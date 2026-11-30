//! Desktop OS storage plugin managing `app_state.ron`, local Robot Library,
//! and non-blocking `rfd::AsyncFileDialog` open/save operations for `RobotPackage`s and `.mb` scripts.

pub mod app_state;
pub mod package;

use std::fs;
use std::path::PathBuf;

use bevy::{
    prelude::*,
    tasks::{IoTaskPool, Task, block_on, poll_once},
    window::WindowCloseRequested,
};

use self::{
    app_state::{APP_STATE_FILE_NAME, PersistentAppState, resolve_app_data_dir},
    package::{
        LoadedRobotPackage, apply_loaded_package_to_world, load_robot_package, save_robot_package,
        slugify_robot_name,
    },
};
use crate::cad_loader::RobotCadState;
use crate::ik::IkTargetState;
use crate::kinematics::RobotState;
use crate::melfa::{PoseRegisters, runner::MelfaRunner};
use crate::scene::{GridSettings, visuals::SceneViewSettings};
use crate::ui::tabs::DockLayout;

pub struct StoragePlugin;

impl Plugin for StoragePlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<StorageManager>()
            .add_systems(
                PostStartup,
                restore_workspace_on_startup,
            )
            .add_systems(
                Update,
                (
                    poll_async_storage_tasks,
                    periodic_and_exit_autosave_system,
                ),
            );
    }
}

pub enum StorageTaskOutcome {
    OpenPackage(Result<Box<LoadedRobotPackage>, String>),
    SavedPackage(Result<PathBuf, String>),
    OpenScript(Result<(String, String), String>),
    SavedScript(Result<PathBuf, String>),
}

#[derive(Resource)]
pub struct StorageManager {
    pub app_data_dir: Option<PathBuf>,
    pub recent_packages: Vec<PathBuf>,
    pub active_package_dir: Option<PathBuf>,
    pub last_status_banner: Option<String>,
    pub autosave_timer: Timer,
    pub tasks: Vec<Task<Option<StorageTaskOutcome>>>,
}

impl Default for StorageManager {
    fn default() -> Self {
        Self {
            app_data_dir: resolve_app_data_dir(),
            recent_packages: Vec::new(),
            active_package_dir: None,
            last_status_banner: None,
            autosave_timer: Timer::from_seconds(8.0, TimerMode::Repeating),
            tasks: Vec::new(),
        }
    }
}

impl StorageManager {
    pub fn app_state_file(&self) -> Option<PathBuf> {
        self.app_data_dir.as_ref().map(|d| d.join(APP_STATE_FILE_NAME))
    }

    pub fn local_library_dir(&self) -> Option<PathBuf> {
        self.app_data_dir.as_ref().map(|d| d.join("library"))
    }

    /// Lists saved robot package folders inside `<ProjectDirs>/library/`.
    pub fn list_library_packages(&self) -> Vec<(String, PathBuf)> {
        let Some(lib_dir) = self.local_library_dir() else {
            return Vec::new();
        };
        let Ok(entries) = fs::read_dir(lib_dir) else {
            return Vec::new();
        };
        let mut out: Vec<(String, PathBuf)> = entries
            .flatten()
            .filter_map(|e| {
                let p = e.path();
                if p.is_dir() && p.join("robot.toml").is_file() {
                    let name = p.file_name()?.to_str()?.to_string();
                    Some((name, p))
                } else {
                    None
                }
            })
            .collect();
        out.sort_by(|a, b| a.0.cmp(&b.0));
        out
    }

    pub fn spawn_open_package_manifest_dialog(&mut self) {
        let task = IoTaskPool::get().spawn(async move {
            let picked = rfd::AsyncFileDialog::new()
                .set_title("Open Robot Package (robot.toml)")
                .add_filter("Robot Package Manifest (robot.toml)", &["toml"])
                .pick_file()
                .await?;
            let path = picked.path().to_path_buf();
            let res = load_robot_package(&path)
                .map(Box::new)
                .map_err(|e| e.to_string());
            Some(StorageTaskOutcome::OpenPackage(res))
        });
        self.tasks.push(task);
    }

    pub fn spawn_open_package_folder_dialog(&mut self) {
        let task = IoTaskPool::get().spawn(async move {
            let folder = rfd::AsyncFileDialog::new()
                .set_title("Select Robot Package Folder")
                .pick_folder()
                .await?;
            let path = folder.path().to_path_buf();
            let res = load_robot_package(&path)
                .map(Box::new)
                .map_err(|e| e.to_string());
            Some(StorageTaskOutcome::OpenPackage(res))
        });
        self.tasks.push(task);
    }

    pub fn spawn_save_package_dialog(
        &mut self,
        robot: &RobotState,
        cad: &RobotCadState,
        poses: &PoseRegisters,
        script_source: String,
    ) {
        let robot_snap = RobotSnapshot {
            chain: robot.chain.clone(),
            joint_positions: robot.joint_positions.clone(),
        };
        let cad_snap = cad.clone_for_export();
        let poses_snap = poses.clone();
        let default_slug = slugify_robot_name(&robot.chain.name);

        let task = IoTaskPool::get().spawn(async move {
            let parent_folder = rfd::AsyncFileDialog::new()
                .set_title(format!(
                    "Choose Parent Folder to Save Robot Package '{default_slug}'"
                ))
                .pick_folder()
                .await?;
            let dest_dir = parent_folder.path().join(&default_slug);
            let temp_robot = robot_snap.into_robot_state();
            let res = save_robot_package(&dest_dir, &temp_robot, &cad_snap, &poses_snap, &script_source)
                .map_err(|e| e.to_string());
            Some(StorageTaskOutcome::SavedPackage(res))
        });
        self.tasks.push(task);
    }

    pub fn spawn_open_script_dialog(&mut self) {
        let task = IoTaskPool::get().spawn(async move {
            let file = rfd::AsyncFileDialog::new()
                .set_title("Open MELFA-BASIC Script")
                .add_filter("MELFA-BASIC Script (.mb, .prg, .txt)", &["mb", "prg", "txt"])
                .pick_file()
                .await?;
            let name = file.file_name();
            let bytes = file.read().await;
            let res = String::from_utf8(bytes)
                .map(|src| (name, src))
                .map_err(|e| format!("Invalid UTF-8 script file: {e}"));
            Some(StorageTaskOutcome::OpenScript(res))
        });
        self.tasks.push(task);
    }

    pub fn spawn_save_script_dialog(&mut self, source_code: String) {
        let task = IoTaskPool::get().spawn(async move {
            let file = rfd::AsyncFileDialog::new()
                .set_title("Save MELFA-BASIC Script As")
                .set_file_name("program.mb")
                .add_filter("MELFA-BASIC Script (.mb)", &["mb", "prg", "txt"])
                .save_file()
                .await?;
            let path = file.path().to_path_buf();
            let res = fs::write(&path, source_code.as_bytes())
                .map(|()| path)
                .map_err(|e| e.to_string());
            Some(StorageTaskOutcome::SavedScript(res))
        });
        self.tasks.push(task);
    }
}

struct RobotSnapshot {
    chain: crate::kinematics::dh::KinematicChain,
    joint_positions: Vec<f64>,
}

impl RobotSnapshot {
    fn into_robot_state(self) -> RobotState {
        let fk_cache = self.chain.forward_kinematics(&self.joint_positions);
        let tcp_pose = crate::kinematics::dh::CartesianPose::from_isometry(&fk_cache.tcp_transform);
        RobotState {
            active_preset: None,
            chain: self.chain,
            joint_positions: self.joint_positions,
            fk_cache,
            tcp_pose,
            structure_generation: 1,
        }
    }
}

impl RobotCadState {
    /// Clones link filenames, raw byte buffers (`Arc<[u8]>`), and calibrations for off-thread package saving.
    pub fn clone_for_export(&self) -> Self {
        Self {
            slots: self.slots.clone(),
            next_upload_serial: self.next_upload_serial,
        }
    }
}

/// Saves the current robot directly into `<ProjectDirs>/library/<robot_slug>/`.
pub fn save_current_robot_to_local_library(world: &mut World) -> Result<PathBuf, String> {
    let lib_dir = world
        .get_resource::<StorageManager>()
        .and_then(|s| s.local_library_dir())
        .ok_or_else(|| "OS application support directory unavailable.".to_string())?;

    let (dest_dir, res) = {
        let robot = world
            .get_resource::<RobotState>()
            .ok_or_else(|| "RobotState missing.".to_string())?;
        let cad = world
            .get_resource::<RobotCadState>()
            .ok_or_else(|| "RobotCadState missing.".to_string())?;
        let poses = world
            .get_resource::<PoseRegisters>()
            .ok_or_else(|| "PoseRegisters missing.".to_string())?;
        let script = world
            .get_resource::<MelfaRunner>()
            .map(|r| r.source_code.as_str())
            .unwrap_or("");

        let slug = slugify_robot_name(&robot.chain.name);
        let dest = lib_dir.join(slug);
        let saved = save_robot_package(&dest, robot, cad, poses, script).map_err(|e| e.to_string());
        (dest, saved)
    };

    let path = res?;
    if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
        storage.active_package_dir = Some(dest_dir.clone());
        storage.recent_packages.retain(|p| p != &dest_dir);
        storage.recent_packages.insert(0, dest_dir);
        storage.recent_packages.truncate(app_state::MAX_RECENT_PACKAGES);
        storage.last_status_banner = Some(format!("Saved to Library: {}", path.display()));
    }
    flush_app_state_snapshot(world);
    Ok(path)
}

/// Synchronously loads a `RobotPackage` from `path` (e.g. from `Recent Packages` or `Local Library`).
pub fn open_package_from_known_path(world: &mut World, path: &std::path::Path) -> Result<(), String> {
    let pkg = load_robot_package(path).map_err(|e| e.to_string())?;
    let pkg_dir = pkg.package_dir.clone();
    let robot_name = pkg.manifest.chain.name.clone();
    apply_loaded_package_to_world(world, pkg);

    if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
        storage.active_package_dir = Some(pkg_dir.clone());
        storage.recent_packages.retain(|p| p != &pkg_dir);
        storage.recent_packages.insert(0, pkg_dir);
        storage.recent_packages.truncate(app_state::MAX_RECENT_PACKAGES);
        storage.last_status_banner = Some(format!("Loaded package: {robot_name}"));
    }
    flush_app_state_snapshot(world);
    Ok(())
}

fn restore_workspace_on_startup(world: &mut World) {
    let Some(state_path) = world
        .get_resource::<StorageManager>()
        .and_then(StorageManager::app_state_file)
    else {
        return;
    };

    if !state_path.exists() {
        // First launch: load default preset's tailored demo script & poses
        if let Some(preset) = world.get_resource::<RobotState>().and_then(|r| r.active_preset) {
            crate::ui::ribbon::load_preset_and_frame_camera(world, preset);
        }
        return;
    }

    let persisted = PersistentAppState::load_from_path_or_default(&state_path);

    if let Some(mut dock) = world.get_resource_mut::<DockLayout>() {
        dock.state = persisted.dock_state;
    }
    if let Some(mut grid) = world.get_resource_mut::<GridSettings>() {
        grid.show_grid = persisted.show_grid;
        grid.cell_size = persisted.grid_cell_size.clamp(0.02, 5.0);
    }
    if let Some(mut view) = world.get_resource_mut::<SceneViewSettings>() {
        view.show_joint_axes = persisted.show_joint_axes;
        view.show_skeleton = persisted.show_skeleton;
        view.show_cad_meshes = persisted.show_cad_meshes;
        view.show_gripper = persisted.show_gripper;
        view.show_tcp_trail = persisted.show_tcp_trail;
    }
    if let Some(mut ik) = world.get_resource_mut::<IkTargetState>() {
        ik.show_target_gizmo = persisted.show_target_gizmo;
        ik.live_follow_gizmo = persisted.live_follow_gizmo;
        ik.solve_type = persisted.ik_solve_type;
        ik.timeout_ms = persisted.ik_timeout_ms;
        ik.tolerance = persisted.ik_tolerance;
    }
    if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
        storage.recent_packages = persisted
            .recent_packages
            .into_iter()
            .filter(|p| p.exists())
            .collect();
        storage.active_package_dir = persisted.last_package_dir.clone();
    }

    // Restore active robot: prefer last opened RobotPackage if no active_preset was selected
    let mut restored_package = false;
    if persisted.active_preset.is_none()
        && let Some(ref pkg_dir) = persisted.last_package_dir
        && pkg_dir.exists()
        && let Ok(pkg) = load_robot_package(pkg_dir)
    {
        apply_loaded_package_to_world(world, pkg);
        restored_package = true;
    }

    if !restored_package {
        let preset = persisted.active_preset.unwrap_or_default();
        crate::ui::ribbon::load_preset_and_frame_camera(world, preset);
        // Preserve user's explicit skeleton/CAD visibility preferences after preset load
        if let Some(mut view) = world.get_resource_mut::<SceneViewSettings>() {
            view.show_joint_axes = persisted.show_joint_axes;
            view.show_cad_meshes = persisted.show_cad_meshes;
            view.show_gripper = persisted.show_gripper;
            view.show_tcp_trail = persisted.show_tcp_trail;
        }
    }

    // Restore scratchpad MELFA script & override
    if let Some(mut runner) = world.get_resource_mut::<MelfaRunner>() {
        if !persisted.scratchpad_script.trim().is_empty() {
            runner.source_code = persisted.scratchpad_script;
            runner.compile_source();
        }
        runner.ovrd_pct = persisted.ovrd_pct;
    }
}

fn poll_async_storage_tasks(world: &mut World) {
    let mut finished = Vec::new();
    if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
        storage.tasks.retain_mut(|task| {
            if let Some(outcome) = block_on(poll_once(task)) {
                if let Some(item) = outcome {
                    finished.push(item);
                }
                false
            } else {
                true
            }
        });
    }

    for outcome in finished {
        match outcome {
            StorageTaskOutcome::OpenPackage(Ok(pkg)) => {
                let dir = pkg.package_dir.clone();
                let name = pkg.manifest.chain.name.clone();
                apply_loaded_package_to_world(world, *pkg);
                if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
                    storage.active_package_dir = Some(dir.clone());
                    storage.recent_packages.retain(|p| p != &dir);
                    storage.recent_packages.insert(0, dir);
                    storage.recent_packages.truncate(app_state::MAX_RECENT_PACKAGES);
                    storage.last_status_banner = Some(format!("Loaded package: {name}"));
                }
                flush_app_state_snapshot(world);
            }
            StorageTaskOutcome::OpenPackage(Err(err)) => {
                warn!("Failed to open RobotPackage: {err}");
                if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
                    storage.last_status_banner = Some(format!("Package open failed: {err}"));
                }
            }
            StorageTaskOutcome::SavedPackage(Ok(dir)) => {
                if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
                    storage.active_package_dir = Some(dir.clone());
                    storage.recent_packages.retain(|p| p != &dir);
                    storage.recent_packages.insert(0, dir.clone());
                    storage.recent_packages.truncate(app_state::MAX_RECENT_PACKAGES);
                    storage.last_status_banner = Some(format!("Saved package: {}", dir.display()));
                }
                flush_app_state_snapshot(world);
            }
            StorageTaskOutcome::SavedPackage(Err(err)) => {
                warn!("Failed to save RobotPackage: {err}");
                if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
                    storage.last_status_banner = Some(format!("Package save failed: {err}"));
                }
            }
            StorageTaskOutcome::OpenScript(Ok((name, src))) => {
                if let Some(mut runner) = world.get_resource_mut::<MelfaRunner>() {
                    runner.source_code = src;
                    runner.compile_source();
                }
                if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
                    storage.last_status_banner = Some(format!("Opened script: {name}"));
                }
                flush_app_state_snapshot(world);
            }
            StorageTaskOutcome::OpenScript(Err(err)) => {
                if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
                    storage.last_status_banner = Some(format!("Script open failed: {err}"));
                }
            }
            StorageTaskOutcome::SavedScript(Ok(path)) => {
                if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
                    storage.last_status_banner = Some(format!("Saved script: {}", path.display()));
                }
            }
            StorageTaskOutcome::SavedScript(Err(err)) => {
                if let Some(mut storage) = world.get_resource_mut::<StorageManager>() {
                    storage.last_status_banner = Some(format!("Script save failed: {err}"));
                }
            }
        }
    }
}

fn periodic_and_exit_autosave_system(world: &mut World) {
    let dt = world
        .get_resource::<Time>()
        .map(Time::delta)
        .unwrap_or_default();

    let exiting = world
        .get_resource::<Messages<AppExit>>()
        .is_some_and(|m| !m.is_empty())
        || world
            .get_resource::<Messages<WindowCloseRequested>>()
            .is_some_and(|m| !m.is_empty());

    let timer_fired = world
        .get_resource_mut::<StorageManager>()
        .is_some_and(|mut s| s.autosave_timer.tick(dt).just_finished());

    if exiting || timer_fired {
        flush_app_state_snapshot(world);
    }
}

pub fn flush_app_state_snapshot(world: &mut World) {
    let Some(state_path) = world
        .get_resource::<StorageManager>()
        .and_then(StorageManager::app_state_file)
    else {
        return;
    };

    let dock_state = world
        .get_resource::<DockLayout>()
        .map(|d| d.state.clone())
        .unwrap_or_else(|| DockLayout::default().state);
    let (show_grid, grid_cell_size) = world
        .get_resource::<GridSettings>()
        .map(|g| (g.show_grid, g.cell_size))
        .unwrap_or((true, 0.2));
    let (show_joint_axes, show_skeleton, show_cad_meshes, show_gripper, show_tcp_trail) = world
        .get_resource::<SceneViewSettings>()
        .map(|v| {
            (
                v.show_joint_axes,
                v.show_skeleton,
                v.show_cad_meshes,
                v.show_gripper,
                v.show_tcp_trail,
            )
        })
        .unwrap_or((true, true, true, true, true));
    let (show_target_gizmo, live_follow_gizmo, ik_solve_type, ik_timeout_ms, ik_tolerance) = world
        .get_resource::<IkTargetState>()
        .map(|ik| {
            (
                ik.show_target_gizmo,
                ik.live_follow_gizmo,
                ik.solve_type,
                ik.timeout_ms,
                ik.tolerance,
            )
        })
        .unwrap_or((true, true, crate::ik::metrics::TracIkSolveType::Distance, 5.0, 1e-5));
    let active_preset = world
        .get_resource::<RobotState>()
        .and_then(|r| r.active_preset);
    let (last_package_dir, recent_packages) = world
        .get_resource::<StorageManager>()
        .map(|s| (s.active_package_dir.clone(), s.recent_packages.clone()))
        .unwrap_or_default();
    let (scratchpad_script, ovrd_pct) = world
        .get_resource::<MelfaRunner>()
        .map(|r| (r.source_code.clone(), r.ovrd_pct))
        .unwrap_or_else(|| (String::new(), 100.0));

    let snapshot = PersistentAppState {
        dock_state,
        show_grid,
        grid_cell_size,
        show_joint_axes,
        show_skeleton,
        show_cad_meshes,
        show_gripper,
        show_tcp_trail,
        show_target_gizmo,
        live_follow_gizmo,
        ik_solve_type,
        ik_timeout_ms,
        ik_tolerance,
        active_preset,
        last_package_dir,
        recent_packages,
        scratchpad_script,
        ovrd_pct,
    };

    if let Err(err) = snapshot.save_to_path(&state_path) {
        warn!("Autosave to {} failed: {err}", state_path.display());
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::cad_loader::{CadCalibration, LinkCadSlot};
    use crate::kinematics::presets::BuiltinPreset;

    fn make_unique_temp_dir(label: &str) -> PathBuf {
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("rac_rs_test_{label}_{nanos}"));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn robot_package_round_trips_dh_chain_cad_meshes_poses_and_script() {
        let temp = make_unique_temp_dir("pkg_roundtrip");
        let pkg_dir = temp.join("custom_scara_cell");

        let mut robot = RobotState::from_preset(BuiltinPreset::Scara);
        robot.chain.name = "Custom SCARA Cell".into();
        robot.joint_positions = vec![0.3, -0.4, 0.18, 0.5];
        robot.refresh_kinematics();

        // Build minimal valid ASCII STL payload on Link 1 to verify self-contained mesh copying
        let ascii_stl = b"solid link1\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 0.1 0 0\nvertex 0 0.1 0\nendloop\nendfacet\nendsolid link1\n";
        let mut cad = RobotCadState::default();
        cad.clear_all(robot.chain.dof());
        cad.slots[1] = LinkCadSlot {
            file_name: Some("arm1.stl".into()),
            raw_bytes: Some(Arc::from(&ascii_stl[..])),
            asset: None,
            calibration: CadCalibration {
                offset_xyz_m: [0.01, -0.02, 0.05],
                offset_rpy_deg: [90.0, 0.0, 0.0],
                scale: 0.001,
                visible: true,
            },
            base_color_srgb: Some([0.8, 0.3, 0.2]),
            revision: 1,
            last_error: None,
        };

        let poses = PoseRegisters::from_preset_robot(&robot);
        let script = "SERVO ON\nMOV P1\nHCLOSE 1\nEND\n";

        save_robot_package(&pkg_dir, &robot, &cad, &poses, script)
            .expect("saving RobotPackage must succeed");

        assert!(pkg_dir.join("robot.toml").is_file());
        assert!(pkg_dir.join("programs/main.mb").is_file());

        let loaded = load_robot_package(&pkg_dir).expect("loading RobotPackage must succeed");
        assert_eq!(loaded.manifest.chain.name, "Custom SCARA Cell");
        assert_eq!(loaded.manifest.chain, robot.chain);
        assert_eq!(loaded.manifest.joint_positions, robot.joint_positions);
        assert_eq!(loaded.manifest.poses, poses.poses);
        assert_eq!(loaded.program_source.as_deref(), Some(script));
        assert_eq!(loaded.mesh_payloads.len(), 1);
        assert_eq!(loaded.mesh_payloads[0].link_index, 1);
        assert_eq!(loaded.mesh_payloads[0].bytes, ascii_stl);
        assert_eq!(loaded.mesh_payloads[0].calibration.scale, 0.001);

        let _ = fs::remove_dir_all(&temp);
    }

    #[test]
    fn persistent_app_state_round_trips_and_recovers_from_corrupt_ron() {
        let temp = make_unique_temp_dir("app_state");
        let state_file = temp.join("app_state.ron");

        let mut original = PersistentAppState {
            show_grid: false,
            grid_cell_size: 0.5,
            show_tcp_trail: false,
            ik_timeout_ms: 12.5,
            scratchpad_script: "10 MOV P2\n20 END".into(),
            ovrd_pct: 65.0,
            ..Default::default()
        };
        original.record_recent_package(PathBuf::from("/tmp/demo_pkg"));
        original
            .save_to_path(&state_file)
            .expect("saving app_state.ron must succeed");

        let restored = PersistentAppState::load_from_path_or_default(&state_file);
        assert!(!restored.show_grid);
        assert!((restored.grid_cell_size - 0.5).abs() < 1e-6);
        assert!(!restored.show_tcp_trail);
        assert!((restored.ik_timeout_ms - 12.5).abs() < 1e-6);
        assert_eq!(restored.scratchpad_script, "10 MOV P2\n20 END");
        assert_eq!(restored.ovrd_pct, 65.0);
        assert_eq!(restored.recent_packages, vec![PathBuf::from("/tmp/demo_pkg")]);

        // Corrupt the RON file and verify graceful fallback to defaults without panicking
        fs::write(&state_file, "<<<not valid RON syntax").unwrap();
        let fallback = PersistentAppState::load_from_path_or_default(&state_file);
        assert!(fallback.show_grid);
        assert!(!fallback.dock_state.main_surface().is_empty());

        let _ = fs::remove_dir_all(&temp);
    }
}
