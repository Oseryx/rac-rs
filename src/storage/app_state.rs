//! OS-standard desktop workspace persistence (`<ProjectDirs>/app_state.ron`).

use std::fs;
use std::path::{Path, PathBuf};

use directories::ProjectDirs;
use egui_dock::DockState;
use serde::{Deserialize, Serialize};

use crate::ik::metrics::TracIkSolveType;
use crate::kinematics::presets::BuiltinPreset;
use crate::ui::tabs::{DockLayout, Tab};

pub const APP_STATE_FILE_NAME: &str = "app_state.ron";
pub const MAX_RECENT_PACKAGES: usize = 8;

/// Resolves the OS-native configuration & state directory for `rac-rs`
/// (e.g. `~/Library/Application Support/io.rac.rac-rs` on macOS).
pub fn resolve_app_data_dir() -> Option<PathBuf> {
    ProjectDirs::from("io", "rac", "rac-rs").map(|dirs| dirs.data_local_dir().to_path_buf())
}

/// Persistent session state written to `app_state.ron`.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct PersistentAppState {
    pub dock_state: DockState<Tab>,
    pub show_grid: bool,
    pub grid_cell_size: f32,
    pub show_joint_axes: bool,
    pub show_skeleton: bool,
    pub show_cad_meshes: bool,
    pub show_gripper: bool,
    pub show_tcp_trail: bool,
    pub show_target_gizmo: bool,
    pub live_follow_gizmo: bool,
    pub ik_solve_type: TracIkSolveType,
    pub ik_timeout_ms: f64,
    pub ik_tolerance: f64,
    pub active_preset: Option<BuiltinPreset>,
    pub last_package_dir: Option<PathBuf>,
    pub recent_packages: Vec<PathBuf>,
    pub scratchpad_script: String,
    pub ovrd_pct: f64,
}

impl Default for PersistentAppState {
    fn default() -> Self {
        Self {
            dock_state: DockLayout::default().state,
            show_grid: true,
            grid_cell_size: 0.2,
            show_joint_axes: true,
            show_skeleton: true,
            show_cad_meshes: true,
            show_gripper: true,
            show_tcp_trail: true,
            show_target_gizmo: true,
            live_follow_gizmo: true,
            ik_solve_type: TracIkSolveType::Distance,
            ik_timeout_ms: 5.0,
            ik_tolerance: 1e-5,
            active_preset: Some(BuiltinPreset::Rv4fl),
            last_package_dir: None,
            recent_packages: Vec::new(),
            scratchpad_script: crate::melfa::SampleProgram::PickAndPlace.source().to_string(),
            ovrd_pct: 100.0,
        }
    }
}

impl PersistentAppState {
    /// Adds `dir` to the front of `recent_packages` (deduplicated and capped at `MAX_RECENT_PACKAGES`).
    pub fn record_recent_package(&mut self, dir: PathBuf) {
        self.recent_packages.retain(|p| p != &dir);
        self.recent_packages.insert(0, dir.clone());
        self.recent_packages.truncate(MAX_RECENT_PACKAGES);
        self.last_package_dir = Some(dir);
    }

    pub fn save_to_path(&self, file_path: &Path) -> Result<(), String> {
        if let Some(parent) = file_path.parent() {
            fs::create_dir_all(parent).map_err(|e| format!("mkdir {}: {e}", parent.display()))?;
        }
        let pretty = ron::ser::PrettyConfig::new()
            .depth_limit(6)
            .separate_tuple_members(true);
        let encoded = ron::ser::to_string_pretty(self, pretty)
            .map_err(|e| format!("RON serialize error: {e}"))?;
        fs::write(file_path, encoded).map_err(|e| format!("write {}: {e}", file_path.display()))
    }

    /// Loads `app_state.ron` from `file_path`, falling back cleanly to `Default` if missing or corrupt.
    pub fn load_from_path_or_default(file_path: &Path) -> Self {
        let Ok(raw) = fs::read_to_string(file_path) else {
            return Self::default();
        };
        match ron::from_str::<Self>(&raw) {
            Ok(mut state) => {
                // Guard against empty dock surface if user closed every panel before quitting
                if state.dock_state.main_surface().is_empty() {
                    state.dock_state = DockLayout::default().state;
                }
                state.ik_timeout_ms = state.ik_timeout_ms.clamp(0.5, 50.0);
                state.ovrd_pct = state.ovrd_pct.clamp(1.0, 100.0);
                state
            }
            Err(err) => {
                bevy::log::warn!(
                    "Ignoring corrupt {} ({err}); restoring default workspace.",
                    file_path.display()
                );
                Self::default()
            }
        }
    }
}
