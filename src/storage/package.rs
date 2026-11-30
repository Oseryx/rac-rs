//! Self-contained `RobotPackage` folder serialization (`robot.toml` + `meshes/` + `programs/main.mb`).

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::cad_loader::{CadCalibration, RobotCadState};
use crate::kinematics::{
    RobotState,
    dh::{CartesianPose, KinematicChain},
};
use crate::melfa::{PoseRegisters, runner::MelfaRunner};

pub const PACKAGE_FORMAT_VERSION: u32 = 1;
pub const MANIFEST_FILE_NAME: &str = "robot.toml";

#[derive(Debug, Error)]
pub enum PackageError {
    #[error("I/O error accessing '{path}': {source}")]
    Io {
        path: PathBuf,
        source: std::io::Error,
    },
    #[error("Failed to serialize robot.toml: {0}")]
    TomlSerialize(#[from] toml::ser::Error),
    #[error("Invalid robot.toml in '{path}': {source}")]
    TomlParse {
        path: PathBuf,
        source: toml::de::Error,
    },
}

/// Per-link CAD reference serialized inside `robot.toml`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LinkCadManifestEntry {
    pub link_index: usize,
    /// Relative path under the package root (e.g. `"meshes/link_0_L0.stl"`).
    #[serde(default)]
    pub mesh_path: Option<String>,
    #[serde(default)]
    pub calibration: CadCalibration,
    #[serde(default)]
    pub base_color_srgb: Option<[f32; 3]>,
}

/// Canonical manifest stored in `<package_dir>/robot.toml`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotPackageManifest {
    #[serde(default = "default_format_version")]
    pub format_version: u32,
    pub chain: KinematicChain,
    #[serde(default)]
    pub joint_positions: Vec<f64>,
    #[serde(default)]
    pub cad_links: Vec<LinkCadManifestEntry>,
    #[serde(default)]
    pub poses: BTreeMap<String, CartesianPose>,
    #[serde(default)]
    pub default_program_path: Option<String>,
}

fn default_format_version() -> u32 {
    PACKAGE_FORMAT_VERSION
}

/// In-memory loaded robot package ready to apply onto the Bevy `World`.
#[derive(Debug, Clone)]
pub struct LoadedRobotPackage {
    pub package_dir: PathBuf,
    pub manifest: RobotPackageManifest,
    /// Loaded mesh buffers `(link_index, display_file_name, bytes, calibration, color_srgb)`.
    pub mesh_payloads: Vec<LoadedLinkMeshPayload>,
    pub program_source: Option<String>,
}

#[derive(Debug, Clone)]
pub struct LoadedLinkMeshPayload {
    pub link_index: usize,
    pub file_name: String,
    pub bytes: Vec<u8>,
    pub calibration: CadCalibration,
    pub base_color_srgb: Option<[f32; 3]>,
}

/// Writes a self-contained robot package directory (`robot.toml` + `meshes/*` + `programs/main.mb`).
pub fn save_robot_package(
    package_dir: &Path,
    robot: &RobotState,
    cad: &RobotCadState,
    poses: &PoseRegisters,
    script_source: &str,
) -> Result<PathBuf, PackageError> {
    let meshes_dir = package_dir.join("meshes");
    let programs_dir = package_dir.join("programs");

    for dir in [package_dir, meshes_dir.as_path(), programs_dir.as_path()] {
        fs::create_dir_all(dir).map_err(|source| PackageError::Io {
            path: dir.to_path_buf(),
            source,
        })?;
    }

    let dof = robot.chain.dof();
    let mut cad_links = Vec::with_capacity(dof + 1);

    for link_idx in 0..=dof {
        let slot = cad.slots.get(link_idx);
        let calibration = slot.map(|s| s.calibration).unwrap_or_default();
        let base_color_srgb = slot.and_then(|s| s.base_color_srgb);

        let mesh_path = if let Some(s) = slot
            && let (Some(orig_name), Some(raw)) = (&s.file_name, &s.raw_bytes)
        {
            let clean_name = sanitize_file_name(orig_name, link_idx);
            let dest_name = format!("link_{link_idx}_{clean_name}");
            let dest_abs = meshes_dir.join(&dest_name);
            fs::write(&dest_abs, raw.as_ref()).map_err(|source| PackageError::Io {
                path: dest_abs,
                source,
            })?;
            Some(format!("meshes/{dest_name}"))
        } else {
            None
        };

        cad_links.push(LinkCadManifestEntry {
            link_index: link_idx,
            mesh_path,
            calibration,
            base_color_srgb,
        });
    }

    let prog_rel = "programs/main.mb".to_string();
    let prog_abs = package_dir.join(&prog_rel);
    fs::write(&prog_abs, script_source).map_err(|source| PackageError::Io {
        path: prog_abs,
        source,
    })?;

    let manifest = RobotPackageManifest {
        format_version: PACKAGE_FORMAT_VERSION,
        chain: robot.chain.clone(),
        joint_positions: robot.joint_positions.clone(),
        cad_links,
        poses: poses.poses.clone(),
        default_program_path: Some(prog_rel),
    };

    let toml_text = toml::to_string_pretty(&manifest)?;
    let manifest_path = package_dir.join(MANIFEST_FILE_NAME);
    fs::write(&manifest_path, toml_text).map_err(|source| PackageError::Io {
        path: manifest_path.clone(),
        source,
    })?;

    Ok(package_dir.to_path_buf())
}

/// Loads a `RobotPackage` from either its root directory or its `robot.toml` file path.
pub fn load_robot_package(path: &Path) -> Result<LoadedRobotPackage, PackageError> {
    let (package_dir, manifest_path) = if path.is_dir() {
        (path.to_path_buf(), path.join(MANIFEST_FILE_NAME))
    } else {
        let parent = path
            .parent()
            .map(Path::to_path_buf)
            .unwrap_or_else(|| PathBuf::from("."));
        (parent, path.to_path_buf())
    };

    let toml_str = fs::read_to_string(&manifest_path).map_err(|source| PackageError::Io {
        path: manifest_path.clone(),
        source,
    })?;

    let manifest: RobotPackageManifest =
        toml::from_str(&toml_str).map_err(|source| PackageError::TomlParse {
            path: manifest_path,
            source,
        })?;

    let mut mesh_payloads = Vec::new();
    for entry in &manifest.cad_links {
        if let Some(rel) = &entry.mesh_path {
            let mesh_abs = package_dir.join(rel);
            let bytes = fs::read(&mesh_abs).map_err(|source| PackageError::Io {
                path: mesh_abs.clone(),
                source,
            })?;
            let file_name = mesh_abs
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or("mesh.stl")
                .to_string();
            mesh_payloads.push(LoadedLinkMeshPayload {
                link_index: entry.link_index,
                file_name,
                bytes,
                calibration: entry.calibration,
                base_color_srgb: entry.base_color_srgb,
            });
        }
    }

    let program_source = if let Some(rel_prog) = &manifest.default_program_path {
        let prog_abs = package_dir.join(rel_prog);
        fs::read_to_string(&prog_abs).ok()
    } else {
        None
    };

    Ok(LoadedRobotPackage {
        package_dir,
        manifest,
        mesh_payloads,
        program_source,
    })
}

/// Applies a [`LoadedRobotPackage`] onto the Bevy `World` (DH chain, CAD meshes, calibrations, poses, script, and camera).
pub fn apply_loaded_package_to_world(world: &mut bevy::prelude::World, pkg: LoadedRobotPackage) {
    use bevy::asset::io::embedded::EmbeddedAssetRegistry;
    use bevy::prelude::{AssetServer, Assets, Mesh, StandardMaterial, Transform};

    let dof = pkg.manifest.chain.dof();

    // 1. Update RobotState
    if let Some(mut robot) = world.get_resource_mut::<RobotState>() {
        robot.active_preset = None;
        robot.chain = pkg.manifest.chain.clone();
        robot.joint_positions = robot.chain.clamp_joints(&pkg.manifest.joint_positions);
        robot.structure_generation = robot.structure_generation.wrapping_add(1);
        robot.refresh_kinematics();
    }

    // 2. Populate RobotCadState (calibrations on all links + mesh assets where present)
    let mut loaded_meshes = 0usize;
    world.resource_scope::<RobotCadState, _>(|world, mut cad| {
        cad.clear_all(dof);
        for entry in &pkg.manifest.cad_links {
            if entry.link_index < cad.slots.len() {
                cad.slots[entry.link_index].calibration = entry.calibration;
                cad.slots[entry.link_index].base_color_srgb = entry.base_color_srgb;
            }
        }

        world.resource_scope::<Assets<Mesh>, _>(|world, mut meshes| {
            world.resource_scope::<Assets<StandardMaterial>, _>(|world, mut materials| {
                let embedded = world.resource::<EmbeddedAssetRegistry>();
                let asset_server = world.resource::<AssetServer>();
                for item in pkg.mesh_payloads {
                    if cad
                        .load_bytes_into_slot(
                            item.link_index,
                            item.file_name,
                            item.bytes,
                            Some(item.calibration),
                            item.base_color_srgb,
                            &mut meshes,
                            &mut materials,
                            embedded,
                            asset_server,
                        )
                        .is_ok()
                    {
                        loaded_meshes += 1;
                    }
                }
            });
        });
    });

    if let Some(mut view) = world.get_resource_mut::<crate::scene::visuals::SceneViewSettings>() {
        view.show_cad_meshes = true;
        view.show_skeleton = loaded_meshes == 0;
    }

    // 3. Restore PoseRegisters & MELFA script
    let resolved_poses = if pkg.manifest.poses.is_empty() {
        world
            .get_resource::<RobotState>()
            .map(PoseRegisters::from_preset_robot)
    } else {
        Some(PoseRegisters {
            poses: pkg.manifest.poses,
        })
    };
    if let (Some(new_poses), Some(mut poses)) =
        (resolved_poses, world.get_resource_mut::<PoseRegisters>())
    {
        *poses = new_poses;
    }

    if let Some(mut runner) = world.get_resource_mut::<MelfaRunner>() {
        if let Some(src) = pkg.program_source {
            runner.source_code = src;
        }
        runner.compile_source();
    }

    world.resource_scope::<crate::ik::IkTargetState, _>(|world, mut ik| {
        if let Some(robot) = world.get_resource::<RobotState>() {
            ik.snap_to_current_tcp(robot);
        }
    });

    if let Some(mut trail) = world.get_resource_mut::<crate::melfa::TcpTrail>() {
        trail.clear();
    }
    if let Some(mut tel) = world.get_resource_mut::<crate::melfa::MotionTelemetry>() {
        tel.clear();
    }

    // 4. Frame camera smoothly around loaded robot
    let mut cam_q = world.query::<(&mut Transform, &mut crate::scene::camera::PanOrbitCamera)>();
    if let Ok((mut tf, mut pan_orbit)) = cam_q.single_mut(world) {
        pan_orbit.frame(0.42, 1.85, &mut tf);
    }
}

pub fn slugify_robot_name(name: &str) -> String {
    let mut slug = String::with_capacity(name.len());
    let mut prev_sep = false;
    for ch in name.chars() {
        if ch.is_ascii_alphanumeric() {
            slug.push(ch.to_ascii_lowercase());
            prev_sep = false;
        } else if !prev_sep && !slug.is_empty() {
            slug.push('_');
            prev_sep = true;
        }
    }
    let trimmed = slug.trim_matches('_');
    if trimmed.is_empty() {
        "custom_robot".to_string()
    } else {
        trimmed.to_string()
    }
}

fn sanitize_file_name(raw: &str, fallback_idx: usize) -> String {
    let fname = Path::new(raw)
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("");
    let cleaned: String = fname
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '.' || c == '_' || c == '-' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if cleaned.is_empty() {
        format!("mesh_{fallback_idx}.stl")
    } else {
        cleaned
    }
}
