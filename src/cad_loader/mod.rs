//! Per-link CAD mesh state, async `rfd::AsyncFileDialog` picker polling, and local
//! `(X, Y, Z, Roll, Pitch, Yaw, Scale)` calibration applied to `CadMeshContainer` entities.

pub mod glb;
pub mod stl;

use std::sync::Arc;

use bevy::{
    asset::io::embedded::EmbeddedAssetRegistry,
    prelude::*,
    tasks::{IoTaskPool, Task, block_on, poll_once},
    world_serialization::{WorldAsset, WorldAssetRoot},
};
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::kinematics::RobotState;
use crate::scene::visuals::CadMeshContainer;

#[derive(Debug, Error)]
pub enum CadLoadError {
    #[error("Unsupported CAD extension '{0}' (expected .stl, .glb, or .gltf)")]
    UnsupportedExtension(String),
    #[error(transparent)]
    Stl(#[from] stl::StlLoadError),
    #[error(transparent)]
    Glb(#[from] glb::GlbLoadError),
}

pub struct CadLoaderPlugin;

impl Plugin for CadLoaderPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<RobotCadState>()
            .init_resource::<PendingCadDialogTasks>()
            .add_systems(Startup, load_initial_preset_cad_meshes)
            .add_systems(
                Update,
                (
                    resize_cad_slots_to_robot,
                    poll_async_cad_dialog_tasks,
                    sync_cad_containers_in_scene,
                )
                    .chain()
                    .after(crate::scene::visuals::sync_robot_hierarchy),
            );
    }
}

/// Editable local origin and unit-scale calibration aligning a CAD mesh to its parent DH frame.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CadCalibration {
    pub offset_xyz_m: [f64; 3],
    /// Extrinsic XYZ (Roll, Pitch, Yaw) in degrees.
    pub offset_rpy_deg: [f64; 3],
    pub scale: f64,
    pub visible: bool,
}

impl Default for CadCalibration {
    fn default() -> Self {
        Self {
            offset_xyz_m: [0.0, 0.0, 0.0],
            offset_rpy_deg: [0.0, 0.0, 0.0],
            scale: 1.0,
            visible: true,
        }
    }
}

impl CadCalibration {
    pub fn from_isometry(iso: &nalgebra::Isometry3<f64>, scale: f64) -> Self {
        let t = iso.translation.vector;
        let (r, p, y) = iso.rotation.euler_angles();
        Self {
            offset_xyz_m: [t.x, t.y, t.z],
            offset_rpy_deg: [r.to_degrees(), p.to_degrees(), y.to_degrees()],
            scale,
            visible: true,
        }
    }

    pub fn to_isometry(self) -> nalgebra::Isometry3<f64> {
        nalgebra::Isometry3::from_parts(
            nalgebra::Translation3::new(
                self.offset_xyz_m[0],
                self.offset_xyz_m[1],
                self.offset_xyz_m[2],
            ),
            nalgebra::UnitQuaternion::from_euler_angles(
                self.offset_rpy_deg[0].to_radians(),
                self.offset_rpy_deg[1].to_radians(),
                self.offset_rpy_deg[2].to_radians(),
            ),
        )
    }

    pub fn to_local_transform(self) -> Transform {
        let s = (self.scale as f32).max(1e-6);
        let rot = Quat::from_euler(
            EulerRot::ZYX,
            (self.offset_rpy_deg[2] as f32).to_radians(),
            (self.offset_rpy_deg[1] as f32).to_radians(),
            (self.offset_rpy_deg[0] as f32).to_radians(),
        );
        Transform {
            translation: Vec3::new(
                self.offset_xyz_m[0] as f32,
                self.offset_xyz_m[1] as f32,
                self.offset_xyz_m[2] as f32,
            ),
            rotation: rot,
            scale: Vec3::splat(s),
        }
    }
}

#[derive(Clone)]
pub enum LoadedCadAsset {
    Stl {
        mesh: Handle<Mesh>,
        material: Handle<StandardMaterial>,
    },
    GlbScene {
        scene: Handle<WorldAsset>,
    },
}

/// Authoritative CAD attachment and calibration record for a single link (`0 = Base`, `1..=N = Links`).
#[derive(Clone, Default)]
pub struct LinkCadSlot {
    pub file_name: Option<String>,
    pub raw_bytes: Option<Arc<[u8]>>,
    pub asset: Option<LoadedCadAsset>,
    pub calibration: CadCalibration,
    pub base_color_srgb: Option<[f32; 3]>,
    pub revision: u64,
    pub last_error: Option<String>,
}

/// Holds CAD meshes and local calibration transforms for `Base (0)` and `Links (1..=N)`.
#[derive(Resource)]
pub struct RobotCadState {
    pub slots: Vec<LinkCadSlot>,
    pub next_upload_serial: u64,
}

impl Default for RobotCadState {
    fn default() -> Self {
        Self {
            slots: vec![LinkCadSlot::default(); 7],
            next_upload_serial: 1,
        }
    }
}

impl RobotCadState {
    pub fn ensure_link_count(&mut self, dof: usize) {
        let required = dof + 1;
        if self.slots.len() != required {
            self.slots.resize_with(required, LinkCadSlot::default);
        }
    }

    pub fn clear_all(&mut self, dof: usize) {
        self.slots = (0..=dof).map(|_| LinkCadSlot::default()).collect();
    }

    pub fn clear_slot(&mut self, link_index: usize) {
        if let Some(slot) = self.slots.get_mut(link_index) {
            let next_rev = slot.revision.wrapping_add(1);
            *slot = LinkCadSlot {
                revision: next_rev,
                ..Default::default()
            };
        }
    }

    pub fn insert_joint_slot(&mut self, joint_index: usize) {
        let slot_idx = (joint_index + 1).min(self.slots.len());
        self.slots.insert(slot_idx, LinkCadSlot::default());
    }

    pub fn remove_joint_slot(&mut self, joint_index: usize) {
        let slot_idx = joint_index + 1;
        if slot_idx < self.slots.len() {
            self.slots.remove(slot_idx);
        }
    }

    pub fn swap_joint_slots(&mut self, joint_a: usize, joint_b: usize) {
        let a = joint_a + 1;
        let b = joint_b + 1;
        if a < self.slots.len() && b < self.slots.len() && a != b {
            self.slots.swap(a, b);
            self.slots[a].revision = self.slots[a].revision.wrapping_add(1);
            self.slots[b].revision = self.slots[b].revision.wrapping_add(1);
        }
    }

    /// Parses and attaches raw `.stl`, `.glb`, or `.gltf` bytes into `link_index`.
    #[allow(clippy::too_many_arguments)]
    pub fn load_bytes_into_slot(
        &mut self,
        link_index: usize,
        file_name: impl Into<String>,
        bytes: Vec<u8>,
        calibration: Option<CadCalibration>,
        color_srgb: Option<[f32; 3]>,
        meshes: &mut Assets<Mesh>,
        materials: &mut Assets<StandardMaterial>,
        embedded: &EmbeddedAssetRegistry,
        asset_server: &AssetServer,
    ) -> Result<(), CadLoadError> {
        if link_index >= self.slots.len() {
            self.slots.resize_with(link_index + 1, LinkCadSlot::default);
        }

        let name_str = file_name.into();
        let ext = std::path::Path::new(&name_str)
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();

        let serial = self.next_upload_serial;
        self.next_upload_serial = self.next_upload_serial.wrapping_add(1);

        let loaded = match ext.as_str() {
            "stl" => {
                let mesh_data = stl::parse_stl_bytes_to_mesh(&bytes)?;
                let rgb = color_srgb.unwrap_or(default_link_tint(link_index));
                let mat = materials.add(StandardMaterial {
                    base_color: Color::srgb(rgb[0], rgb[1], rgb[2]),
                    metallic: 0.35,
                    perceptual_roughness: 0.42,
                    ..default()
                });
                LoadedCadAsset::Stl {
                    mesh: meshes.add(mesh_data),
                    material: mat,
                }
            }
            "glb" | "gltf" => {
                let shared_arc: Arc<[u8]> = Arc::from(bytes.as_slice());
                let scene = glb::load_glb_scene_from_bytes(
                    embedded,
                    asset_server,
                    link_index,
                    serial,
                    bytes,
                )?;
                let slot = &mut self.slots[link_index];
                if let Some(cal) = calibration {
                    slot.calibration = cal;
                }
                slot.file_name = Some(name_str);
                slot.raw_bytes = Some(shared_arc);
                slot.asset = Some(LoadedCadAsset::GlbScene { scene });
                slot.base_color_srgb = color_srgb;
                slot.last_error = None;
                slot.revision = slot.revision.wrapping_add(1);
                return Ok(());
            }
            other => {
                let err = CadLoadError::UnsupportedExtension(other.to_string());
                self.slots[link_index].last_error = Some(err.to_string());
                return Err(err);
            }
        };

        let slot = &mut self.slots[link_index];
        if let Some(cal) = calibration {
            slot.calibration = cal;
        }
        slot.file_name = Some(name_str);
        slot.raw_bytes = Some(Arc::from(bytes));
        slot.asset = Some(loaded);
        slot.base_color_srgb = color_srgb;
        slot.last_error = None;
        slot.revision = slot.revision.wrapping_add(1);
        Ok(())
    }
}

fn default_link_tint(link_index: usize) -> [f32; 3] {
    if link_index == 0 {
        [0.26, 0.28, 0.32]
    } else if link_index % 2 == 1 {
        [0.86, 0.88, 0.91]
    } else {
        [0.72, 0.76, 0.82]
    }
}

pub struct RawFileUpload {
    pub link_index: usize,
    pub file_name: String,
    pub bytes: Vec<u8>,
}

#[derive(Resource, Default)]
pub struct PendingCadDialogTasks {
    pub tasks: Vec<Task<Option<RawFileUpload>>>,
}

impl PendingCadDialogTasks {
    /// Spawns a non-blocking native OS file dialog (`rfd::AsyncFileDialog`) for `link_index`.
    pub fn spawn_picker(&mut self, link_index: usize, link_label: String) {
        let task = IoTaskPool::get().spawn(async move {
            let file = rfd::AsyncFileDialog::new()
                .set_title(format!("Upload CAD Mesh — {link_label}"))
                .add_filter(
                    "3D CAD Mesh (.stl, .glb, .gltf)",
                    &["stl", "STL", "glb", "GLB", "gltf", "GLTF"],
                )
                .pick_file()
                .await?;
            let file_name = file.file_name();
            let bytes = file.read().await;
            Some(RawFileUpload {
                link_index,
                file_name,
                bytes,
            })
        });
        self.tasks.push(task);
    }
}

/// Marker storing which `LinkCadSlot::revision` is currently spawned inside a `CadMeshContainer`.
#[derive(Component, Default)]
pub struct SpawnedCadRevision(pub u64);

fn load_initial_preset_cad_meshes(world: &mut World) {
    if let Some(preset) = world.get_resource::<RobotState>().and_then(|r| r.active_preset) {
        load_bundled_cad_for_preset(world, preset);
    }
}

/// Populates `RobotCadState` with bundled `.stl` meshes when `preset` ships industrial CAD geometry,
/// hiding the procedural cylinder skeleton automatically when all link housings load cleanly.
pub fn load_bundled_cad_for_preset(
    world: &mut World,
    preset: crate::kinematics::presets::BuiltinPreset,
) {
    let dof = preset.build_chain().dof();
    let Some(bundled_list) = preset.bundled_cad_meshes() else {
        if let Some(mut cad) = world.get_resource_mut::<RobotCadState>() {
            cad.clear_all(dof);
        }
        if let Some(mut view) = world.get_resource_mut::<crate::scene::visuals::SceneViewSettings>()
        {
            view.show_skeleton = true;
        }
        return;
    };

    let mut loaded_count = 0usize;
    world.resource_scope::<RobotCadState, _>(|world, mut cad| {
        cad.clear_all(dof);
        world.resource_scope::<Assets<Mesh>, _>(|world, mut meshes| {
            world.resource_scope::<Assets<StandardMaterial>, _>(|world, mut materials| {
                let embedded = world.resource::<EmbeddedAssetRegistry>();
                let asset_server = world.resource::<AssetServer>();
                for (idx, item) in bundled_list.into_iter().enumerate() {
                    if cad
                        .load_bytes_into_slot(
                            idx,
                            item.file_name,
                            item.bytes.to_vec(),
                            Some(item.calibration),
                            Some(item.color_srgb),
                            &mut meshes,
                            &mut materials,
                            embedded,
                            asset_server,
                        )
                        .is_ok()
                    {
                        loaded_count += 1;
                    }
                }
            });
        });
    });

    if let Some(mut view) = world.get_resource_mut::<crate::scene::visuals::SceneViewSettings>() {
        view.show_cad_meshes = true;
        view.show_skeleton = loaded_count < dof + 1;
    }
}

fn resize_cad_slots_to_robot(robot: Res<RobotState>, mut cad: ResMut<RobotCadState>) {
    cad.ensure_link_count(robot.chain.dof());
}

fn poll_async_cad_dialog_tasks(
    mut pending: ResMut<PendingCadDialogTasks>,
    mut cad: ResMut<RobotCadState>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    embedded: Res<EmbeddedAssetRegistry>,
    asset_server: Res<AssetServer>,
) {
    let mut completed = Vec::new();
    pending.tasks.retain_mut(|task| {
        if let Some(result) = block_on(poll_once(task)) {
            if let Some(upload) = result {
                completed.push(upload);
            }
            false
        } else {
            true
        }
    });

    for upload in completed {
        if let Err(err) = cad.load_bytes_into_slot(
            upload.link_index,
            upload.file_name,
            upload.bytes,
            None,
            None,
            &mut meshes,
            &mut materials,
            &embedded,
            &asset_server,
        ) {
            warn!("CAD upload failed for link {}: {err}", upload.link_index);
            if let Some(slot) = cad.slots.get_mut(upload.link_index) {
                slot.last_error = Some(err.to_string());
            }
        }
    }
}

/// Synchronizes spawned mesh/scene children and local calibration `Transform`s on every `CadMeshContainer`.
#[allow(clippy::type_complexity)]
fn sync_cad_containers_in_scene(
    mut commands: Commands,
    cad: Res<RobotCadState>,
    view_settings: Res<crate::scene::visuals::SceneViewSettings>,
    mut containers: Query<(
        Entity,
        &CadMeshContainer,
        &mut Transform,
        &mut Visibility,
        Option<&mut SpawnedCadRevision>,
        Option<&Children>,
    )>,
) {
    for (entity, container, mut tf, mut vis, spawned_rev, children) in &mut containers {
        let Some(slot) = cad.slots.get(container.link_index) else {
            *vis = Visibility::Hidden;
            continue;
        };

        *tf = slot.calibration.to_local_transform();
        *vis = if view_settings.show_cad_meshes && slot.calibration.visible && slot.asset.is_some()
        {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        };

        let current_rev = spawned_rev.as_ref().map(|r| r.0).unwrap_or(0);
        if current_rev == slot.revision {
            continue;
        }

        if let Some(children) = children {
            let old_children: Vec<Entity> = children.iter().collect();
            for child in old_children {
                commands.entity(child).despawn();
            }
        }

        if let Some(asset) = &slot.asset {
            let child_id = match asset {
                LoadedCadAsset::Stl { mesh, material } => commands
                    .spawn((
                        Name::new(
                            slot.file_name
                                .clone()
                                .unwrap_or_else(|| "StlMesh".to_string()),
                        ),
                        Mesh3d(mesh.clone()),
                        MeshMaterial3d(material.clone()),
                        Transform::IDENTITY,
                    ))
                    .id(),
                LoadedCadAsset::GlbScene { scene } => commands
                    .spawn((
                        Name::new(
                            slot.file_name
                                .clone()
                                .unwrap_or_else(|| "GlbScene".to_string()),
                        ),
                        WorldAssetRoot(scene.clone()),
                        Transform::IDENTITY,
                    ))
                    .id(),
            };
            commands.entity(entity).add_child(child_id);
        }

        if let Some(mut rev_comp) = spawned_rev {
            rev_comp.0 = slot.revision;
        } else {
            commands.entity(entity).insert(SpawnedCadRevision(slot.revision));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cad_calibration_composes_xyz_zyx_rpy_and_millimeter_scale() {
        let cal = CadCalibration {
            offset_xyz_m: [0.12, -0.05, 0.30],
            offset_rpy_deg: [90.0, 0.0, 0.0],
            scale: 0.001,
            visible: true,
        };
        let tf = cal.to_local_transform();
        assert!((tf.translation - Vec3::new(0.12, -0.05, 0.30)).length() < 1e-6);
        assert!((tf.scale - Vec3::splat(0.001)).length() < 1e-7);

        // A point at (0, 1000, 0) mm scaled by 0.001 -> (0, 1, 0) m, rotated +90° about X -> (0, 0, 1) m,
        // plus offset (0.12, -0.05, 0.30) -> (0.12, -0.05, 1.30) m.
        let p_transformed = tf.transform_point(Vec3::new(0.0, 1000.0, 0.0));
        assert!((p_transformed - Vec3::new(0.12, -0.05, 1.30)).length() < 1e-5);
    }

    #[test]
    fn all_bundled_rv4fl_and_ur5_stl_meshes_parse_into_valid_geometry() {
        use crate::kinematics::presets::BuiltinPreset;

        for preset in [BuiltinPreset::Rv4fl, BuiltinPreset::Ur5] {
            let meshes = preset
                .bundled_cad_meshes()
                .expect("Preset must provide bundled CAD meshes");
            assert_eq!(meshes.len(), 7, "{preset:?} must provide Base + 6 link meshes");

            for (idx, item) in meshes.iter().enumerate() {
                let mesh = stl::parse_stl_bytes_to_mesh(item.bytes).unwrap_or_else(|e| {
                    panic!("{preset:?} link {idx} ({}) failed to parse: {e}", item.file_name)
                });
                assert!(
                    mesh.count_vertices() >= 12,
                    "{preset:?} link {idx} ({}) produced unexpectedly few vertices: {}",
                    item.file_name,
                    mesh.count_vertices()
                );
            }
        }
    }
}
