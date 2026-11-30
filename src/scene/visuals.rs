//! 3D robot hierarchy entities, Z-up <-> Bevy Y-up coordinate boundary helpers,
//! procedural link/joint skeleton geometry, and RGB joint frame gizmos.

use bevy::prelude::*;
use nalgebra::{Isometry3, Translation3, UnitQuaternion};

use crate::kinematics::{
    RobotState,
    dh::{DhConvention, DhJoint, JointType},
};

/// Viewport visibility toggles for procedural robot overlays.
#[derive(Resource, Debug, Clone)]
pub struct SceneViewSettings {
    pub show_joint_axes: bool,
    pub axis_length_m: f32,
    pub show_skeleton: bool,
    pub show_cad_meshes: bool,
    pub show_gripper: bool,
    pub show_tcp_trail: bool,
}

impl Default for SceneViewSettings {
    fn default() -> Self {
        Self {
            show_joint_axes: true,
            axis_length_m: 0.09,
            show_skeleton: true,
            show_cad_meshes: true,
            show_gripper: true,
            show_tcp_trail: true,
        }
    }
}

/// Reusable unit-sized mesh and material handles for zero-allocation procedural skeleton updates.
#[derive(Resource)]
pub struct RobotVisualAssets {
    pub unit_cylinder: Handle<Mesh>,
    pub unit_sphere: Handle<Mesh>,
    pub unit_cuboid: Handle<Mesh>,
    pub base_pedestal_mat: Handle<StandardMaterial>,
    pub link_body_mat: Handle<StandardMaterial>,
    pub revolute_joint_mat: Handle<StandardMaterial>,
    pub prismatic_joint_mat: Handle<StandardMaterial>,
    pub tcp_flange_mat: Handle<StandardMaterial>,
    pub gripper_body_mat: Handle<StandardMaterial>,
    pub gripper_jaw_open_mat: Handle<StandardMaterial>,
    pub gripper_jaw_closed_mat: Handle<StandardMaterial>,
}

/// Root entity carrying the single $-90^\circ$ X-axis rotation isolating Z-up robotics math from Bevy's Y-up scene.
#[derive(Component)]
pub struct RobotBase {
    pub spawned_generation: u64,
    pub spawned_dof: usize,
}

/// Entity representing DH frame $F_{index + 1}$, parented to `RobotLink(index - 1)` (or `RobotBase` for `0`).
#[derive(Component, Debug, Clone, Copy)]
pub struct RobotLink {
    pub index: usize,
}

/// Child node of each link holding procedural skeleton primitives and marking RGB gizmo frames.
#[derive(Component, Reflect, Debug, Clone, Copy)]
#[reflect(Component)]
pub struct JointFrameVisual {
    /// `0` for `RobotBase` ($F_0$), `1..=N` for `RobotLink` frames.
    pub frame_index: usize,
}

/// Child node of each link reserved for uploaded `.stl` / `.glb` CAD meshes with local calibration offset.
#[derive(Component, Reflect, Debug, Clone, Copy)]
#[reflect(Component)]
pub struct CadMeshContainer {
    /// `0` for base link, `1..=N` for actuated links.
    pub link_index: usize,
}

/// Tool Center Point frame entity attached to the final `RobotLink` with local transform $T_{\text{tcp}}^n$.
#[derive(Component)]
pub struct TcpFrameEntity;

/// Root node of the parallel pneumatic end-effector gripper attached to [`TcpFrameEntity`].
#[derive(Component)]
pub struct GripperVisualRoot;

/// Animated gripper finger sliding along local TCP $\pm Y$ (`side = -1.0` or `+1.0`).
#[derive(Component, Clone, Copy)]
pub struct GripperJaw {
    pub side: f32,
}

#[derive(Component, Debug, Clone, Copy)]
pub enum ProceduralPart {
    ActuatorHub { link_index: usize },
    StrutZ { link_index: usize },
    StrutX { link_index: usize },
    ElbowCap { link_index: usize },
}

/// Fixed $-90^\circ$ X rotation mapping Z-up robotics base coordinates into Bevy's Y-up world space.
#[inline]
pub fn zup_root_rotation() -> Quat {
    Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)
}

/// Converts a parent-relative `nalgebra::Isometry3<f64>` directly into a local Bevy [`Transform`].
///
/// Child links under [`RobotBase`] require no axis permutation because [`RobotBase`] already carries `R_x(-90°)`.
pub fn isometry_to_local_transform(iso: &Isometry3<f64>) -> Transform {
    let t = iso.translation.vector;
    let q = iso.rotation.quaternion();
    Transform {
        translation: Vec3::new(t.x as f32, t.y as f32, t.z as f32),
        rotation: Quat::from_xyzw(q.i as f32, q.j as f32, q.k as f32, q.w as f32).normalize(),
        scale: Vec3::ONE,
    }
}

/// Maps a Z-up Base-Frame pose into Bevy Y-up world space for root-level entities (e.g. 3D IK target gizmo).
pub fn zup_to_bevy_world(iso_zup: &Isometry3<f64>) -> Transform {
    let root_rot = zup_root_rotation();
    let local = isometry_to_local_transform(iso_zup);
    Transform {
        translation: root_rot * local.translation,
        rotation: (root_rot * local.rotation).normalize(),
        scale: Vec3::ONE,
    }
}

/// Recovers a Z-up Base-Frame pose from a Bevy Y-up world-space [`Transform`].
pub fn bevy_world_to_zup(world_tf: &Transform) -> Isometry3<f64> {
    let inv_root = zup_root_rotation().inverse();
    let p = inv_root * world_tf.translation;
    let r = (inv_root * world_tf.rotation).normalize();
    let quat = nalgebra::Quaternion::new(r.w as f64, r.x as f64, r.y as f64, r.z as f64);
    Isometry3::from_parts(
        Translation3::new(p.x as f64, p.y as f64, p.z as f64),
        UnitQuaternion::from_quaternion(quat),
    )
}

pub fn init_robot_visual_assets(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.insert_resource(RobotVisualAssets {
        unit_cylinder: meshes.add(Cylinder::new(1.0, 1.0)),
        unit_sphere: meshes.add(Sphere::new(1.0)),
        unit_cuboid: meshes.add(Cuboid::new(1.0, 1.0, 1.0)),
        base_pedestal_mat: materials.add(StandardMaterial {
            base_color: Color::srgb(0.22, 0.24, 0.28),
            metallic: 0.6,
            perceptual_roughness: 0.45,
            ..default()
        }),
        link_body_mat: materials.add(StandardMaterial {
            base_color: Color::srgb(0.76, 0.79, 0.84),
            metallic: 0.35,
            perceptual_roughness: 0.4,
            ..default()
        }),
        revolute_joint_mat: materials.add(StandardMaterial {
            base_color: Color::srgb(0.92, 0.58, 0.16),
            metallic: 0.5,
            perceptual_roughness: 0.35,
            ..default()
        }),
        prismatic_joint_mat: materials.add(StandardMaterial {
            base_color: Color::srgb(0.20, 0.68, 0.86),
            metallic: 0.55,
            perceptual_roughness: 0.3,
            ..default()
        }),
        tcp_flange_mat: materials.add(StandardMaterial {
            base_color: Color::srgb(0.88, 0.26, 0.28),
            metallic: 0.4,
            perceptual_roughness: 0.35,
            ..default()
        }),
        gripper_body_mat: materials.add(StandardMaterial {
            base_color: Color::srgb(0.20, 0.22, 0.26),
            metallic: 0.65,
            perceptual_roughness: 0.38,
            ..default()
        }),
        gripper_jaw_open_mat: materials.add(StandardMaterial {
            base_color: Color::srgb(0.24, 0.82, 0.54),
            metallic: 0.45,
            perceptual_roughness: 0.35,
            ..default()
        }),
        gripper_jaw_closed_mat: materials.add(StandardMaterial {
            base_color: Color::srgb(0.95, 0.62, 0.18),
            metallic: 0.45,
            perceptual_roughness: 0.35,
            ..default()
        }),
    });
}

/// Spawns or rebuilds the hierarchical `RobotBase -> RobotLink(0..N) -> TcpFrameEntity` tree
/// whenever `RobotState::structure_generation` advances.
pub fn sync_robot_hierarchy(
    mut commands: Commands,
    robot: Res<RobotState>,
    assets: Res<RobotVisualAssets>,
    existing_base: Query<(Entity, &RobotBase)>,
) {
    let needs_rebuild = match existing_base.single() {
        Ok((_, base)) => {
            base.spawned_generation != robot.structure_generation
                || base.spawned_dof != robot.chain.dof()
        }
        Err(_) => true,
    };

    if !needs_rebuild {
        return;
    }

    for (entity, _) in existing_base.iter() {
        commands.entity(entity).despawn();
    }

    let base_entity = commands
        .spawn((
            Name::new(format!("RobotBase ({})", robot.chain.name)),
            RobotBase {
                spawned_generation: robot.structure_generation,
                spawned_dof: robot.chain.dof(),
            },
            Transform::from_rotation(zup_root_rotation()),
            Visibility::default(),
        ))
        .id();

    // Base frame F_0 visual (pedestal + axes marker) and Link 0 CAD container
    let base_visual = commands
        .spawn((
            Name::new("BaseFrameVisual (F0)"),
            JointFrameVisual { frame_index: 0 },
            Transform::IDENTITY,
            Visibility::default(),
        ))
        .with_children(|parent| {
            // Pedestal cylinder aligned with local Z_0 (extends slightly into Z<=0 base plate)
            parent.spawn((
                Name::new("BasePedestal"),
                Mesh3d(assets.unit_cylinder.clone()),
                MeshMaterial3d(assets.base_pedestal_mat.clone()),
                Transform {
                    translation: Vec3::new(0.0, 0.0, 0.03),
                    rotation: Quat::from_rotation_x(std::f32::consts::FRAC_PI_2),
                    scale: Vec3::new(0.085, 0.06, 0.085),
                },
            ));
        })
        .id();

    let base_cad = commands
        .spawn((
            Name::new("CadMeshContainer (Base)"),
            CadMeshContainer { link_index: 0 },
            Transform::IDENTITY,
            Visibility::default(),
        ))
        .id();

    commands.entity(base_entity).add_children(&[base_visual, base_cad]);

    let mut parent_entity = base_entity;

    for (idx, joint) in robot.chain.joints.iter().enumerate() {
        let local_tf = robot
            .fk_cache
            .local_transforms
            .get(idx)
            .map(isometry_to_local_transform)
            .unwrap_or(Transform::IDENTITY);

        let hub_mat = match joint.joint_type {
            JointType::Revolute => assets.revolute_joint_mat.clone(),
            JointType::Prismatic => assets.prismatic_joint_mat.clone(),
        };

        let link_entity = commands
            .spawn((
                Name::new(format!("Link {} ({})", idx + 1, joint.name)),
                RobotLink { index: idx },
                local_tf,
                Visibility::default(),
            ))
            .id();

        let frame_visual = commands
            .spawn((
                Name::new(format!("JointFrameVisual (F{})", idx + 1)),
                JointFrameVisual {
                    frame_index: idx + 1,
                },
                Transform::IDENTITY,
                Visibility::default(),
            ))
            .with_children(|vis| {
                vis.spawn((
                    Name::new("ActuatorHub"),
                    ProceduralPart::ActuatorHub { link_index: idx },
                    Mesh3d(assets.unit_cylinder.clone()),
                    MeshMaterial3d(hub_mat),
                    Transform::IDENTITY,
                ));
                vis.spawn((
                    Name::new("StrutZ"),
                    ProceduralPart::StrutZ { link_index: idx },
                    Mesh3d(assets.unit_cylinder.clone()),
                    MeshMaterial3d(assets.link_body_mat.clone()),
                    Transform::IDENTITY,
                ));
                vis.spawn((
                    Name::new("StrutX"),
                    ProceduralPart::StrutX { link_index: idx },
                    Mesh3d(assets.unit_cylinder.clone()),
                    MeshMaterial3d(assets.link_body_mat.clone()),
                    Transform::IDENTITY,
                ));
                vis.spawn((
                    Name::new("ElbowCap"),
                    ProceduralPart::ElbowCap { link_index: idx },
                    Mesh3d(assets.unit_sphere.clone()),
                    MeshMaterial3d(assets.link_body_mat.clone()),
                    Transform::from_scale(Vec3::splat(0.028)),
                ));
            })
            .id();

        let cad_container = commands
            .spawn((
                Name::new(format!("CadMeshContainer (Link {})", idx + 1)),
                CadMeshContainer {
                    link_index: idx + 1,
                },
                Transform::IDENTITY,
                Visibility::default(),
            ))
            .id();

        commands
            .entity(link_entity)
            .add_children(&[frame_visual, cad_container]);
        commands.entity(parent_entity).add_child(link_entity);
        parent_entity = link_entity;
    }

    // Attach Tool Center Point flange entity to the final link (or RobotBase if 0-DOF)
    let tcp_tf = isometry_to_local_transform(&robot.chain.tcp_offset.to_isometry());
    let tcp_entity = commands
        .spawn((
            Name::new("ToolCenterPoint (TCP)"),
            TcpFrameEntity,
            tcp_tf,
            Visibility::default(),
        ))
        .with_children(|tcp| {
            tcp.spawn((
                Name::new("TcpFlangeDisc"),
                Mesh3d(assets.unit_cylinder.clone()),
                MeshMaterial3d(assets.tcp_flange_mat.clone()),
                Transform {
                    translation: Vec3::new(0.0, 0.0, 0.008),
                    rotation: Quat::from_rotation_x(std::f32::consts::FRAC_PI_2),
                    scale: Vec3::new(0.026, 0.016, 0.026),
                },
            ));

            tcp.spawn((
                Name::new("GripperVisual"),
                GripperVisualRoot,
                Transform::IDENTITY,
                Visibility::default(),
            ))
            .with_children(|grip| {
                // Pneumatic palm block mounted onto flange
                grip.spawn((
                    Name::new("GripperPalmHousing"),
                    Mesh3d(assets.unit_cuboid.clone()),
                    MeshMaterial3d(assets.gripper_body_mat.clone()),
                    Transform {
                        translation: Vec3::new(0.0, 0.0, 0.024),
                        scale: Vec3::new(0.028, 0.064, 0.018),
                        ..default()
                    },
                ));

                for (label, side) in [("GripperJawLeft", -1.0_f32), ("GripperJawRight", 1.0_f32)] {
                    grip.spawn((
                        Name::new(label),
                        GripperJaw { side },
                        Mesh3d(assets.unit_cuboid.clone()),
                        MeshMaterial3d(assets.gripper_jaw_open_mat.clone()),
                        Transform {
                            translation: Vec3::new(0.0, side * 0.022, 0.052),
                            scale: Vec3::new(0.012, 0.007, 0.038),
                            ..default()
                        },
                    ));
                }
            });
        })
        .id();

    commands.entity(parent_entity).add_child(tcp_entity);
}

/// Updates every `RobotLink` transform, `TcpFrameEntity` transform, and procedural link segment geometry
/// from `RobotState` without reallocating mesh assets.
#[allow(clippy::type_complexity)]
    pub fn update_robot_visual_transforms(
    robot: Res<RobotState>,
    view_settings: Res<SceneViewSettings>,
    mut links: Query<
        (&RobotLink, &mut Transform),
        (Without<TcpFrameEntity>, Without<ProceduralPart>, Without<GripperJaw>),
    >,
    mut tcp_query: Query<
        &mut Transform,
        (With<TcpFrameEntity>, Without<RobotLink>, Without<ProceduralPart>, Without<GripperJaw>),
    >,
    mut frame_vis_query: Query<
        (&JointFrameVisual, &mut Visibility),
        (Without<ProceduralPart>, Without<CadMeshContainer>, Without<GripperVisualRoot>),
    >,
    mut cad_vis_query: Query<
        (&CadMeshContainer, &mut Visibility),
        (Without<ProceduralPart>, Without<JointFrameVisual>, Without<GripperVisualRoot>),
    >,
    mut parts: Query<
        (&ProceduralPart, &mut Transform, &mut Visibility),
        (
            Without<RobotLink>,
            Without<TcpFrameEntity>,
            Without<JointFrameVisual>,
            Without<CadMeshContainer>,
            Without<GripperVisualRoot>,
            Without<GripperJaw>,
        ),
    >,
) {
    for (link, mut tf) in &mut links {
        if let Some(iso) = robot.fk_cache.local_transforms.get(link.index) {
            *tf = isometry_to_local_transform(iso);
        }
    }

    let tcp_local = isometry_to_local_transform(&robot.chain.tcp_offset.to_isometry());
    for mut tcp_tf in &mut tcp_query {
        *tcp_tf = tcp_local;
    }

    let skeleton_vis = if view_settings.show_skeleton {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };
    for (_, mut vis) in &mut frame_vis_query {
        *vis = skeleton_vis;
    }

    let cad_vis = if view_settings.show_cad_meshes {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };
    for (_, mut vis) in &mut cad_vis_query {
        *vis = cad_vis;
    }

    if !view_settings.show_skeleton {
        return;
    }

    for (part, mut tf, mut vis) in &mut parts {
        let idx = match *part {
            ProceduralPart::ActuatorHub { link_index }
            | ProceduralPart::StrutZ { link_index }
            | ProceduralPart::StrutX { link_index }
            | ProceduralPart::ElbowCap { link_index } => link_index,
        };

        let Some(joint) = robot.chain.joints.get(idx) else {
            *vis = Visibility::Hidden;
            continue;
        };
        let q = robot.fk_cache.clamped_q.get(idx).copied().unwrap_or(0.0);
        let geom = compute_link_local_geometry(robot.chain.convention, joint, q);

        match *part {
            ProceduralPart::ActuatorHub { .. } => {
                let hub_radius = match joint.joint_type {
                    JointType::Revolute => 0.042,
                    JointType::Prismatic => 0.034,
                };
                let hub_len = 0.075;
                let half = geom.joint_axis_in_fi * (hub_len * 0.5);
                if let Some(cyl_tf) = cylinder_between(
                    geom.joint_origin_in_fi - half,
                    geom.joint_origin_in_fi + half,
                    hub_radius,
                ) {
                    *tf = cyl_tf;
                    *vis = Visibility::Inherited;
                } else {
                    *vis = Visibility::Hidden;
                }
            }
            ProceduralPart::StrutZ { .. } => {
                if let Some(cyl_tf) = cylinder_between(geom.origin_prev_in_fi, geom.elbow_in_fi, 0.024) {
                    *tf = cyl_tf;
                    *vis = Visibility::Inherited;
                } else {
                    *vis = Visibility::Hidden;
                }
            }
            ProceduralPart::StrutX { .. } => {
                if let Some(cyl_tf) = cylinder_between(geom.elbow_in_fi, Vec3::ZERO, 0.024) {
                    *tf = cyl_tf;
                    *vis = Visibility::Inherited;
                } else {
                    *vis = Visibility::Hidden;
                }
            }
            ProceduralPart::ElbowCap { .. } => {
                tf.translation = geom.elbow_in_fi;
                tf.scale = Vec3::splat(0.027);
                *vis = Visibility::Inherited;
            }
        }
    }
}

/// Key points of link `i` expressed in `RobotLink(i)`'s own local frame $F_i$.
struct LinkLocalGeometry {
    origin_prev_in_fi: Vec3,
    elbow_in_fi: Vec3,
    joint_origin_in_fi: Vec3,
    joint_axis_in_fi: Vec3,
}

fn compute_link_local_geometry(convention: DhConvention, joint: &DhJoint, q: f64) -> LinkLocalGeometry {
    let (theta, d) = match joint.joint_type {
        JointType::Revolute => (joint.theta_offset_rad + q, joint.d_offset_m),
        JointType::Prismatic => (joint.theta_offset_rad, joint.d_offset_m + q),
    };
    let a = joint.a_m as f32;
    let d_f = d as f32;
    let (sa, ca) = (joint.alpha_rad as f32).sin_cos();
    let (st, ct) = (theta as f32).sin_cos();

    match convention {
        DhConvention::Standard => {
            // In Standard DH: O_{i-1} --(d along z_{i-1})--> Elbow --(a along x_i)--> O_i (0,0,0).
            // Expressed in F_i: z_{i-1} = R_x(-alpha_i) * (0,0,1) = (0, sin(alpha_i), cos(alpha_i)).
            let z_prev_in_fi = Vec3::new(0.0, sa, ca);
            let elbow = Vec3::new(-a, 0.0, 0.0);
            let origin_prev = elbow - z_prev_in_fi * d_f;
            LinkLocalGeometry {
                origin_prev_in_fi: origin_prev,
                elbow_in_fi: elbow,
                joint_origin_in_fi: origin_prev,
                joint_axis_in_fi: z_prev_in_fi,
            }
        }
        DhConvention::Modified => {
            // In Modified DH: O_{i-1} --(a_{i-1} along x_{i-1})--> Elbow --(d_i along z_i)--> O_i (0,0,0).
            // Joint i actuates around z_i at Elbow (or O_i along z_i).
            let elbow = Vec3::new(0.0, 0.0, -d_f);
            let origin_prev = Vec3::new(-a * ct, a * st, -d_f);
            LinkLocalGeometry {
                origin_prev_in_fi: origin_prev,
                elbow_in_fi: elbow,
                joint_origin_in_fi: elbow,
                joint_axis_in_fi: Vec3::Z,
            }
        }
    }
}

/// Computes a Bevy [`Transform`] scaling and orienting a unit `(radius=1, height=1)` Y-axis cylinder between `a` and `b`.
fn cylinder_between(a: Vec3, b: Vec3, radius: f32) -> Option<Transform> {
    let delta = b - a;
    let len = delta.length();
    if len < 1e-4 {
        return None;
    }
    let dir = delta / len;
    Some(Transform {
        translation: (a + b) * 0.5,
        rotation: Quat::from_rotation_arc(Vec3::Y, dir),
        scale: Vec3::new(radius, len, radius),
    })
}

/// Draws RGB coordinate axes (`X = Red`, `Y = Green`, `Z = Blue`) for Base $F_0$, all joint frames, TCP, and IK target.
pub fn draw_joint_frame_gizmos(
    mut gizmos: Gizmos,
    settings: Res<SceneViewSettings>,
    ik_state: Option<Res<crate::ik::IkTargetState>>,
    frames: Query<&GlobalTransform, With<JointFrameVisual>>,
    tcp_frames: Query<&GlobalTransform, With<TcpFrameEntity>>,
    ik_markers: Query<&GlobalTransform, With<crate::ik::IkTargetMarker>>,
) {
    let col_x = Color::srgb(0.95, 0.22, 0.22);
    let col_y = Color::srgb(0.22, 0.88, 0.35);
    let col_z = Color::srgb(0.25, 0.52, 0.98);
    let len = settings.axis_length_m;

    if settings.show_joint_axes {
        for gtf in frames.iter() {
            draw_rgb_triad(&mut gizmos, gtf, len, col_x, col_y, col_z);
        }

        for gtf in tcp_frames.iter() {
            draw_rgb_triad(&mut gizmos, gtf, len * 1.25, col_x, col_y, col_z);
        }
    }

    if ik_state.is_some_and(|s| s.show_target_gizmo) {
        for gtf in ik_markers.iter() {
            draw_rgb_triad(&mut gizmos, gtf, len * 1.35, col_x, col_y, col_z);
        }
    }
}

fn draw_rgb_triad(
    gizmos: &mut Gizmos,
    gtf: &GlobalTransform,
    len: f32,
    col_x: Color,
    col_y: Color,
    col_z: Color,
) {
    let origin = gtf.translation();
    let (_, rot, _) = gtf.to_scale_rotation_translation();
    gizmos.line(origin, origin + rot * Vec3::X * len, col_x);
    gizmos.line(origin, origin + rot * Vec3::Y * len, col_y);
    gizmos.line(origin, origin + rot * Vec3::Z * len, col_z);
}

/// Animates the pneumatic gripper jaws (`HOPEN 1` / `HCLOSE 1`) smoothly across frames.
#[allow(clippy::type_complexity)]
pub fn update_gripper_visuals(
    time: Res<Time>,
    settings: Res<SceneViewSettings>,
    assets: Res<RobotVisualAssets>,
    gripper: Option<ResMut<crate::melfa::GripperState>>,
    mut root_vis: Query<&mut Visibility, With<GripperVisualRoot>>,
    mut jaws: Query<
        (&GripperJaw, &mut Transform, &mut MeshMaterial3d<StandardMaterial>),
        (Without<RobotLink>, Without<TcpFrameEntity>, Without<ProceduralPart>),
    >,
) {
    let vis = if settings.show_gripper {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };
    for mut v in &mut root_vis {
        *v = vis;
    }

    let Some(mut grip) = gripper else {
        return;
    };

    let target_open = if grip.is_open(1) { 1.0_f32 } else { 0.0_f32 };
    let rate = (12.0 * time.delta_secs()).clamp(0.0, 1.0);
    grip.visual_aperture += (target_open - grip.visual_aperture) * rate;

    // Half-gap ranges from 5 mm (clamped) to 23 mm (fully open)
    let half_gap_m = 0.005 + 0.018 * grip.visual_aperture;
    let jaw_mat = if grip.is_open(1) {
        assets.gripper_jaw_open_mat.clone()
    } else {
        assets.gripper_jaw_closed_mat.clone()
    };

    for (jaw, mut tf, mut mat) in &mut jaws {
        tf.translation.y = jaw.side * half_gap_m;
        mat.0 = jaw_mat.clone();
    }
}

/// Draws the rolling 3D Tool Center Point path trail (cyan for `MVS`/`MVR` linear strokes, amber for `MOV`/jog).
pub fn draw_tcp_trail_gizmos(
    mut gizmos: Gizmos,
    settings: Res<SceneViewSettings>,
    trail: Option<Res<crate::melfa::TcpTrail>>,
) {
    if !settings.show_tcp_trail {
        return;
    }
    let Some(trail) = trail else {
        return;
    };
    if trail.vertices.len() < 2 {
        return;
    }

    let root_rot = zup_root_rotation();
    let total = trail.vertices.len() as f32;

    for (idx, (v0, v1)) in trail
        .vertices
        .iter()
        .zip(trail.vertices.iter().skip(1))
        .enumerate()
    {
        let a = root_rot * v0.pos_zup_m;
        let b = root_rot * v1.pos_zup_m;
        let fade = ((idx as f32) / total).clamp(0.20, 1.0);
        let color = if v1.is_linear_mvs {
            Color::srgba(0.18, 0.92, 0.95, 0.85 * fade)
        } else {
            Color::srgba(0.96, 0.68, 0.24, 0.72 * fade)
        };
        gizmos.line(a, b, color);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Vector3;

    #[test]
    fn zup_to_bevy_world_maps_plus_z_to_plus_bevy_y_and_round_trips() {
        let iso_zup = Isometry3::from_parts(
            Translation3::new(0.3, 0.4, 0.75),
            UnitQuaternion::from_euler_angles(0.25, -0.4, 1.1),
        );

        let world_tf = zup_to_bevy_world(&iso_zup);
        // Z-up (0.3, 0.4, 0.75) under R_x(-90°): x -> 0.3, y_bevy -> +0.75, z_bevy -> -0.4
        assert!((world_tf.translation - Vec3::new(0.3, 0.75, -0.4)).length() < 1e-6);

        let recovered = bevy_world_to_zup(&world_tf);
        assert!(
            (recovered.translation.vector - Vector3::new(0.3, 0.4, 0.75)).norm() < 1e-6
        );
        let angle_err = (iso_zup.rotation.inverse() * recovered.rotation).angle();
        assert!(angle_err < 1e-6);
    }

    #[test]
    fn procedural_link_origin_prev_maps_back_to_parent_joint_origin() {
        let joint = DhJoint::revolute_deg("TestLink", 25.0, 0.37, 0.44, -90.0, -180.0, 180.0);
        let q = 0.62;

        for conv in [DhConvention::Standard, DhConvention::Modified] {
            let local_tf = isometry_to_local_transform(&joint.local_transform(conv, q));
            let geom = compute_link_local_geometry(conv, &joint, q);
            let parent_origin_in_parent = local_tf.transform_point(geom.origin_prev_in_fi);
            assert!(
                parent_origin_in_parent.length() < 1e-5,
                "{conv:?} procedural link origin_prev did not land at parent origin: {parent_origin_in_parent:?}"
            );
        }
    }

    #[test]
    fn ecs_robot_hierarchy_global_tcp_matches_analytical_fk_and_rebuilds_on_row_add() {
        use crate::kinematics::{KinematicsPlugin, presets::BuiltinPreset};

        let mut app = App::new();
        app.add_plugins((MinimalPlugins, TransformPlugin, KinematicsPlugin));
        app.init_resource::<Assets<Mesh>>();
        app.init_resource::<Assets<StandardMaterial>>();
        app.init_resource::<SceneViewSettings>();
        app.add_systems(Startup, init_robot_visual_assets);
        app.add_systems(
            Update,
            (sync_robot_hierarchy, update_robot_visual_transforms).chain(),
        );

        // Frame 1: spawns 6-DOF RV-6S hierarchy; Frame 2: ensures GlobalTransform propagation is current.
        app.update();
        app.update();

        {
            let world = app.world_mut();
            let link_count = world.query::<&RobotLink>().iter(world).count();
            assert_eq!(link_count, 6);

            let expected_tcp = world.resource::<RobotState>().fk_cache.tcp_transform;
            let tcp_gtf = *world
                .query_filtered::<&GlobalTransform, With<TcpFrameEntity>>()
                .single(world)
                .expect("TcpFrameEntity must exist");
            let (_, rot, trans) = tcp_gtf.to_scale_rotation_translation();
            let tcp_zup = bevy_world_to_zup(&Transform {
                translation: trans,
                rotation: rot,
                scale: Vec3::ONE,
            });

            let pos_err = (tcp_zup.translation.vector - expected_tcp.translation.vector).norm();
            let rot_err = (expected_tcp.rotation.inverse() * tcp_zup.rotation).angle();
            assert!(pos_err < 1e-4, "ECS GlobalTransform TCP pos mismatch: {pos_err}");
            assert!(rot_err < 1e-4, "ECS GlobalTransform TCP rot mismatch: {rot_err}");
        }

        // Mutate structure: switch to SCARA (4-DOF) then add a 5th row, verifying clean rebuild.
        app.world_mut()
            .resource_mut::<RobotState>()
            .load_preset(BuiltinPreset::Scara);
        app.world_mut().resource_mut::<RobotState>().add_joint_row();
        app.update();
        app.update();

        let world = app.world_mut();
        assert_eq!(world.query::<&RobotLink>().iter(world).count(), 5);
        assert_eq!(world.query::<&RobotBase>().iter(world).count(), 1);
    }
}
