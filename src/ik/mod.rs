//! Pure-Rust TRAC-IK inverse kinematics engine and Bevy interactive 3D target gizmo integration.

pub mod error;
pub mod kdl_rr;
pub mod metrics;
pub mod nl_opt;
pub mod trac_ik;

use std::time::Duration;

use bevy::prelude::*;
use bevy_egui::{EguiContext, PrimaryEguiContext};
use transform_gizmo_bevy::{
    GizmoMode, GizmoOptions, GizmoOrientation, GizmoTarget, enum_set,
};

use self::{
    error::TwistBounds,
    metrics::TracIkSolveType,
    trac_ik::{IkError, SolverWinner, TracIkConfig, TracIkSolver},
};
use crate::{
    kinematics::{RobotState, dh::CartesianPose},
    scene::{
        InteractiveGizmoEntity,
        visuals::{bevy_world_to_zup, zup_to_bevy_world},
    },
};

pub struct IkPlugin;

impl Plugin for IkPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<IkTargetState>()
            .add_systems(Startup, setup_ik_target_gizmo)
            .add_systems(
                Update,
                (
                    handle_gizmo_mode_hotkeys,
                    sync_ik_target_and_solve,
                )
                    .chain()
                    .after(crate::scene::visuals::sync_robot_hierarchy)
                    .before(crate::scene::visuals::update_robot_visual_transforms),
            );
    }
}

/// Latest outcome from [`TracIkSolver`] for UI and statusbar display.
#[derive(Debug, Clone, Default)]
pub enum IkTelemetry {
    #[default]
    Idle,
    Solved {
        elapsed_us: u128,
        winner: SolverWinner,
        candidate_count: usize,
        max_pose_error: f64,
        mode: TracIkSolveType,
    },
    Unreachable {
        elapsed_us: u128,
    },
}

impl IkTelemetry {
    pub fn is_unreachable(&self) -> bool {
        matches!(self, Self::Unreachable { .. })
    }
}

/// Authoritative Z-up interactive IK target state and solver configuration.
#[derive(Resource, Debug, Clone)]
pub struct IkTargetState {
    pub show_target_gizmo: bool,
    pub live_follow_gizmo: bool,
    pub target_pose: CartesianPose,
    pub solve_type: TracIkSolveType,
    pub timeout_ms: f64,
    pub tolerance: f64,
    pub telemetry: IkTelemetry,
}

impl Default for IkTargetState {
    fn default() -> Self {
        let default_robot = RobotState::default();
        Self {
            show_target_gizmo: true,
            live_follow_gizmo: true,
            target_pose: default_robot.tcp_pose,
            solve_type: TracIkSolveType::Distance,
            timeout_ms: 5.0,
            tolerance: 1e-5,
            telemetry: IkTelemetry::Idle,
        }
    }
}

impl IkTargetState {
    /// Snaps the IK target pose onto the robot's current Tool Center Point pose and clears fault status.
    pub fn snap_to_current_tcp(&mut self, robot: &RobotState) {
        self.target_pose = robot.tcp_pose;
        self.telemetry = IkTelemetry::Idle;
    }

    /// Runs `TracIkSolver` toward `self.target_pose` and applies the resulting joint angles to `robot` on success.
    ///
    /// When `interactive_cap_ms` is `Some(cap)`, bounds the wall-clock timeout so continuous gizmo dragging
    /// stays well inside a 60–120 Hz frame budget.
    pub fn solve_and_apply(
        &mut self,
        robot: &mut RobotState,
        interactive_cap_ms: Option<f64>,
    ) -> bool {
        let budget_ms = match interactive_cap_ms {
            Some(cap) => self.timeout_ms.min(cap).max(0.5),
            None => self.timeout_ms.max(0.5),
        };
        let target_iso = self.target_pose.to_isometry();
        let config = TracIkConfig {
            timeout: Duration::from_secs_f64(budget_ms * 1e-3),
            eps: self.tolerance,
            solve_type: self.solve_type,
            bounds: TwistBounds::auto_for_dof(robot.chain.dof()),
        };

        match TracIkSolver::solve(&robot.chain, &robot.joint_positions, &target_iso, &config) {
            Ok(sol) => {
                robot.joint_positions = sol.q;
                robot.refresh_kinematics();
                self.telemetry = IkTelemetry::Solved {
                    elapsed_us: sol.elapsed.as_micros(),
                    winner: sol.winner,
                    candidate_count: sol.candidate_count,
                    max_pose_error: sol.max_pose_error,
                    mode: self.solve_type,
                };
                true
            }
            Err(IkError::Unreachable { elapsed }) => {
                self.telemetry = IkTelemetry::Unreachable {
                    elapsed_us: elapsed.as_micros(),
                };
                false
            }
            Err(IkError::EmptyChain) => {
                self.telemetry = IkTelemetry::Idle;
                false
            }
        }
    }
}

/// Top-level world-space entity manipulated by `transform-gizmo-bevy`.
///
/// Kept unparented because `transform-gizmo-bevy` transforms `&mut Transform` directly in Bevy world space;
/// [`zup_to_bevy_world`] and [`bevy_world_to_zup`] bridge across the Z-up / Y-up boundary.
#[derive(Component)]
pub struct IkTargetMarker;

#[derive(Component)]
pub struct IkTargetSphereVisual;

#[derive(Resource)]
struct IkTargetMaterials {
    reachable: Handle<StandardMaterial>,
    unreachable: Handle<StandardMaterial>,
}

fn setup_ik_target_gizmo(
    mut commands: Commands,
    mut gizmo_options: ResMut<GizmoOptions>,
    ik_state: Res<IkTargetState>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    // Configure 6-DOF rigid pose gizmo (translate + rotate in local TCP axes, no scale handles).
    gizmo_options.gizmo_modes = GizmoMode::all_translate() | GizmoMode::all_rotate();
    gizmo_options.gizmo_orientation = GizmoOrientation::Local;
    gizmo_options.group_targets = false;

    let reachable = materials.add(StandardMaterial {
        base_color: Color::srgba(0.18, 0.90, 0.56, 0.68),
        emissive: LinearRgba::new(0.05, 0.35, 0.18, 1.0),
        alpha_mode: AlphaMode::Blend,
        unlit: false,
        ..default()
    });
    let unreachable = materials.add(StandardMaterial {
        base_color: Color::srgba(0.95, 0.22, 0.24, 0.80),
        emissive: LinearRgba::new(0.55, 0.05, 0.05, 1.0),
        alpha_mode: AlphaMode::Blend,
        unlit: false,
        ..default()
    });

    let sphere_mesh = meshes.add(Sphere::new(0.024));
    let initial_tf = zup_to_bevy_world(&ik_state.target_pose.to_isometry());

    commands
        .spawn((
            Name::new("IK Target Gizmo"),
            IkTargetMarker,
            InteractiveGizmoEntity,
            GizmoTarget::default(),
            initial_tf,
            Visibility::default(),
        ))
        .with_children(|parent| {
            parent.spawn((
                Name::new("IK Target Indicator"),
                IkTargetSphereVisual,
                Mesh3d(sphere_mesh),
                MeshMaterial3d(reachable.clone()),
                Transform::IDENTITY,
            ));
        });

    commands.insert_resource(IkTargetMaterials {
        reachable,
        unreachable,
    });
}

/// Switches gizmo handles between Translate (`G`), Rotate (`R`), and Combined (`Esc`)
/// when `egui` does not hold keyboard focus.
fn handle_gizmo_mode_hotkeys(
    keys: Res<ButtonInput<KeyCode>>,
    mut gizmo_options: ResMut<GizmoOptions>,
    mut egui_ctx: Query<&mut EguiContext, With<PrimaryEguiContext>>,
) {
    let egui_typing = egui_ctx
        .single_mut()
        .map(|mut ctx| ctx.get_mut().egui_wants_keyboard_input())
        .unwrap_or(false);
    if egui_typing {
        return;
    }

    if keys.just_pressed(KeyCode::KeyG) {
        gizmo_options.gizmo_modes = GizmoMode::all_translate();
    } else if keys.just_pressed(KeyCode::KeyR) {
        gizmo_options.gizmo_modes = GizmoMode::all_rotate();
    } else if keys.just_pressed(KeyCode::Escape) {
        gizmo_options.gizmo_modes = enum_set!(
            GizmoMode::TranslateX
                | GizmoMode::TranslateY
                | GizmoMode::TranslateZ
                | GizmoMode::RotateX
                | GizmoMode::RotateY
                | GizmoMode::RotateZ
        );
    }
}

/// Synchronizes `IkTargetMarker` <-> `IkTargetState`, solving TRAC-IK live during 3D gizmo drags
/// and tinting the indicator red when dragged outside workspace reach.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn sync_ik_target_and_solve(
    mut commands: Commands,
    mut ik_state: ResMut<IkTargetState>,
    mut robot: ResMut<RobotState>,
    mut melfa_runner: Option<ResMut<crate::melfa::runner::MelfaRunner>>,
    mats: Option<Res<IkTargetMaterials>>,
    mut marker_q: Query<(Entity, &mut Transform, &mut Visibility, Option<&GizmoTarget>), With<IkTargetMarker>>,
    mut sphere_q: Query<&mut MeshMaterial3d<StandardMaterial>, With<IkTargetSphereVisual>>,
) {
    let Ok((entity, mut marker_tf, mut vis, maybe_gizmo)) = marker_q.single_mut() else {
        return;
    };

    if !ik_state.show_target_gizmo {
        *vis = Visibility::Hidden;
        if maybe_gizmo.is_some() {
            commands.entity(entity).remove::<GizmoTarget>();
        }
        return;
    }

    *vis = Visibility::Inherited;
    if maybe_gizmo.is_none() {
        commands.entity(entity).insert(GizmoTarget::default());
    }

    let is_dragging_gizmo = maybe_gizmo.is_some_and(|g| g.is_active());

    if is_dragging_gizmo {
        // Pause active MELFA playback if the user manually grabs the 3D target gizmo
        if let Some(ref mut runner) = melfa_runner
            && runner.status.is_active()
        {
            runner.pause();
        }
        let iso_zup = bevy_world_to_zup(&marker_tf);
        let dragged_pose = CartesianPose::from_isometry(&iso_zup);
        let moved = (dragged_pose.xyz_mm[0] - ik_state.target_pose.xyz_mm[0]).abs() > 1e-3
            || (dragged_pose.xyz_mm[1] - ik_state.target_pose.xyz_mm[1]).abs() > 1e-3
            || (dragged_pose.xyz_mm[2] - ik_state.target_pose.xyz_mm[2]).abs() > 1e-3
            || (dragged_pose.abc_deg[0] - ik_state.target_pose.abc_deg[0]).abs() > 1e-3
            || (dragged_pose.abc_deg[1] - ik_state.target_pose.abc_deg[1]).abs() > 1e-3
            || (dragged_pose.abc_deg[2] - ik_state.target_pose.abc_deg[2]).abs() > 1e-3;

        if moved {
            ik_state.target_pose = dragged_pose;
            if ik_state.live_follow_gizmo {
                // Cap live drag solve to 3.5 ms (using Speed if user picked a slow budget, or active mode)
                ik_state.solve_and_apply(&mut robot, Some(3.5));
            }
        }
    } else {
        *marker_tf = zup_to_bevy_world(&ik_state.target_pose.to_isometry());
    }

    if let Some(mats) = mats
        && let Ok(mut mat_handle) = sphere_q.single_mut()
    {
        mat_handle.0 = if ik_state.telemetry.is_unreachable() {
            mats.unreachable.clone()
        } else {
            mats.reachable.clone()
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::presets::BuiltinPreset;

    #[test]
    fn ik_target_state_applies_reachable_target_and_preserves_joints_when_unreachable() {
        let mut robot = RobotState::from_preset(BuiltinPreset::Ur5);
        let mut ik = IkTargetState::default();
        ik.snap_to_current_tcp(&robot);

        // Displace target by +60 mm in X and -40 mm in Z within UR5 workspace
        ik.target_pose.xyz_mm[0] += 60.0;
        ik.target_pose.xyz_mm[2] -= 40.0;
        assert!(ik.solve_and_apply(&mut robot, Some(10.0)));
        assert!(!ik.telemetry.is_unreachable());
        assert!((robot.tcp_pose.xyz_mm[0] - ik.target_pose.xyz_mm[0]).abs() < 0.05);
        assert!((robot.tcp_pose.xyz_mm[2] - ik.target_pose.xyz_mm[2]).abs() < 0.05);

        // Snapshot solved joints, then command an impossible 5-meter target
        let prev_joints = robot.joint_positions.clone();
        ik.target_pose.xyz_mm = [5000.0, 0.0, 5000.0];
        ik.timeout_ms = 2.0;
        assert!(!ik.solve_and_apply(&mut robot, None));
        assert!(ik.telemetry.is_unreachable());
        assert_eq!(robot.joint_positions, prev_joints);

        // Snapping back restores TCP alignment and clears unreachable status
        ik.snap_to_current_tcp(&robot);
        assert!(!ik.telemetry.is_unreachable());
        assert_eq!(ik.target_pose, robot.tcp_pose);
    }
}
