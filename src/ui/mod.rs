use bevy::prelude::*;
use bevy_egui::{EguiContext, EguiPrimaryContextPass, PrimaryEguiContext};

use crate::kinematics::RobotState;
use crate::melfa::runner::{MelfaRunner, RunnerStatus};
use crate::scene::camera::PanOrbitCamera;

pub mod dock;
pub mod icons;
pub mod menubar;
pub mod ribbon;
pub mod statusbar;
pub mod tabs;

pub struct UiPlugin;

impl Plugin for UiPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<tabs::DockLayout>()
            .init_resource::<statusbar::AppMetrics>()
            .add_systems(
                Update,
                (
                    statusbar::update_app_metrics,
                    handle_global_viewport_and_melfa_shortcuts,
                ),
            )
            .add_systems(EguiPrimaryContextPass, dock::show_ui_system);
    }
}

/// Handles global ergonomic shortcuts (`F` to frame active robot, `Space` to toggle MELFA Run/Pause)
/// strictly when `egui` does not hold keyboard input focus.
pub fn handle_global_viewport_and_melfa_shortcuts(
    keys: Res<ButtonInput<KeyCode>>,
    mut egui_ctx: Query<&mut EguiContext, With<PrimaryEguiContext>>,
    robot: Option<Res<RobotState>>,
    mut runner: Option<ResMut<MelfaRunner>>,
    mut cam_q: Query<(&mut Transform, &mut PanOrbitCamera)>,
) {
    let egui_typing = egui_ctx
        .single_mut()
        .map(|mut ctx| ctx.get_mut().egui_wants_keyboard_input())
        .unwrap_or(false);
    if egui_typing {
        return;
    }

    let modifier_held = keys.any_pressed([
        KeyCode::ControlLeft,
        KeyCode::ControlRight,
        KeyCode::SuperLeft,
        KeyCode::SuperRight,
        KeyCode::AltLeft,
        KeyCode::AltRight,
    ]);
    if modifier_held {
        return;
    }

    if keys.just_pressed(KeyCode::KeyF) {
        let (focus_h, radius) = robot
            .and_then(|r| r.active_preset)
            .map(|p| p.camera_framing())
            .unwrap_or((0.45, 1.8));
        if let Ok((mut tf, mut pan_orbit)) = cam_q.single_mut() {
            pan_orbit.frame(focus_h, radius, &mut tf);
        }
    }

    if keys.just_pressed(KeyCode::Space)
        && let Some(ref mut melfa) = runner
    {
        if melfa.status == RunnerStatus::Running {
            melfa.pause();
        } else {
            melfa.start_or_resume();
        }
    }
}
