use bevy::{
    picking::pointer::{PointerAction, PointerButton, PointerInput, PointerInteraction},
    prelude::*,
};
use transform_gizmo_bevy::{GizmoOptions, GizmoTarget};

use crate::ui::tabs::DockLayout;

pub mod camera;
pub mod visuals;

/// Marker for world-space entities (such as the Milestone 3 IK Target) eligible for interactive 3D gizmo dragging.
#[derive(Component)]
pub struct InteractiveGizmoEntity;

pub struct ScenePlugin;

impl Plugin for ScenePlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<GizmoOptions>()
            .init_resource::<GridSettings>()
            .init_resource::<visuals::SceneViewSettings>()
            .register_type::<visuals::JointFrameVisual>()
            .register_type::<visuals::CadMeshContainer>()
            .add_systems(
                Startup,
                (camera::setup_camera, visuals::init_robot_visual_assets),
            )
            .add_systems(
                Update,
                (
                    visuals::sync_robot_hierarchy,
                    visuals::update_robot_visual_transforms,
                    visuals::update_gripper_visuals,
                    draw_grid_gizmo,
                    visuals::draw_joint_frame_gizmos,
                    visuals::draw_tcp_trail_gizmos,
                    camera::pan_orbit_camera,
                )
                    .chain(),
            )
            .add_systems(
                PostUpdate,
                (
                    camera::set_camera_viewport.after(crate::ui::dock::show_ui_system),
                    handle_pick_events,
                ),
            );
    }
}

#[derive(Resource)]
pub struct GridSettings {
    pub show_grid: bool,
    pub cell_size: f32,
    pub grid_extent: f32,
}

impl Default for GridSettings {
    fn default() -> Self {
        Self {
            show_grid: true,
            cell_size: 0.2,
            grid_extent: 2.0,
        }
    }
}

fn draw_grid_gizmo(mut gizmos: Gizmos, settings: Res<GridSettings>) {
    if !settings.show_grid {
        return;
    }

    let extent = settings.grid_extent;
    let step = settings.cell_size.max(0.01);
    let color = Color::srgba(0.35, 0.4, 0.5, 0.3);
    // Ground plane lies at Robotics Z = 0 (Bevy Y = 0):
    // Robotics +X maps to +Bevy X (Red); Robotics +Y maps to -Bevy Z (Green).
    let axis_rob_x = Color::srgba(0.9, 0.25, 0.25, 0.75);
    let axis_rob_y = Color::srgba(0.25, 0.8, 0.35, 0.75);

    let count = (extent / step).round() as i32;
    for i in -count..=count {
        let offset = i as f32 * step;
        let cx = if i == 0 { axis_rob_y } else { color };
        gizmos.line(Vec3::new(offset, 0.0, -extent), Vec3::new(offset, 0.0, extent), cx);

        let cz = if i == 0 { axis_rob_x } else { color };
        gizmos.line(Vec3::new(-extent, 0.0, offset), Vec3::new(extent, 0.0, offset), cz);
    }
}

#[allow(clippy::too_many_arguments)]
fn handle_pick_events(
    mut dock_layout: ResMut<DockLayout>,
    mut click_events: MessageReader<PointerInput>,
    pointers: Query<&PointerInteraction>,
    button: Res<ButtonInput<KeyCode>>,
    cameras: Query<&camera::PanOrbitCamera>,
    gizmo_targets: Query<(Entity, &GizmoTarget)>,
    gizmo_eligible: Query<(), With<InteractiveGizmoEntity>>,
    mut commands: Commands,
) {
    if !dock_layout.pointer_in_viewport {
        return;
    }

    let was_camera_drag = cameras.iter().any(|c| c.drag_travel_px > 4.0);

    for event in click_events.read() {
        if let PointerAction::Release(PointerButton::Primary) = event.action {
            if was_camera_drag || gizmo_targets.iter().any(|(_, target)| target.is_focused()) {
                continue;
            }
            for interaction in pointers.iter() {
                if let Some((entity, _)) = interaction.as_slice().first() {
                    let add = button.any_pressed([
                        KeyCode::ControlLeft,
                        KeyCode::ControlRight,
                        KeyCode::ShiftLeft,
                        KeyCode::ShiftRight,
                    ]);
                    dock_layout.selected_entities.select_maybe_add(*entity, add);

                    // Attach 3D transform gizmo handles only to designated interactive target entities,
                    // preventing accidental manual dragging of FK-driven robot links.
                    for (target, _) in gizmo_targets.iter() {
                        if !dock_layout.selected_entities.contains(target) {
                            commands.entity(target).remove::<GizmoTarget>();
                        }
                    }
                    for selected in dock_layout.selected_entities.iter() {
                        if gizmo_eligible.contains(selected) && !gizmo_targets.contains(selected) {
                            commands.entity(selected).insert(GizmoTarget::default());
                        }
                    }
                }
            }
        }
    }
}
