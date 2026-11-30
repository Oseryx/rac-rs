use bevy::{
    picking::pointer::{PointerAction, PointerButton, PointerInput, PointerInteraction},
    prelude::*,
};
use transform_gizmo_bevy::{GizmoOptions, GizmoTarget};

use crate::ui::tabs::DockLayout;

pub mod camera;

pub struct ScenePlugin;

impl Plugin for ScenePlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<GizmoOptions>()
            .add_systems(Startup, (camera::setup_camera, setup_placeholder_scene))
            .add_systems(Update, (draw_grid_gizmo, camera::pan_orbit_camera))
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
            cell_size: 1.0,
            grid_extent: 8.0,
        }
    }
}

fn setup_placeholder_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.init_resource::<GridSettings>();

    // 1. Substrate slab (silicon base)
    commands.spawn((
        Name::new("Substrate"),
        Mesh3d(meshes.add(Cuboid::new(8.0, 1.0, 8.0))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.55, 0.20, 0.22),
            perceptual_roughness: 0.6,
            ..default()
        })),
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));

    // 2. Middle dielectric layer (oxide spacer)
    commands.spawn((
        Name::new("Dielectric Spacer"),
        Mesh3d(meshes.add(Cuboid::new(8.0, 0.4, 8.0))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgba(0.85, 0.90, 0.95, 0.7),
            alpha_mode: AlphaMode::Blend,
            ..default()
        })),
        Transform::from_xyz(0.0, 0.2, 0.0),
    ));

    // 3. Top array of structures (green, blue, red patterned blocks)
    let colors = [
        Color::srgb(0.25, 0.65, 0.35), // Green
        Color::srgb(0.30, 0.45, 0.85), // Blue
        Color::srgb(0.85, 0.30, 0.30), // Red
    ];

    for i in 0..4 {
        for j in 0..4 {
            let x = -3.0 + (i as f32 * 2.0);
            let z = -3.0 + (j as f32 * 2.0);
            let color = colors[(i + j) % 3];

            commands.spawn((
                Name::new(format!("Cavity Block [{i}, {j}]")),
                Mesh3d(meshes.add(Cuboid::new(1.4, 0.6, 1.4))),
                MeshMaterial3d(materials.add(StandardMaterial {
                    base_color: color,
                    perceptual_roughness: 0.4,
                    ..default()
                })),
                Transform::from_xyz(x, 0.7, z),
            ));
        }
    }
}

fn draw_grid_gizmo(mut gizmos: Gizmos, settings: Res<GridSettings>) {
    if !settings.show_grid {
        return;
    }

    let extent = settings.grid_extent;
    let step = settings.cell_size;
    let color = Color::srgba(0.35, 0.4, 0.5, 0.3);
    let axis_x = Color::srgba(0.9, 0.25, 0.25, 0.7);
    let axis_z = Color::srgba(0.25, 0.5, 0.9, 0.7);

    let mut x = -extent;
    while x <= extent {
        let c = if x.abs() < 0.01 { axis_z } else { color };
        gizmos.line(Vec3::new(x, 0.0, -extent), Vec3::new(x, 0.0, extent), c);
        x += step;
    }

    let mut z = -extent;
    while z <= extent {
        let c = if z.abs() < 0.01 { axis_x } else { color };
        gizmos.line(Vec3::new(-extent, 0.0, z), Vec3::new(extent, 0.0, z), c);
        z += step;
    }
}

fn handle_pick_events(
    mut dock_layout: ResMut<DockLayout>,
    mut click_events: MessageReader<PointerInput>,
    pointers: Query<&PointerInteraction>,
    button: Res<ButtonInput<KeyCode>>,
    gizmo_targets: Query<(Entity, &GizmoTarget)>,
    mut commands: Commands,
) {
    if !dock_layout.pointer_in_viewport {
        return;
    }

    for event in click_events.read() {
        if let PointerAction::Press(PointerButton::Primary) = event.action {
            if gizmo_targets.iter().any(|(_, target)| target.is_focused()) {
                continue;
            }
            for interaction in pointers.iter() {
                for (entity, _) in interaction.as_slice() {
                    let add = button.any_pressed([
                        KeyCode::ControlLeft,
                        KeyCode::ControlRight,
                        KeyCode::ShiftLeft,
                        KeyCode::ShiftRight,
                    ]);
                    dock_layout.selected_entities.select_maybe_add(*entity, add);
                    for (target, _) in gizmo_targets.iter() {
                        if !dock_layout.selected_entities.contains(target) {
                            commands.entity(target).remove::<GizmoTarget>();
                        }
                    }
                    for selected in dock_layout.selected_entities.iter() {
                        if !gizmo_targets.contains(selected) {
                            commands.entity(selected).insert(GizmoTarget::default());
                        }
                    }
                }
            }
        }
    }
}
