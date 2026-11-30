use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::prelude::*;
use bevy_camera::{visibility::RenderLayers, Viewport};
use bevy_egui::{EguiGlobalSettings, PrimaryEguiContext};
use bevy_window::{PrimaryWindow, Window};
use transform_gizmo_bevy::GizmoCamera;

use crate::ui::tabs::DockLayout;

#[derive(Component)]
pub struct PanOrbitCamera {
    pub focus: Vec3,
    pub radius: f32,
    pub pitch: f32,
    pub yaw: f32,
}

impl Default for PanOrbitCamera {
    fn default() -> Self {
        Self {
            focus: Vec3::new(0.0, 0.45, 0.0),
            radius: 1.8,
            pitch: 0.35,
            yaw: 0.65,
        }
    }
}

impl PanOrbitCamera {
    pub fn apply_to_transform(&self, transform: &mut Transform) {
        let rotation =
            Quat::from_axis_angle(Vec3::Y, self.yaw) * Quat::from_axis_angle(Vec3::X, self.pitch);
        transform.rotation = rotation;
        transform.translation = self.focus + rotation * Vec3::new(0.0, 0.0, self.radius);
    }

    pub fn frame(&mut self, focus_height_m: f32, radius_m: f32, transform: &mut Transform) {
        self.focus = Vec3::new(0.0, focus_height_m, 0.0);
        self.radius = radius_m.clamp(0.2, 50.0);
        self.apply_to_transform(transform);
    }
}

pub fn setup_camera(
    mut commands: Commands,
    mut egui_global_settings: ResMut<EguiGlobalSettings>,
) {
    egui_global_settings.auto_create_primary_context = false;

    let pan_orbit = PanOrbitCamera::default();
    let rotation = Quat::from_axis_angle(Vec3::Y, pan_orbit.yaw)
        * Quat::from_axis_angle(Vec3::X, pan_orbit.pitch);
    let translation = pan_orbit.focus + rotation * Vec3::new(0.0, 0.0, pan_orbit.radius);

    // 3D Perspective Scene Camera (starts inactive until first valid viewport rect is set)
    commands.spawn((
        Camera3d::default(),
        Transform::from_translation(translation).looking_at(pan_orbit.focus, Vec3::Y),
        pan_orbit,
        GizmoCamera,
        Camera {
            is_active: false,
            ..default()
        },
    ));

    // 2D Egui Camera
    commands.spawn((
        Camera2d,
        Name::new("Egui Camera"),
        PrimaryEguiContext,
        RenderLayers::none(),
        Camera {
            order: 1,
            clear_color: ClearColorConfig::None,
            ..default()
        },
    ));

    // Directional illumination
    commands.spawn((
        DirectionalLight {
            illuminance: 15_000.0,
            ..default()
        },
        Transform::from_xyz(8.0, 20.0, 10.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    // Global ambient lighting & window clear color matching egui dark theme
    commands.insert_resource(GlobalAmbientLight {
        color: Color::WHITE,
        brightness: 0.2,
        ..default()
    });
    commands.insert_resource(ClearColor(Color::srgb(0.11, 0.11, 0.13)));
}

pub fn set_camera_viewport(
    dock_layout: Res<DockLayout>,
    window: Single<&Window, With<PrimaryWindow>>,
    mut cam: Single<&mut Camera, Without<PrimaryEguiContext>>,
) {
    let scale_factor = window.scale_factor();
    let viewport_pos = dock_layout.viewport_rect.left_top().to_vec2() * scale_factor;
    let viewport_size = dock_layout.viewport_rect.size() * scale_factor;
    let physical_position = UVec2::new(viewport_pos.x.max(0.0) as u32, viewport_pos.y.max(0.0) as u32);
    let physical_size = UVec2::new(viewport_size.x.max(0.0) as u32, viewport_size.y.max(0.0) as u32);
    let rect = physical_position + physical_size;
    let window_size = window.physical_size();

    if physical_size.x > 0 && physical_size.y > 0 && rect.x <= window_size.x && rect.y <= window_size.y {
        cam.viewport = Some(Viewport {
            physical_position,
            physical_size,
            depth: 0.0..1.0,
        });
        cam.is_active = true;
    } else {
        cam.is_active = false;
    }
}

pub fn pan_orbit_camera(
    dock_layout: Res<DockLayout>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    mouse_motion: Res<AccumulatedMouseMotion>,
    mouse_scroll: Res<AccumulatedMouseScroll>,
    mut query: Query<(&mut PanOrbitCamera, &mut Transform)>,
) {
    if !dock_layout.pointer_in_viewport {
        return;
    }

    let delta = mouse_motion.delta;
    let scroll = mouse_scroll.delta.y;

    for (mut pan_orbit, mut transform) in query.iter_mut() {
        let is_orbit = mouse_buttons.pressed(MouseButton::Right)
            && !keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
        let is_pan = mouse_buttons.pressed(MouseButton::Middle)
            || (mouse_buttons.pressed(MouseButton::Right)
                && keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]));

        if is_orbit && delta != Vec2::ZERO {
            let sensitivity = 0.005;
            pan_orbit.yaw -= delta.x * sensitivity;
            pan_orbit.pitch -= delta.y * sensitivity;
            pan_orbit.pitch = pan_orbit.pitch.clamp(
                -std::f32::consts::FRAC_PI_2 + 0.01,
                std::f32::consts::FRAC_PI_2 - 0.01,
            );
        } else if is_pan && delta != Vec2::ZERO {
            let pan_sensitivity = 0.001 * pan_orbit.radius;
            let right = transform.right();
            let up = transform.up();
            pan_orbit.focus += (*right * -delta.x + *up * delta.y) * pan_sensitivity;
        }

        if scroll != 0.0 {
            let zoom_factor = 1.0 - scroll * 0.1;
            pan_orbit.radius = (pan_orbit.radius * zoom_factor).clamp(0.2, 100.0);
        }

        let rotation = Quat::from_axis_angle(Vec3::Y, pan_orbit.yaw)
            * Quat::from_axis_angle(Vec3::X, pan_orbit.pitch);
        transform.rotation = rotation;
        transform.translation = pan_orbit.focus + rotation * Vec3::new(0.0, 0.0, pan_orbit.radius);
    }
}
