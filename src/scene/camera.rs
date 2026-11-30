use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::prelude::*;
use bevy_camera::{visibility::RenderLayers, Viewport};
use bevy_egui::{EguiGlobalSettings, PrimaryEguiContext};
use bevy_window::{PrimaryWindow, Window};
use transform_gizmo_bevy::{GizmoCamera, GizmoTarget};

use crate::ui::tabs::DockLayout;

#[derive(Component)]
pub struct PanOrbitCamera {
    pub focus: Vec3,
    pub radius: f32,
    pub pitch: f32,
    pub yaw: f32,
    /// Latches true when a mouse button press begins inside the 3D viewport so fast drags remain smooth.
    pub active_drag: bool,
    /// Tracks pointer travel during the current press so click-picking ignores orbit/pan drags.
    pub drag_travel_px: f32,
}

impl Default for PanOrbitCamera {
    fn default() -> Self {
        Self {
            focus: Vec3::new(0.0, 0.45, 0.0),
            radius: 1.8,
            // Negative pitch tilts local -Z downward from above the ground plane (+Y in Bevy).
            pitch: -0.38,
            yaw: 0.65,
            active_drag: false,
            drag_travel_px: 0.0,
        }
    }
}

/// Six principal Robotics Z-up axis view presets for the viewport toolbar and interactive triad gizmo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZUpAxisView {
    PosX,
    NegX,
    PosY,
    NegY,
    PosZ,
    NegZ,
}

impl ZUpAxisView {
    /// Returns `(yaw, pitch)` in Bevy camera angles placing the camera along `axis` looking at `focus`.
    pub fn camera_angles(self) -> (f32, f32) {
        use std::f32::consts::{FRAC_PI_2, PI};
        match self {
            Self::PosX => (FRAC_PI_2, 0.0),
            Self::NegX => (-FRAC_PI_2, 0.0),
            Self::PosY => (PI, 0.0),
            Self::NegY => (0.0, 0.0),
            Self::PosZ => (0.0, -FRAC_PI_2 + 0.001),
            Self::NegZ => (0.0, FRAC_PI_2 - 0.001),
        }
    }

    pub fn tooltip(self) -> &'static str {
        match self {
            Self::PosX => "Snap view to +X (Front-Right)",
            Self::NegX => "Snap view to -X (Back-Left)",
            Self::PosY => "Snap view to +Y (Left Side)",
            Self::NegY => "Snap view to -Y (Right Side)",
            Self::PosZ => "Snap view to +Z (Top)",
            Self::NegZ => "Snap view to -Z (Bottom)",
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

    pub fn snap_to_axis(&mut self, axis: ZUpAxisView, transform: &mut Transform) {
        let (yaw, pitch) = axis.camera_angles();
        self.yaw = yaw;
        self.pitch = pitch;
        self.apply_to_transform(transform);
    }

    pub fn orbit_by_pixels(&mut self, delta: Vec2, sensitivity: f32, transform: &mut Transform) {
        self.yaw -= delta.x * sensitivity;
        self.pitch = (self.pitch - delta.y * sensitivity).clamp(
            -std::f32::consts::FRAC_PI_2 + 0.005,
            std::f32::consts::FRAC_PI_2 - 0.005,
        );
        self.apply_to_transform(transform);
    }

    pub fn pan_by_pixels(&mut self, delta: Vec2, transform: &mut Transform) {
        let pan_sensitivity = 0.0012 * self.radius;
        let right = transform.right();
        let up = transform.up();
        self.focus += (*right * -delta.x + *up * delta.y) * pan_sensitivity;
        self.apply_to_transform(transform);
    }

    pub fn zoom_by_scroll(&mut self, scroll_y: f32, transform: &mut Transform) {
        let zoom_factor = (1.0 - scroll_y * 0.1).clamp(0.5, 2.0);
        self.radius = (self.radius * zoom_factor).clamp(0.15, 100.0);
        self.apply_to_transform(transform);
    }
}

pub fn setup_camera(
    mut commands: Commands,
    mut egui_global_settings: ResMut<EguiGlobalSettings>,
) {
    egui_global_settings.auto_create_primary_context = false;

    let pan_orbit = PanOrbitCamera::default();
    let mut initial_tf = Transform::IDENTITY;
    pan_orbit.apply_to_transform(&mut initial_tf);

    // 3D Perspective Scene Camera (starts inactive until first valid viewport rect is set)
    commands.spawn((
        Camera3d::default(),
        initial_tf,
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
    gizmo_targets: Query<&GizmoTarget>,
    mut query: Query<(&mut PanOrbitCamera, &mut Transform)>,
) {
    let gizmo_busy = gizmo_targets
        .iter()
        .any(|t| t.is_focused() || t.is_active());

    let any_cam_btn_just_pressed =
        mouse_buttons.any_just_pressed([MouseButton::Left, MouseButton::Right, MouseButton::Middle]);
    let any_cam_btn_pressed =
        mouse_buttons.any_pressed([MouseButton::Left, MouseButton::Right, MouseButton::Middle]);

    let delta = mouse_motion.delta;
    let scroll = mouse_scroll.delta.y;

    for (mut pan_orbit, mut transform) in query.iter_mut() {
        if any_cam_btn_just_pressed && dock_layout.pointer_in_viewport && !gizmo_busy {
            pan_orbit.active_drag = true;
            pan_orbit.drag_travel_px = 0.0;
        }
        if !any_cam_btn_pressed || gizmo_busy {
            pan_orbit.active_drag = false;
        }

        if pan_orbit.active_drag && delta != Vec2::ZERO {
            pan_orbit.drag_travel_px += delta.length();

            let shift = keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
            let alt = keys.any_pressed([KeyCode::AltLeft, KeyCode::AltRight]);
            let is_pan = mouse_buttons.pressed(MouseButton::Middle)
                || ((mouse_buttons.pressed(MouseButton::Left)
                    || mouse_buttons.pressed(MouseButton::Right))
                    && (shift || alt));
            let is_orbit = (mouse_buttons.pressed(MouseButton::Left)
                || mouse_buttons.pressed(MouseButton::Right))
                && !shift
                && !alt;

            if is_pan {
                pan_orbit.pan_by_pixels(delta, &mut transform);
            } else if is_orbit {
                pan_orbit.orbit_by_pixels(delta, 0.0055, &mut transform);
            }
        }

        if scroll != 0.0 && dock_layout.pointer_in_viewport {
            pan_orbit.zoom_by_scroll(scroll, &mut transform);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zup_axis_snap_views_place_camera_along_expected_robotics_axes() {
        let mut cam = PanOrbitCamera {
            focus: Vec3::ZERO,
            radius: 2.0,
            ..default()
        };
        let mut tf = Transform::IDENTITY;

        // Under RobotBase R_x(-90°): +X_rob = +X_bevy, +Y_rob = -Z_bevy, +Z_rob = +Y_bevy
        let cases = [
            (ZUpAxisView::PosX, Vec3::X),
            (ZUpAxisView::NegX, Vec3::NEG_X),
            (ZUpAxisView::PosY, Vec3::NEG_Z),
            (ZUpAxisView::NegY, Vec3::Z),
            (ZUpAxisView::PosZ, Vec3::Y),
            (ZUpAxisView::NegZ, Vec3::NEG_Y),
        ];

        for (view, expected_dir) in cases {
            cam.snap_to_axis(view, &mut tf);
            let actual_dir = tf.translation.normalize();
            assert!(
                (actual_dir - expected_dir).length() < 2e-3,
                "{view:?} camera direction mismatch: got {actual_dir:?}, expected {expected_dir:?}"
            );
        }
    }

    #[test]
    fn orbit_pan_and_zoom_mutate_camera_transform_predictably() {
        let mut cam = PanOrbitCamera::default();
        let mut tf = Transform::IDENTITY;
        cam.apply_to_transform(&mut tf);
        assert!(tf.translation.y > cam.focus.y, "Default camera must start above focus");

        let yaw0 = cam.yaw;
        cam.orbit_by_pixels(Vec2::new(40.0, -20.0), 0.005, &mut tf);
        assert!(cam.yaw < yaw0);

        let focus0 = cam.focus;
        cam.pan_by_pixels(Vec2::new(25.0, 15.0), &mut tf);
        assert_ne!(cam.focus, focus0);

        let r0 = cam.radius;
        cam.zoom_by_scroll(1.0, &mut tf);
        assert!(cam.radius < r0);
    }
}
