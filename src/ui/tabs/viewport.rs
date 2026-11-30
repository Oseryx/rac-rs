use bevy::prelude::*;
use crate::scene::GridSettings;
use crate::scene::camera::PanOrbitCamera;

pub fn show(ui: &mut egui::Ui, world: &mut World) {
    // 1. Top toolbar
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(4.0, 2.0);

        if let Some(mut settings) = world.get_resource_mut::<GridSettings>() {
            ui.toggle_value(&mut settings.show_grid, "Grid");
        }

        ui.separator();

        // XY Plane View (Looking along Z at the XY plane)
        if ui.button("XY").clicked() {
            let mut query = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
            if let Ok((mut transform, mut pan_orbit)) = query.single_mut(world) {
                pan_orbit.yaw = 0.0;
                pan_orbit.pitch = 0.0;
                pan_orbit.focus = Vec3::ZERO;
                let rotation = Quat::from_axis_angle(Vec3::Y, pan_orbit.yaw)
                    * Quat::from_axis_angle(Vec3::X, pan_orbit.pitch);
                transform.rotation = rotation;
                transform.translation =
                    pan_orbit.focus + rotation * Vec3::new(0.0, 0.0, pan_orbit.radius);
            }
        }

        // XZ Plane View (Looking down from +Y at the XZ plane)
        if ui.button("XZ").clicked() {
            let mut query = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
            if let Ok((mut transform, mut pan_orbit)) = query.single_mut(world) {
                pan_orbit.yaw = 0.0;
                pan_orbit.pitch = std::f32::consts::FRAC_PI_2 - 0.001;
                pan_orbit.focus = Vec3::ZERO;
                let rotation = Quat::from_axis_angle(Vec3::Y, pan_orbit.yaw)
                    * Quat::from_axis_angle(Vec3::X, pan_orbit.pitch);
                transform.rotation = rotation;
                transform.translation =
                    pan_orbit.focus + rotation * Vec3::new(0.0, 0.0, pan_orbit.radius);
            }
        }

        // YZ Plane View (Looking along X at the YZ plane)
        if ui.button("YZ").clicked() {
            let mut query = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
            if let Ok((mut transform, mut pan_orbit)) = query.single_mut(world) {
                pan_orbit.yaw = std::f32::consts::FRAC_PI_2;
                pan_orbit.pitch = 0.0;
                pan_orbit.focus = Vec3::ZERO;
                let rotation = Quat::from_axis_angle(Vec3::Y, pan_orbit.yaw)
                    * Quat::from_axis_angle(Vec3::X, pan_orbit.pitch);
                transform.rotation = rotation;
                transform.translation =
                    pan_orbit.focus + rotation * Vec3::new(0.0, 0.0, pan_orbit.radius);
            }
        }

        if ui.button("3D").clicked() {
            let mut query = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
            if let Ok((mut transform, mut pan_orbit)) = query.single_mut(world) {
                pan_orbit.yaw = 0.5;
                pan_orbit.pitch = 0.3;
                pan_orbit.focus = Vec3::new(0.0, 0.5, 0.0);
                pan_orbit.radius = 8.0;
                let rotation = Quat::from_axis_angle(Vec3::Y, pan_orbit.yaw)
                    * Quat::from_axis_angle(Vec3::X, pan_orbit.pitch);
                transform.rotation = rotation;
                transform.translation =
                    pan_orbit.focus + rotation * Vec3::new(0.0, 0.0, pan_orbit.radius);
            }
        }

        ui.separator();

        if ui.button("Reset View").clicked() {
            let mut query = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
            if let Ok((mut transform, mut pan_orbit)) = query.single_mut(world) {
                *pan_orbit = PanOrbitCamera::default();
                let rotation = Quat::from_axis_angle(Vec3::Y, pan_orbit.yaw)
                    * Quat::from_axis_angle(Vec3::X, pan_orbit.pitch);
                transform.rotation = rotation;
                transform.translation =
                    pan_orbit.focus + rotation * Vec3::new(0.0, 0.0, pan_orbit.radius);
            }
        }
    });

    // 2. 3D Orientation Indicator on bottom-left of the viewport
    draw_orientation_triad(ui, world);
}

fn draw_orientation_triad(ui: &mut egui::Ui, world: &mut World) {
    let mut query = world.query_filtered::<&Transform, With<PanOrbitCamera>>();
    let Ok(transform) = query.single(world) else {
        return;
    };

    let cam_rotation = transform.rotation;
    let inv_rotation = cam_rotation.inverse();

    let clip_rect = ui.clip_rect();
    let center = clip_rect.left_bottom() + egui::vec2(48.0, -48.0);
    let radius = 28.0_f32;

    let painter = ui.painter();

    // Semi-transparent backdrop disk
    painter.circle_filled(
        center,
        38.0_f32,
        egui::Color32::from_black_alpha(110),
    );
    painter.circle_stroke(
        center,
        38.0_f32,
        egui::Stroke::new(1.0_f32, egui::Color32::from_white_alpha(35)),
    );

    // Axes definitions: (Name, World vector, Color)
    let axes = [
        ("X", Vec3::X, egui::Color32::from_rgb(235, 75, 75)),
        ("Y", Vec3::Y, egui::Color32::from_rgb(70, 205, 95)),
        ("Z", Vec3::Z, egui::Color32::from_rgb(75, 145, 250)),
    ];

    // Project each axis into camera space
    struct ProjectedAxis {
        name: &'static str,
        end_pos: egui::Pos2,
        label_pos: egui::Pos2,
        depth: f32,
        color: egui::Color32,
    }

    let mut projected: Vec<ProjectedAxis> = axes
        .iter()
        .map(|&(name, world_dir, color)| {
            let v_cam = inv_rotation * world_dir;
            // Screen mapping: +X is right, +Y is up (so -Y in egui coords)
            let dir_2d = egui::vec2(v_cam.x, -v_cam.y);
            let end_pos = center + dir_2d * radius;
            let dir_norm = if dir_2d.length() > 0.001 {
                dir_2d.normalized()
            } else {
                egui::vec2(0.0, -1.0)
            };
            let label_pos = end_pos + dir_norm * 9.0;
            ProjectedAxis {
                name,
                end_pos,
                label_pos,
                depth: v_cam.z,
                color,
            }
        })
        .collect();

    // Sort by depth (further away rendered first)
    projected.sort_by(|a, b| a.depth.partial_cmp(&b.depth).unwrap_or(std::cmp::Ordering::Equal));

    // Center anchor
    painter.circle_filled(center, 2.5_f32, egui::Color32::from_gray(180));

    // Draw lines, end nodes, and text labels
    for axis in projected {
        // Axis line
        painter.line_segment(
            [center, axis.end_pos],
            egui::Stroke::new(2.5_f32, axis.color),
        );

        // End circle
        painter.circle_filled(axis.end_pos, 4.0_f32, axis.color);

        // Axis label
        painter.text(
            axis.label_pos,
            egui::Align2::CENTER_CENTER,
            axis.name,
            egui::FontId::proportional(11.0),
            egui::Color32::WHITE,
        );
    }
}
