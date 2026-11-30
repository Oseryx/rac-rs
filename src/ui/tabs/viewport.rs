use bevy::prelude::*;

use crate::kinematics::RobotState;
use crate::scene::GridSettings;
use crate::scene::camera::PanOrbitCamera;
use crate::scene::visuals::SceneViewSettings;

pub fn show(ui: &mut egui::Ui, world: &mut World) {
    // 1. Top viewport overlay toolbar (Z-up plane presets & visual toggles)
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(4.0, 2.0);

        if let Some(mut grid) = world.get_resource_mut::<GridSettings>() {
            ui.toggle_value(&mut grid.show_grid, "Grid");
        }
        if let Some(mut view) = world.get_resource_mut::<SceneViewSettings>() {
            ui.toggle_value(&mut view.show_joint_axes, "Axes");
            ui.toggle_value(&mut view.show_skeleton, "Skeleton");
        }

        ui.separator();

        // Top View (looking down -Z_rob onto the Robotics XY horizontal plane)
        if ui
            .button("Top (XY)")
            .on_hover_text("Look down Robotics +Z onto the XY ground plane")
            .clicked()
        {
            set_camera_angles(world, 0.0, -std::f32::consts::FRAC_PI_2 + 0.001);
        }

        // Front View (looking from -Y_rob onto the Robotics XZ vertical plane)
        if ui
            .button("Front (XZ)")
            .on_hover_text("Look onto the Robotics XZ vertical plane")
            .clicked()
        {
            set_camera_angles(world, 0.0, 0.0);
        }

        // Side View (looking from +X_rob onto the Robotics YZ vertical plane)
        if ui
            .button("Side (YZ)")
            .on_hover_text("Look along Robotics +X onto the YZ vertical plane")
            .clicked()
        {
            set_camera_angles(world, std::f32::consts::FRAC_PI_2, 0.0);
        }

        if ui.button("3D Iso").clicked() {
            set_camera_angles(world, 0.65, -0.35);
        }

        ui.separator();

        if ui
            .button("Frame Robot")
            .on_hover_text("Center and fit camera around the active manipulator")
            .clicked()
        {
            let (focus_h, radius) = world
                .get_resource::<RobotState>()
                .and_then(|r| r.active_preset)
                .map(|p| p.camera_framing())
                .unwrap_or((0.45, 1.8));
            let mut query = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
            if let Ok((mut transform, mut pan_orbit)) = query.single_mut(world) {
                pan_orbit.yaw = 0.65;
                pan_orbit.pitch = -0.35;
                pan_orbit.frame(focus_h, radius, &mut transform);
            }
        }
    });

    // 2. Z-up 3D Orientation Indicator on bottom-left of the viewport
    draw_zup_orientation_triad(ui, world);
}

fn set_camera_angles(world: &mut World, yaw: f32, pitch: f32) {
    let mut query = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
    if let Ok((mut transform, mut pan_orbit)) = query.single_mut(world) {
        pan_orbit.yaw = yaw;
        pan_orbit.pitch = pitch;
        pan_orbit.apply_to_transform(&mut transform);
    }
}

fn draw_zup_orientation_triad(ui: &mut egui::Ui, world: &mut World) {
    let mut query = world.query_filtered::<&Transform, With<PanOrbitCamera>>();
    let Ok(transform) = query.single(world) else {
        return;
    };

    let inv_rotation = transform.rotation.inverse();
    let clip_rect = ui.clip_rect();
    let center = clip_rect.left_bottom() + egui::vec2(48.0, -48.0);
    let radius = 28.0_f32;

    let painter = ui.painter();

    painter.circle_filled(center, 38.0_f32, egui::Color32::from_black_alpha(120));
    painter.circle_stroke(
        center,
        38.0_f32,
        egui::Stroke::new(1.0_f32, egui::Color32::from_white_alpha(35)),
    );

    // Robotics Z-up world directions under RobotBase R_x(-90°):
    // +X_rob -> +Bevy X (Red), +Y_rob -> -Bevy Z (Green), +Z_rob -> +Bevy Y (Blue, Up)
    let axes = [
        ("X", Vec3::X, egui::Color32::from_rgb(235, 75, 75)),
        ("Y", Vec3::NEG_Z, egui::Color32::from_rgb(70, 205, 95)),
        ("Z", Vec3::Y, egui::Color32::from_rgb(75, 145, 250)),
    ];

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

    projected.sort_by(|a, b| {
        a.depth
            .partial_cmp(&b.depth)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    painter.circle_filled(center, 2.5_f32, egui::Color32::from_gray(180));

    for axis in projected {
        painter.line_segment(
            [center, axis.end_pos],
            egui::Stroke::new(2.5_f32, axis.color),
        );
        painter.circle_filled(axis.end_pos, 4.0_f32, axis.color);
        painter.text(
            axis.label_pos,
            egui::Align2::CENTER_CENTER,
            axis.name,
            egui::FontId::proportional(11.0),
            egui::Color32::WHITE,
        );
    }
}
