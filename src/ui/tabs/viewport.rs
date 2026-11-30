//! 3D Perspective Viewport overlay toolbar and interactive Z-up orientation gizmo.

use bevy::prelude::*;

use crate::kinematics::RobotState;
use crate::scene::GridSettings;
use crate::scene::camera::{PanOrbitCamera, ZUpAxisView};
use crate::scene::visuals::SceneViewSettings;

/// Renders the viewport overlay controls and returns `true` when the pointer is over the
/// unobstructed 3D canvas (outside the top toolbar, orientation gizmo, and popup menus).
pub fn show(ui: &mut egui::Ui, world: &mut World) -> bool {
    let full_rect = ui.clip_rect();

    // 1. Top viewport overlay toolbar (Z-up plane presets & visual toggles)
    let toolbar_resp = ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(4.0, 2.0);

        if let Some(mut grid) = world.get_resource_mut::<GridSettings>() {
            ui.toggle_value(&mut grid.show_grid, "Grid");
        }
        if let Some(mut view) = world.get_resource_mut::<SceneViewSettings>() {
            ui.toggle_value(&mut view.show_joint_axes, "Axes");
            ui.toggle_value(&mut view.show_skeleton, "Skeleton");
            ui.toggle_value(&mut view.show_cad_meshes, "CAD");
        }
        if let Some(mut ik) = world.get_resource_mut::<crate::ik::IkTargetState>() {
            ui.toggle_value(&mut ik.show_target_gizmo, "Gizmo");
        }

        ui.separator();

        if ui
            .button("Top (XY)")
            .on_hover_text("Look down Robotics +Z onto the XY ground plane")
            .clicked()
        {
            snap_camera_axis(world, ZUpAxisView::PosZ);
        }

        if ui
            .button("Front (XZ)")
            .on_hover_text("Look onto the Robotics XZ vertical plane")
            .clicked()
        {
            snap_camera_axis(world, ZUpAxisView::NegY);
        }

        if ui
            .button("Side (YZ)")
            .on_hover_text("Look along Robotics +X onto the YZ vertical plane")
            .clicked()
        {
            snap_camera_axis(world, ZUpAxisView::PosX);
        }

        if ui.button("3D Iso").clicked() {
            set_camera_angles(world, 0.65, -0.38);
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
                pan_orbit.pitch = -0.38;
                pan_orbit.frame(focus_h, radius, &mut transform);
            }
        }
    });

    // 2. Interactive Z-up 3D Orientation Gizmo on bottom-left (click axis to snap, drag disk to orbit)
    let gizmo_captured = show_interactive_zup_triad(ui, world, full_rect);

    // 3. Determine whether the pointer sits over the unobstructed 3D canvas area
    let canvas_rect = egui::Rect::from_min_max(
        egui::pos2(full_rect.min.x, toolbar_resp.response.rect.max.y + 2.0),
        full_rect.max,
    );
    ui.rect_contains_pointer(canvas_rect) && !gizmo_captured
}

fn snap_camera_axis(world: &mut World, axis: ZUpAxisView) {
    let mut query = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
    if let Ok((mut transform, mut pan_orbit)) = query.single_mut(world) {
        pan_orbit.snap_to_axis(axis, &mut transform);
    }
}

fn set_camera_angles(world: &mut World, yaw: f32, pitch: f32) {
    let mut query = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
    if let Ok((mut transform, mut pan_orbit)) = query.single_mut(world) {
        pan_orbit.yaw = yaw;
        pan_orbit.pitch = pitch;
        pan_orbit.apply_to_transform(&mut transform);
    }
}

/// Draws the bottom-left Z-up orientation gizmo and handles axis-click snapping & drag-to-orbit.
/// Returns `true` if the pointer is hovering or actively interacting with the gizmo.
fn show_interactive_zup_triad(ui: &mut egui::Ui, world: &mut World, viewport_rect: egui::Rect) -> bool {
    let cam_rotation = {
        let mut query = world.query_filtered::<&Transform, With<PanOrbitCamera>>();
        let Ok(transform) = query.single(world) else {
            return false;
        };
        transform.rotation
    };

    let disk_radius = 42.0_f32;
    let arm_len = 30.0_f32;
    let center = viewport_rect.left_bottom() + egui::vec2(52.0, -52.0);
    let gizmo_rect = egui::Rect::from_center_size(center, egui::vec2(disk_radius * 2.0, disk_radius * 2.0));

    let resp = ui.interact(
        gizmo_rect,
        ui.make_persistent_id("zup_orientation_gizmo"),
        egui::Sense::click_and_drag(),
    );

    let inv_rotation = cam_rotation.inverse();

    // Robotics Z-up signed axes in Bevy world space:
    // +X_rob = +X_bevy, +Y_rob = -Z_bevy, +Z_rob = +Y_bevy (Up)
    let axes = [
        ("X", Vec3::X, egui::Color32::from_rgb(235, 75, 75), true, ZUpAxisView::PosX),
        ("-X", Vec3::NEG_X, egui::Color32::from_rgb(155, 60, 60), false, ZUpAxisView::NegX),
        ("Y", Vec3::NEG_Z, egui::Color32::from_rgb(70, 205, 95), true, ZUpAxisView::PosY),
        ("-Y", Vec3::Z, egui::Color32::from_rgb(50, 135, 68), false, ZUpAxisView::NegY),
        ("Z", Vec3::Y, egui::Color32::from_rgb(75, 145, 250), true, ZUpAxisView::PosZ),
        ("-Z", Vec3::NEG_Y, egui::Color32::from_rgb(55, 98, 165), false, ZUpAxisView::NegZ),
    ];

    struct ProjectedCap {
        label: &'static str,
        pos: egui::Pos2,
        depth: f32,
        color: egui::Color32,
        is_positive: bool,
        view: ZUpAxisView,
    }

    let mut caps: Vec<ProjectedCap> = axes
        .into_iter()
        .map(|(label, world_dir, color, is_positive, view)| {
            let v_cam = inv_rotation * world_dir;
            let dir_2d = egui::vec2(v_cam.x, -v_cam.y);
            ProjectedCap {
                label,
                pos: center + dir_2d * arm_len,
                depth: v_cam.z,
                color,
                is_positive,
                view,
            }
        })
        .collect();

    // Sort back-to-front (smaller camera-space Z is further away since camera looks along -Z)
    caps.sort_by(|a, b| {
        a.depth
            .partial_cmp(&b.depth)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let hover_pos = resp.hover_pos();
    // Pick topmost (last in sorted order) cap within hit radius
    let hovered_cap_idx = hover_pos.and_then(|hp| {
        caps.iter()
            .enumerate()
            .rev()
            .find(|(_, cap)| hp.distance(cap.pos) <= 9.5)
            .map(|(idx, _)| idx)
    });

    if resp.dragged() {
        let delta = resp.drag_delta();
        if delta != egui::Vec2::ZERO {
            let mut query = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
            if let Ok((mut transform, mut pan_orbit)) = query.single_mut(world) {
                pan_orbit.orbit_by_pixels(Vec2::new(delta.x, delta.y), 0.012, &mut transform);
            }
        }
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
    } else if let Some(idx) = hovered_cap_idx {
        let target_view = caps[idx].view;
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        if resp.clicked() {
            snap_camera_axis(world, target_view);
        }
        resp.clone().on_hover_text(target_view.tooltip());
    } else if resp.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
        resp.clone()
            .on_hover_text("Drag to orbit camera • Click an axis tip to snap view");
    }

    let bg_alpha = if resp.hovered() || resp.dragged() {
        155
    } else {
        115
    };
    let painter = ui.painter();
    painter.circle_filled(center, disk_radius, egui::Color32::from_black_alpha(bg_alpha));
    painter.circle_stroke(
        center,
        disk_radius,
        egui::Stroke::new(1.0_f32, egui::Color32::from_white_alpha(45)),
    );
    painter.circle_filled(center, 2.5_f32, egui::Color32::from_gray(190));

    for (idx, cap) in caps.iter().enumerate() {
        let is_hovered = hovered_cap_idx == Some(idx);

        if cap.is_positive {
            painter.line_segment([center, cap.pos], egui::Stroke::new(2.4_f32, cap.color));
        } else if is_hovered {
            painter.line_segment(
                [center, cap.pos],
                egui::Stroke::new(1.4_f32, cap.color.gamma_multiply(0.8)),
            );
        }

        let cap_r = if cap.is_positive { 7.5_f32 } else { 5.8_f32 };
        painter.circle_filled(cap.pos, cap_r, cap.color);
        if is_hovered {
            painter.circle_stroke(
                cap.pos,
                cap_r + 1.5_f32,
                egui::Stroke::new(1.5_f32, egui::Color32::WHITE),
            );
        }

        if cap.is_positive || is_hovered {
            painter.text(
                cap.pos,
                egui::Align2::CENTER_CENTER,
                cap.label,
                egui::FontId::proportional(if cap.is_positive { 10.5 } else { 9.0 }),
                egui::Color32::WHITE,
            );
        }
    }

    resp.hovered() || resp.dragged()
}
