//! Dockable Denavit-Hartenberg spreadsheet editor supporting Standard & Modified DH
//! and dynamic row insertion, reordering, duplication, and deletion.

use bevy::prelude::*;

use crate::cad_loader::RobotCadState;
use crate::kinematics::{
    RobotState,
    dh::{DhConvention, JointType, TcpOffset},
};

#[derive(Clone, Copy)]
enum RowAction {
    MoveUp(usize),
    MoveDown(usize),
    Duplicate(usize),
    Remove(usize),
}

pub fn show(ui: &mut egui::Ui, world: &mut World) {
    egui::Frame::central_panel(ui.style()).show(ui, |ui| {
        let Some(mut robot) = world.get_resource_mut::<RobotState>() else {
            return;
        };

        let mut added_row = false;
        // 1. Header bar: Convention toggle + Add Joint + Home + TCP Flange Offset
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new("Convention:").strong());
            for conv in [DhConvention::Standard, DhConvention::Modified] {
                if ui
                    .selectable_label(robot.chain.convention == conv, conv.label())
                    .clicked()
                    && robot.chain.convention != conv
                {
                    robot.chain.convention = conv;
                    robot.active_preset = None;
                    robot.refresh_kinematics();
                }
            }

            ui.separator();

            if ui
                .button(
                    egui::RichText::new("+ Add Joint Row")
                        .color(egui::Color32::from_rgb(80, 215, 130))
                        .strong(),
                )
                .on_hover_text("Append a new joint/link row to the end of the manipulator chain")
                .clicked()
            {
                robot.add_joint_row();
                added_row = true;
            }

            if ui
                .button("Reset Home")
                .on_hover_text("Restore all joint coordinates to home pose")
                .clicked()
            {
                robot.reset_home();
            }
        });

        // Collapsible Tool Center Point (TCP) flange offset relative to final frame F_N
        egui::CollapsingHeader::new("Tool Center Point (TCP) Flange Offset (relative to final link)")
            .default_open(false)
            .show(ui, |ui| {
                show_tcp_offset_editor(ui, &mut robot);
            });

        ui.separator();

        if robot.chain.joints.is_empty() {
            ui.vertical_centered(|ui| {
                ui.add_space(20.0);
                ui.label(
                    egui::RichText::new(
                        "No joints defined. Click '+ Add Joint Row' or choose a manipulator preset above.",
                    )
                    .color(egui::Color32::from_gray(160)),
                );
            });
            return;
        }

        let (a_header, alpha_header) = match robot.chain.convention {
            DhConvention::Standard => ("a_i (m)", "α_i (deg)"),
            DhConvention::Modified => ("a_{i-1} (m)", "α_{i-1} (deg)"),
        };

        let mut pending_action: Option<RowAction> = None;
        let mut any_param_edited = false;
        let mut type_changed_to: Option<(usize, JointType)> = None;
        let dof = robot.chain.joints.len();

        // 2. Editable row-by-row DH table
        egui::ScrollArea::both()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                egui::Grid::new("dh_parameters_table")
                    .striped(true)
                    .spacing([10.0, 6.0])
                    .min_col_width(48.0)
                    .show(ui, |ui| {
                        ui.label(egui::RichText::new("#").strong());
                        ui.label(egui::RichText::new("Link Name").strong());
                        ui.label(egui::RichText::new("Type").strong());
                        ui.label(
                            egui::RichText::new("θ₀ (deg)")
                                .strong()
                                .color(egui::Color32::from_rgb(230, 195, 110)),
                        )
                        .on_hover_text("Home joint angle offset about Z");
                        ui.label(
                            egui::RichText::new("d₀ (m)")
                                .strong()
                                .color(egui::Color32::from_rgb(130, 205, 240)),
                        )
                        .on_hover_text("Home link offset along Z");
                        ui.label(egui::RichText::new(a_header).strong())
                            .on_hover_text("Link length along common normal X");
                        ui.label(egui::RichText::new(alpha_header).strong())
                            .on_hover_text("Link twist angle about common normal X");
                        ui.label(egui::RichText::new("Min").strong());
                        ui.label(egui::RichText::new("Max").strong());
                        ui.label(egui::RichText::new("Actions").strong());
                        ui.end_row();

                        for idx in 0..dof {
                            let q_curr = robot.joint_positions.get(idx).copied().unwrap_or(0.0);
                            let joint = &mut robot.chain.joints[idx];

                            ui.label(
                                egui::RichText::new(format!("J{}", idx + 1))
                                    .monospace()
                                    .strong(),
                            );

                            let name_resp = ui.add(
                                egui::TextEdit::singleline(&mut joint.name).desired_width(115.0),
                            );
                            any_param_edited |= name_resp.changed();

                            let mut selected_type = joint.joint_type;
                            egui::ComboBox::from_id_salt(("dh_joint_type", idx))
                                .width(86.0)
                                .selected_text(selected_type.short_label())
                                .show_ui(ui, |ui| {
                                    ui.selectable_value(
                                        &mut selected_type,
                                        JointType::Revolute,
                                        "Revolute",
                                    );
                                    ui.selectable_value(
                                        &mut selected_type,
                                        JointType::Prismatic,
                                        "Prismatic",
                                    );
                                });
                            if selected_type != joint.joint_type {
                                type_changed_to = Some((idx, selected_type));
                            }

                            let mut theta_deg = joint.theta_offset_rad.to_degrees();
                            let theta_resp = ui.add(
                                egui::DragValue::new(&mut theta_deg)
                                    .speed(0.5)
                                    .max_decimals(2)
                                    .suffix("°"),
                            );
                            if joint.joint_type == JointType::Revolute {
                                let active_deg = (joint.theta_offset_rad + q_curr).to_degrees();
                                theta_resp.clone().on_hover_text(format!(
                                    "Active θ = {active_deg:+.2}° (offset + q)"
                                ));
                            }
                            if theta_resp.changed() {
                                joint.theta_offset_rad = theta_deg.to_radians();
                                any_param_edited = true;
                            }

                            let d_resp = ui.add(
                                egui::DragValue::new(&mut joint.d_offset_m)
                                    .speed(0.005)
                                    .max_decimals(4)
                                    .suffix(" m"),
                            );
                            if joint.joint_type == JointType::Prismatic {
                                let active_m = joint.d_offset_m + q_curr;
                                d_resp.clone().on_hover_text(format!(
                                    "Active d = {active_m:+.4} m (offset + q)"
                                ));
                            }
                            any_param_edited |= d_resp.changed();

                            let a_resp = ui.add(
                                egui::DragValue::new(&mut joint.a_m)
                                    .speed(0.005)
                                    .max_decimals(4)
                                    .suffix(" m"),
                            );
                            any_param_edited |= a_resp.changed();

                            let mut alpha_deg = joint.alpha_rad.to_degrees();
                            let alpha_resp = ui.add(
                                egui::DragValue::new(&mut alpha_deg)
                                    .speed(1.0)
                                    .max_decimals(2)
                                    .suffix("°"),
                            );
                            if alpha_resp.changed() {
                                joint.alpha_rad = alpha_deg.to_radians();
                                any_param_edited = true;
                            }

                            match joint.joint_type {
                                JointType::Revolute => {
                                    let mut min_deg = joint.q_min.to_degrees();
                                    let mut max_deg = joint.q_max.to_degrees();
                                    let r_min = ui.add(
                                        egui::DragValue::new(&mut min_deg)
                                            .speed(1.0)
                                            .max_decimals(1)
                                            .suffix("°"),
                                    );
                                    let r_max = ui.add(
                                        egui::DragValue::new(&mut max_deg)
                                            .speed(1.0)
                                            .max_decimals(1)
                                            .suffix("°"),
                                    );
                                    if r_min.changed() || r_max.changed() {
                                        if min_deg > max_deg {
                                            std::mem::swap(&mut min_deg, &mut max_deg);
                                        }
                                        joint.q_min = min_deg.to_radians();
                                        joint.q_max = max_deg.to_radians();
                                        any_param_edited = true;
                                    }
                                }
                                JointType::Prismatic => {
                                    let mut min_m = joint.q_min;
                                    let mut max_m = joint.q_max;
                                    let r_min = ui.add(
                                        egui::DragValue::new(&mut min_m)
                                            .speed(0.005)
                                            .max_decimals(3)
                                            .suffix(" m"),
                                    );
                                    let r_max = ui.add(
                                        egui::DragValue::new(&mut max_m)
                                            .speed(0.005)
                                            .max_decimals(3)
                                            .suffix(" m"),
                                    );
                                    if r_min.changed() || r_max.changed() {
                                        if min_m > max_m {
                                            std::mem::swap(&mut min_m, &mut max_m);
                                        }
                                        joint.q_min = min_m;
                                        joint.q_max = max_m;
                                        any_param_edited = true;
                                    }
                                }
                            }

                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 3.0;
                                if ui
                                    .add_enabled(idx > 0, egui::Button::new("↑").small())
                                    .on_hover_text("Move joint up")
                                    .clicked()
                                {
                                    pending_action = Some(RowAction::MoveUp(idx));
                                }
                                if ui
                                    .add_enabled(idx + 1 < dof, egui::Button::new("↓").small())
                                    .on_hover_text("Move joint down")
                                    .clicked()
                                {
                                    pending_action = Some(RowAction::MoveDown(idx));
                                }
                                if ui
                                    .add(egui::Button::new("⧉").small())
                                    .on_hover_text("Duplicate joint row")
                                    .clicked()
                                {
                                    pending_action = Some(RowAction::Duplicate(idx));
                                }
                                if ui
                                    .add(
                                        egui::Button::new(
                                            egui::RichText::new("✕")
                                                .color(egui::Color32::from_rgb(235, 95, 95)),
                                        )
                                        .small(),
                                    )
                                    .on_hover_text("Delete joint row")
                                    .clicked()
                                {
                                    pending_action = Some(RowAction::Remove(idx));
                                }
                            });

                            ui.end_row();
                        }
                    });
            });

        if let Some((idx, new_type)) = type_changed_to {
            let new_q = robot.chain.joints[idx].switch_joint_type(new_type);
            if let Some(slot) = robot.joint_positions.get_mut(idx) {
                *slot = new_q;
            }
            robot.active_preset = None;
            robot.structure_generation = robot.structure_generation.wrapping_add(1);
            robot.refresh_kinematics();
        } else if let Some(action) = pending_action {
            match action {
                RowAction::MoveUp(idx) => robot.move_joint_row(idx, idx - 1),
                RowAction::MoveDown(idx) => robot.move_joint_row(idx, idx + 1),
                RowAction::Duplicate(idx) => robot.duplicate_joint_row(idx),
                RowAction::Remove(idx) => robot.remove_joint_row(idx),
            }
        } else if any_param_edited {
            robot.active_preset = None;
            robot.refresh_kinematics();
        }
        let new_dof = robot.chain.dof();
        let _ = robot;

        // Keep per-link CAD slots synchronized with structural DH row edits.
        if (added_row || pending_action.is_some())
            && let Some(mut cad) = world.get_resource_mut::<RobotCadState>()
        {
            if added_row {
                cad.ensure_link_count(new_dof);
            }
            if let Some(action) = pending_action {
                match action {
                    RowAction::MoveUp(idx) => cad.swap_joint_slots(idx, idx - 1),
                    RowAction::MoveDown(idx) => cad.swap_joint_slots(idx, idx + 1),
                    RowAction::Duplicate(idx) => cad.insert_joint_slot(idx + 1),
                    RowAction::Remove(idx) => cad.remove_joint_slot(idx),
                }
            }
        }
    });
}

fn show_tcp_offset_editor(ui: &mut egui::Ui, robot: &mut RobotState) {
    let mut edited = false;
    let tcp = &mut robot.chain.tcp_offset;

    ui.horizontal_wrapped(|ui| {
        ui.label("Pos:");
        for (i, label) in ["X", "Y", "Z"].into_iter().enumerate() {
            edited |= ui
                .add(
                    egui::DragValue::new(&mut tcp.xyz_m[i])
                        .prefix(format!("{label}: "))
                        .suffix(" m")
                        .speed(0.002)
                        .max_decimals(4),
                )
                .changed();
        }

        ui.separator();
        ui.label("Rot:");
        for (i, label) in ["Roll", "Pitch", "Yaw"].into_iter().enumerate() {
            let mut deg = tcp.rpy_rad[i].to_degrees();
            if ui
                .add(
                    egui::DragValue::new(&mut deg)
                        .prefix(format!("{label}: "))
                        .suffix("°")
                        .speed(0.5)
                        .max_decimals(2),
                )
                .changed()
            {
                tcp.rpy_rad[i] = deg.to_radians();
                edited = true;
            }
        }

        if ui.small_button("Zero TCP").clicked() {
            *tcp = TcpOffset::default();
            edited = true;
        }
    });

    if edited {
        robot.refresh_kinematics();
    }
}
