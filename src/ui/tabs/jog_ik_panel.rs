//! Dockable Joint Jogger and live Z-up Tool Center Point (end-effector tip) readout panel.

use bevy::prelude::*;

use crate::kinematics::{RobotState, dh::JointType};

pub fn show(ui: &mut egui::Ui, world: &mut World) {
    egui::Frame::central_panel(ui.style()).show(ui, |ui| {
        let Some(mut robot) = world.get_resource_mut::<RobotState>() else {
            return;
        };

        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                // 1. Manipulator summary & quick reset buttons
                ui.horizontal_wrapped(|ui| {
                    ui.heading(&robot.chain.name);
                    ui.label(
                        egui::RichText::new(format!(
                            "({}-DOF • {})",
                            robot.chain.dof(),
                            robot.chain.convention.label()
                        ))
                        .color(egui::Color32::from_gray(160))
                        .small(),
                    );
                });

                ui.horizontal(|ui| {
                    if ui
                        .button("Home Pose")
                        .on_hover_text("Move all joints to the preset home configuration")
                        .clicked()
                    {
                        robot.reset_home();
                    }
                    if ui
                        .button("Zero All (q = 0)")
                        .on_hover_text("Set every joint variable q_i to 0 (clamped to limits)")
                        .clicked()
                    {
                        let zeros = vec![0.0; robot.chain.dof()];
                        robot.joint_positions = robot.chain.clamp_joints(&zeros);
                        robot.refresh_kinematics();
                    }
                });

                ui.separator();

                // 2. Per-Joint Jog Sliders
                ui.label(egui::RichText::new("Joint Jog Controls").strong());
                ui.add_space(4.0);

                if robot.chain.joints.is_empty() {
                    ui.label(
                        egui::RichText::new("No joints available to jog.")
                            .color(egui::Color32::from_gray(150)),
                    );
                } else {
                    let mut jogged = false;
                    let dof = robot.chain.dof();
                    if robot.joint_positions.len() < dof {
                        robot.joint_positions.resize(dof, 0.0);
                    }

                    for idx in 0..dof {
                        let joint = robot.chain.joints[idx].clone();
                        let q_ref = &mut robot.joint_positions[idx];

                        let span = (joint.q_max - joint.q_min).abs().max(1e-6);
                        let near_limit = (*q_ref - joint.q_min).abs() < 0.05 * span
                            || (joint.q_max - *q_ref).abs() < 0.05 * span;
                        let label_color = if near_limit {
                            egui::Color32::from_rgb(245, 180, 75)
                        } else {
                            ui.visuals().text_color()
                        };

                        ui.horizontal(|ui| {
                            ui.label(
                                egui::RichText::new(format!("J{}", idx + 1))
                                    .monospace()
                                    .strong()
                                    .color(label_color),
                            )
                            .on_hover_text(&joint.name);

                            ui.add_sized(
                                [92.0, 18.0],
                                egui::Label::new(
                                    egui::RichText::new(&joint.name).color(label_color),
                                )
                                .truncate(),
                            );

                            match joint.joint_type {
                                JointType::Revolute => {
                                    let mut deg = q_ref.to_degrees();
                                    let min_deg = joint.q_min.to_degrees();
                                    let max_deg = joint.q_max.to_degrees();
                                    let slider = egui::Slider::new(&mut deg, min_deg..=max_deg)
                                        .suffix("°")
                                        .fixed_decimals(1);
                                    if ui.add(slider).changed() {
                                        *q_ref = deg.to_radians();
                                        jogged = true;
                                    }
                                }
                                JointType::Prismatic => {
                                    let slider =
                                        egui::Slider::new(q_ref, joint.q_min..=joint.q_max)
                                            .suffix(" m")
                                            .fixed_decimals(3);
                                    if ui.add(slider).changed() {
                                        jogged = true;
                                    }
                                }
                            }

                            if ui
                                .small_button("0")
                                .on_hover_text("Reset joint to 0 (within limits)")
                                .clicked()
                            {
                                *q_ref = joint.clamp_q(0.0);
                                jogged = true;
                            }
                        });
                    }

                    if jogged {
                        robot.refresh_kinematics();
                    }
                }

                ui.add_space(8.0);
                ui.separator();

                // 3. Live Tool Center Point (End-Effector Tip) Z-up Readout
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new("Tool Center Point (Z-Up Base Frame)").strong(),
                    );
                    let tcp = robot.tcp_pose;
                    if ui
                        .small_button("Copy MELFA Pose")
                        .on_hover_text("Copy current pose as P1 = (X, Y, Z, A, B, C) literal")
                        .clicked()
                    {
                        let literal = format!(
                            "P1 = ({:.2}, {:.2}, {:.2}, {:.2}, {:.2}, {:.2})",
                            tcp.xyz_mm[0],
                            tcp.xyz_mm[1],
                            tcp.xyz_mm[2],
                            tcp.abc_deg[0],
                            tcp.abc_deg[1],
                            tcp.abc_deg[2],
                        );
                        ui.ctx().copy_text(literal);
                    }
                });
                ui.add_space(4.0);

                let tcp = robot.tcp_pose;
                egui::Grid::new("tcp_readout_grid")
                    .striped(true)
                    .num_columns(3)
                    .spacing([14.0, 4.0])
                    .show(ui, |ui| {
                        let axis_colors = [
                            ("X", egui::Color32::from_rgb(235, 85, 85), "A (Roll X)"),
                            ("Y", egui::Color32::from_rgb(80, 210, 105), "B (Pitch Y)"),
                            ("Z", egui::Color32::from_rgb(85, 155, 250), "C (Yaw Z)"),
                        ];

                        for (i, (pos_axis, col, rot_axis)) in axis_colors.into_iter().enumerate() {
                            ui.label(
                                egui::RichText::new(format!(
                                    "{pos_axis}: {:+8.2} mm",
                                    tcp.xyz_mm[i]
                                ))
                                .monospace()
                                .color(col),
                            );
                            ui.label(
                                egui::RichText::new(format!("({:+.4} m)", tcp.xyz_mm[i] * 1e-3))
                                    .monospace()
                                    .color(egui::Color32::from_gray(145)),
                            );
                            ui.label(
                                egui::RichText::new(format!(
                                    "{rot_axis}: {:+7.2}°",
                                    tcp.abc_deg[i]
                                ))
                                .monospace(),
                            );
                            ui.end_row();
                        }
                    });
            });
    });
}
