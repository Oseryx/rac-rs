//! Dockable Joint Jogger, Z-up Tool Center Point readout, and Interactive Pure-Rust TRAC-IK panel.

use bevy::prelude::*;

use crate::ik::{IkTargetState, IkTelemetry, metrics::TracIkSolveType};
use crate::kinematics::{RobotState, dh::JointType};

pub fn show(ui: &mut egui::Ui, world: &mut World) {
    egui::Frame::central_panel(ui.style()).show(ui, |ui| {
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let mut snap_target_to_tcp = false;

                // 1. Joint Jogger & TCP Readout
                if let Some(mut robot) = world.get_resource_mut::<RobotState>() {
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
                            snap_target_to_tcp = true;
                        }
                        if ui
                            .button("Zero All (q = 0)")
                            .on_hover_text("Set every joint variable q_i to 0 (clamped to limits)")
                            .clicked()
                        {
                            let zeros = vec![0.0; robot.chain.dof()];
                            robot.joint_positions = robot.chain.clamp_joints(&zeros);
                            robot.refresh_kinematics();
                            snap_target_to_tcp = true;
                        }
                    });

                    ui.separator();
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
                                    [88.0, 18.0],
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

                    ui.add_space(6.0);
                    ui.separator();

                    // 2. Live Tool Center Point (End-Effector Tip) Z-up Readout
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
                    ui.add_space(3.0);

                    let tcp = robot.tcp_pose;
                    egui::Grid::new("tcp_readout_grid")
                        .striped(true)
                        .num_columns(3)
                        .spacing([12.0, 3.0])
                        .show(ui, |ui| {
                            let axis_colors = [
                                ("X", egui::Color32::from_rgb(235, 85, 85), "A (Roll)"),
                                ("Y", egui::Color32::from_rgb(80, 210, 105), "B (Pitch)"),
                                ("Z", egui::Color32::from_rgb(85, 155, 250), "C (Yaw)"),
                            ];

                            for (i, (pos_axis, col, rot_axis)) in axis_colors.into_iter().enumerate()
                            {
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
                }

                // Manual End-Effector Gripper Control (`HOPEN 1` / `HCLOSE 1`)
                if let Some(mut grip) = world.get_resource_mut::<crate::melfa::GripperState>() {
                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        let is_open = grip.is_open(1);
                        ui.label(egui::RichText::new("Gripper (Hand 1):").strong());
                        if ui
                            .selectable_label(is_open, "Open (HOPEN 1)")
                            .clicked()
                        {
                            grip.set_open(1, true);
                        }
                        if ui
                            .selectable_label(!is_open, "Close (HCLOSE 1)")
                            .clicked()
                        {
                            grip.set_open(1, false);
                        }
                    });
                }

                ui.add_space(8.0);
                ui.separator();

                // 3. Pure-Rust TRAC-IK Interactive Target Controls
                show_trac_ik_controls(ui, world, snap_target_to_tcp);
            });
    });
}

fn show_trac_ik_controls(ui: &mut egui::Ui, world: &mut World, force_snap_to_tcp: bool) {
    let mut trigger_solve = false;
    let mut trigger_snap = force_snap_to_tcp;
    let mut numeric_target_edited = false;

    ui.label(egui::RichText::new("Inverse Kinematics (Pure-Rust TRAC-IK)").strong());
    ui.add_space(3.0);

    if let Some(mut ik) = world.get_resource_mut::<IkTargetState>() {
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut ik.show_target_gizmo, "3D Target Gizmo")
                .on_hover_text("Show interactive 6-DOF gizmo in viewport (G: Translate, R: Rotate, Esc: Both)");
            ui.checkbox(&mut ik.live_follow_gizmo, "Live Solve on Drag")
                .on_hover_text("Continuously solve TRAC-IK while dragging the 3D target or numeric fields");
        });

        ui.horizontal_wrapped(|ui| {
            let solve_btn = egui::Button::new(
                egui::RichText::new("Solve IK")
                    .color(egui::Color32::from_rgb(75, 220, 130))
                    .strong(),
            );
            if ui
                .add(solve_btn)
                .on_hover_text("Run concurrent KDL-RR + Nonlinear Box Optimizer toward target pose")
                .clicked()
            {
                trigger_solve = true;
            }

            if ui
                .button("Sync Target <- Current Pose")
                .on_hover_text("Snap the 3D IK target gizmo onto the current Tool Center Point frame")
                .clicked()
            {
                trigger_snap = true;
            }
        });

        ui.horizontal_wrapped(|ui| {
            ui.label("Mode:");
            egui::ComboBox::from_id_salt("ik_panel_solve_type")
                .width(175.0)
                .selected_text(ik.solve_type.label())
                .show_ui(ui, |ui| {
                    for mode in TracIkSolveType::ALL {
                        ui.selectable_value(&mut ik.solve_type, mode, mode.label());
                    }
                });

            ui.label("Budget:");
            ui.add(
                egui::DragValue::new(&mut ik.timeout_ms)
                    .range(0.5..=50.0)
                    .speed(0.5)
                    .max_decimals(1)
                    .suffix(" ms"),
            );
        });

        ui.add_space(4.0);
        egui::Grid::new("ik_target_pose_grid")
            .num_columns(2)
            .spacing([10.0, 4.0])
            .show(ui, |ui| {
                for (i, (pos_label, rot_label)) in
                    [("X:", "A (Roll):"), ("Y:", "B (Pitch):"), ("Z:", "C (Yaw):")]
                        .into_iter()
                        .enumerate()
                {
                    numeric_target_edited |= ui
                        .add(
                            egui::DragValue::new(&mut ik.target_pose.xyz_mm[i])
                                .prefix(pos_label)
                                .suffix(" mm")
                                .speed(2.0)
                                .max_decimals(2),
                        )
                        .changed();

                    numeric_target_edited |= ui
                        .add(
                            egui::DragValue::new(&mut ik.target_pose.abc_deg[i])
                                .prefix(rot_label)
                                .suffix("°")
                                .speed(1.0)
                                .max_decimals(2),
                        )
                        .changed();
                    ui.end_row();
                }
            });

        ui.add_space(4.0);
        match &ik.telemetry {
            IkTelemetry::Idle => {
                ui.label(
                    egui::RichText::new(
                        "Tip: Drag the 3D gizmo (G: Move, R: Rotate, Esc: Both) or edit coordinates.",
                    )
                    .small()
                    .color(egui::Color32::from_gray(145)),
                );
            }
            IkTelemetry::Solved {
                elapsed_us,
                winner,
                candidate_count,
                max_pose_error,
                mode,
            } => {
                ui.label(
                    egui::RichText::new(format!(
                        "Solved in {elapsed_us} µs via {} ({candidate_count} cand • {mode:?} • err {max_pose_error:.1e})",
                        winner.label()
                    ))
                    .small()
                    .color(egui::Color32::from_rgb(85, 220, 130)),
                );
            }
            IkTelemetry::Unreachable { elapsed_us } => {
                ui.label(
                    egui::RichText::new(format!(
                        "Unreachable: Target exceeds reach or joint limits (searched {elapsed_us} µs)"
                    ))
                    .small()
                    .color(egui::Color32::from_rgb(245, 95, 95)),
                );
            }
        }
    }

    if trigger_snap {
        world.resource_scope::<IkTargetState, _>(|world, mut ik| {
            if let Some(robot) = world.get_resource::<RobotState>() {
                ik.snap_to_current_tcp(robot);
            }
        });
    } else if trigger_solve || numeric_target_edited {
        world.resource_scope::<IkTargetState, _>(|world, mut ik| {
            if trigger_solve || ik.live_follow_gizmo {
                let cap = if trigger_solve { None } else { Some(3.5) };
                if let Some(mut robot) = world.get_resource_mut::<RobotState>() {
                    ik.solve_and_apply(&mut robot, cap);
                }
            }
        });
    }
}
