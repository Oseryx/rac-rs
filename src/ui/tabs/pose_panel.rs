//! Dockable MELFA Pose Registers (`P1..Pn`) spreadsheet and "Teach Current Pose" panel.

use bevy::prelude::*;

use crate::kinematics::{RobotState, dh::CartesianPose};
use crate::melfa::{GripperState, PoseRegisters, ast::canonical_pose_var, runner::MelfaRunner};

pub fn show(ui: &mut egui::Ui, world: &mut World) {
    egui::Frame::central_panel(ui.style()).show(ui, |ui| {
        let current_tcp = world
            .get_resource::<RobotState>()
            .map(|r| r.tcp_pose)
            .unwrap_or(CartesianPose {
                xyz_mm: [0.0; 3],
                abc_deg: [0.0; 3],
            });

        let mut reseed_from_workspace = false;
        let mut pending_snippet: Option<String> = None;

        // Top toolbar: Add Pose, Re-seed P1..P4, and Gripper Hand 1 quick control
        ui.horizontal_wrapped(|ui| {
            if let Some(mut poses) = world.get_resource_mut::<PoseRegisters>()
                && ui
                    .button("+ New Pose (Teach P_CURR)")
                    .on_hover_text("Create the next Pn register initialized to the current Tool Center Point pose")
                    .clicked()
            {
                let next_name = poses.next_available_name();
                poses.poses.insert(next_name, current_tcp);
            }

            if ui
                .button("Seed P1..P4")
                .on_hover_text("Populate P1..P4 with reachable workspace poses around the active robot's home posture")
                .clicked()
            {
                reseed_from_workspace = true;
            }

            ui.separator();

            if let Some(mut grip) = world.get_resource_mut::<GripperState>() {
                let is_open = grip.is_open(1);
                ui.label("Hand 1:");
                if ui
                    .selectable_label(is_open, "OPEN")
                    .on_hover_text("HOPEN 1")
                    .clicked()
                {
                    grip.set_open(1, true);
                }
                if ui
                    .selectable_label(!is_open, "CLOSED")
                    .on_hover_text("HCLOSE 1")
                    .clicked()
                {
                    grip.set_open(1, false);
                }
            }
        });

        if reseed_from_workspace {
            let seeded = world
                .get_resource::<RobotState>()
                .map(PoseRegisters::from_preset_robot);
            if let Some(new_poses) = seeded
                && let Some(mut reg) = world.get_resource_mut::<PoseRegisters>()
            {
                for (k, v) in new_poses.poses {
                    reg.poses.insert(k, v);
                }
            }
        }

        ui.separator();
        ui.label(
            egui::RichText::new(
                "Z-Up Base Coordinates: Position (X, Y, Z) in mm • Orientation (A=Roll, B=Pitch, C=Yaw) in deg",
            )
            .small()
            .color(egui::Color32::from_gray(150)),
        );
        ui.add_space(4.0);

        egui::ScrollArea::both()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let Some(mut poses) = world.get_resource_mut::<PoseRegisters>() else {
                    ui.label("PoseRegisters resource unavailable.");
                    return;
                };

                if poses.poses.is_empty() {
                    ui.label(
                        egui::RichText::new(
                            "No pose registers defined. Click '+ New Pose (Teach P_CURR)' or 'Seed P1..P4' above.",
                        )
                        .color(egui::Color32::from_gray(155)),
                    );
                    return;
                }

                let keys: Vec<String> = poses.poses.keys().cloned().collect();
                let mut delete_key: Option<String> = None;
                let mut teach_key: Option<String> = None;

                egui::Grid::new("melfa_pose_registers_grid")
                    .striped(true)
                    .num_columns(8)
                    .spacing([6.0, 5.0])
                    .show(ui, |ui| {
                        for header in [
                            "Reg",
                            "X (mm)",
                            "Y (mm)",
                            "Z (mm)",
                            "A (°)",
                            "B (°)",
                            "C (°)",
                            "Actions",
                        ] {
                            ui.label(egui::RichText::new(header).strong().small());
                        }
                        ui.end_row();

                        for key in &keys {
                            let Some(pose) = poses.poses.get_mut(key) else {
                                continue;
                            };

                            ui.label(
                                egui::RichText::new(canonical_pose_var(key))
                                    .monospace()
                                    .strong()
                                    .color(egui::Color32::from_rgb(245, 195, 95)),
                            );

                            for axis in 0..3 {
                                ui.add(
                                    egui::DragValue::new(&mut pose.xyz_mm[axis])
                                        .speed(1.5)
                                        .max_decimals(2),
                                );
                            }
                            for axis in 0..3 {
                                ui.add(
                                    egui::DragValue::new(&mut pose.abc_deg[axis])
                                        .speed(1.0)
                                        .max_decimals(2),
                                );
                            }

                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                if ui
                                    .small_button("Teach")
                                    .on_hover_text("Overwrite register with current robot TCP pose (P_CURR)")
                                    .clicked()
                                {
                                    teach_key = Some(key.clone());
                                }
                                if ui
                                    .small_button("MOV")
                                    .on_hover_text("Joint-interpolated point-to-point motion to this pose")
                                    .clicked()
                                {
                                    pending_snippet = Some(format!("SERVO ON\nMOV {key}\nEND"));
                                }
                                if ui
                                    .small_button("MVS")
                                    .on_hover_text("Straight-line Cartesian motion to this pose")
                                    .clicked()
                                {
                                    pending_snippet = Some(format!("SERVO ON\nMVS {key}\nEND"));
                                }
                                if ui
                                    .small_button("Copy")
                                    .on_hover_text("Copy MELFA assignment line to clipboard")
                                    .clicked()
                                {
                                    ui.ctx().copy_text(format_pose_assignment(key, pose));
                                }
                                if crate::ui::icons::action_icon_button(
                                    ui,
                                    crate::ui::icons::ActionIcon::Delete,
                                    true,
                                    "Delete pose register",
                                )
                                .clicked()
                                {
                                    delete_key = Some(key.clone());
                                }
                            });
                            ui.end_row();
                        }
                    });

                if let Some(k) = teach_key {
                    poses.poses.insert(k, current_tcp);
                }
                if let Some(k) = delete_key {
                    poses.poses.remove(&k);
                }
            });

        if let Some(snippet) = pending_snippet
            && let Some(mut runner) = world.get_resource_mut::<MelfaRunner>()
        {
            runner.run_immediate_snippet(&snippet);
        }
    });
}

fn format_pose_assignment(name: &str, p: &CartesianPose) -> String {
    format!(
        "{name} = ({:.2}, {:.2}, {:.2}, {:.2}, {:.2}, {:.2})",
        p.xyz_mm[0], p.xyz_mm[1], p.xyz_mm[2], p.abc_deg[0], p.abc_deg[1], p.abc_deg[2]
    )
}
