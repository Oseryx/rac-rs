//! Dockable CAD Link Meshes panel for uploading `.stl` / `.glb` link geometry via
//! `rfd::AsyncFileDialog` and calibrating local `(X, Y, Z, Roll, Pitch, Yaw, Scale)` offsets.

use bevy::prelude::*;

use crate::cad_loader::{CadCalibration, PendingCadDialogTasks, RobotCadState};
use crate::kinematics::RobotState;
use crate::scene::visuals::SceneViewSettings;

pub fn show(ui: &mut egui::Ui, world: &mut World) {
    egui::Frame::central_panel(ui.style()).show(ui, |ui| {
        let dof_and_names: Vec<(usize, String)> = {
            let Some(robot) = world.get_resource::<RobotState>() else {
                return;
            };
            let mut list = Vec::with_capacity(robot.chain.dof() + 1);
            list.push((0, "Base (F0)".to_string()));
            for (i, j) in robot.chain.joints.iter().enumerate() {
                list.push((i + 1, format!("J{} {}", i + 1, j.name)));
            }
            list
        };
        let dof = dof_and_names.len().saturating_sub(1);

        // 1. Header controls: global visibility toggles & batch helpers
        ui.horizontal_wrapped(|ui| {
            if let Some(mut view) = world.get_resource_mut::<SceneViewSettings>() {
                ui.checkbox(&mut view.show_cad_meshes, "Show CAD Meshes");
                ui.checkbox(&mut view.show_skeleton, "Show Procedural Skeleton")
                    .on_hover_text("Hide procedural cylinders to inspect pure CAD link geometry");
                ui.checkbox(&mut view.show_joint_axes, "Show Joint RGB Axes");
            }

            ui.separator();

            if ui
                .button("Scale All -> mm (0.001x)")
                .on_hover_text("Set unit scale to 0.001 on every link (for millimeter STL exports)")
                .clicked()
                && let Some(mut cad) = world.get_resource_mut::<RobotCadState>()
            {
                for slot in &mut cad.slots {
                    slot.calibration.scale = 0.001;
                }
            }

            if ui
                .button("Scale All -> m (1.0x)")
                .on_hover_text("Set unit scale to 1.0 on every link (for meter CAD exports)")
                .clicked()
                && let Some(mut cad) = world.get_resource_mut::<RobotCadState>()
            {
                for slot in &mut cad.slots {
                    slot.calibration.scale = 1.0;
                }
            }

            if ui
                .button("Clear All Meshes")
                .on_hover_text("Detach uploaded CAD meshes from all links")
                .clicked()
                && let Some(mut cad) = world.get_resource_mut::<RobotCadState>()
            {
                for idx in 0..=dof {
                    cad.clear_slot(idx);
                }
            }
        });

        ui.separator();

        // 2. Per-link CAD upload & local calibration table
        let mut upload_request: Option<(usize, String)> = None;
        let mut clear_request: Option<usize> = None;

        if let Some(mut cad) = world.get_resource_mut::<RobotCadState>() {
            cad.ensure_link_count(dof);

            egui::ScrollArea::both()
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    egui::Grid::new("cad_link_calibration_grid")
                        .striped(true)
                        .spacing([8.0, 6.0])
                        .show(ui, |ui| {
                            ui.label(egui::RichText::new("Link").strong());
                            ui.label(egui::RichText::new("Vis").strong());
                            ui.label(egui::RichText::new("Mesh File (.stl / .glb)").strong());
                            ui.label(egui::RichText::new("Scale").strong());
                            ui.label(egui::RichText::new("Offset X / Y / Z (m)").strong());
                            ui.label(egui::RichText::new("Offset Roll / Pitch / Yaw (°)").strong());
                            ui.label(egui::RichText::new("Quick Align").strong());
                            ui.end_row();

                            for (link_idx, label) in &dof_and_names {
                                let slot = &mut cad.slots[*link_idx];

                                ui.label(egui::RichText::new(label).monospace().strong());
                                ui.checkbox(&mut slot.calibration.visible, "");

                                // Upload / file status cell
                                ui.horizontal(|ui| {
                                    if ui
                                        .button("Upload...")
                                        .on_hover_text("Select a .stl, .glb, or .gltf mesh file")
                                        .clicked()
                                    {
                                        upload_request = Some((*link_idx, label.clone()));
                                    }

                                    if let Some(fname) = &slot.file_name {
                                        ui.label(
                                            egui::RichText::new(fname)
                                                .color(egui::Color32::from_rgb(95, 215, 135))
                                                .monospace(),
                                        );
                                        if crate::ui::icons::action_icon_button(
                                            ui,
                                            crate::ui::icons::ActionIcon::Delete,
                                            true,
                                            "Remove attached CAD mesh",
                                        )
                                        .clicked()
                                        {
                                            clear_request = Some(*link_idx);
                                        }
                                    } else {
                                        ui.label(
                                            egui::RichText::new("None")
                                                .color(egui::Color32::from_gray(130)),
                                        );
                                    }

                                    if let Some(err) = &slot.last_error {
                                        ui.label(
                                            egui::RichText::new("⚠ Error")
                                                .color(egui::Color32::from_rgb(240, 95, 95)),
                                        )
                                        .on_hover_text(err);
                                    }
                                });

                                // Unit scale cell
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 3.0;
                                    ui.add(
                                        egui::DragValue::new(&mut slot.calibration.scale)
                                            .speed(0.001)
                                            .range(1e-5..=1_000.0)
                                            .max_decimals(4)
                                            . suffix("x"),
                                    );
                                    if ui
                                        .small_button("m")
                                        .on_hover_text("1.0x (meters)")
                                        .clicked()
                                    {
                                        slot.calibration.scale = 1.0;
                                    }
                                    if ui
                                        .small_button("mm")
                                        .on_hover_text("0.001x (millimeters -> meters)")
                                        .clicked()
                                    {
                                        slot.calibration.scale = 0.001;
                                    }
                                });

                                // XYZ local offset cell (meters)
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 4.0;
                                    for (axis_idx, prefix) in ["X:", "Y:", "Z:"].into_iter().enumerate() {
                                        ui.add(
                                            egui::DragValue::new(
                                                &mut slot.calibration.offset_xyz_m[axis_idx],
                                            )
                                            .prefix(prefix)
                                            .suffix(" m")
                                            .speed(0.002)
                                            .max_decimals(4),
                                        );
                                    }
                                });

                                // RPY local offset cell (degrees)
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 4.0;
                                    for (axis_idx, prefix) in ["R:", "P:", "Y:"].into_iter().enumerate() {
                                        ui.add(
                                            egui::DragValue::new(
                                                &mut slot.calibration.offset_rpy_deg[axis_idx],
                                            )
                                            .prefix(prefix)
                                            .suffix("°")
                                            .speed(1.0)
                                            .max_decimals(1),
                                        );
                                    }
                                });

                                // Quick-align buttons
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 3.0;
                                    if ui
                                        .small_button("+90°X")
                                        .on_hover_text("Rotate +90° about X (converts Y-up GLB to Z-up DH frame)")
                                        .clicked()
                                    {
                                        slot.calibration.offset_rpy_deg[0] += 90.0;
                                    }
                                    if ui
                                        .small_button("-90°X")
                                        .on_hover_text("Rotate -90° about X")
                                        .clicked()
                                    {
                                        slot.calibration.offset_rpy_deg[0] -= 90.0;
                                    }
                                    if ui
                                        .small_button("Zero")
                                        .on_hover_text("Reset XYZ and RPY offsets to zero (keeps scale)")
                                        .clicked()
                                    {
                                        let keep_scale = slot.calibration.scale;
                                        let keep_vis = slot.calibration.visible;
                                        slot.calibration = CadCalibration {
                                            scale: keep_scale,
                                            visible: keep_vis,
                                            ..Default::default()
                                        };
                                    }
                                });

                                ui.end_row();
                            }
                        });
                });
        }

        if let Some(idx) = clear_request
            && let Some(mut cad) = world.get_resource_mut::<RobotCadState>()
        {
            cad.clear_slot(idx);
        }

        if let Some((link_idx, label)) = upload_request
            && let Some(mut pending) = world.get_resource_mut::<PendingCadDialogTasks>()
        {
            pending.spawn_picker(link_idx, label);
        }
    });
}
