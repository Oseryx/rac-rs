use bevy::prelude::*;
use bevy_egui::{EguiContext, PrimaryEguiContext};
use egui_dock::{DockArea, Style};

use crate::ui::{
    menubar::show_menubar,
    ribbon::show_ribbon,
    statusbar::show_statusbar,
    tabs::{DockLayout, Tab, plot::PlotTabState},
};

pub struct TabViewer<'a> {
    pub world: &'a mut World,
    pub added_tab: Option<(egui_dock::NodePath, Tab)>,
    pub viewport_rect: egui::Rect,
    pub pointer_in_viewport: bool,
}

impl egui_dock::TabViewer for TabViewer<'_> {
    type Tab = Tab;

    fn title(&mut self, tab: &mut Self::Tab) -> egui::WidgetText {
        tab.title()
    }

    fn ui(&mut self, ui: &mut egui::Ui, tab: &mut Self::Tab) {
        match tab {
            Tab::SimulationView => {
                self.viewport_rect = ui.clip_rect();
                self.pointer_in_viewport = crate::ui::tabs::viewport::show(ui, self.world);
            }
            _ => {
                tab.ui(ui, self.world);
            }
        }
    }

    fn clear_background(&self, tab: &Self::Tab) -> bool {
        !matches!(tab, Tab::SimulationView)
    }

    fn scroll_bars(&self, tab: &Self::Tab) -> [bool; 2] {
        // Disable egui_dock's outer ScrollArea on the 3D viewport and self-scrolling panels
        // so mouse wheel zoom and left-drag camera orbiting are never intercepted by egui.
        match tab {
            Tab::SimulationView
            | Tab::DhParameters
            | Tab::CadMeshes
            | Tab::JointJog
            | Tab::PoseRegisters
            | Tab::MelfaEditor
            | Tab::Plot(_) => [false, false],
            _ => [true, true],
        }
    }

    fn context_menu(&mut self, ui: &mut egui::Ui, tab: &mut Self::Tab, _node: egui_dock::NodePath) {
        ui.set_min_width(130.0);
        ui.label(egui::RichText::new("Panel Options").strong());
        ui.separator();

        if let Tab::Plot(state) = tab {
            ui.checkbox(&mut state.show_legend, "Show Legend");
            ui.separator();
        }

        if ui.button("Close Panel").clicked() {
            ui.close();
        }
    }

    fn add_popup(&mut self, ui: &mut egui::Ui, node: egui_dock::NodePath) {
        ui.set_min_width(150.0);
        if ui.button("3D Viewport").clicked() {
            self.added_tab = Some((node, Tab::SimulationView));
            ui.close();
        }
        if ui.button("DH Parameters").clicked() {
            self.added_tab = Some((node, Tab::DhParameters));
            ui.close();
        }
        if ui.button("CAD Link Meshes").clicked() {
            self.added_tab = Some((node, Tab::CadMeshes));
            ui.close();
        }
        if ui.button("Joint Jog & IK").clicked() {
            self.added_tab = Some((node, Tab::JointJog));
            ui.close();
        }
        if ui.button("Pose Registers").clicked() {
            self.added_tab = Some((node, Tab::PoseRegisters));
            ui.close();
        }
        if ui.button("MELFA-BASIC IDE").clicked() {
            self.added_tab = Some((node, Tab::MelfaEditor));
            ui.close();
        }
        if ui.button("Motion Telemetry").clicked() {
            self.added_tab = Some((node, Tab::Plot(PlotTabState::new("Motion Telemetry"))));
            ui.close();
        }
        ui.separator();
        if ui.button("Hierarchy").clicked() {
            self.added_tab = Some((node, Tab::Hierarchy));
            ui.close();
        }
        if ui.button("Inspector").clicked() {
            self.added_tab = Some((node, Tab::Inspector));
            ui.close();
        }
    }
}

pub fn show_ui_system(world: &mut World) {
    let ctx = {
        let Ok(mut egui_context) = world
            .query_filtered::<&mut EguiContext, With<PrimaryEguiContext>>()
            .single_mut(world)
        else {
            return;
        };
        egui_context.get_mut().clone()
    };

    let mut ui = egui::Ui::new(
        ctx.clone(),
        "viewport".into(),
        egui::UiBuilder::new()
            .layer_id(egui::LayerId::background())
            .max_rect(ctx.viewport_rect()),
    );

    world.resource_scope::<DockLayout, _>(|world, mut dock_layout| {
        // 1. Top Menu Bar
        egui::Panel::top("top_menubar").show_inside(&mut ui, |ui| {
            show_menubar(ui, &mut dock_layout, world);
        });

        // 2. Compact Robotics Ribbon Bar
        egui::Panel::top("ribbon_bar").show_inside(&mut ui, |ui| {
            show_ribbon(ui, world);
        });

        // 3. Bottom Status Bar
        egui::Panel::bottom("status_bar").show_inside(&mut ui, |ui| {
            show_statusbar(ui, world);
        });

        // 4. Main Dock Area / Central panel (Frame::NONE allows 3D camera to show through SimulationView)
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show_inside(&mut ui, |ui| {
                let mut tab_viewer = TabViewer {
                    world,
                    added_tab: None,
                    viewport_rect: egui::Rect::NOTHING,
                    pointer_in_viewport: false,
                };

                let is_empty = dock_layout.state.main_surface().is_empty();

                if is_empty {
                    ui.painter()
                        .rect_filled(ui.max_rect(), 0.0, ui.visuals().window_fill());

                    ui.centered_and_justified(|ui| {
                        ui.vertical_centered(|ui| {
                            ui.label(
                                egui::RichText::new("No active panels")
                                    .size(16.0)
                                    .color(egui::Color32::from_gray(140)),
                            );
                            ui.add_space(10.0);
                            if ui.button("Open 3D Viewport").clicked() {
                                dock_layout
                                    .state
                                    .main_surface_mut()
                                    .push_to_focused_leaf(Tab::SimulationView);
                            }
                            if ui.button("Reset Default Layout").clicked() {
                                dock_layout.state = DockLayout::default().state;
                            }
                        });
                    });
                } else {
                    DockArea::new(&mut dock_layout.state)
                        .style(Style::from_egui(&ui.global_style()))
                        .show_add_popup(true)
                        .show_add_buttons(true)
                        .show_close_buttons(true)
                        .show_inside(ui, &mut tab_viewer);
                }

                dock_layout.viewport_rect = tab_viewer.viewport_rect;
                dock_layout.pointer_in_viewport = tab_viewer.pointer_in_viewport;

                if let Some((node_path, new_tab)) = tab_viewer.added_tab {
                    dock_layout.state.main_surface_mut()[node_path.node].append_tab(new_tab);
                }
            });

        if dock_layout.show_about_modal {
            show_about_and_shortcuts_modal(&ctx, &mut dock_layout.show_about_modal);
        }
    });
}

fn show_about_and_shortcuts_modal(ctx: &egui::Context, open: &mut bool) {
    egui::Window::new("About rac-rs & Keyboard Shortcuts")
        .open(open)
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .show(ctx, |ui| {
            ui.set_min_width(420.0);
            ui.heading("rac-rs — 3D Robotic Arm & MELFA-BASIC V Simulator");
            ui.label(
                egui::RichText::new("100% Pure-Rust DH Kinematics • Concurrent TRAC-IK • 120 Hz FixedUpdate Emulator")
                    .color(egui::Color32::from_gray(165))
                    .small(),
            );
            ui.separator();

            ui.label(egui::RichText::new("Viewport & Simulation Shortcuts").strong());
            egui::Grid::new("rac_rs_shortcuts_grid")
                .striped(true)
                .num_columns(2)
                .spacing([18.0, 5.0])
                .show(ui, |ui| {
                    for (shortcut, desc) in [
                        ("Left / Right Drag", "Orbit 3D camera around manipulator"),
                        ("Shift / Middle Drag", "Pan 3D camera target"),
                        ("Mouse Wheel", "Zoom 3D camera in / out"),
                        ("Click Z-Up Triad", "Snap camera to ±X, ±Y, or ±Z robotics axis"),
                        ("F", "Frame active manipulator in 3D viewport"),
                        ("Space", "Toggle MELFA-BASIC Run / Pause"),
                        ("G / R / Esc", "3D IK Target Gizmo: Translate / Rotate / Both"),
                    ] {
                        ui.label(egui::RichText::new(shortcut).monospace().strong());
                        ui.label(desc);
                        ui.end_row();
                    }
                });
        });
}
