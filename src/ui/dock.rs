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
                let rect = ui.clip_rect();
                self.viewport_rect = rect;
                self.pointer_in_viewport = ui
                    .ctx()
                    .rect_contains_pointer(egui::LayerId::background(), rect.shrink(16.0));
                tab.ui(ui, self.world);
            }
            _ => {
                tab.ui(ui, self.world);
            }
        }
    }

    fn clear_background(&self, tab: &Self::Tab) -> bool {
        !matches!(tab, Tab::SimulationView)
    }

    fn context_menu(&mut self, ui: &mut egui::Ui, tab: &mut Self::Tab, _node: egui_dock::NodePath) {
        ui.set_min_width(120.0);
        ui.label(egui::RichText::new("Tab Settings").strong());
        ui.separator();

        match tab {
            Tab::Plot(state) => {
                ui.checkbox(&mut state.show_legend, "Show Legend");
            }
            Tab::SimulationView => {
                ui.label("Projection Settings");
            }
            Tab::Inspector => {
                ui.label("Inspector Options");
            }
            Tab::Hierarchy => {
                ui.label("Hierarchy Options");
            }
        }

        ui.separator();
        if ui.button("Close Tab").clicked() {
            ui.close();
        }
    }

    fn add_popup(&mut self, ui: &mut egui::Ui, node: egui_dock::NodePath) {
        ui.set_min_width(130.0);
        if ui.button("Plot Monitor").clicked() {
            self.added_tab = Some((node, Tab::Plot(PlotTabState::new("Monitor"))));
            ui.close();
        }
        if ui.button("Inspector").clicked() {
            self.added_tab = Some((node, Tab::Inspector));
            ui.close();
        }
        if ui.button("Hierarchy").clicked() {
            self.added_tab = Some((node, Tab::Hierarchy));
            ui.close();
        }
        if ui.button("Perspective View").clicked() {
            self.added_tab = Some((node, Tab::SimulationView));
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

        // 2. Ribbon Tool Menu Bar (Lumerical style with dropdowns)
        egui::Panel::top("ribbon_bar").show_inside(&mut ui, |ui| {
            show_ribbon(ui, &mut dock_layout);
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
                    // Paint solid background only when all tabs are closed
                    ui.painter().rect_filled(ui.max_rect(), 0.0, ui.visuals().window_fill());

                    ui.centered_and_justified(|ui| {
                        ui.vertical_centered(|ui| {
                            ui.label(
                                egui::RichText::new("No active tabs")
                                    .size(16.0)
                                    .color(egui::Color32::from_gray(140)),
                            );
                            ui.add_space(10.0);
                            if ui.button("Open Perspective View").clicked() {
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
    });
}
