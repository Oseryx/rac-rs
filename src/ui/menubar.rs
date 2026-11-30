use bevy::prelude::*;

use crate::ui::tabs::{DockLayout, Tab, plot::PlotTabState};

pub fn menu_button<R>(
    ui: &mut egui::Ui,
    title: &'static str,
    open_menu: &mut Option<&'static str>,
    add_contents: impl FnOnce(&mut egui::Ui, &mut bool) -> R,
) -> Option<R> {
    let is_open = *open_menu == Some(title);
    let button = ui.selectable_label(is_open, title);

    if button.clicked() {
        *open_menu = if is_open { None } else { Some(title) };
    } else if button.hovered() && open_menu.is_some() {
        *open_menu = Some(title);
    }

    let mut result = None;

    if *open_menu == Some(title) {
        let pos = button.rect.left_bottom();
        let mut should_close = false;

        let area_response = egui::Area::new(ui.make_persistent_id(title))
            .fixed_pos(pos)
            .order(egui::Order::Foreground)
            .show(ui.ctx(), |ui| {
                egui::Frame::menu(ui.style()).show(ui, |ui| {
                    ui.set_min_width(140.0);
                    result = Some(add_contents(ui, &mut should_close));
                });
            });

        if should_close {
            *open_menu = None;
        }

        if ui.input(|i| i.pointer.any_pressed()) {
            if let Some(click_pos) = ui.input(|i| i.pointer.interact_pos()) {
                if !button.rect.contains(click_pos)
                    && !area_response.response.rect.contains(click_pos)
                {
                    *open_menu = None;
                }
            }
        }

        if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            *open_menu = None;
        }
    }

    result
}

pub fn show_menubar(
    ui: &mut egui::Ui,
    dock_layout: &mut DockLayout,
    world: &mut World,
) {
    ui.horizontal(|ui| {
        menu_button(ui, "File", &mut dock_layout.open_menu, |ui, close| {
            if ui.button("New Simulation").clicked() { *close = true; }
            if ui.button("Open Layout...").clicked() { *close = true; }
            if ui.button("Save Layout").clicked() { *close = true; }
            ui.separator();
            if ui.button("Quit").clicked() {
                world.write_message(AppExit::Success);
                *close = true;
            }
        });

        menu_button(ui, "Edit", &mut dock_layout.open_menu, |ui, close| {
            if ui.button("Undo").clicked() { *close = true; }
            if ui.button("Redo").clicked() { *close = true; }
        });

        menu_button(ui, "Add Tab", &mut dock_layout.open_menu, |ui, close| {
            if ui.button("Plot Monitor").clicked() {
                let count = dock_layout
                    .state
                    .iter_all_tabs()
                    .filter(|(_, tab)| matches!(tab, Tab::Plot(_)))
                    .count();
                let title = format!("Monitor {}", count + 1);
                dock_layout
                    .state
                    .main_surface_mut()
                    .push_to_focused_leaf(Tab::Plot(PlotTabState::new(title)));
                *close = true;
            }

            if ui.button("Inspector").clicked() {
                dock_layout
                    .state
                    .main_surface_mut()
                    .push_to_focused_leaf(Tab::Inspector);
                *close = true;
            }

            if ui.button("Hierarchy").clicked() {
                dock_layout
                    .state
                    .main_surface_mut()
                    .push_to_focused_leaf(Tab::Hierarchy);
                *close = true;
            }

            if ui.button("Perspective View").clicked() {
                dock_layout
                    .state
                    .main_surface_mut()
                    .push_to_focused_leaf(Tab::SimulationView);
                *close = true;
            }
        });

        menu_button(ui, "Simulation", &mut dock_layout.open_menu, |ui, close| {
            if ui.button("Run Simulation").clicked() {
                *close = true;
            }
        });

        menu_button(ui, "View", &mut dock_layout.open_menu, |ui, close| {
            if ui.button("Reset Layout").clicked() {
                dock_layout.state = DockLayout::default().state;
                *close = true;
            }
        });

        menu_button(ui, "Help", &mut dock_layout.open_menu, |ui, close| {
            if ui.button("Documentation").clicked() { *close = true; }
            if ui.button("About Maxwell.rs").clicked() { *close = true; }
        });
    });
}
