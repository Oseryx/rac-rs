use crate::ui::menubar::menu_button;
use crate::ui::tabs::{DockLayout, Tab, plot::PlotTabState};

pub fn show_ribbon(ui: &mut egui::Ui, dock_layout: &mut DockLayout) {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(4.0, 2.0);

        menu_button(
            ui,
            "Components",
            &mut dock_layout.open_ribbon_menu,
            |ui, close| {
                if ui.button("Integrated Components...").clicked() {
                    *close = true;
                }
                if ui.button("Custom Component...").clicked() {
                    *close = true;
                }
                if ui.button("Material Database...").clicked() {
                    *close = true;
                }
            },
        );

        menu_button(
            ui,
            "Groups",
            &mut dock_layout.open_ribbon_menu,
            |ui, close| {
                if ui.button("Structure Group").clicked() {
                    *close = true;
                }
                if ui.button("Analysis Group").clicked() {
                    *close = true;
                }
            },
        );

        menu_button(
            ui,
            "Simulation",
            &mut dock_layout.open_ribbon_menu,
            |ui, close| {
                if ui.button("FDTD Region").clicked() {
                    *close = true;
                }
                if ui.button("varFDTD 2.5D").clicked() {
                    *close = true;
                }
                if ui.button("EME Solver").clicked() {
                    *close = true;
                }
            },
        );

        menu_button(
            ui,
            "Analysis",
            &mut dock_layout.open_ribbon_menu,
            |ui, close| {
                if ui.button("Modal Analysis").clicked() {
                    *close = true;
                }
                if ui.button("Parameter Sweep").clicked() {
                    *close = true;
                }
                if ui.button("Optimization").clicked() {
                    *close = true;
                }
            },
        );

        menu_button(
            ui,
            "Import",
            &mut dock_layout.open_ribbon_menu,
            |ui, close| {
                if ui.button("GDSII Layout...").clicked() {
                    *close = true;
                }
                if ui.button("Layer Builder File...").clicked() {
                    *close = true;
                }
                if ui.button("Spatial Data (n, k)...").clicked() {
                    *close = true;
                }
            },
        );

        ui.separator();

        menu_button(
            ui,
            "Build",
            &mut dock_layout.open_ribbon_menu,
            |ui, close| {
                if ui.button("Rectangle").clicked() {
                    *close = true;
                }
                if ui.button("Polygon").clicked() {
                    *close = true;
                }
                if ui.button("Circle / Cylinder").clicked() {
                    *close = true;
                }
                if ui.button("Ring").clicked() {
                    *close = true;
                }
                if ui.button("Sphere").clicked() {
                    *close = true;
                }
                if ui.button("Pyramid").clicked() {
                    *close = true;
                }
            },
        );

        menu_button(
            ui,
            "Sources",
            &mut dock_layout.open_ribbon_menu,
            |ui, close| {
                if ui.button("Plane Wave").clicked() {
                    *close = true;
                }
                if ui.button("Gaussian Beam").clicked() {
                    *close = true;
                }
                if ui.button("Dipole Source").clicked() {
                    *close = true;
                }
                if ui.button("Mode Source").clicked() {
                    *close = true;
                }
                if ui.button("Total-Field Scattered-Field (TFSF)").clicked() {
                    *close = true;
                }
            },
        );

        menu_button(
            ui,
            "Monitors",
            &mut dock_layout.open_ribbon_menu,
            |ui, close| {
                if ui.button("Time Monitor (Point)").clicked() {
                    let count = dock_layout
                        .state
                        .iter_all_tabs()
                        .filter(|(_, tab)| matches!(tab, Tab::Plot(_)))
                        .count();
                    let title = format!("Time Monitor {}", count + 1);
                    dock_layout
                        .state
                        .main_surface_mut()
                        .push_to_focused_leaf(Tab::Plot(PlotTabState::new(title)));
                    *close = true;
                }
                if ui.button("Frequency-Domain Field Profile").clicked() {
                    *close = true;
                }
                if ui.button("Movie Monitor").clicked() {
                    *close = true;
                }
            },
        );

        menu_button(
            ui,
            "Port",
            &mut dock_layout.open_ribbon_menu,
            |ui, close| {
                if ui.button("Add Port").clicked() {
                    *close = true;
                }
                if ui.button("Edit Ports...").clicked() {
                    *close = true;
                }
            },
        );

        ui.separator();

        menu_button(
            ui,
            "Resources",
            &mut dock_layout.open_ribbon_menu,
            |ui, close| {
                if ui.button("Local CPU (Threads)").clicked() {
                    *close = true;
                }
                if ui.button("GPU Acceleration").clicked() {
                    *close = true;
                }
                if ui.button("Distributed Cluster...").clicked() {
                    *close = true;
                }
            },
        );

        menu_button(
            ui,
            "Check",
            &mut dock_layout.open_ribbon_menu,
            |ui, close| {
                if ui.button("Memory Requirements").clicked() {
                    *close = true;
                }
                if ui.button("Geometry Check").clicked() {
                    *close = true;
                }
            },
        );

        // Run Action Button
        let run_button = egui::Button::new(
            egui::RichText::new(" Run ")
                .color(egui::Color32::from_rgb(50, 210, 100))
                .strong(),
        );
        if ui.add(run_button).clicked() {
            // UI placeholder action
        }

        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui.button("Docs").clicked() {}
            if ui.button("Examples").clicked() {}
        });
    });
}
