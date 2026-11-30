use bevy::prelude::*;
use bevy_inspector_egui::bevy_inspector::hierarchy::hierarchy_ui;
use crate::ui::tabs::DockLayout;

pub fn show(ui: &mut egui::Ui, world: &mut World) {
    egui::Frame::central_panel(ui.style()).show(ui, |ui| {
        ui.heading("Scene Hierarchy");
        ui.separator();

        egui::ScrollArea::vertical().show(ui, |ui| {
            if let Some(mut dock_layout) = world.get_resource_mut::<DockLayout>() {
                let mut selected = std::mem::take(&mut dock_layout.selected_entities);
                hierarchy_ui(world, ui, &mut selected);
                if let Some(mut dock_layout) = world.get_resource_mut::<DockLayout>() {
                    dock_layout.selected_entities = selected;
                }
            }
        });
    });
}




