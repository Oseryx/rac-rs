use bevy::prelude::*;
use bevy_inspector_egui::bevy_inspector::{
    ui_for_entities_shared_components, ui_for_entity_with_children,
};
use crate::ui::tabs::DockLayout;

pub fn show(ui: &mut egui::Ui, world: &mut World) {
    egui::Frame::central_panel(ui.style()).show(ui, |ui| {
        ui.heading("Inspector");
        ui.separator();

        egui::ScrollArea::vertical().show(ui, |ui| {
            let selected: Vec<Entity> = world
                .get_resource::<DockLayout>()
                .map(|dl| dl.selected_entities.as_slice().to_vec())
                .unwrap_or_default();

            match selected.as_slice() {
                [] => {
                    ui.label("No entity selected. Select an object in the viewport or hierarchy.");
                }
                &[entity] => {
                    ui_for_entity_with_children(world, entity, ui);
                }
                entities => {
                    ui_for_entities_shared_components(world, entities, ui);
                }
            }
        });
    });
}



