use bevy::prelude::*;
use bevy_egui::EguiPrimaryContextPass;

pub mod dock;
pub mod menubar;
pub mod ribbon;
pub mod statusbar;
pub mod tabs;

pub struct UiPlugin;

impl Plugin for UiPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<tabs::DockLayout>()
            .init_resource::<statusbar::AppMetrics>()
            .add_systems(Update, statusbar::update_app_metrics)
            .add_systems(EguiPrimaryContextPass, dock::show_ui_system);
    }
}
