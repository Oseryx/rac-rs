use bevy::prelude::*;
use bevy_inspector_egui::DefaultInspectorConfigPlugin;
use transform_gizmo_bevy::TransformGizmoPlugin;

mod engine;
mod scene;
mod ui;

use crate::scene::ScenePlugin;
use crate::ui::UiPlugin;

fn main() {
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "Maxwell.rs - FDTD EM Simulation".into(),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(MeshPickingPlugin)
        .add_plugins(TransformGizmoPlugin)
        .add_plugins(bevy_framepace::FramepacePlugin)
        .add_plugins(bevy_egui::EguiPlugin::default())
        .add_plugins(DefaultInspectorConfigPlugin)
        .add_plugins(ScenePlugin)
        .add_plugins(UiPlugin)
        .insert_resource(bevy::winit::WinitSettings::desktop_app())
        .register_type::<Option<Handle<Image>>>()
        .register_type::<AlphaMode>()
        .add_systems(Startup, setup)
        .run();
}

pub fn setup() {
    info!("Maxwell.rs simulation environment initialized.");
}
