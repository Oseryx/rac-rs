use bevy::prelude::*;
use bevy_inspector_egui::DefaultInspectorConfigPlugin;
use transform_gizmo_bevy::TransformGizmoPlugin;

pub mod cad_loader;
pub mod ik;
pub mod kinematics;
pub mod melfa;
pub mod scene;
pub mod storage;
pub mod ui;

use crate::cad_loader::CadLoaderPlugin;
use crate::ik::IkPlugin;
use crate::kinematics::KinematicsPlugin;
use crate::melfa::MelfaPlugin;
use crate::scene::ScenePlugin;
use crate::storage::StoragePlugin;
use crate::ui::UiPlugin;

fn main() {
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "rac-rs — 3D Robotic Arm & MELFA-BASIC Simulator".into(),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(MeshPickingPlugin)
        .add_plugins(TransformGizmoPlugin)
        .add_plugins(bevy_framepace::FramepacePlugin)
        .add_plugins(bevy_egui::EguiPlugin::default())
        .add_plugins(DefaultInspectorConfigPlugin)
        .add_plugins(KinematicsPlugin)
        .add_plugins(ScenePlugin)
        .add_plugins(CadLoaderPlugin)
        .add_plugins(IkPlugin)
        .add_plugins(MelfaPlugin)
        .add_plugins(UiPlugin)
        .add_plugins(StoragePlugin)
        // Use continuous focused updates (capped by FramepacePlugin) and 60 Hz background ticks
        // so FixedUpdate trajectory execution and async file dialogs never stall when the mouse is idle.
        .insert_resource(bevy::winit::WinitSettings::game())
        .insert_resource(Time::<Fixed>::from_hz(120.0))
        .register_type::<Option<Handle<Image>>>()
        .register_type::<AlphaMode>()
        .add_systems(Startup, setup)
        .run();
}

pub fn setup() {
    info!("rac-rs simulation environment initialized.");
}
