use bevy::prelude::*;

use crate::kinematics::{RobotState, presets::BuiltinPreset};
use crate::scene::camera::PanOrbitCamera;
use crate::ui::{
    ribbon::load_preset_and_frame_camera,
    tabs::{DockLayout, Tab, focus_or_open_tab, plot::PlotTabState},
};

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
                    ui.set_min_width(170.0);
                    result = Some(add_contents(ui, &mut should_close));
                });
            });

        if should_close {
            *open_menu = None;
        }

        if ui.input(|i| i.pointer.any_pressed())
            && let Some(click_pos) = ui.input(|i| i.pointer.interact_pos())
            && !button.rect.contains(click_pos)
            && !area_response.response.rect.contains(click_pos)
        {
            *open_menu = None;
        }

        if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            *open_menu = None;
        }
    }

    result
}

pub fn show_menubar(ui: &mut egui::Ui, dock_layout: &mut DockLayout, world: &mut World) {
    ui.horizontal(|ui| {
        menu_button(ui, "File", &mut dock_layout.open_menu, |ui, close| {
            if ui.button("New Empty Manipulator").clicked() {
                if let Some(mut robot) = world.get_resource_mut::<RobotState>() {
                    robot.chain.name = "Custom Manipulator".into();
                    robot.chain.joints.clear();
                    robot.joint_positions.clear();
                    robot.active_preset = None;
                    robot.structure_generation = robot.structure_generation.wrapping_add(1);
                    robot.refresh_kinematics();
                }
                if let Some(mut cad) = world.get_resource_mut::<crate::cad_loader::RobotCadState>()
                {
                    cad.clear_all(0);
                }
                if let Some(mut view) =
                    world.get_resource_mut::<crate::scene::visuals::SceneViewSettings>()
                {
                    view.show_skeleton = true;
                }
                *close = true;
            }
            ui.separator();
            if ui.button("Quit").clicked() {
                world.write_message(AppExit::Success);
                *close = true;
            }
        });

        menu_button(ui, "Presets", &mut dock_layout.open_menu, |ui, close| {
            for preset in BuiltinPreset::ALL {
                if ui.button(preset.display_name()).clicked() {
                    load_preset_and_frame_camera(world, preset);
                    *close = true;
                }
            }
        });

        menu_button(ui, "Panels", &mut dock_layout.open_menu, |ui, close| {
            let state = &mut dock_layout.state;
            if ui.button("3D Viewport").clicked() {
                focus_or_open_tab(state, |t| matches!(t, Tab::SimulationView), Tab::SimulationView);
                *close = true;
            }
            if ui.button("DH Parameters").clicked() {
                focus_or_open_tab(state, |t| matches!(t, Tab::DhParameters), Tab::DhParameters);
                *close = true;
            }
            if ui.button("CAD Link Meshes").clicked() {
                focus_or_open_tab(state, |t| matches!(t, Tab::CadMeshes), Tab::CadMeshes);
                *close = true;
            }
            if ui.button("Joint Jog & IK").clicked() {
                focus_or_open_tab(state, |t| matches!(t, Tab::JointJog), Tab::JointJog);
                *close = true;
            }
            if ui.button("Pose Registers").clicked() {
                focus_or_open_tab(
                    state,
                    |t| matches!(t, Tab::PoseRegisters),
                    Tab::PoseRegisters,
                );
                *close = true;
            }
            if ui.button("MELFA-BASIC IDE").clicked() {
                focus_or_open_tab(state, |t| matches!(t, Tab::MelfaEditor), Tab::MelfaEditor);
                *close = true;
            }
            if ui.button("Motion Telemetry Plot").clicked() {
                focus_or_open_tab(
                    state,
                    |t| matches!(t, Tab::Plot(_)),
                    Tab::Plot(PlotTabState::new("Motion Telemetry")),
                );
                *close = true;
            }
            ui.separator();
            if ui.button("ECS Hierarchy").clicked() {
                focus_or_open_tab(state, |t| matches!(t, Tab::Hierarchy), Tab::Hierarchy);
                *close = true;
            }
            if ui.button("ECS Inspector").clicked() {
                focus_or_open_tab(state, |t| matches!(t, Tab::Inspector), Tab::Inspector);
                *close = true;
            }
        });

        menu_button(ui, "View", &mut dock_layout.open_menu, |ui, close| {
            if ui.button("Frame Active Robot").clicked() {
                let (focus_h, radius) = world
                    .get_resource::<RobotState>()
                    .and_then(|r| r.active_preset)
                    .map(|p| p.camera_framing())
                    .unwrap_or((0.45, 1.8));
                let mut cam_q = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
                if let Ok((mut tf, mut pan_orbit)) = cam_q.single_mut(world) {
                    pan_orbit.frame(focus_h, radius, &mut tf);
                }
                *close = true;
            }
            if ui.button("Reset Default Dock Layout").clicked() {
                dock_layout.state = DockLayout::default().state;
                *close = true;
            }
        });

        menu_button(ui, "Help", &mut dock_layout.open_menu, |ui, close| {
            if ui.button("About rac-rs").clicked() {
                *close = true;
            }
        });
    });
}
