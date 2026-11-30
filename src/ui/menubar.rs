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
            ui.set_min_width(240.0);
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
                if let Some(mut storage) = world.get_resource_mut::<crate::storage::StorageManager>()
                {
                    storage.active_package_dir = None;
                }
                *close = true;
            }

            ui.separator();

            if ui.button("Open Robot Package (robot.toml)...").clicked() {
                if let Some(mut storage) = world.get_resource_mut::<crate::storage::StorageManager>()
                {
                    storage.spawn_open_package_manifest_dialog();
                }
                *close = true;
            }
            if ui.button("Open Robot Package Folder...").clicked() {
                if let Some(mut storage) = world.get_resource_mut::<crate::storage::StorageManager>()
                {
                    storage.spawn_open_package_folder_dialog();
                }
                *close = true;
            }
            if ui.button("Save Robot Package to Folder...").clicked() {
                let args = {
                    let r = world.get_resource::<RobotState>().cloned_for_dialog();
                    let c = world
                        .get_resource::<crate::cad_loader::RobotCadState>()
                        .map(|c| c.clone_for_export());
                    let p = world
                        .get_resource::<crate::melfa::PoseRegisters>()
                        .cloned();
                    let s = world
                        .get_resource::<crate::melfa::runner::MelfaRunner>()
                        .map(|m| m.source_code.clone())
                        .unwrap_or_default();
                    (r, c, p, s)
                };
                if let (Some(r), Some(c), Some(p), s) = args
                    && let Some(mut storage) =
                        world.get_resource_mut::<crate::storage::StorageManager>()
                {
                    storage.spawn_save_package_dialog(&r, &c, &p, s);
                }
                *close = true;
            }
            if ui
                .button("Save Current Robot to Local Library")
                .on_hover_text("Persist this robot + CAD calibrations into your OS rac-rs library")
                .clicked()
            {
                if let Err(err) = crate::storage::save_current_robot_to_local_library(world)
                    && let Some(mut storage) =
                        world.get_resource_mut::<crate::storage::StorageManager>()
                {
                    storage.last_status_banner = Some(format!("Library save error: {err}"));
                }
                *close = true;
            }

            let (library_items, recent_items) = world
                .get_resource::<crate::storage::StorageManager>()
                .map(|s| (s.list_library_packages(), s.recent_packages.clone()))
                .unwrap_or_default();

            let mut package_to_load: Option<std::path::PathBuf> = None;

            if !library_items.is_empty() {
                ui.separator();
                ui.label(
                    egui::RichText::new("Local Library")
                        .small()
                        .strong()
                        .color(egui::Color32::from_gray(150)),
                );
                for (slug, path) in library_items.iter().take(6) {
                    if ui.button(format!("  {slug}")).clicked() {
                        package_to_load = Some(path.clone());
                        *close = true;
                    }
                }
            }

            if !recent_items.is_empty() {
                ui.separator();
                ui.label(
                    egui::RichText::new("Recent Packages")
                        .small()
                        .strong()
                        .color(egui::Color32::from_gray(150)),
                );
                for path in recent_items.iter().take(5) {
                    let short = path
                        .file_name()
                        .and_then(|n| n.to_str())
                        .unwrap_or("package");
                    if ui
                        .button(format!("  {short}"))
                        .on_hover_text(path.display().to_string())
                        .clicked()
                    {
                        package_to_load = Some(path.clone());
                        *close = true;
                    }
                }
            }

            if let Some(target_path) = package_to_load {
                let _ = crate::storage::open_package_from_known_path(world, &target_path);
            }

            ui.separator();
            if ui.button("Open MELFA Script (.mb)...").clicked() {
                if let Some(mut storage) = world.get_resource_mut::<crate::storage::StorageManager>()
                {
                    storage.spawn_open_script_dialog();
                }
                *close = true;
            }
            if ui.button("Save MELFA Script As (.mb)...").clicked() {
                let src = world
                    .get_resource::<crate::melfa::runner::MelfaRunner>()
                    .map(|r| r.source_code.clone())
                    .unwrap_or_default();
                if let Some(mut storage) = world.get_resource_mut::<crate::storage::StorageManager>()
                {
                    storage.spawn_save_script_dialog(src);
                }
                *close = true;
            }

            ui.separator();
            if ui.button("Quit").clicked() {
                crate::storage::flush_app_state_snapshot(world);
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
            if ui.button("Keyboard & Mouse Shortcuts").clicked() {
                dock_layout.show_about_modal = true;
                *close = true;
            }
            if ui.button("About rac-rs").clicked() {
                dock_layout.show_about_modal = true;
                *close = true;
            }
        });
    });
}

trait RobotDialogClone {
    fn cloned_for_dialog(&self) -> Option<RobotState>;
}

impl RobotDialogClone for Option<&RobotState> {
    fn cloned_for_dialog(&self) -> Option<RobotState> {
        let r = (*self)?;
        Some(RobotState {
            active_preset: r.active_preset,
            chain: r.chain.clone(),
            joint_positions: r.joint_positions.clone(),
            fk_cache: r.fk_cache.clone(),
            tcp_pose: r.tcp_pose,
            structure_generation: r.structure_generation,
        })
    }
}
