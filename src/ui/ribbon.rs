//! Compact top robotics toolbar for preset selection, DH convention switching, and viewport overlays.

use bevy::prelude::*;

use crate::ik::{IkTargetState, metrics::TracIkSolveType};
use crate::kinematics::{RobotState, dh::DhConvention, presets::BuiltinPreset};
use crate::scene::{GridSettings, camera::PanOrbitCamera, visuals::SceneViewSettings};

pub fn show_ribbon(ui: &mut egui::Ui, world: &mut World) {
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(6.0, 2.0);

        // 1. Robot Preset Selector
        let (current_label, current_preset) = world
            .get_resource::<RobotState>()
            .map(|r| {
                let label = r
                    .active_preset
                    .map(|p| p.display_name().to_string())
                    .unwrap_or_else(|| format!("Custom ({})", r.chain.name));
                (label, r.active_preset)
            })
            .unwrap_or_else(|| ("Robot".into(), None));

        ui.label(egui::RichText::new("Robot:").strong());
        let mut chosen_preset: Option<BuiltinPreset> = None;
        egui::ComboBox::from_id_salt("ribbon_preset_picker")
            .width(215.0)
            .selected_text(current_label)
            .show_ui(ui, |ui| {
                for preset in BuiltinPreset::ALL {
                    if ui
                        .selectable_label(current_preset == Some(preset), preset.display_name())
                        .clicked()
                    {
                        chosen_preset = Some(preset);
                    }
                }
            });

        if let Some(preset) = chosen_preset {
            load_preset_and_frame_camera(world, preset);
        }

        let mut home_clicked = false;
        if let Some(mut robot) = world.get_resource_mut::<RobotState>() {
            if ui
                .button("Home")
                .on_hover_text("Reset joints to home configuration")
                .clicked()
            {
                robot.reset_home();
                home_clicked = true;
            }

            ui.separator();

            // 2. DH Convention quick switch
            for conv in [DhConvention::Standard, DhConvention::Modified] {
                let short = match conv {
                    DhConvention::Standard => "Std DH",
                    DhConvention::Modified => "Mod DH",
                };
                if ui
                    .selectable_label(robot.chain.convention == conv, short)
                    .on_hover_text(conv.label())
                    .clicked()
                    && robot.chain.convention != conv
                {
                    robot.chain.convention = conv;
                    robot.active_preset = None;
                    robot.refresh_kinematics();
                }
            }
        }

        if home_clicked {
            world.resource_scope::<IkTargetState, _>(|world, mut ik| {
                if let Some(robot) = world.get_resource::<RobotState>() {
                    ik.snap_to_current_tcp(robot);
                }
            });
        }

        ui.separator();

        // 3. Viewport Overlays
        ui.label("Overlays:");
        if let Some(mut grid) = world.get_resource_mut::<GridSettings>() {
            ui.toggle_value(&mut grid.show_grid, "Grid");
        }
        if let Some(mut view) = world.get_resource_mut::<SceneViewSettings>() {
            ui.toggle_value(&mut view.show_joint_axes, "Axes");
            ui.toggle_value(&mut view.show_skeleton, "Skeleton");
            ui.toggle_value(&mut view.show_cad_meshes, "CAD");
        }
        if let Some(mut ik) = world.get_resource_mut::<IkTargetState>() {
            ui.toggle_value(&mut ik.show_target_gizmo, "Gizmo")
                .on_hover_text("Toggle 3D interactive IK target gizmo");

            ui.separator();
            ui.label("IK:");
            egui::ComboBox::from_id_salt("ribbon_ik_mode")
                .width(155.0)
                .selected_text(ik.solve_type.label())
                .show_ui(ui, |ui| {
                    for mode in TracIkSolveType::ALL {
                        ui.selectable_value(&mut ik.solve_type, mode, mode.label());
                    }
                });
        }
    });
}

pub fn load_preset_and_frame_camera(world: &mut World, preset: BuiltinPreset) {
    if let Some(mut robot) = world.get_resource_mut::<RobotState>() {
        robot.load_preset(preset);
    }
    crate::cad_loader::load_bundled_cad_for_preset(world, preset);
    world.resource_scope::<IkTargetState, _>(|world, mut ik| {
        if let Some(robot) = world.get_resource::<RobotState>() {
            ik.snap_to_current_tcp(robot);
        }
    });

    let (focus_h, radius) = preset.camera_framing();
    let mut cam_q = world.query::<(&mut Transform, &mut PanOrbitCamera)>();
    if let Ok((mut tf, mut pan_orbit)) = cam_q.single_mut(world) {
        pan_orbit.frame(focus_h, radius, &mut tf);
    }
}
