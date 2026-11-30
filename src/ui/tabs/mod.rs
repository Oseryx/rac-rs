use bevy::ecs::{resource::Resource, world::World};
use bevy_inspector_egui::bevy_inspector::hierarchy::SelectedEntities;
use egui_dock::{DockState, NodeIndex};
use serde::{Deserialize, Serialize};

pub mod cad_panel;
pub mod dh_panel;
pub mod hierarchy;
pub mod inspector;
pub mod jog_ik_panel;
pub mod melfa_editor;
pub mod plot;
pub mod pose_panel;
pub mod viewport;

use self::plot::PlotTabState;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Tab {
    SimulationView,
    DhParameters,
    CadMeshes,
    JointJog,
    PoseRegisters,
    MelfaEditor,
    Plot(PlotTabState),
    Hierarchy,
    Inspector,
}

impl Tab {
    pub fn title(&self) -> egui::WidgetText {
        match self {
            Tab::SimulationView => "3D Viewport".into(),
            Tab::DhParameters => "DH Parameters".into(),
            Tab::CadMeshes => "CAD Link Meshes".into(),
            Tab::JointJog => "Joint Jog & IK".into(),
            Tab::PoseRegisters => "Pose Registers".into(),
            Tab::MelfaEditor => "MELFA-BASIC IDE".into(),
            Tab::Plot(state) => state.title.clone().into(),
            Tab::Hierarchy => "Hierarchy".into(),
            Tab::Inspector => "Inspector".into(),
        }
    }

    pub fn ui(&mut self, ui: &mut egui::Ui, world: &mut World) {
        match self {
            Tab::SimulationView => {
                let _ = viewport::show(ui, world);
            }
            Tab::DhParameters => dh_panel::show(ui, world),
            Tab::CadMeshes => cad_panel::show(ui, world),
            Tab::JointJog => jog_ik_panel::show(ui, world),
            Tab::PoseRegisters => pose_panel::show(ui, world),
            Tab::MelfaEditor => melfa_editor::show(ui, world),
            Tab::Plot(state) => plot::show(ui, world, state),
            Tab::Hierarchy => hierarchy::show(ui, world),
            Tab::Inspector => inspector::show(ui, world),
        }
    }
}

#[derive(Resource)]
pub struct DockLayout {
    pub state: DockState<Tab>,
    pub open_menu: Option<&'static str>,
    pub show_about_modal: bool,
    pub viewport_rect: egui::Rect,
    pub pointer_in_viewport: bool,
    pub selected_entities: SelectedEntities,
}

impl Default for DockLayout {
    fn default() -> Self {
        let mut state = DockState::new(vec![Tab::SimulationView]);
        let tree = state.main_surface_mut();

        let [left_pane, right_pane] = tree.split_right(
            NodeIndex::root(),
            0.64,
            vec![
                Tab::JointJog,
                Tab::PoseRegisters,
                Tab::Hierarchy,
                Tab::Inspector,
            ],
        );

        let [_top_right, _bottom_right_ide] =
            tree.split_below(right_pane, 0.52, vec![Tab::MelfaEditor]);

        let [_top_viewport, _bottom_tables] = tree.split_below(
            left_pane,
            0.66,
            vec![
                Tab::DhParameters,
                Tab::CadMeshes,
                Tab::Plot(PlotTabState::new("Motion Telemetry")),
            ],
        );

        Self {
            state,
            open_menu: None,
            show_about_modal: false,
            viewport_rect: egui::Rect::NOTHING,
            pointer_in_viewport: false,
            selected_entities: SelectedEntities::default(),
        }
    }
}

/// Focuses an existing tab matching `predicate`, or appends `new_tab` to the focused leaf.
pub fn focus_or_open_tab(
    state: &mut DockState<Tab>,
    predicate: impl Fn(&Tab) -> bool,
    new_tab: Tab,
) {
    let found = state
        .iter_all_tabs()
        .find(|(_, t)| predicate(t))
        .map(|(path, _)| path);
    if let Some(path) = found {
        state.set_focused_node_and_surface(path.node_path());
        let _ = state.set_active_tab(path);
    } else {
        state.main_surface_mut().push_to_focused_leaf(new_tab);
    }
}
