use bevy::ecs::{resource::Resource, world::World};
use bevy_inspector_egui::bevy_inspector::hierarchy::SelectedEntities;
use egui_dock::{DockState, NodeIndex};

pub mod hierarchy;
pub mod inspector;
pub mod plot;
pub mod viewport;

use self::plot::PlotTabState;

#[derive(Debug)]
pub enum Tab {
    SimulationView,
    Hierarchy,
    Inspector,
    Plot(PlotTabState),
}

impl Tab {
    pub fn title(&self) -> egui::WidgetText {
        match self {
            Tab::Hierarchy => "Hierarchy".into(),
            Tab::Inspector => "Inspector".into(),
            Tab::Plot(state) => state.title.clone().into(),
            Tab::SimulationView => "Perspective View".into(),
        }
    }

    pub fn ui(&mut self, ui: &mut egui::Ui, world: &mut World) {
        match self {
            Tab::Hierarchy => hierarchy::show(ui, world),
            Tab::Inspector => inspector::show(ui, world),
            Tab::Plot(state) => plot::show(ui, world, state),
            Tab::SimulationView => viewport::show(ui, world),
        }
    }
}

#[derive(Resource)]
pub struct DockLayout {
    pub state: DockState<Tab>,
    pub open_menu: Option<&'static str>,
    pub open_ribbon_menu: Option<&'static str>,
    pub viewport_rect: egui::Rect,
    pub pointer_in_viewport: bool,
    pub selected_entities: SelectedEntities,
}

impl Default for DockLayout {
    fn default() -> Self {
        let mut state = DockState::new(vec![Tab::SimulationView]);
        let tree = state.main_surface_mut();

        let [left_pane, _right_pane] = tree.split_right(
            NodeIndex::root(),
            0.75,
            vec![Tab::Hierarchy, Tab::Inspector],
        );

        let [_top_viewport, _bottom_plot] = tree.split_below(
            left_pane,
            0.65,
            vec![Tab::Plot(PlotTabState::new("Probe Plot"))],
        );

        Self {
            state,
            open_menu: None,
            open_ribbon_menu: None,
            viewport_rect: egui::Rect::NOTHING,
            pointer_in_viewport: false,
            selected_entities: SelectedEntities::default(),
        }
    }
}
