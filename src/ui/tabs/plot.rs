use bevy::prelude::*;
use egui_plot::{Line, Plot, PlotPoints};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlotTabState {
    pub title: String,
    pub show_legend: bool,
    pub selected_signal: String,
}

impl Default for PlotTabState {
    fn default() -> Self {
        Self {
            title: "Motion Telemetry".to_string(),
            show_legend: true,
            selected_signal: "Joint Positions (deg)".to_string(),
        }
    }
}

impl PlotTabState {
    pub fn new(title: impl Into<String>) -> Self {
        Self {
            title: title.into(),
            ..default()
        }
    }
}

pub fn show(ui: &mut egui::Ui, _world: &mut World, state: &mut PlotTabState) {
    egui::Frame::central_panel(ui.style()).show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.checkbox(&mut state.show_legend, "Legend");

            egui::ComboBox::from_label("Signal")
                .selected_text(&state.selected_signal)
                .show_ui(ui, |ui| {
                    ui.selectable_value(
                        &mut state.selected_signal,
                        "Joint Positions (deg)".into(),
                        "Joint Positions (deg)",
                    );
                    ui.selectable_value(
                        &mut state.selected_signal,
                        "Joint Velocities (deg/s)".into(),
                        "Joint Velocities (deg/s)",
                    );
                    ui.selectable_value(
                        &mut state.selected_signal,
                        "Tool Center Point Speed (mm/s)".into(),
                        "Tool Center Point Speed (mm/s)",
                    );
                });
        });

        let mut plot = Plot::new(ui.make_persistent_id(&state.title))
            .x_axis_label("Time (s)")
            .y_axis_label(&state.selected_signal);

        if state.show_legend {
            plot = plot.legend(egui_plot::Legend::default());
        }

        plot.show(ui, |plot_ui| {
            // Preview trapezoidal profile until live Milestone 4 telemetry stream connects
            let points = PlotPoints::from_explicit_callback(
                |t| {
                    if t < 1.0 {
                        100.0 * t
                    } else if t < 3.0 {
                        100.0
                    } else if t < 4.0 {
                        100.0 * (4.0 - t)
                    } else {
                        0.0
                    }
                },
                0.0..=5.0,
                250,
            );
            plot_ui.line(Line::new(&state.selected_signal, points).width(2.0_f32));
        });
    });
}

