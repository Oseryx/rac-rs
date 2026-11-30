use bevy::prelude::*;
use egui_plot::{Line, Plot, PlotPoints};

#[derive(Debug, Clone, PartialEq)]
pub struct PlotTabState {
    pub title: String,
    pub show_legend: bool,
    pub selected_signal: String,
}

impl Default for PlotTabState {
    fn default() -> Self {
        Self {
            title: "Plot Monitor".to_string(),
            show_legend: true,
            selected_signal: "Ez Field (V/m)".to_string(),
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
                    ui.selectable_value(&mut state.selected_signal, "Ez Field (V/m)".into(), "Ez Field (V/m)");
                    ui.selectable_value(&mut state.selected_signal, "Hy Field (A/m)".into(), "Hy Field (A/m)");
                    ui.selectable_value(&mut state.selected_signal, "Poynting Vector Sz (W/m^2)".into(), "Poynting Vector Sz (W/m^2)");
                });
        });



        let mut plot = Plot::new(ui.make_persistent_id(&state.title))
            .x_axis_label("Time (fs)")
            .y_axis_label("Amplitude");

        if state.show_legend {
            plot = plot.legend(egui_plot::Legend::default());
        }

        plot.show(ui, |plot_ui| {
            // Static placeholder optical pulse waveform
            let points = PlotPoints::from_explicit_callback(
                |t| {
                    let t_norm = t - 50.0;
                    let envelope = (-((t_norm / 15.0).powi(2))).exp();
                    let carrier = (0.4 * t_norm).sin();
                    envelope * carrier
                },
                0.0..=100.0,
                1000,
            );
            plot_ui.line(Line::new(&state.selected_signal, points).width(2.0_f32));
        });
    });
}

