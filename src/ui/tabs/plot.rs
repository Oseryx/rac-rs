//! Real-time `Motion Telemetry Plot` graphing rolling 120 Hz Joint Positions,
//! Joint Velocities, and Tool Center Point linear speed (`mm/s`).

use bevy::prelude::*;
use egui_plot::{HLine, Line, LineStyle, Plot};
use serde::{Deserialize, Serialize};

use crate::kinematics::{RobotState, dh::JointType};
use crate::melfa::{MotionTelemetry, runner::MelfaRunner};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum TelemetrySignal {
    #[default]
    JointPositions,
    JointVelocities,
    TcpSpeed,
}

impl TelemetrySignal {
    pub const ALL: [Self; 3] = [
        Self::JointPositions,
        Self::JointVelocities,
        Self::TcpSpeed,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::JointPositions => "Joint Positions (deg / mm)",
            Self::JointVelocities => "Joint Velocities (deg/s / mm/s)",
            Self::TcpSpeed => "Tool Center Point Speed (mm/s)",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlotTabState {
    pub title: String,
    pub show_legend: bool,
    pub signal: TelemetrySignal,
}

impl Default for PlotTabState {
    fn default() -> Self {
        Self {
            title: "Motion Telemetry".to_string(),
            show_legend: true,
            signal: TelemetrySignal::TcpSpeed,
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

const JOINT_SERIES_COLORS: [egui::Color32; 8] = [
    egui::Color32::from_rgb(240, 95, 95),
    egui::Color32::from_rgb(85, 215, 120),
    egui::Color32::from_rgb(90, 165, 250),
    egui::Color32::from_rgb(245, 190, 75),
    egui::Color32::from_rgb(195, 130, 250),
    egui::Color32::from_rgb(75, 220, 215),
    egui::Color32::from_rgb(245, 135, 185),
    egui::Color32::from_rgb(180, 215, 95),
];

pub fn show(ui: &mut egui::Ui, world: &mut World, state: &mut PlotTabState) {
    egui::Frame::central_panel(ui.style()).show(ui, |ui| {
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("telemetry_signal_picker")
                .selected_text(state.signal.label())
                .width(220.0)
                .show_ui(ui, |ui| {
                    for sig in TelemetrySignal::ALL {
                        ui.selectable_value(&mut state.signal, sig, sig.label());
                    }
                });

            ui.checkbox(&mut state.show_legend, "Legend");

            if let Some(mut tel) = world.get_resource_mut::<MotionTelemetry>() {
                ui.toggle_value(&mut tel.paused, "Pause")
                    .on_hover_text("Freeze telemetry capture to inspect curves");
                if ui.button("Clear").clicked() {
                    tel.clear();
                }

                ui.separator();
                ui.label("Window:");
                for win in [5.0_f64, 15.0, 30.0] {
                    if ui
                        .selectable_label((tel.window_seconds - win).abs() < 0.1, format!("{win:.0}s"))
                        .clicked()
                    {
                        tel.window_seconds = win;
                    }
                }
            }
        });

        let joint_labels: Vec<String> = world
            .get_resource::<RobotState>()
            .map(|r| {
                r.chain
                    .joints
                    .iter()
                    .enumerate()
                    .map(|(i, j)| {
                        let unit = match j.joint_type {
                            JointType::Revolute => match state.signal {
                                TelemetrySignal::JointPositions => "°",
                                _ => "°/s",
                            },
                            JointType::Prismatic => match state.signal {
                                TelemetrySignal::JointPositions => "mm",
                                _ => "mm/s",
                            },
                        };
                        format!("J{} {} ({unit})", i + 1, j.name)
                    })
                    .collect()
            })
            .unwrap_or_default();

        let target_cruise_mm_s = world
            .get_resource::<MelfaRunner>()
            .map(|r| r.spd_mm_s * (r.ovrd_pct / 100.0));

        let mut plot = Plot::new(ui.make_persistent_id(&state.title))
            .x_axis_label("Time (s)")
            .y_axis_label(state.signal.label());

        if state.show_legend {
            plot = plot.legend(egui_plot::Legend::default());
        }

        let Some(tel) = world.get_resource::<MotionTelemetry>() else {
            return;
        };

        plot.show(ui, |plot_ui| {
            match state.signal {
                TelemetrySignal::JointPositions => {
                    for (j_idx, label) in joint_labels.iter().enumerate() {
                        let pts: Vec<[f64; 2]> = tel
                            .samples
                            .iter()
                            .filter_map(|s| s.joint_pos_display.get(j_idx).map(|&v| [s.time_s, v]))
                            .collect();
                        let col = JOINT_SERIES_COLORS[j_idx % JOINT_SERIES_COLORS.len()];
                        plot_ui.line(Line::new(label.clone(), pts).color(col).width(1.8_f32));
                    }
                }
                TelemetrySignal::JointVelocities => {
                    for (j_idx, label) in joint_labels.iter().enumerate() {
                        let pts: Vec<[f64; 2]> = tel
                            .samples
                            .iter()
                            .filter_map(|s| s.joint_vel_display.get(j_idx).map(|&v| [s.time_s, v]))
                            .collect();
                        let col = JOINT_SERIES_COLORS[j_idx % JOINT_SERIES_COLORS.len()];
                        plot_ui.line(Line::new(label.clone(), pts).color(col).width(1.8_f32));
                    }
                }
                TelemetrySignal::TcpSpeed => {
                    let pts: Vec<[f64; 2]> = tel
                        .samples
                        .iter()
                        .map(|s| [s.time_s, s.tcp_speed_mm_s])
                        .collect();
                    plot_ui.line(
                        Line::new("TCP Linear Speed (mm/s)", pts)
                            .color(egui::Color32::from_rgb(70, 225, 225))
                            .width(2.2_f32),
                    );
                    if let Some(cmd_spd) = target_cruise_mm_s {
                        plot_ui.hline(
                            HLine::new("SPD × OVRD Target", cmd_spd)
                                .color(egui::Color32::from_rgba_unmultiplied(245, 195, 85, 130))
                                .style(LineStyle::Dashed { length: 6.0 }),
                        );
                    }
                }
            }
        });
    });
}
