use crate::ik::{IkTargetState, IkTelemetry};
use crate::kinematics::RobotState;
use crate::scene::GridSettings;
use bevy::prelude::*;
use sysinfo::{ProcessesToUpdate, System, get_current_pid};

#[derive(Resource)]
pub struct AppMetrics {
    sys: System,
    pid: sysinfo::Pid,
    timer: Timer,
    num_cpus: f32,
    pub memory_mb: f32,
    pub cpu_percent: f32,
}

impl Default for AppMetrics {
    fn default() -> Self {
        let pid = get_current_pid().unwrap_or(sysinfo::Pid::from_u32(0));
        let num_cpus = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1) as f32;

        let mut sys = System::new();
        // First sample to record baseline
        sys.refresh_processes(ProcessesToUpdate::Some(&[pid]), true);

        Self {
            sys,
            pid,
            timer: Timer::from_seconds(1.0, TimerMode::Repeating),
            num_cpus,
            memory_mb: 0.0,
            cpu_percent: 0.0,
        }
    }
}

pub fn update_app_metrics(time: Res<Time>, mut metrics: ResMut<AppMetrics>) {
    if metrics.timer.tick(time.delta()).just_finished() {
        let pid = metrics.pid;
        let num_cpus = metrics.num_cpus;
        metrics.sys.refresh_processes(ProcessesToUpdate::Some(&[pid]), true);
        if let Some(process) = metrics.sys.process(pid) {
            let memory_mb = process.memory() as f32 / (1024.0 * 1024.0);
            // sysinfo returns sum of all core percentages (e.g. 180% on 8 cores = 22.5% system CPU)
            let raw_cpu = process.cpu_usage();
            let normalized_cpu = if num_cpus > 0.0 {
                (raw_cpu / num_cpus).clamp(0.0, 100.0)
            } else {
                raw_cpu
            };

            metrics.memory_mb = memory_mb;
            metrics.cpu_percent = normalized_cpu;
        }
    }
}

pub fn show_statusbar(ui: &mut egui::Ui, world: &mut World) {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 12.0;

        if let Some(robot) = world.get_resource::<RobotState>() {
            ui.label(format!(
                "Robot: {} ({}-DOF • {})",
                robot.chain.name,
                robot.chain.dof(),
                robot.chain.convention.label()
            ));
            ui.separator();
            let p = robot.tcp_pose.xyz_mm;
            ui.label(
                egui::RichText::new(format!(
                    "TCP: ({:+.1}, {:+.1}, {:+.1}) mm",
                    p[0], p[1], p[2]
                ))
                .monospace(),
            );
        } else {
            ui.label("Status: Ready");
        }

        ui.separator();

        if let Some(ik) = world.get_resource::<IkTargetState>() {
            match &ik.telemetry {
                IkTelemetry::Idle => {
                    ui.label("IK: Ready (G/R/Esc)");
                }
                IkTelemetry::Solved {
                    elapsed_us,
                    winner,
                    mode,
                    ..
                } => {
                    ui.label(
                        egui::RichText::new(format!(
                            "IK: {elapsed_us} µs ({} • {mode:?})",
                            winner.label()
                        ))
                        .color(egui::Color32::from_rgb(90, 215, 130)),
                    );
                }
                IkTelemetry::Unreachable { .. } => {
                    ui.label(
                        egui::RichText::new("IK: Unreachable")
                            .color(egui::Color32::from_rgb(245, 95, 95)),
                    );
                }
            }
            ui.separator();
        }

        if let Some(runner) = world.get_resource::<crate::melfa::runner::MelfaRunner>() {
            let color = match &runner.status {
                crate::melfa::runner::RunnerStatus::Running => {
                    egui::Color32::from_rgb(85, 225, 130)
                }
                crate::melfa::runner::RunnerStatus::Paused => {
                    egui::Color32::from_rgb(245, 195, 80)
                }
                crate::melfa::runner::RunnerStatus::Fault { .. } => {
                    egui::Color32::from_rgb(245, 95, 95)
                }
                _ => ui.visuals().text_color(),
            };
            let line_suffix = runner
                .active_line
                .map(|ln| format!(" (L{ln})"))
                .unwrap_or_default();
            ui.label(
                egui::RichText::new(format!("MELFA: {}{}", runner.status.label(), line_suffix))
                    .color(color),
            );
            ui.separator();
        }

        if let Some(grip) = world.get_resource::<crate::melfa::GripperState>() {
            let open = grip.is_open(1);
            ui.label(format!("Grip: {}", if open { "OPEN" } else { "CLOSED" }));
            ui.separator();
        }

        if let Some(grid) = world.get_resource::<GridSettings>() {
            ui.label(format!("Grid: {:.2} m", grid.cell_size));
        }

        if let Some(banner) = world
            .get_resource::<crate::storage::StorageManager>()
            .and_then(|s| s.last_status_banner.as_deref())
        {
            ui.separator();
            ui.label(
                egui::RichText::new(banner)
                    .small()
                    .color(egui::Color32::from_rgb(135, 200, 250)),
            );
        } else {
            ui.separator();
            ui.label(
                egui::RichText::new("Keys: F Frame • Space Run/Pause • G/R/Esc Gizmo")
                    .small()
                    .color(egui::Color32::from_gray(145)),
            );
        }

        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            // FPS Counter
            if let Some(time) = world.get_resource::<Time>() {
                let dt = time.delta_secs();
                let fps = if dt > 0.0 { 1.0 / dt } else { 0.0 };
                ui.label(format!("{:.0} FPS", fps));
            }

            ui.separator();

            // CPU & RAM Process Metrics
            if let Some(metrics) = world.get_resource::<AppMetrics>() {
                ui.label(format!("RAM: {:.1} MB", metrics.memory_mb));
                ui.label(format!("CPU: {:.1}%", metrics.cpu_percent));
            }

            ui.separator();
            ui.label("Z-Up Robotics Mode");
        });
    });
}
