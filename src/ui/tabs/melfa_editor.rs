//! Dockable MELFA-BASIC V IDE with line-number gutter, active/fault line highlighting,
//! sample program library, transport controls, and controller register/I/O watch.

use std::sync::Arc;

use bevy::prelude::*;
use egui::{Color32, FontId, TextBuffer, TextFormat, text::LayoutJob};

use crate::melfa::{
    GripperState, SampleProgram, TcpTrail,
    runner::{ActiveAction, MelfaRunner, RunnerStatus},
};

pub fn show(ui: &mut egui::Ui, world: &mut World) {
    egui::Frame::central_panel(ui.style()).show(ui, |ui| {
        let mut clear_trail = false;

        let hand1_open = world
            .get_resource::<GripperState>()
            .map(|g| g.is_open(1))
            .unwrap_or(true);

        let Some(mut runner) = world.get_resource_mut::<MelfaRunner>() else {
            ui.label("MelfaRunner resource unavailable.");
            return;
        };

        // 1. Top Transport & Sample Selector Bar
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 5.0;

            let is_running = runner.status == RunnerStatus::Running;
            let run_label = if runner.status == RunnerStatus::Paused {
                "▶ Resume"
            } else {
                "▶ Run"
            };

            let run_btn = egui::Button::new(
                egui::RichText::new(run_label)
                    .strong()
                    .color(if is_running {
                        Color32::from_gray(135)
                    } else {
                        Color32::from_rgb(80, 225, 130)
                    }),
            );
            if ui
                .add_enabled(!is_running, run_btn)
                .on_hover_text("Compile and execute MELFA-BASIC V script at 120 Hz")
                .clicked()
            {
                runner.start_or_resume();
            }

            if ui
                .add_enabled(
                    runner.status.is_active(),
                    egui::Button::new("⏸ Pause"),
                )
                .on_hover_text("Pause script execution mid-trajectory")
                .clicked()
            {
                runner.pause();
            }

            if ui
                .add_enabled(!is_running, egui::Button::new("⏭ Step"))
                .on_hover_text("Execute a single instruction and pause")
                .clicked()
            {
                runner.step_once();
            }

            if ui
                .button("⏹ Stop")
                .on_hover_text("Stop execution and reset program counter to top")
                .clicked()
            {
                runner.reset_cursor();
            }

            if ui
                .button("✓ Verify")
                .on_hover_text("Validate MELFA-BASIC syntax, labels, and FOR/IF blocks")
                .clicked()
            {
                runner.compile_source();
            }

            ui.separator();
            ui.label("OVRD:");
            ui.add(
                egui::DragValue::new(&mut runner.ovrd_pct)
                    .range(1.0..=100.0)
                    .speed(1.0)
                    .max_decimals(0)
                    .suffix("%"),
            )
            .on_hover_text("Live global speed override (1..100%)");

            ui.separator();
            egui::ComboBox::from_id_salt("melfa_sample_picker")
                .selected_text("Load Sample ▾")
                .width(155.0)
                .show_ui(ui, |ui| {
                    for sample in SampleProgram::ALL {
                        if ui.selectable_label(false, sample.label()).clicked() {
                            runner.source_code = sample.source().to_string();
                            runner.compile_source();
                            clear_trail = true;
                        }
                    }
                });

            if ui
                .small_button("Clear Trail")
                .on_hover_text("Clear 3D Tool Center Point path trail")
                .clicked()
            {
                clear_trail = true;
            }
        });

        // 2. Status Pill + Fault Banner (when present)
        ui.add_space(3.0);
        render_status_and_watch_strip(ui, &mut runner, hand1_open);

        if let RunnerStatus::Fault { line, message } = runner.status.clone() {
            ui.add_space(3.0);
            egui::Frame::new()
                .fill(Color32::from_rgba_unmultiplied(150, 28, 34, 95))
                .stroke(egui::Stroke::new(1.0_f32, Color32::from_rgb(235, 85, 85)))
                .corner_radius(4.0)
                .inner_margin(egui::Margin::symmetric(8, 5))
                .show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            egui::RichText::new(format!("FAULT on Line {line}:"))
                                .strong()
                                .color(Color32::from_rgb(255, 165, 165)),
                        );
                        ui.label(
                            egui::RichText::new(&message)
                                .color(Color32::from_rgb(250, 225, 225)),
                        );
                        if ui.small_button("Dismiss").clicked() {
                            runner.reset_cursor();
                        }
                    });
                });
        }

        ui.add_space(4.0);
        ui.separator();

        // 3. Synchronized Line-Number Gutter + Highlighted Monospace Code Editor
        let active_line = match &runner.status {
            RunnerStatus::Running | RunnerStatus::Paused | RunnerStatus::Stepping => {
                runner.active_line
            }
            _ => None,
        };
        let fault_line = match &runner.status {
            RunnerStatus::Fault { line, .. } => Some(*line),
            _ => None,
        };

        let footer_reserve = 56.0_f32;
        let editor_height = (ui.available_height() - footer_reserve).max(110.0);

        egui::ScrollArea::both()
            .id_salt("melfa_ide_code_scroll")
            .max_height(editor_height)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let font_id = FontId::monospace(13.0);
                let line_count = runner.source_code.split('\n').count().max(1);

                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;

                    // Left 1-based line-number & execution cursor gutter
                    let mut gutter_job = LayoutJob::default();
                    for idx in 0..line_count {
                        let ln = idx + 1;
                        let is_fault = fault_line == Some(ln);
                        let is_active = !is_fault && active_line == Some(ln);

                        let prefix = if is_fault {
                            "! "
                        } else if is_active {
                            "▶ "
                        } else {
                            "  "
                        };
                        let fg = if is_fault {
                            Color32::from_rgb(255, 115, 115)
                        } else if is_active {
                            Color32::from_rgb(95, 235, 145)
                        } else {
                            Color32::from_gray(115)
                        };
                        let bg = if is_fault {
                            Color32::from_rgba_unmultiplied(185, 35, 40, 90)
                        } else if is_active {
                            Color32::from_rgba_unmultiplied(35, 155, 80, 80)
                        } else {
                            Color32::TRANSPARENT
                        };

                        let mut text = format!("{prefix}{ln:>3} ");
                        if idx + 1 < line_count {
                            text.push('\n');
                        }
                        gutter_job.append(
                            &text,
                            0.0,
                            TextFormat {
                                font_id: font_id.clone(),
                                color: fg,
                                background: bg,
                                ..Default::default()
                            },
                        );
                    }
                    ui.add(egui::Label::new(gutter_job).selectable(false));

                    // Editable code buffer with MELFA-BASIC syntax coloring & active/fault row background
                    let mut layouter =
                        |ui: &egui::Ui, buf: &dyn TextBuffer, _wrap_width: f32| -> Arc<egui::Galley> {
                            let job = highlight_melfa_source(
                                buf.as_str(),
                                &font_id,
                                active_line,
                                fault_line,
                            );
                            ui.fonts_mut(|f| f.layout_job(job))
                        };

                    let edit = egui::TextEdit::multiline(&mut runner.source_code)
                        .id_salt("melfa_source_editor")
                        .font(font_id.clone())
                        .code_editor()
                        .lock_focus(true)
                        .desired_rows(14)
                        .desired_width(f32::INFINITY)
                        .layouter(&mut layouter);

                    ui.add(edit);
                });
            });

        ui.separator();

        // 4. Compact Controller Console Footer
        egui::ScrollArea::vertical()
            .id_salt("melfa_console_footer")
            .max_height(46.0)
            .stick_to_bottom(true)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                for entry in runner.console_log.iter().rev().take(4).rev() {
                    let color = if entry.contains("FAULT") || entry.contains("Syntax error") {
                        Color32::from_rgb(245, 110, 110)
                    } else {
                        Color32::from_gray(155)
                    };
                    ui.label(egui::RichText::new(entry).monospace().small().color(color));
                }
            });

        if clear_trail && let Some(mut trail) = world.get_resource_mut::<TcpTrail>() {
            trail.clear();
        }
    });
}

fn render_status_and_watch_strip(
    ui: &mut egui::Ui,
    runner: &mut MelfaRunner,
    hand1_open: bool,
) {
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 8.0;

        let (badge_text, badge_col) = match &runner.status {
            RunnerStatus::Stopped => ("● STOPPED", Color32::from_gray(150)),
            RunnerStatus::Running => ("▶ RUNNING", Color32::from_rgb(80, 225, 130)),
            RunnerStatus::Paused => ("⏸ PAUSED", Color32::from_rgb(245, 195, 80)),
            RunnerStatus::Stepping => ("⏭ STEPPING", Color32::from_rgb(110, 195, 250)),
            RunnerStatus::Completed => ("✓ COMPLETED", Color32::from_rgb(95, 210, 165)),
            RunnerStatus::Fault { .. } => ("! FAULT", Color32::from_rgb(245, 95, 95)),
        };
        ui.label(egui::RichText::new(badge_text).monospace().strong().color(badge_col));

        if let Some(ln) = runner.active_line {
            ui.label(egui::RichText::new(format!("Line {ln}")).monospace().small());
        }

        ui.label(
            egui::RichText::new(format!(
                "SPD:{:.0}mm/s  JOVRD:{:.0}%  Servo:{}  Hand1:{}",
                runner.spd_mm_s,
                runner.jovrd_pct,
                if runner.servo_on { "ON" } else { "OFF" },
                if hand1_open { "OPEN" } else { "SHUT" },
            ))
            .monospace()
            .small()
            .color(Color32::from_gray(175)),
        );

        if let Some(ActiveAction::Dwell { remaining_s }) = &runner.active_action {
            ui.label(
                egui::RichText::new(format!("DLY:{remaining_s:.2}s"))
                    .monospace()
                    .small()
                    .color(Color32::from_rgb(130, 200, 250)),
            );
        }

        if !runner.num_vars.is_empty() {
            let vars_summary: String = runner
                .num_vars
                .iter()
                .take(3)
                .map(|(k, v)| format!("{k}={v:.0}"))
                .collect::<Vec<_>>()
                .join(" ");
            ui.label(
                egui::RichText::new(vars_summary)
                    .monospace()
                    .small()
                    .color(Color32::from_rgb(235, 190, 105)),
            );
        }

        ui.separator();
        ui.label(egui::RichText::new("I/O:").small());
        for bit in 1..=2 {
            let inp = runner.m_in(bit);
            if ui
                .small_button(
                    egui::RichText::new(format!("IN{bit}:{}", u8::from(inp)))
                        .monospace()
                        .color(if inp {
                            Color32::from_rgb(90, 225, 135)
                        } else {
                            Color32::from_gray(140)
                        }),
                )
                .on_hover_text(format!("Toggle virtual digital input M_IN({bit})"))
                .clicked()
            {
                runner.set_m_in(bit, !inp);
            }
        }
        for bit in 1..=2 {
            let out = runner.m_out(bit);
            ui.label(
                egui::RichText::new(format!("OUT{bit}:{}", u8::from(out)))
                    .monospace()
                    .small()
                    .color(if out {
                        Color32::from_rgb(250, 195, 75)
                    } else {
                        Color32::from_gray(120)
                    }),
            );
        }
    });
}

fn highlight_melfa_source(
    src: &str,
    font_id: &FontId,
    active_line: Option<usize>,
    fault_line: Option<usize>,
) -> LayoutJob {
    let mut job = LayoutJob {
        wrap: egui::text::TextWrapping {
            max_width: f32::INFINITY,
            ..Default::default()
        },
        ..Default::default()
    };

    let lines: Vec<&str> = src.split('\n').collect();
    for (idx, line) in lines.iter().enumerate() {
        let ln = idx + 1;
        let bg = if fault_line == Some(ln) {
            Color32::from_rgba_unmultiplied(175, 32, 38, 85)
        } else if active_line == Some(ln) {
            Color32::from_rgba_unmultiplied(32, 145, 75, 75)
        } else {
            Color32::TRANSPARENT
        };

        append_highlighted_line(&mut job, line, font_id, bg);
        if idx + 1 < lines.len() {
            job.append(
                "\n",
                0.0,
                TextFormat {
                    font_id: font_id.clone(),
                    color: Color32::from_gray(215),
                    background: bg,
                    ..Default::default()
                },
            );
        }
    }

    job
}

fn append_highlighted_line(job: &mut LayoutJob, line: &str, font_id: &FontId, bg: Color32) {
    // Split inline `' ...` comment outside quotes
    let mut comment_idx = None;
    let mut in_quotes = false;
    for (byte_i, ch) in line.char_indices() {
        match ch {
            '"' => in_quotes = !in_quotes,
            '\'' if !in_quotes => {
                comment_idx = Some(byte_i);
                break;
            }
            _ => {}
        }
    }

    let (code_part, comment_part) = match comment_idx {
        Some(ci) => (&line[..ci], Some(&line[ci..])),
        None => (line, None),
    };

    let bytes = code_part.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        let b = bytes[i];
        if b.is_ascii_whitespace() {
            let start = i;
            while i < bytes.len() && bytes[i].is_ascii_whitespace() {
                i += 1;
            }
            push_span(job, &code_part[start..i], font_id, Color32::from_gray(220), bg);
        } else if b == b'*' && (i == 0 || bytes[i - 1].is_ascii_whitespace()) {
            // Label `*LOOP`
            let start = i;
            i += 1;
            while i < bytes.len() && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                i += 1;
            }
            push_span(
                job,
                &code_part[start..i],
                font_id,
                Color32::from_rgb(198, 145, 255),
                bg,
            );
        } else if b.is_ascii_alphabetic() || b == b'_' {
            let start = i;
            while i < bytes.len()
                && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_' || bytes[i] == b'$')
            {
                i += 1;
            }
            let word = &code_part[start..i];
            let up = word.to_ascii_uppercase();
            if up == "REM" {
                push_span(
                    job,
                    &code_part[start..],
                    font_id,
                    Color32::from_rgb(115, 150, 120),
                    bg,
                );
                break;
            }
            let color = if is_melfa_keyword(&up) {
                Color32::from_rgb(95, 185, 255)
            } else if up == "P_CURR"
                || up == "J_CURR"
                || up.starts_with('P')
                || up.starts_with('J')
            {
                Color32::from_rgb(245, 195, 95)
            } else {
                Color32::from_gray(228)
            };
            push_span(job, word, font_id, color, bg);
        } else if b.is_ascii_digit() || b == b'&' {
            let start = i;
            i += 1;
            while i < bytes.len()
                && (bytes[i].is_ascii_hexdigit() || bytes[i] == b'.' || bytes[i] == b'H' || bytes[i] == b'B')
            {
                i += 1;
            }
            push_span(
                job,
                &code_part[start..i],
                font_id,
                Color32::from_rgb(155, 225, 165),
                bg,
            );
        } else {
            let ch_len = code_part[i..].chars().next().map_or(1, char::len_utf8);
            push_span(
                job,
                &code_part[i..i + ch_len],
                font_id,
                Color32::from_gray(195),
                bg,
            );
            i += ch_len;
        }
    }

    if let Some(comment) = comment_part {
        push_span(
            job,
            comment,
            font_id,
            Color32::from_rgb(115, 150, 120),
            bg,
        );
    }
}

fn push_span(job: &mut LayoutJob, text: &str, font_id: &FontId, color: Color32, bg: Color32) {
    if text.is_empty() {
        return;
    }
    job.append(
        text,
        0.0,
        TextFormat {
            font_id: font_id.clone(),
            color,
            background: bg,
            ..Default::default()
        },
    );
}

fn is_melfa_keyword(up: &str) -> bool {
    matches!(
        up,
        "MOV"
            | "MVS"
            | "MVR"
            | "SPD"
            | "OVRD"
            | "JOVRD"
            | "ACCEL"
            | "CNT"
            | "TORQ"
            | "SERVO"
            | "ON"
            | "OFF"
            | "DLY"
            | "HOPEN"
            | "HCLOSE"
            | "GOTO"
            | "GOSUB"
            | "RETURN"
            | "IF"
            | "THEN"
            | "ELSE"
            | "ENDIF"
            | "FOR"
            | "TO"
            | "STEP"
            | "NEXT"
            | "WHILE"
            | "WEND"
            | "WAIT"
            | "DEF"
            | "POS"
            | "JNT"
            | "INTE"
            | "FLOAT"
            | "DOUBLE"
            | "CHAR"
            | "IO"
            | "BIT"
            | "M_IN"
            | "M_OUT"
            | "END"
            | "HLT"
    )
}
