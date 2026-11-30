//! Vector-painted action button icons for `egui` tables and toolbars.
//!
//! `egui`'s bundled proportional font stack (`Ubuntu-Light` + `NotoEmoji` + `emoji-icon-font`)
//! lacks glyphs for Unicode arrows/symbols such as `↑`, `↓`, `⧉`, `✕`, and `✓`, causing them
//! to render as missing-glyph tofu boxes (`□`). Drawing crisp geometric strokes via `egui::Painter`
//! guarantees sharp rendering at any DPI scale on every OS without external font dependencies.

use egui::{Color32, Pos2, Rect, Response, Sense, Stroke, StrokeKind, Ui, Vec2};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActionIcon {
    MoveUp,
    MoveDown,
    Duplicate,
    Delete,
}

/// Renders a compact `20x18` button with a vector-painted [`ActionIcon`].
pub fn action_icon_button(ui: &mut Ui, icon: ActionIcon, enabled: bool, tooltip: &str) -> Response {
    let desired_size = Vec2::new(20.0, 18.0);
    let sense = if enabled {
        Sense::click()
    } else {
        Sense::hover()
    };
    let (rect, response) = ui.allocate_exact_size(desired_size, sense);

    if ui.is_rect_visible(rect) {
        let visuals = if enabled {
            ui.style().interact(&response)
        } else {
            &ui.style().visuals.widgets.noninteractive
        };

        let bg_fill = if enabled && (response.hovered() || response.is_pointer_button_down_on()) {
            visuals.bg_fill
        } else {
            ui.style().visuals.widgets.inactive.weak_bg_fill
        };

        ui.painter().rect(
            rect.expand(visuals.expansion),
            3.0,
            bg_fill,
            visuals.bg_stroke,
            StrokeKind::Inside,
        );

        let stroke_color = match (enabled, icon) {
            (false, _) => ui.visuals().weak_text_color().gamma_multiply(0.55),
            (true, ActionIcon::Delete) => {
                if response.hovered() {
                    Color32::from_rgb(255, 115, 115)
                } else {
                    Color32::from_rgb(235, 90, 90)
                }
            }
            (true, _) => visuals.fg_stroke.color,
        };
        let stroke = Stroke::new(1.5_f32, stroke_color);
        paint_icon_glyph(ui.painter(), rect, icon, stroke);
    }

    response.on_hover_text(tooltip)
}

fn paint_icon_glyph(painter: &egui::Painter, rect: Rect, icon: ActionIcon, stroke: Stroke) {
    let c = rect.center();
    match icon {
        ActionIcon::MoveUp => {
            let top = Pos2::new(c.x, c.y - 4.5);
            let bot = Pos2::new(c.x, c.y + 4.5);
            painter.line_segment([bot, top], stroke);
            painter.line_segment([Pos2::new(c.x - 3.5, c.y - 1.0), top], stroke);
            painter.line_segment([Pos2::new(c.x + 3.5, c.y - 1.0), top], stroke);
        }
        ActionIcon::MoveDown => {
            let top = Pos2::new(c.x, c.y - 4.5);
            let bot = Pos2::new(c.x, c.y + 4.5);
            painter.line_segment([top, bot], stroke);
            painter.line_segment([Pos2::new(c.x - 3.5, c.y + 1.0), bot], stroke);
            painter.line_segment([Pos2::new(c.x + 3.5, c.y + 1.0), bot], stroke);
        }
        ActionIcon::Duplicate => {
            let back = Rect::from_min_max(Pos2::new(c.x - 4.5, c.y - 4.5), Pos2::new(c.x + 1.5, c.y + 1.5));
            let front = Rect::from_min_max(Pos2::new(c.x - 1.5, c.y - 1.5), Pos2::new(c.x + 4.5, c.y + 4.5));
            painter.line_segment([back.left_bottom(), back.left_top()], stroke);
            painter.line_segment([back.left_top(), back.right_top()], stroke);
            painter.rect_stroke(front, 1.0, stroke, StrokeKind::Inside);
        }
        ActionIcon::Delete => {
            let d = 3.6_f32;
            painter.line_segment([Pos2::new(c.x - d, c.y - d), Pos2::new(c.x + d, c.y + d)], stroke);
            painter.line_segment([Pos2::new(c.x - d, c.y + d), Pos2::new(c.x + d, c.y - d)], stroke);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::Path;

    fn collect_rs_files(dir: &Path, out: &mut Vec<std::path::PathBuf>) {
        if let Ok(entries) = fs::read_dir(dir) {
            for entry in entries.flatten() {
                let path = entry.path();
                if path.is_dir() {
                    collect_rs_files(&path, out);
                } else if path.extension().and_then(|e| e.to_str()) == Some("rs") {
                    out.push(path);
                }
            }
        }
    }

    #[test]
    fn ui_sources_contain_no_missing_font_glyph_codepoints() {
        // Codepoints verified absent from `epaint_default_fonts` proportional stack (`Ubuntu-Light` + `NotoEmoji` + `emoji-icon-font`)
        const FORBIDDEN_UI_GLYPHS: &[(char, &str)] = &[
            ('\u{29C9}', "U+29C9 TWO JOINED SQUARES"),
            ('\u{2715}', "U+2715 MULTIPLICATION X"),
            ('\u{2713}', "U+2713 CHECK MARK"),
            ('\u{2191}', "U+2191 UPWARDS ARROW (missing in proportional font)"),
            ('\u{2193}', "U+2193 DOWNWARDS ARROW (missing in proportional font)"),
            ('\u{25BE}', "U+25BE BLACK DOWN-POINTING SMALL TRIANGLE (missing in proportional font)"),
        ];

        let ui_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("src/ui");
        let mut files = Vec::new();
        collect_rs_files(&ui_dir, &mut files);
        assert!(!files.is_empty());

        for file in files {
            // Skip this test's own doc comment in `icons.rs` by stripping `//!` and `//` lines
            let content = fs::read_to_string(&file).expect("must read UI source file");
            for (line_idx, line) in content.lines().enumerate() {
                let trimmed = line.trim_start();
                if trimmed.starts_with("//") {
                    continue;
                }
                for &(bad_ch, desc) in FORBIDDEN_UI_GLYPHS {
                    assert!(
                        !line.contains(bad_ch),
                        "{}:{} contains unsupported egui font glyph {} — use `ui::icons::action_icon_button` or supported glyphs instead",
                        file.display(),
                        line_idx + 1,
                        desc
                    );
                }
            }
        }
    }
}
