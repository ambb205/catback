//! Small painted instruments: needle gauges, drag knobs, LEDs and bars.

use super::{mono, DIM, NEEDLE, PANEL, TEXT, WARN};
use egui::{pos2, vec2, Align2, Color32, CornerRadius, FontId, Sense, Stroke, Ui, Vec2};

#[allow(clippy::too_many_arguments)]
pub(crate) fn gauge(
    ui: &mut Ui,
    size: f32,
    label: &str,
    unit: &str,
    value: f64,
    min: f64,
    max: f64,
    redline: Option<f64>,
) {
    let (resp, p) = ui.allocate_painter(Vec2::splat(size), Sense::hover());
    let rect = resp.rect;
    p.rect_filled(rect, CornerRadius::same(8), PANEL);

    let c = rect.center() + vec2(0.0, size * 0.02);
    let r = size * 0.36;
    // 270° sweep from lower-left to lower-right, clockwise (screen y is down).
    let ang = |t: f32| 0.75 * std::f32::consts::PI + t * 1.5 * std::f32::consts::PI;
    let dir = |a: f32| vec2(a.cos(), a.sin());

    let ticks = 20;
    for i in 0..=ticks {
        let t = i as f32 / ticks as f32;
        let v = min + t as f64 * (max - min);
        let major = i % 2 == 0;
        let col = if redline.is_some_and(|rl| v >= rl) {
            WARN
        } else {
            TEXT
        };
        let a = ang(t);
        let inner = if major { 0.80 } else { 0.87 };
        p.line_segment(
            [c + dir(a) * (r * inner), c + dir(a) * (r * 0.95)],
            Stroke::new(if major { 2.0 } else { 1.0 }, col),
        );
    }

    let t = (((value - min) / (max - min)) as f32).clamp(0.0, 1.0);
    let a = ang(t);
    p.line_segment(
        [c - dir(a) * (r * 0.12), c + dir(a) * (r * 0.70)],
        Stroke::new(2.5, NEEDLE),
    );
    p.circle_filled(c, size * 0.02, TEXT);

    p.text(
        pos2(rect.center().x, rect.top() + 16.0),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(size * 0.05),
        DIM,
    );
    p.text(
        pos2(rect.center().x, rect.bottom() - 20.0),
        Align2::CENTER_CENTER,
        format!("{value:.0} {unit}"),
        FontId::monospace(size * 0.065),
        TEXT,
    );
}

/// Small gauge that adjusts by vertical drag. Returns true when changed.
pub(crate) fn knob(ui: &mut Ui, label: &str, value: &mut f32, min: f32, max: f32) -> bool {
    let size = 64.0;
    let (resp, p) = ui.allocate_painter(Vec2::splat(size), Sense::drag());
    let mut changed = false;
    if resp.dragged() {
        *value = (*value - resp.drag_delta().y * (max - min) / 120.0).clamp(min, max);
        changed = true;
    }
    let rect = resp.rect;
    p.rect_filled(rect, CornerRadius::same(6), PANEL);
    let c = rect.center() + vec2(0.0, 2.0);
    let r = size * 0.30;
    let ang = |t: f32| 0.75 * std::f32::consts::PI + t * 1.5 * std::f32::consts::PI;
    let dir = |a: f32| vec2(a.cos(), a.sin());
    for i in 0..=8 {
        let a = ang(i as f32 / 8.0);
        p.line_segment(
            [c + dir(a) * (r * 0.85), c + dir(a) * r],
            Stroke::new(1.0, DIM),
        );
    }
    let t = ((*value - min) / (max - min)).clamp(0.0, 1.0);
    let a = ang(t);
    p.line_segment([c, c + dir(a) * (r * 0.8)], Stroke::new(2.0, NEEDLE));
    p.text(
        pos2(rect.center().x, rect.top() + 8.0),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(9.0),
        if resp.hovered() { TEXT } else { DIM },
    );
    p.text(
        pos2(rect.center().x, rect.bottom() - 8.0),
        Align2::CENTER_CENTER,
        format!("{value:.2}"),
        FontId::monospace(9.0),
        TEXT,
    );
    changed
}

pub(crate) fn led(ui: &mut Ui, on: bool, label: &str) {
    ui.horizontal(|ui| {
        let (resp, p) = ui.allocate_painter(vec2(18.0, 18.0), Sense::hover());
        let color = if on {
            NEEDLE
        } else {
            Color32::from_rgb(45, 22, 22)
        };
        p.circle_filled(resp.rect.center(), 6.0, color);
        if on {
            p.circle_stroke(resp.rect.center(), 8.0, Stroke::new(1.0, NEEDLE));
        }
        ui.label(mono(label, 13.0, if on { TEXT } else { DIM }));
    });
}

pub(crate) fn bar(ui: &mut Ui, label: &str, frac: f32, color: Color32) {
    ui.horizontal(|ui| {
        let (resp, p) = ui.allocate_painter(vec2(160.0, 14.0), Sense::hover());
        let rect = resp.rect;
        p.rect_filled(rect, CornerRadius::same(3), PANEL);
        let mut fill = rect;
        fill.set_width(rect.width() * frac.clamp(0.0, 1.0));
        p.rect_filled(fill, CornerRadius::same(3), color);
        ui.label(mono(label, 11.0, DIM));
    });
}
