//! Instrument plots: cycle-angle traces, PV loop, tailpipe oscilloscope.

use super::{mono, ACCENT, CYAN, DIM, PANEL, TEXT};
use crate::sim_thread::UiSnapshot;
use egui::{pos2, vec2, Align2, Color32, FontId, Pos2, Sense, Shape, Stroke, Ui};

/// Combustion instruments: chamber-0 pressure vs cycle angle, PV loop,
/// angle-resolved torque, and the fuel/AFR cluster.
pub(crate) fn combustion_panel(ui: &mut Ui, snap: &UiSnapshot) {
    let tr = &snap.trace;
    ui.vertical(|ui| {
        ui.set_width(250.0);
        ui.label(mono("COMBUSTION", 11.0, DIM));
        if tr.p.len() > 1 && tr.p.len() == tr.v.len() {
            trace_plot(ui, &tr.p, "P(θ)", CYAN);
            pv_plot(ui, &tr.p, &tr.v);
            trace_plot(ui, &tr.torque, "τ(θ)", ACCENT);
        }
        ui.label(mono(
            &format!("AFR {:>4.1}   φ {:>4.2}", snap.gauges.afr, snap.gauges.phi),
            11.0,
            TEXT,
        ));
        ui.label(mono(
            &format!(
                "FUEL {:>5.2} g/s  Σ {:>6.1} g",
                snap.gauges.fuel_gs, snap.gauges.fuel_total_g
            ),
            11.0,
            TEXT,
        ));
    });
}

/// One cycle-angle trace, min–max normalized, with a zero line when bipolar.
fn trace_plot(ui: &mut Ui, data: &[f32], label: &str, color: Color32) {
    let (resp, painter) = ui.allocate_painter(vec2(250.0, 46.0), Sense::hover());
    let r = resp.rect;
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    for &d in data {
        lo = lo.min(d);
        hi = hi.max(d);
    }
    let span = (hi - lo).max(1e-6);
    painter.rect_filled(r, 2.0, PANEL);
    if lo < 0.0 && hi > 0.0 {
        let y0 = r.bottom() - r.height() * (0.0 - lo) / span;
        painter.line_segment(
            [pos2(r.left(), y0), pos2(r.right(), y0)],
            Stroke::new(1.0, DIM),
        );
    }
    let pts: Vec<Pos2> = data
        .iter()
        .enumerate()
        .map(|(i, &d)| {
            pos2(
                r.left() + r.width() * i as f32 / (data.len() - 1) as f32,
                r.bottom() - r.height() * (d - lo) / span,
            )
        })
        .collect();
    painter.add(Shape::line(pts, Stroke::new(1.0, color)));
    painter.text(
        r.left_top() + vec2(4.0, 2.0),
        Align2::LEFT_TOP,
        label,
        FontId::monospace(9.0),
        DIM,
    );
}

/// Indicator diagram: chamber pressure against volume as a closed loop.
fn pv_plot(ui: &mut Ui, p: &[f32], v: &[f32]) {
    let (resp, painter) = ui.allocate_painter(vec2(250.0, 70.0), Sense::hover());
    let r = resp.rect;
    let range = |d: &[f32]| {
        let (mut lo, mut hi) = (f32::MAX, f32::MIN);
        for &x in d {
            lo = lo.min(x);
            hi = hi.max(x);
        }
        (lo, (hi - lo).max(1e-9))
    };
    let (plo, pspan) = range(p);
    let (vlo, vspan) = range(v);
    painter.rect_filled(r, 2.0, PANEL);
    let pts: Vec<Pos2> = (0..p.len())
        .map(|i| {
            pos2(
                r.left() + r.width() * (v[i] - vlo) / vspan,
                r.bottom() - r.height() * (p[i] - plo) / pspan,
            )
        })
        .collect();
    painter.add(Shape::closed_line(pts, Stroke::new(1.0, CYAN)));
    painter.text(
        r.left_top() + vec2(4.0, 2.0),
        Align2::LEFT_TOP,
        "PV",
        FontId::monospace(9.0),
        DIM,
    );
}

pub(crate) fn scope(ui: &mut Ui, samples: &[f32], w: f32) {
    let (resp, p) = ui.allocate_painter(vec2(w, 150.0), Sense::hover());
    let rect = resp.rect;
    p.rect_filled(rect, egui::CornerRadius::same(8), PANEL);
    p.text(
        pos2(rect.left() + 12.0, rect.top() + 14.0),
        Align2::LEFT_CENTER,
        "TAILPIPE FLOW",
        FontId::monospace(12.0),
        DIM,
    );
    let mid = rect.center().y;
    p.line_segment(
        [pos2(rect.left() + 8.0, mid), pos2(rect.right() - 8.0, mid)],
        Stroke::new(1.0, Color32::from_rgb(35, 35, 42)),
    );
    if samples.len() >= 2 {
        let n = samples.len();
        let points: Vec<Pos2> = samples
            .iter()
            .enumerate()
            .map(|(i, &s)| {
                pos2(
                    rect.left() + 8.0 + i as f32 / (n - 1) as f32 * (rect.width() - 16.0),
                    mid - s * rect.height() * 0.42,
                )
            })
            .collect();
        p.add(Shape::line(points, Stroke::new(1.5, ACCENT)));
    }
}
