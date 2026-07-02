//! Instrument plots: shared grid/tick widget, combustion panel, tailpipe
//! oscilloscope.

use super::{mono, ACCENT, CYAN, DIM, PANEL, TEXT};
use crate::sim_thread::UiSnapshot;
use egui::{pos2, vec2, Align2, Color32, FontId, Pos2, Sense, Shape, Stroke, Ui, Vec2};

/// Shared styling for every cockpit instrument plot.
pub(crate) struct PlotSpec {
    pub label: &'static str,
    pub unit: &'static str,
    pub color: Color32,
    /// Data x-extent (plot_line spaces samples evenly across it).
    pub x_range: (f32, f32),
    /// None = autoscale to data, padded 4%.
    pub y_range: Option<(f32, f32)>,
    pub zero_line: bool,
    /// Suppress x tick labels (e.g. the scope's x axis is just time).
    pub x_ticks: bool,
    /// Extra readout drawn top-right (e.g. "PK 62").
    pub peak: Option<String>,
}

const GRID: Color32 = Color32::from_rgb(30, 30, 37);

/// Largest of 1/2/5×10^k that yields at most `target` ticks over `span`.
fn nice_step(span: f32, target: usize) -> f32 {
    if span <= 0.0 || !span.is_finite() {
        return 1.0;
    }
    let raw = span / target.max(1) as f32;
    let mag = 10f32.powf(raw.log10().floor());
    let norm = raw / mag;
    let nice = if norm <= 1.0 {
        1.0
    } else if norm <= 2.0 {
        2.0
    } else if norm <= 5.0 {
        5.0
    } else {
        10.0
    };
    nice * mag
}

/// Step multiples inside [lo, hi].
fn ticks(lo: f32, hi: f32, step: f32) -> Vec<f32> {
    let mut v = Vec::new();
    let mut t = (lo / step).ceil() * step;
    while t <= hi + step * 1e-3 {
        v.push(t);
        t += step;
    }
    v
}

fn tick_label(v: f32) -> String {
    if v == 0.0 || v.abs() >= 10.0 {
        format!("{v:.0}")
    } else {
        format!("{v:.1}")
    }
}

fn y_extent(spec: &PlotSpec, data: impl Iterator<Item = f32>) -> (f32, f32) {
    if let Some(r) = spec.y_range {
        return r;
    }
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    for d in data {
        lo = lo.min(d);
        hi = hi.max(d);
    }
    let pad = (hi - lo).max(1e-6) * 0.04;
    (lo - pad, hi + pad)
}

/// Panel, grid, tick labels, zero line, title, peak readout.
fn draw_frame(p: &egui::Painter, r: egui::Rect, spec: &PlotSpec, ylo: f32, yhi: f32) {
    p.rect_filled(r, 2.0, PANEL);
    let (x0, x1) = spec.x_range;
    for tx in ticks(x0, x1, nice_step(x1 - x0, 4)) {
        let x = r.left() + r.width() * (tx - x0) / (x1 - x0).max(1e-9);
        p.line_segment([pos2(x, r.top()), pos2(x, r.bottom())], Stroke::new(1.0, GRID));
        if spec.x_ticks && tx > x0 {
            p.text(
                pos2(x - 2.0, r.bottom() - 7.0),
                Align2::RIGHT_CENTER,
                tick_label(tx),
                FontId::monospace(8.0),
                DIM,
            );
        }
    }
    for ty in ticks(ylo, yhi, nice_step(yhi - ylo, 3)) {
        let y = r.bottom() - r.height() * (ty - ylo) / (yhi - ylo).max(1e-9);
        p.line_segment([pos2(r.left(), y), pos2(r.right(), y)], Stroke::new(1.0, GRID));
        p.text(
            pos2(r.left() + 2.0, y - 6.0),
            Align2::LEFT_CENTER,
            tick_label(ty),
            FontId::monospace(8.0),
            DIM,
        );
    }
    if spec.zero_line && ylo < 0.0 && yhi > 0.0 {
        let y = r.bottom() - r.height() * (0.0 - ylo) / (yhi - ylo);
        p.line_segment([pos2(r.left(), y), pos2(r.right(), y)], Stroke::new(1.0, DIM));
    }
    p.text(
        r.left_top() + vec2(4.0, 2.0),
        Align2::LEFT_TOP,
        format!("{} {}", spec.label, spec.unit),
        FontId::monospace(9.0),
        DIM,
    );
    if let Some(pk) = &spec.peak {
        p.text(
            pos2(r.right() - 4.0, r.top() + 2.0),
            Align2::RIGHT_TOP,
            pk,
            FontId::monospace(9.0),
            TEXT,
        );
    }
}

/// One series, samples evenly spaced over spec.x_range.
pub(crate) fn plot_line(ui: &mut Ui, size: Vec2, spec: &PlotSpec, data: &[f32]) {
    let (resp, p) = ui.allocate_painter(size, Sense::hover());
    let r = resp.rect;
    if data.len() < 2 {
        p.rect_filled(r, 2.0, PANEL);
        return;
    }
    let (ylo, yhi) = y_extent(spec, data.iter().copied());
    draw_frame(&p, r, spec, ylo, yhi);
    let pts: Vec<Pos2> = data
        .iter()
        .enumerate()
        .map(|(i, &d)| {
            pos2(
                r.left() + r.width() * i as f32 / (data.len() - 1) as f32,
                r.bottom() - r.height() * (d - ylo) / (yhi - ylo),
            )
        })
        .collect();
    p.add(Shape::line(pts, Stroke::new(1.0, spec.color)));
}

/// Explicit-x series (PV loop, dyno curves). All series share spec.x_range.
pub(crate) fn plot_xy(
    ui: &mut Ui,
    size: Vec2,
    spec: &PlotSpec,
    series: &[(&[f32], &[f32], Color32)],
    closed: bool,
) {
    let (resp, p) = ui.allocate_painter(size, Sense::hover());
    let r = resp.rect;
    if series.iter().all(|(xs, _, _)| xs.len() < 2) {
        p.rect_filled(r, 2.0, PANEL);
        return;
    }
    let (ylo, yhi) = y_extent(spec, series.iter().flat_map(|(_, ys, _)| ys.iter().copied()));
    draw_frame(&p, r, spec, ylo, yhi);
    let (x0, x1) = spec.x_range;
    for (xs, ys, color) in series {
        if xs.len() < 2 {
            continue;
        }
        let pts: Vec<Pos2> = xs
            .iter()
            .zip(ys.iter())
            .map(|(&x, &y)| {
                pos2(
                    r.left() + r.width() * (x - x0) / (x1 - x0).max(1e-9),
                    r.bottom() - r.height() * (y - ylo) / (yhi - ylo),
                )
            })
            .collect();
        let stroke = Stroke::new(1.0, *color);
        if closed {
            p.add(Shape::closed_line(pts, stroke));
        } else {
            p.add(Shape::line(pts, stroke));
        }
    }
}

/// Combustion instruments: P(θ) in bar, PV indicator loop, τ(θ), fuel cluster.
pub(crate) fn combustion_panel(ui: &mut Ui, snap: &UiSnapshot, w: f32) {
    let tr = &snap.trace;
    ui.vertical(|ui| {
        ui.set_width(w);
        ui.label(mono("COMBUSTION", 11.0, DIM));
        if tr.p.len() > 1 && tr.p.len() == tr.v.len() {
            let p_bar: Vec<f32> = tr.p.iter().map(|&p| p * 1e-5).collect();
            let pk = p_bar.iter().copied().fold(f32::MIN, f32::max);
            plot_line(
                ui,
                vec2(w, 52.0),
                &PlotSpec {
                    label: "P(θ)",
                    unit: "BAR",
                    color: CYAN,
                    x_range: (0.0, 720.0),
                    y_range: None,
                    zero_line: false,
                    x_ticks: true,
                    peak: Some(format!("PK {pk:.0}")),
                },
                &p_bar,
            );
            let v_cc: Vec<f32> = tr.v.iter().map(|&v| v * 1e6).collect();
            let (vlo, vhi) = v_cc
                .iter()
                .fold((f32::MAX, f32::MIN), |(lo, hi), &v| (lo.min(v), hi.max(v)));
            plot_xy(
                ui,
                vec2(w, 64.0),
                &PlotSpec {
                    label: "PV",
                    unit: "CC·BAR",
                    color: CYAN,
                    x_range: (vlo, vhi.max(vlo + 1e-6)),
                    y_range: None,
                    zero_line: false,
                    x_ticks: true,
                    peak: None,
                },
                &[(&v_cc, &p_bar, CYAN)],
                true,
            );
            plot_line(
                ui,
                vec2(w, 52.0),
                &PlotSpec {
                    label: "τ(θ)",
                    unit: "NM",
                    color: ACCENT,
                    x_range: (0.0, 720.0),
                    y_range: None,
                    zero_line: true,
                    x_ticks: true,
                    peak: None,
                },
                &tr.torque,
            );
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

/// Tailpipe waveform: normalized amplitude, so fixed ±1 range, no x labels.
pub(crate) fn scope(ui: &mut Ui, samples: &[f32], w: f32, h: f32) {
    plot_line(
        ui,
        vec2(w, h),
        &PlotSpec {
            label: "TAILPIPE FLOW",
            unit: "",
            color: ACCENT,
            x_range: (0.0, 1.0),
            y_range: Some((-1.05, 1.05)),
            zero_line: true,
            x_ticks: false,
            peak: None,
        },
        samples,
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nice_step_picks_1_2_5() {
        assert_eq!(nice_step(10.0, 5), 2.0);
        assert_eq!(nice_step(720.0, 4), 200.0);
        assert_eq!(nice_step(1.0, 3), 0.5);
        assert_eq!(nice_step(0.0, 4), 1.0); // degenerate span guard
    }

    #[test]
    fn ticks_cover_range_on_step_multiples() {
        assert_eq!(ticks(0.0, 720.0, 200.0), vec![0.0, 200.0, 400.0, 600.0]);
        assert_eq!(ticks(-30.0, 80.0, 50.0), vec![0.0, 50.0]);
        assert_eq!(ticks(0.0, 1.0, 0.5), vec![0.0, 0.5, 1.0]);
    }
}
