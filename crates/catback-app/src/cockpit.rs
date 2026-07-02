//! The cockpit: custom-painted retro gauges, LEDs and oscilloscope on egui.

use crate::driver::AssistToggles;
use crate::sim_thread::UiSnapshot;
use catback_audio::AudioParams;
use catback_sim::DriveView;
use egui::{
    pos2, vec2, Align2, Color32, CornerRadius, FontId, Pos2, Sense, Shape, Stroke, Ui, Vec2,
};

const BG: Color32 = Color32::from_rgb(11, 11, 14);
const PANEL: Color32 = Color32::from_rgb(18, 18, 23);
const TEXT: Color32 = Color32::from_rgb(224, 226, 230);
const DIM: Color32 = Color32::from_rgb(108, 110, 122);
const NEEDLE: Color32 = Color32::from_rgb(255, 59, 48);
const ACCENT: Color32 = Color32::from_rgb(255, 140, 40);
const CYAN: Color32 = Color32::from_rgb(80, 200, 220);
const WARN: Color32 = Color32::from_rgb(255, 90, 0);

pub struct Controls {
    pub throttle: f32,
    pub ignition: bool,
    pub starter: bool,
    pub dyno: f32,
    /// Dyno speed hold: engage + target rpm (PI brake servo in the sim).
    pub dyno_hold: bool,
    pub dyno_rpm: f32,
    pub audio: AudioParams,
    pub audio_changed: bool,
    pub assists: AssistToggles,
    pub assists_changed: bool,
}

impl Default for Controls {
    fn default() -> Self {
        Self {
            throttle: 0.0,
            ignition: false,
            starter: false,
            dyno: 0.0,
            dyno_hold: false,
            dyno_rpm: 3000.0,
            audio: AudioParams::default(),
            audio_changed: false,
            assists: AssistToggles::default(),
            assists_changed: false,
        }
    }
}

pub fn draw(
    root: &mut Ui,
    snap: &UiSnapshot,
    controls: &mut Controls,
    status: &str,
    torque_scale: f64,
    anim_theta: f64,
    turbo_spin: f64,
) {
    let rev_limit = if snap.gauges.rev_limit_rpm > 0.0 {
        snap.gauges.rev_limit_rpm
    } else {
        8000.0
    };
    let rpm_max = ((rev_limit * 1.2) / 1000.0).ceil() * 1000.0;
    egui::CentralPanel::default()
        .frame(
            egui::Frame::NONE
                .fill(BG)
                .inner_margin(egui::Margin::same(14)),
        )
        .show(root, |ui| {
            header(ui, snap, status);
            ui.add_space(10.0);
            ui.horizontal(|ui| {
                engine_view(ui, vec2(440.0, 440.0), snap, anim_theta, turbo_spin);
                ui.add_space(8.0);
                ui.vertical(|ui| {
                    ui.horizontal(|ui| {
                        let driving = snap.drive.is_some();
                        let (big, small) = if driving {
                            (220.0, 150.0)
                        } else {
                            (240.0, 180.0)
                        };
                        gauge(
                            ui,
                            big,
                            "ENGINE SPEED",
                            "RPM",
                            snap.gauges.rpm,
                            0.0,
                            rpm_max,
                            Some(rev_limit),
                        );
                        if let Some(d) = &snap.drive {
                            gauge(ui, big, "ROAD SPEED", "KM/H", d.speed_kmh, 0.0, 300.0, None);
                        }
                        // The MAP gauge IS the driver's boost gauge on a
                        // turbo engine: vacuum at idle, boost under load —
                        // only its range widens.
                        let map_max = if snap.gauges.turbo.is_some() {
                            250.0
                        } else {
                            110.0
                        };
                        gauge(
                            ui,
                            small,
                            "MANIFOLD PRESSURE",
                            "KPA",
                            snap.gauges.map_kpa,
                            0.0,
                            map_max,
                            None,
                        );
                        gauge(
                            ui,
                            small,
                            "TORQUE",
                            "NM",
                            snap.gauges.torque_nm,
                            -0.25 * torque_scale,
                            torque_scale,
                            None,
                        );
                        if let Some(t) = &snap.gauges.turbo {
                            gauge(
                                ui,
                                small,
                                "TURBO",
                                "KRPM",
                                t.shaft_rpm / 1000.0,
                                0.0,
                                (t.shaft_rpm_max / 1000.0).ceil().max(1.0),
                                Some(t.shaft_rpm_max / 1000.0),
                            );
                        }
                    });
                    ui.add_space(10.0);
                    side_panel(ui, snap, controls);
                });
            });
            ui.add_space(10.0);
            ui.horizontal(|ui| {
                let scope_w = (ui.available_width() - 566.0).max(300.0);
                scope(ui, &snap.scope, scope_w);
                combustion_panel(ui, snap);
                audio_panel(ui, controls, &snap.mic_label);
            });
        });
}

/// Animated cross-section: crank, rods, pistons, valves, combustion glow —
/// plus the exhaust runs as live heat strips (per-cell temperature/pressure).
fn engine_view(ui: &mut Ui, size: Vec2, snap: &UiSnapshot, theta: f64, turbo_spin: f64) {
    use catback_sim::mechanism::CYCLE;

    let (resp, p) = ui.allocate_painter(size, Sense::hover());
    let rect = resp.rect;
    p.rect_filled(rect, CornerRadius::same(8), PANEL);
    p.text(
        pos2(rect.left() + 12.0, rect.top() + 14.0),
        Align2::LEFT_CENTER,
        "ENGINE",
        FontId::monospace(12.0),
        DIM,
    );

    let v = &snap.view;
    let m = &v.mech;
    if m.cylinders.is_empty() {
        return;
    }

    let steel = Color32::from_rgb(150, 154, 164);
    let steel_edge = Color32::from_rgb(205, 209, 218);
    let iron = Color32::from_rgb(110, 114, 126);
    let block = Color32::from_rgb(62, 62, 72);

    let engine_h = size.y * 0.6;
    let c = pos2(rect.center().x, rect.top() + engine_h * 0.88);
    let reach = (m.rod + m.crank_r + m.bore * 1.3) as f32;
    let scale = (engine_h * 0.78) / reach;
    let r_px = m.crank_r as f32 * scale;
    let bore_px = m.bore as f32 * scale;

    p.circle_stroke(c, r_px * 1.18, Stroke::new(2.0, block));

    let dir_at = |ang: f32| vec2(ang.sin(), -ang.cos());
    let d_max = (m.rod + m.crank_r) as f32 * scale;
    let d_min = (m.rod - m.crank_r) as f32 * scale;
    let head_d = d_max + bore_px * 0.55;

    // Walls, head and valves once per distinct bank angle (inline cylinders
    // share a bore in cross-section); valves animate with that bank's first
    // cylinder. Pistons/rods/glow are drawn per cylinder, ghosted.
    let mut drawn_banks: Vec<f32> = Vec::new();
    for &(bank, fire) in &m.cylinders {
        let ba = bank as f32;
        if drawn_banks.iter().any(|b| (b - ba).abs() < 1e-3) {
            continue;
        }
        drawn_banks.push(ba);
        let axis = dir_at(ba);
        let perp = vec2(axis.y, -axis.x);
        for side in [-1.0f32, 1.0] {
            let off = perp * (bore_px * 0.52 * side);
            p.line_segment(
                [c + axis * (d_min * 0.88) + off, c + axis * head_d + off],
                Stroke::new(2.5, block),
            );
        }
        p.line_segment(
            [
                c + axis * head_d - perp * (bore_px * 0.52),
                c + axis * head_d + perp * (bore_px * 0.52),
            ],
            Stroke::new(3.5, block),
        );
        // Valves: intake toward the engine centerline side, exhaust outboard.
        let phi = (theta - fire).rem_euclid(CYCLE);
        let lift = |win: (f64, f64)| -> f32 {
            let pos = (phi - win.0).rem_euclid(CYCLE);
            if pos < win.1 {
                (0.5 * (1.0 - (std::f64::consts::TAU * pos / win.1).cos())) as f32
            } else {
                0.0
            }
        };
        // Intake lives on the valley (centerline) side, exhaust outboard.
        let inboard = if axis.x * perp.x > 0.0 { -1.0f32 } else { 1.0 };
        for (side, l, col) in [
            (inboard, lift(v.intake_window), CYAN),
            (-inboard, lift(v.exhaust_window), ACCENT),
        ] {
            let seat = c + axis * head_d + perp * (bore_px * 0.24 * side);
            let head = seat - axis * (l * bore_px * 0.2 + 2.0);
            p.line_segment([head, head + axis * (bore_px * 0.2)], Stroke::new(2.0, col));
            p.line_segment(
                [
                    head - perp * (bore_px * 0.09),
                    head + perp * (bore_px * 0.09),
                ],
                Stroke::new(3.0, col),
            );
        }
    }

    for (i, &(bank, fire)) in m.cylinders.iter().enumerate() {
        let ba = bank as f32;
        let axis = dir_at(ba);
        let perp = vec2(axis.y, -axis.x);
        let alpha = theta - fire;
        let (sin_a, cos_a) = alpha.sin_cos();
        let d = ((m.crank_r * cos_a
            + (m.rod * m.rod - (m.crank_r * sin_a) * (m.crank_r * sin_a)).sqrt())
            as f32)
            * scale;
        let pin = c + dir_at(ba + alpha as f32) * r_px;

        // Combustion glow between piston crown and head.
        let (t_k, _) = v.chambers.get(i).copied().unwrap_or((300.0, 0.0));
        if t_k > 700.0 {
            let g = heat_color(t_k);
            let a = (((t_k - 700.0) / 1800.0).clamp(0.0, 1.0) * 150.0) as u8;
            let crown = d + bore_px * 0.34;
            if crown < head_d {
                let pts = vec![
                    c + axis * crown - perp * (bore_px * 0.5),
                    c + axis * crown + perp * (bore_px * 0.5),
                    c + axis * head_d + perp * (bore_px * 0.5),
                    c + axis * head_d - perp * (bore_px * 0.5),
                ];
                p.add(Shape::convex_polygon(
                    pts,
                    Color32::from_rgba_unmultiplied(g.r(), g.g(), g.b(), a),
                    Stroke::NONE,
                ));
            }
        }

        // Crank web, rod, piston.
        p.line_segment([c, pin], Stroke::new(bore_px * 0.11, iron));
        let wrist = c + axis * (d + bore_px * 0.15);
        p.line_segment([pin, wrist], Stroke::new(bore_px * 0.08, steel));
        let pw = bore_px * 0.47;
        let ph = bore_px * 0.34;
        let base = c + axis * d;
        let pts = vec![
            base - perp * pw,
            base + perp * pw,
            base + axis * ph + perp * pw,
            base + axis * ph - perp * pw,
        ];
        p.add(Shape::convex_polygon(
            pts,
            Color32::from_rgba_unmultiplied(steel.r(), steel.g(), steel.b(), 215),
            Stroke::new(1.0, steel_edge),
        ));
        p.circle_filled(pin, bore_px * 0.06, steel_edge);
    }
    p.circle_filled(c, r_px * 0.2, iron);

    // Exhaust heat strips: collector → pipe cells → muffler, live T/P per cell.
    let mut y = rect.top() + engine_h + 26.0;
    for (bi, bank) in v.banks.iter().enumerate() {
        let x0 = rect.left() + 16.0;
        let x1 = rect.right() - 16.0;
        p.text(
            pos2(x0, y - 9.0),
            Align2::LEFT_CENTER,
            format!("EXHAUST {}", bi + 1),
            FontId::monospace(9.0),
            DIM,
        );
        let h = 12.0;
        let mut x = x0;
        if let Some(tb) = &bank.turbo {
            // Turbine housing: heat-glow circle with a spinning 4-spoke
            // impeller; a white puff above it on BOV/surge events.
            let cc = pos2(x + 9.0, y + h * 0.5);
            p.circle_filled(cc, 9.0, heat_color(tb.outlet_t));
            p.circle_stroke(cc, 9.0, Stroke::new(1.0, DIM));
            for k in 0..4 {
                let a = turbo_spin as f32 + k as f32 * std::f32::consts::FRAC_PI_2;
                p.line_segment(
                    [cc, cc + vec2(a.cos(), a.sin()) * 7.0],
                    Stroke::new(1.5, PANEL),
                );
            }
            if tb.vent > 0.01 {
                let alpha = ((tb.vent * 6.0).min(1.0) * 200.0) as u8;
                p.circle_filled(
                    cc + vec2(2.0, -14.0),
                    5.0,
                    Color32::from_rgba_unmultiplied(230, 235, 245, alpha),
                );
            }
            x += 24.0;
        }
        let coll_w = 16.0;
        p.rect_filled(
            egui::Rect::from_min_size(pos2(x, y), vec2(coll_w, h)),
            CornerRadius::same(2),
            heat_color(bank.collector_t),
        );
        x += coll_w + 2.0;
        let muff_w = if bank.muffler_t.is_some() { 26.0 } else { 0.0 };
        let cells_w = x1 - x - muff_w - 4.0;
        let n = bank.pipe_cells.len().max(1);
        let cw = cells_w / n as f32;
        for (ci, &(t, pres)) in bank.pipe_cells.iter().enumerate() {
            let col = pressure_tint(heat_color(t), pres);
            p.rect_filled(
                egui::Rect::from_min_size(pos2(x + ci as f32 * cw, y), vec2(cw + 0.5, h)),
                CornerRadius::ZERO,
                col,
            );
        }
        x += cells_w + 4.0;
        if let Some(mt) = bank.muffler_t {
            p.rect_filled(
                egui::Rect::from_min_size(pos2(x, y - 3.0), vec2(muff_w, h + 6.0)),
                CornerRadius::same(3),
                heat_color(mt),
            );
        }
        y += 34.0;
    }
}

/// Black-body-ish palette: ambient → dull red → orange → near-white.
fn heat_color(t_k: f32) -> Color32 {
    let stops: [(f32, [f32; 3]); 5] = [
        (300.0, [30.0, 30.0, 36.0]),
        (600.0, [85.0, 25.0, 18.0]),
        (900.0, [195.0, 65.0, 20.0]),
        (1200.0, [255.0, 150.0, 45.0]),
        (1600.0, [255.0, 230.0, 180.0]),
    ];
    let t = t_k.clamp(stops[0].0, stops[4].0);
    for w in stops.windows(2) {
        let ((t0, c0), (t1, c1)) = (w[0], w[1]);
        if t <= t1 {
            let f = (t - t0) / (t1 - t0);
            return Color32::from_rgb(
                (c0[0] + (c1[0] - c0[0]) * f) as u8,
                (c0[1] + (c1[1] - c0[1]) * f) as u8,
                (c0[2] + (c1[2] - c0[2]) * f) as u8,
            );
        }
    }
    Color32::WHITE
}

/// Brighten with overpressure, darken with rarefaction — makes the pulses
/// visibly travel down the strip.
fn pressure_tint(c: Color32, p_pa: f32) -> Color32 {
    let f = ((p_pa / 101_325.0 - 1.0) * 2.0).clamp(-0.4, 0.9);
    let mix = |ch: u8, toward: f32| -> u8 { (ch as f32 + (toward - ch as f32) * f.abs()) as u8 };
    if f >= 0.0 {
        Color32::from_rgb(mix(c.r(), 255.0), mix(c.g(), 255.0), mix(c.b(), 255.0))
    } else {
        Color32::from_rgb(mix(c.r(), 0.0), mix(c.g(), 0.0), mix(c.b(), 0.0))
    }
}

/// Ange-style audio post cluster: five drag-to-adjust knobs, plus the
/// virtual-mic readout ([M] cycles taps through the gas network).
/// Combustion instruments: chamber-0 pressure vs cycle angle, PV loop,
/// angle-resolved torque, and the fuel/AFR cluster.
fn combustion_panel(ui: &mut Ui, snap: &UiSnapshot) {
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

fn audio_panel(ui: &mut Ui, controls: &mut Controls, mic_label: &str) {
    ui.vertical(|ui| {
        ui.label(mono("AUDIO", 12.0, DIM));
        let a = &mut controls.audio;
        let mut changed = false;
        ui.horizontal(|ui| {
            changed |= knob(ui, "VOL", &mut a.volume, 0.0, 2.0);
            changed |= knob(ui, "CONV", &mut a.convolution, 0.0, 1.0);
            changed |= knob(ui, "BRT", &mut a.brightness, 0.0, 2.0);
        });
        ui.horizontal(|ui| {
            changed |= knob(ui, "~MOD", &mut a.lf_noise, 0.0, 1.0);
            changed |= knob(ui, "~HF", &mut a.hf_noise, 0.0, 0.5);
            changed |= knob(ui, "WHINE", &mut a.whine, 0.0, 1.0);
        });
        controls.audio_changed |= changed;
        if !mic_label.is_empty() {
            ui.label(mono(&format!("[M] MIC· {mic_label}"), 11.0, DIM));
        }
    });
}

/// Small gauge that adjusts by vertical drag. Returns true when changed.
fn knob(ui: &mut Ui, label: &str, value: &mut f32, min: f32, max: f32) -> bool {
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

fn header(ui: &mut Ui, snap: &UiSnapshot, status: &str) {
    ui.horizontal(|ui| {
        ui.label(mono("CATBACK // ENGINE SIMULATOR", 18.0, TEXT));
        ui.add_space(18.0);
        if !snap.car_name.is_empty() {
            ui.label(mono(&snap.car_name, 14.0, ACCENT));
            ui.label(mono("//", 12.0, DIM));
        }
        ui.label(mono(&snap.engine_name, 14.0, CYAN));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(mono(status, 12.0, DIM));
            ui.add_space(16.0);
            let rt = snap.rt_factor;
            let rt_col = if rt < 0.7 { DIM } else { WARN };
            ui.label(mono(&format!("RT/DT {rt:4.2}"), 12.0, rt_col));
        });
    });
}

fn side_panel(ui: &mut Ui, snap: &UiSnapshot, controls: &mut Controls) {
    ui.horizontal(|ui| {
        ui.vertical(|ui| {
            led(ui, snap.gauges.ignition, "IGNITION");
            led(ui, snap.gauges.starter, "STARTER");
            ui.add_space(10.0);
            bar(ui, "THROTTLE", snap.gauges.throttle as f32, CYAN);
            match &snap.drive {
                Some(d) => {
                    bar(ui, "CLUTCH", d.clutch as f32, ACCENT);
                    bar(ui, "BRAKE", d.brake as f32, NEEDLE);
                    ui.add_space(10.0);
                    for hint in [
                        "[W] THROTTLE   [C] CLUTCH",
                        "[SPACE] BRAKE  [R] RESET",
                        "[X]/[Z] SHIFT  [1-6] [N] GEAR",
                        "[S] STARTER    [I] IGNITION",
                        "[G] RIG: TO DYNO",
                    ] {
                        ui.label(mono(hint, 12.0, DIM));
                    }
                }
                None => {
                    bar(ui, "DYNO LOAD", controls.dyno / 60.0, ACCENT);
                    ui.add_space(6.0);
                    ui.spacing_mut().slider_width = 160.0;
                    ui.add_enabled(
                        !controls.dyno_hold,
                        egui::Slider::new(&mut controls.dyno, 0.0..=60.0)
                            .text(mono("NM", 11.0, DIM)),
                    );
                    ui.checkbox(&mut controls.dyno_hold, mono("HOLD RPM", 11.0, DIM));
                    if controls.dyno_hold {
                        let max = (snap.gauges.rev_limit_rpm as f32).max(1000.0);
                        ui.add(
                            egui::Slider::new(&mut controls.dyno_rpm, 500.0..=max)
                                .text(mono("RPM", 11.0, DIM)),
                        );
                    }
                    ui.add_space(14.0);
                    for hint in ["[W]  THROTTLE", "[S]  STARTER (HOLD)", "[I]  IGNITION"] {
                        ui.label(mono(hint, 12.0, DIM));
                    }
                    if snap.can_toggle_rig {
                        ui.label(mono("[G]  RIG: TO CAR", 12.0, DIM));
                    }
                }
            }
        });
        if let Some(d) = &snap.drive {
            ui.add_space(14.0);
            gear_panel(ui, d);
            ui.add_space(14.0);
            assists_panel(ui, controls);
        }
    });
}

/// Big gear letter plus the clutch-slip lamp.
fn gear_panel(ui: &mut Ui, d: &DriveView) {
    ui.vertical(|ui| {
        let (resp, p) = ui.allocate_painter(vec2(84.0, 96.0), Sense::hover());
        let rect = resp.rect;
        p.rect_filled(rect, CornerRadius::same(8), PANEL);
        p.text(
            pos2(rect.center().x, rect.top() + 12.0),
            Align2::CENTER_CENTER,
            "GEAR",
            FontId::monospace(10.0),
            DIM,
        );
        let label = d.gear.map(|g| g.to_string()).unwrap_or_else(|| "N".into());
        let col = if d.clutch_slipping { WARN } else { TEXT };
        p.text(
            rect.center() + vec2(0.0, 10.0),
            Align2::CENTER_CENTER,
            label,
            FontId::monospace(46.0),
            col,
        );
        led(ui, d.clutch_slipping, "SLIP");
    });
}

fn assists_panel(ui: &mut Ui, controls: &mut Controls) {
    ui.vertical(|ui| {
        ui.label(mono("ASSISTS", 12.0, DIM));
        ui.add_space(2.0);
        let a = &mut controls.assists;
        let mut changed = false;
        for (on, label) in [
            (&mut a.launch, "AUTO-CLUTCH LAUNCH"),
            (&mut a.stall_guard, "STALL GUARD"),
            (&mut a.shift_clutch, "AUTO-CLUTCH SHIFT"),
            (&mut a.blip, "AUTO BLIP"),
        ] {
            changed |= ui.checkbox(on, mono(label, 12.0, TEXT)).changed();
        }
        controls.assists_changed |= changed;
    });
}

fn mono(text: &str, size: f32, color: Color32) -> egui::RichText {
    egui::RichText::new(text)
        .font(FontId::monospace(size))
        .color(color)
}

fn led(ui: &mut Ui, on: bool, label: &str) {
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

fn bar(ui: &mut Ui, label: &str, frac: f32, color: Color32) {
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

fn gauge(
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

fn scope(ui: &mut Ui, samples: &[f32], w: f32) {
    let (resp, p) = ui.allocate_painter(vec2(w, 150.0), Sense::hover());
    let rect = resp.rect;
    p.rect_filled(rect, CornerRadius::same(8), PANEL);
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
