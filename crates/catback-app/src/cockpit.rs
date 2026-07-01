//! The cockpit: custom-painted retro gauges, LEDs and oscilloscope on egui.

use crate::sim_thread::UiSnapshot;
use catback_audio::AudioParams;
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
    pub audio: AudioParams,
    pub audio_changed: bool,
}

impl Default for Controls {
    fn default() -> Self {
        Self {
            throttle: 0.0,
            ignition: false,
            starter: false,
            dyno: 0.0,
            audio: AudioParams::default(),
            audio_changed: false,
        }
    }
}

pub fn draw(
    root: &mut Ui,
    snap: &UiSnapshot,
    controls: &mut Controls,
    status: &str,
    torque_scale: f64,
) {
    let rev_limit = if snap.gauges.rev_limit_rpm > 0.0 {
        snap.gauges.rev_limit_rpm
    } else {
        8000.0
    };
    let rpm_max = ((rev_limit * 1.2) / 1000.0).ceil() * 1000.0;
    egui::CentralPanel::default()
        .frame(egui::Frame::NONE.fill(BG).inner_margin(egui::Margin::same(14)))
        .show(root, |ui| {
            header(ui, snap, status);
            ui.add_space(12.0);
            ui.horizontal(|ui| {
                gauge(ui, 260.0, "ENGINE SPEED", "RPM", snap.gauges.rpm, 0.0, rpm_max, Some(rev_limit));
                gauge(ui, 190.0, "MANIFOLD PRESSURE", "KPA", snap.gauges.map_kpa, 0.0, 110.0, None);
                gauge(ui, 190.0, "TORQUE", "NM", snap.gauges.torque_nm, -0.25 * torque_scale, torque_scale, None);
                ui.add_space(8.0);
                side_panel(ui, snap, controls);
            });
            ui.add_space(12.0);
            ui.horizontal(|ui| {
                let scope_w = (ui.available_width() - 300.0).max(300.0);
                scope(ui, &snap.scope, scope_w);
                audio_panel(ui, controls);
            });
        });
}

/// Ange-style audio post cluster: five drag-to-adjust knobs.
fn audio_panel(ui: &mut Ui, controls: &mut Controls) {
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
            changed |= knob(ui, "~LF", &mut a.lf_noise, 0.0, 0.5);
            changed |= knob(ui, "~HF", &mut a.hf_noise, 0.0, 0.5);
        });
        controls.audio_changed |= changed;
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
    ui.vertical(|ui| {
        led(ui, snap.gauges.ignition, "IGNITION");
        led(ui, snap.gauges.starter, "STARTER");
        ui.add_space(10.0);
        bar(ui, "THROTTLE", snap.gauges.throttle as f32, CYAN);
        bar(ui, "DYNO LOAD", controls.dyno / 60.0, ACCENT);
        ui.add_space(6.0);
        ui.spacing_mut().slider_width = 160.0;
        ui.add(egui::Slider::new(&mut controls.dyno, 0.0..=60.0).text(mono("NM", 11.0, DIM)));
        ui.add_space(14.0);
        for hint in ["[W]  THROTTLE", "[S]  STARTER (HOLD)", "[I]  IGNITION"] {
            ui.label(mono(hint, 12.0, DIM));
        }
    });
}

fn mono(text: &str, size: f32, color: Color32) -> egui::RichText {
    egui::RichText::new(text).font(FontId::monospace(size)).color(color)
}

fn led(ui: &mut Ui, on: bool, label: &str) {
    ui.horizontal(|ui| {
        let (resp, p) = ui.allocate_painter(vec2(18.0, 18.0), Sense::hover());
        let color = if on { NEEDLE } else { Color32::from_rgb(45, 22, 22) };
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
        let col = if redline.is_some_and(|rl| v >= rl) { WARN } else { TEXT };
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
