//! The cockpit: custom-painted retro gauges, LEDs and oscilloscope on egui.

mod engine2d;
mod gauges;
mod panels;
mod plots;

use crate::driver::AssistToggles;
use crate::sim_thread::UiSnapshot;
use catback_audio::AudioParams;
use egui::{vec2, Color32, FontId, Ui};

pub(crate) const BG: Color32 = Color32::from_rgb(11, 11, 14);
pub(crate) const PANEL: Color32 = Color32::from_rgb(18, 18, 23);
pub(crate) const TEXT: Color32 = Color32::from_rgb(224, 226, 230);
pub(crate) const DIM: Color32 = Color32::from_rgb(108, 110, 122);
pub(crate) const NEEDLE: Color32 = Color32::from_rgb(255, 59, 48);
pub(crate) const ACCENT: Color32 = Color32::from_rgb(255, 140, 40);
pub(crate) const CYAN: Color32 = Color32::from_rgb(80, 200, 220);
pub(crate) const WARN: Color32 = Color32::from_rgb(255, 90, 0);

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

/// Persistent cockpit-side state the App owns across frames.
#[derive(Default)]
pub struct CockpitState {
    pub(crate) dyno: plots::DynoCurve,
    pub(crate) last_engine: String,
}

#[allow(clippy::too_many_arguments)]
pub fn draw(
    root: &mut Ui,
    snap: &UiSnapshot,
    controls: &mut Controls,
    state: &mut CockpitState,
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
    if snap.engine_name != state.last_engine {
        state.last_engine = snap.engine_name.clone();
        state.dyno.clear();
    }
    if snap.gauges.ignition {
        state.dyno.record(snap.gauges.rpm, snap.gauges.torque_nm);
    }
    egui::CentralPanel::default()
        .frame(
            egui::Frame::NONE
                .fill(BG)
                .inner_margin(egui::Margin::same(14)),
        )
        .show(root, |ui| {
            panels::header(ui, snap, status);
            ui.add_space(10.0);
            ui.horizontal(|ui| {
                engine2d::engine_view(ui, vec2(440.0, 440.0), snap, anim_theta, turbo_spin);
                ui.add_space(8.0);
                ui.vertical(|ui| {
                    ui.horizontal(|ui| {
                        let driving = snap.drive.is_some();
                        let (big, small) = if driving {
                            (220.0, 150.0)
                        } else {
                            (240.0, 180.0)
                        };
                        gauges::gauge(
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
                            gauges::gauge(ui, big, "ROAD SPEED", "KM/H", d.speed_kmh, 0.0, 300.0, None);
                        }
                        // The MAP gauge IS the driver's boost gauge on a
                        // turbo engine: vacuum at idle, boost under load —
                        // only its range widens.
                        let map_max = if snap.gauges.turbo.is_some() {
                            250.0
                        } else {
                            110.0
                        };
                        gauges::gauge(
                            ui,
                            small,
                            "MANIFOLD PRESSURE",
                            "KPA",
                            snap.gauges.map_kpa,
                            0.0,
                            map_max,
                            None,
                        );
                        gauges::gauge(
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
                            gauges::gauge(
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
                    panels::side_panel(ui, snap, controls);
                });
            });
            ui.add_space(10.0);
            ui.horizontal(|ui| {
                let scope_w = (ui.available_width() - 866.0).max(300.0);
                plots::scope(ui, &snap.scope, scope_w, 150.0);
                plots::combustion_panel(ui, snap, 250.0);
                plots::dyno_panel(ui, &mut state.dyno, rev_limit, 300.0, 120.0);
                panels::audio_panel(ui, controls, &snap.mic_label);
            });
        });
}

pub(crate) fn mono(text: &str, size: f32, color: Color32) -> egui::RichText {
    egui::RichText::new(text)
        .font(FontId::monospace(size))
        .color(color)
}

/// Black-body-ish palette: ambient → dull red → orange → near-white.
pub(crate) fn heat_color(t_k: f32) -> Color32 {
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
pub(crate) fn pressure_tint(c: Color32, p_pa: f32) -> Color32 {
    let f = ((p_pa / 101_325.0 - 1.0) * 2.0).clamp(-0.4, 0.9);
    let mix = |ch: u8, toward: f32| -> u8 { (ch as f32 + (toward - ch as f32) * f.abs()) as u8 };
    if f >= 0.0 {
        Color32::from_rgb(mix(c.r(), 255.0), mix(c.g(), 255.0), mix(c.b(), 255.0))
    } else {
        Color32::from_rgb(mix(c.r(), 0.0), mix(c.g(), 0.0), mix(c.b(), 0.0))
    }
}
