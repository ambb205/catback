//! The cockpit: custom-painted retro gauges, LEDs and oscilloscope on egui.

mod engine2d;
mod engine3d;
mod gauges;
mod motor2d;
mod panels;
mod plots;

use crate::driver::AssistToggles;
use crate::sim_thread::UiSnapshot;
use catback_audio::{AudioParams, MotorLevels};
use egui::{vec2, Color32, FontId, Ui, Vec2};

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
    /// EV Voice levels (motor chains); mirrors `audio` for engines.
    pub motor_audio: MotorLevels,
    pub motor_audio_changed: bool,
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
            motor_audio: MotorLevels {
                volume: 1.0,
                convolution: 0.4,
                gear: 1.0,
                magnetic: 0.45,
                inverter: 0.2,
                body: 1.0,
            },
            motor_audio_changed: false,
            assists: AssistToggles::default(),
            assists_changed: false,
        }
    }
}

/// Persistent cockpit-side state the App owns across frames.
pub struct CockpitState {
    pub(crate) dyno: plots::DynoCurve,
    pub(crate) last_engine: String,
    pub view3d: bool,
    pub(crate) engine3d: engine3d::Engine3d,
}

impl Default for CockpitState {
    fn default() -> Self {
        Self {
            dyno: plots::DynoCurve::default(),
            last_engine: String::new(),
            view3d: true,
            engine3d: engine3d::Engine3d::new(),
        }
    }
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
    aux_spin: f64,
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
            ui.add_space(8.0);
            let avail = ui.available_size();
            let gap = 10.0;
            let bottom_h = 240.0;
            let main_h = (avail.y - bottom_h - gap).max(320.0);
            let left_w = avail.x * 0.24;
            let center_w = avail.x * 0.44;
            ui.horizontal(|ui| {
                ui.set_height(main_h);
                ui.vertical(|ui| {
                    ui.set_width(left_w);
                    match &snap.motor {
                        Some(m) => gauge_column_motor(ui, snap, m, left_w, main_h),
                        None => {
                            gauge_column(ui, snap, left_w, main_h, rpm_max, rev_limit, torque_scale)
                        }
                    }
                });
                ui.vertical(|ui| {
                    ui.set_width(center_w);
                    hero(ui, vec2(center_w, main_h), snap, state, anim_theta, aux_spin);
                });
                ui.vertical(|ui| {
                    panels::controls_column(ui, snap, controls);
                });
            });
            ui.add_space(gap * 0.5);
            ui.horizontal(|ui| {
                if snap.motor.is_some() {
                    // No combustion panel (a gas-network concept) — the
                    // scope widens and the EV Voice knobs take the corner.
                    let (dyno_w, audio_w) = (300.0, 220.0);
                    let scope_w =
                        (ui.available_width() - dyno_w - audio_w - 2.0 * gap).max(240.0);
                    plots::scope(ui, "EV VOICE", &snap.scope, scope_w, bottom_h - 14.0);
                    plots::dyno_panel(ui, &mut state.dyno, rev_limit, dyno_w, bottom_h - 54.0);
                    panels::motor_audio_panel(ui, controls);
                } else {
                    let (combustion_w, dyno_w, audio_w) = (240.0, 300.0, 220.0);
                    let scope_w = (ui.available_width()
                        - combustion_w
                        - dyno_w
                        - audio_w
                        - 3.0 * gap)
                        .max(240.0);
                    plots::scope(ui, "TAILPIPE FLOW", &snap.scope, scope_w, bottom_h - 14.0);
                    plots::combustion_panel(ui, snap, combustion_w);
                    plots::dyno_panel(ui, &mut state.dyno, rev_limit, dyno_w, bottom_h - 54.0);
                    panels::audio_panel(ui, controls, &snap.mic_label);
                }
            });
        });
}

/// Left column: RPM big, road speed when driving, then the small pairs.
fn gauge_column(
    ui: &mut Ui,
    snap: &UiSnapshot,
    w: f32,
    h: f32,
    rpm_max: f64,
    rev_limit: f64,
    torque_scale: f64,
) {
    let driving = snap.drive.is_some();
    let big = if driving {
        (w * 0.72).min(h * 0.34)
    } else {
        (w * 0.96).min(h * 0.46)
    };
    let small = (w * 0.47).min(h * 0.24);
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
    ui.horizontal(|ui| {
        // The MAP gauge IS the driver's boost gauge on a turbo engine:
        // vacuum at idle, boost under load — only its range widens.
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
    });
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
}

/// EV cluster: power is the hero gauge (regen swings negative), battery
/// bar, motor speed small. The tach yields; there is no redline drama in
/// an EV — the power meter carries the story.
fn gauge_column_motor(
    ui: &mut Ui,
    snap: &UiSnapshot,
    m: &catback_sim::MotorState,
    w: f32,
    h: f32,
) {
    let driving = snap.drive.is_some();
    let big = if driving {
        (w * 0.72).min(h * 0.34)
    } else {
        (w * 0.96).min(h * 0.46)
    };
    let small = (w * 0.47).min(h * 0.24);
    gauges::gauge(
        ui,
        big,
        "POWER",
        "KW",
        m.power_kw,
        -m.regen_power_max_kw,
        m.power_max_kw,
        None,
    );
    if let Some(d) = &snap.drive {
        gauges::gauge(ui, big, "ROAD SPEED", "KM/H", d.speed_kmh, 0.0, 300.0, None);
    }
    ui.horizontal(|ui| {
        gauges::gauge(
            ui,
            small,
            "MOTOR SPEED",
            "KRPM",
            m.rpm / 1000.0,
            0.0,
            (m.rpm_max / 1000.0).ceil(),
            None,
        );
        gauges::gauge(
            ui,
            small,
            "TORQUE",
            "NM",
            m.torque_nm,
            -m.torque_max_nm * 0.6,
            m.torque_max_nm,
            None,
        );
    });
    gauges::bar(
        ui,
        &format!("BATTERY {:>3.0}%", m.soc * 100.0),
        m.soc as f32,
        CYAN,
    );
}

/// Center hero: the 3D engine view, falling back to the 2D cross-section
/// when `[V]`-toggled or when GL is unavailable.
fn hero(
    ui: &mut Ui,
    size: Vec2,
    snap: &UiSnapshot,
    state: &mut CockpitState,
    anim_theta: f64,
    aux_spin: f64,
) {
    // Motors get the minimal placeholder section in both view modes;
    // the artsy pass is a later phase (spec).
    if let Some(m) = &snap.motor {
        motor2d::motor_view(ui, size, m, aux_spin);
        return;
    }
    if state.view3d
        && state
            .engine3d
            .show(ui, size, &snap.view, anim_theta, aux_spin)
    {
        return;
    }
    engine2d::engine_view(ui, size, snap, anim_theta, aux_spin);
    if state.view3d && state.engine3d.failed() {
        ui.label(mono("3D VIEW UNAVAILABLE — 2D FALLBACK", 10.0, WARN));
    }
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
