//! Composite panels: header strip, controls/side panel, gear, assists, audio.

use super::gauges::{bar, knob, led};
use super::{mono, Controls, ACCENT, CYAN, DIM, NEEDLE, PANEL, TEXT, WARN};
use crate::sim_thread::UiSnapshot;
use catback_sim::DriveView;
use egui::{pos2, vec2, Align2, CornerRadius, FontId, Sense, Ui};

pub(crate) fn header(ui: &mut Ui, snap: &UiSnapshot, status: &str) {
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

/// Right column: LEDs, pedals/dyno, gear + assists, key hints. An EV drops
/// ignition/starter/clutch/gear for READY + one-pedal hints.
pub(crate) fn controls_column(ui: &mut Ui, snap: &UiSnapshot, controls: &mut Controls) {
    let ev = snap.motor.is_some();
    if ev {
        led(ui, snap.gauges.ignition, "READY");
    } else {
        led(ui, snap.gauges.ignition, "IGNITION");
        led(ui, snap.gauges.starter, "STARTER");
    }
    ui.add_space(10.0);
    bar(
        ui,
        if ev { "PEDAL" } else { "THROTTLE" },
        snap.gauges.throttle as f32,
        CYAN,
    );
    match &snap.drive {
        Some(d) if ev => {
            bar(ui, "BRAKE", d.brake as f32, NEEDLE);
            ui.add_space(10.0);
            for hint in [
                "[W] PEDAL (ONE-PEDAL)",
                "[SPACE] BRAKE  [R] RESET",
                "[G] RIG: TO DYNO",
                "[V] VIEW",
            ] {
                ui.label(mono(hint, 12.0, DIM));
            }
        }
        Some(d) => {
            bar(ui, "CLUTCH", d.clutch as f32, ACCENT);
            bar(ui, "BRAKE", d.brake as f32, NEEDLE);
            ui.add_space(10.0);
            ui.horizontal(|ui| {
                gear_panel(ui, d);
                ui.add_space(10.0);
                assists_panel(ui, controls);
            });
            ui.add_space(10.0);
            for hint in [
                "[W] THROTTLE   [C] CLUTCH",
                "[SPACE] BRAKE  [R] RESET",
                "[X]/[Z] SHIFT  [1-6] [N] GEAR",
                "[S] STARTER    [I] IGNITION",
                "[G] RIG: TO DYNO",
                "[V] VIEW 3D/2D",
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
                egui::Slider::new(&mut controls.dyno, 0.0..=60.0).text(mono("NM", 11.0, DIM)),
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
            if ev {
                for hint in ["[W]  PEDAL", "[V]  VIEW"] {
                    ui.label(mono(hint, 12.0, DIM));
                }
            } else {
                for hint in [
                    "[W]  THROTTLE",
                    "[S]  STARTER (HOLD)",
                    "[I]  IGNITION",
                    "[V]  VIEW 3D/2D",
                ] {
                    ui.label(mono(hint, 12.0, DIM));
                }
            }
            if snap.can_toggle_rig {
                ui.label(mono("[G]  RIG: TO CAR", 12.0, DIM));
            }
        }
    }
}

/// Big gear letter plus the clutch-slip lamp.
pub(crate) fn gear_panel(ui: &mut Ui, d: &DriveView) {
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

pub(crate) fn assists_panel(ui: &mut Ui, controls: &mut Controls) {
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

/// Ange-style audio post cluster: five drag-to-adjust knobs, plus the
/// virtual-mic readout ([M] cycles taps through the gas network).
pub(crate) fn audio_panel(ui: &mut Ui, controls: &mut Controls, mic_label: &str) {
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

/// EV Voice post cluster: five drag knobs (ADR-0015's whole knob surface).
pub(crate) fn motor_audio_panel(ui: &mut Ui, controls: &mut Controls) {
    ui.vertical(|ui| {
        ui.label(mono("EV VOICE", 12.0, DIM));
        let a = &mut controls.motor_audio;
        let mut changed = false;
        ui.horizontal(|ui| {
            changed |= knob(ui, "VOL", &mut a.volume, 0.0, 2.0);
            changed |= knob(ui, "CONV", &mut a.convolution, 0.0, 1.0);
            changed |= knob(ui, "GEAR", &mut a.gear, 0.0, 2.0);
        });
        ui.horizontal(|ui| {
            changed |= knob(ui, "MAG", &mut a.magnetic, 0.0, 2.0);
            changed |= knob(ui, "INV", &mut a.inverter, 0.0, 2.0);
            changed |= knob(ui, "BODY", &mut a.body, 0.0, 2.0);
        });
        controls.motor_audio_changed |= changed;
    });
}
