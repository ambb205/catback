//! Minimal motor cross-section: stator ring, spinning rotor, reduction
//! gear pair. Deliberately plain — the beauty pass is a later phase (spec).
//! Torque tints the air gap: ACCENT for drive, CYAN for regen.

use super::{ACCENT, CYAN, DIM, PANEL, TEXT};
use catback_sim::MotorState;
use egui::{pos2, vec2, Align2, Color32, CornerRadius, FontId, Sense, Stroke, Ui, Vec2};

pub(crate) fn motor_view(ui: &mut Ui, size: Vec2, m: &MotorState, spin: f64) {
    let (resp, p) = ui.allocate_painter(size, Sense::hover());
    let rect = resp.rect;
    p.rect_filled(rect, CornerRadius::same(8), PANEL);

    let load = (m.torque_nm / m.torque_max_nm).clamp(-1.0, 1.0) as f32;
    let glow = if load >= 0.0 { ACCENT } else { CYAN };
    let glow = Color32::from_rgba_unmultiplied(
        glow.r(),
        glow.g(),
        glow.b(),
        (40.0 + 180.0 * load.abs()) as u8,
    );

    // Stator: outer ring with slot ticks.
    let c = rect.center() - vec2(rect.width() * 0.14, 0.0);
    let r_stator = rect.height() * 0.30;
    p.circle_stroke(c, r_stator, Stroke::new(6.0, DIM));
    for i in 0..24 {
        let a = i as f32 / 24.0 * std::f32::consts::TAU;
        let d = vec2(a.cos(), a.sin());
        p.line_segment(
            [c + d * (r_stator - 8.0), c + d * (r_stator - 2.0)],
            Stroke::new(2.0, DIM),
        );
    }
    // Air gap glow: the torque at work.
    p.circle_stroke(c, r_stator * 0.72, Stroke::new(4.0, glow));

    // Rotor: disc + spokes at the display angle.
    let r_rotor = r_stator * 0.62;
    p.circle_filled(c, r_rotor, Color32::from_rgb(30, 30, 38));
    for i in 0..6 {
        let a = spin as f32 + i as f32 / 6.0 * std::f32::consts::TAU;
        let d = vec2(a.cos(), a.sin());
        p.line_segment([c, c + d * r_rotor * 0.92], Stroke::new(3.0, TEXT));
    }
    p.circle_filled(c, r_rotor * 0.12, TEXT);

    // Reduction pair: pinion on the rotor shaft meshing a big gear.
    let r_pinion = r_stator * 0.22;
    let gc = c + vec2(r_stator + rect.width() * 0.16, rect.height() * 0.10);
    let r_gear = r_pinion * 3.0;
    let pc = gc + vec2(-(r_gear + r_pinion), 0.0);
    gear(&p, pc, r_pinion, spin, 12, TEXT);
    gear(&p, gc, r_gear, -spin / 3.0, 36, DIM);
    p.line_segment([c, pc], Stroke::new(4.0, DIM)); // rotor shaft

    p.text(
        pos2(rect.center().x, rect.top() + 16.0),
        Align2::CENTER_CENTER,
        "MOTOR — PLACEHOLDER VIEW",
        FontId::monospace(11.0),
        DIM,
    );
    let label = if load < -0.02 {
        "REGEN"
    } else if load > 0.02 {
        "DRIVE"
    } else {
        "READY"
    };
    p.text(
        pos2(rect.center().x, rect.bottom() - 18.0),
        Align2::CENTER_CENTER,
        format!("{label}   {:.0} RPM   {:+.0} NM", m.rpm, m.torque_nm),
        FontId::monospace(12.0),
        TEXT,
    );
}

fn gear(p: &egui::Painter, c: egui::Pos2, r: f32, angle: f64, teeth: usize, col: Color32) {
    p.circle_stroke(c, r, Stroke::new(3.0, col));
    for i in 0..teeth {
        let a = angle as f32 + i as f32 / teeth as f32 * std::f32::consts::TAU;
        let d = vec2(a.cos(), a.sin());
        p.line_segment([c + d * r, c + d * (r + 5.0)], Stroke::new(2.0, col));
    }
}
