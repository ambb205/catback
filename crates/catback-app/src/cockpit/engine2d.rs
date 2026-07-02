//! The 2D cross-section engine view + exhaust heat strips (the `[V]`
//! fallback once the 3D hero view lands).

use super::{heat_color, pressure_tint, ACCENT, CYAN, DIM, PANEL};
use crate::sim_thread::UiSnapshot;
use egui::{pos2, vec2, Align2, Color32, CornerRadius, FontId, Sense, Shape, Stroke, Ui, Vec2};

/// Animated cross-section: crank, rods, pistons, valves, combustion glow —
/// plus the exhaust runs as live heat strips (per-cell temperature/pressure).
pub(crate) fn engine_view(ui: &mut Ui, size: Vec2, snap: &UiSnapshot, theta: f64, turbo_spin: f64) {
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
