# Cockpit UI Overhaul Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Rebuild the cockpit around a true-3D hero engine view (mechanism + exhaust + turbo in one GL scene), a responsive centered layout, and real instrument-grade graphs including a live dyno curve.

**Architecture:** All work is in `catback-app` (presentation only; sim crates untouched). `cockpit.rs` splits into a module; the 3D view renders through `egui::PaintCallback` + `eframe::egui_glow` with procedural meshes built from `DrawInfo` and per-bank exhaust topology. Scene building (pure, testable) is separated from GL execution (thin, untestable).

**Tech Stack:** Rust, egui/eframe 0.35 (glow backend, already the default), `glam` 0.30 (new dep, math only), OpenGL 3.3 core via `eframe::glow`.

**Spec:** `docs/superpowers/specs/2026-07-02-cockpit-ui-overhaul-design.md`

## Global Constraints

- Palette is unchanged and shared, verbatim from today's `cockpit.rs`: `BG(11,11,14)`, `PANEL(18,18,23)`, `TEXT(224,226,230)`, `DIM(108,110,122)`, `NEEDLE(255,59,48)`, `ACCENT(255,140,40)`, `CYAN(80,200,220)`, `WARN(255,90,0)`.
- Only new dependency allowed: `glam = "0.30"` in `crates/catback-app/Cargo.toml`. GL types come from `eframe::glow`; callback plumbing from `eframe::egui_glow`. No `egui_extras`, no `three-d`, no `wgpu`.
- Window: default inner size 1600×900, minimum 1200×720, `depth_buffer: 24` in `NativeOptions`.
- 3D style: flat-shaded low-poly + wireframe edge overlay, palette colors, emissive glow — no PBR, no textures. Poly budget < 20k triangles.
- `catback-sim` and `catback-audio` must not be modified by any task.
- Every task: `cargo build` and `cargo clippy --workspace --all-targets` must pass warning-free before commit.
- Monospace type + retro look everywhere; all user-visible text UPPERCASE like existing labels.

## File Structure

| File | Status | Responsibility |
|---|---|---|
| `crates/catback-app/src/cockpit/mod.rs` | new (from split) | `draw()` layout shell, `Controls`, `CockpitState`, palette consts, `mono()`, `heat_color()`, `pressure_tint()` |
| `crates/catback-app/src/cockpit/gauges.rs` | new (from split) | `gauge`, `knob`, `led`, `bar` widgets |
| `crates/catback-app/src/cockpit/panels.rs` | new (from split) | `header`, controls column, `gear_panel`, `assists_panel`, `audio_panel` |
| `crates/catback-app/src/cockpit/plots.rs` | new (from split + new) | shared plot widget, combustion panel, tailpipe scope, `DynoCurve` |
| `crates/catback-app/src/cockpit/engine2d.rs` | new (from split) | today's 2D cross-section + heat strips (the `[V]` fallback) |
| `crates/catback-app/src/cockpit/engine3d/mod.rs` | new | `Engine3d` state, scene assembly (`SceneLayout`, `DrawItem`, per-frame build), `GeomKey` |
| `crates/catback-app/src/cockpit/engine3d/mesh.rs` | new | `MeshData`, primitive builders, tube sweep, slider-crank kinematics, axial slots |
| `crates/catback-app/src/cockpit/engine3d/camera.rs` | new | `OrbitCamera` |
| `crates/catback-app/src/cockpit/engine3d/renderer.rs` | new | GL program, mesh upload, per-frame paint (thin, no logic) |
| `crates/catback-app/src/main.rs` | modify | viewport options, `CockpitState` ownership, `[V]` key, GL-failure fallback status |
| `crates/catback-app/Cargo.toml` | modify | add `glam` |
| `crates/catback-app/src/cockpit.rs` | delete | replaced by the module |

Coordinate system (used everywhere in `engine3d`): **Y up, crank axis along Z, +Z is rearward (exhaust exit), X right.** Bore axis for bank angle `b` is `ang_dir(b) = vec3(sin b, cos b, 0)` — matches the 2D view's `dir_at` with screen-Y flipped. Crank rotation by `θ` is `Mat4::from_rotation_z(-θ)` (so a point placed at `ang_dir(b0)` lands at `ang_dir(b0 + θ)`; there is a unit test for this).

---

### Task 1: Split `cockpit.rs` into the `cockpit/` module

Pure mechanical move — zero behavior change. The app must look pixel-identical after this task.

**Files:**
- Create: `crates/catback-app/src/cockpit/mod.rs`, `gauges.rs`, `panels.rs`, `plots.rs`, `engine2d.rs`
- Delete: `crates/catback-app/src/cockpit.rs`
- `crates/catback-app/src/main.rs` needs no change (`mod cockpit;` resolves to the directory).

**Interfaces:**
- Consumes: current `cockpit.rs` (functions referenced below by name — they exist there today).
- Produces: `cockpit::draw(...)` with today's exact signature; `pub(crate)` items: `mono`, `heat_color`, `pressure_tint`, palette consts, `gauges::{gauge, knob, led, bar}`, `plots::{combustion_panel, scope}`, `panels::{header, side_panel, audio_panel}`, `engine2d::engine_view`.

- [ ] **Step 1: Create the module files and move code**

Move map (function/item → destination; move code verbatim, adjust only `use` lines and visibility):

| Item (in today's `cockpit.rs`) | Destination |
|---|---|
| palette consts `BG, PANEL, TEXT, DIM, NEEDLE, ACCENT, CYAN, WARN` | `mod.rs`, each becomes `pub(crate) const` |
| `Controls` + its `Default` | `mod.rs` (stays `pub`) |
| `draw()` | `mod.rs` (stays `pub`, same signature) |
| `mono()` | `mod.rs`, `pub(crate) fn` |
| `heat_color()`, `pressure_tint()` | `mod.rs`, `pub(crate) fn` (3D reuses them later) |
| `gauge()`, `knob()`, `led()`, `bar()` | `gauges.rs`, all `pub(crate) fn` |
| `header()`, `side_panel()`, `gear_panel()`, `assists_panel()`, `audio_panel()` | `panels.rs`, all `pub(crate) fn` |
| `combustion_panel()`, `trace_plot()`, `pv_plot()`, `scope()` | `plots.rs`; `combustion_panel`/`scope` are `pub(crate)`, the two plot helpers stay private |
| `engine_view()` | `engine2d.rs`, `pub(crate) fn` |

`mod.rs` skeleton (the moved `Controls`/`draw`/`mono`/`heat_color`/`pressure_tint` bodies go where marked):

```rust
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

// pub struct Controls { ... }           // moved verbatim
// impl Default for Controls { ... }     // moved verbatim
// pub fn draw(...) { ... }              // moved verbatim; internal calls become
//                                       //   engine2d::engine_view, gauges::gauge,
//                                       //   panels::{header, side_panel, audio_panel},
//                                       //   plots::{scope, combustion_panel}
// pub(crate) fn mono(...) -> egui::RichText { ... }   // moved verbatim
// pub(crate) fn heat_color(t_k: f32) -> Color32 { ... }     // moved verbatim
// pub(crate) fn pressure_tint(c: Color32, p_pa: f32) -> Color32 { ... } // moved verbatim
```

Each submodule imports what it needs from the parent, e.g. `gauges.rs` starts with:

```rust
use super::{mono, DIM, NEEDLE, PANEL, TEXT, WARN};
use egui::{pos2, vec2, Align2, Color32, CornerRadius, FontId, Sense, Stroke, Ui, Vec2};
```

and `engine2d.rs` with:

```rust
use super::{heat_color, pressure_tint, ACCENT, CYAN, DIM, PANEL};
use crate::sim_thread::UiSnapshot;
use egui::{pos2, vec2, Align2, Color32, CornerRadius, FontId, Pos2, Sense, Shape, Stroke, Ui, Vec2};
```

Fix remaining cross-module references the compiler reports (`panels::side_panel` calls `gauges::{led, bar}` and `panels::{gear_panel, assists_panel}`; `panels::audio_panel` calls `gauges::knob`; `plots::combustion_panel` uses `mono`; `draw` in `mod.rs` qualifies calls with their new module paths).

- [ ] **Step 2: Verify it compiles clean**

Run: `cargo build -p catback-app; cargo clippy -p catback-app --all-targets`
Expected: success, no warnings (unused-import warnings mean a `use` line wasn't trimmed after the move — fix them).

- [ ] **Step 3: Verify pixel-identical behavior**

Run: `cargo run -p catback-app` (loads `engines/thumper.ron`)
Expected: cockpit renders exactly as before — gauges, engine cross-section, exhaust strips, scope, combustion panel, audio knobs. Start the engine (`I` then hold `S`) and confirm the animation runs.

- [ ] **Step 4: Commit**

```bash
git add -A crates/catback-app/src
git commit -m "refactor: split cockpit.rs into cockpit/ module (no behavior change)"
```

### Task 2: Shared plot widget with grids, ticks, units, peak-hold

Replaces the unlabeled min–max squiggles. TDD the tick math (pure), then restyle the four existing plots on top of it.

**Files:**
- Modify: `crates/catback-app/src/cockpit/plots.rs`

**Interfaces:**
- Consumes: `mono`, palette consts from `super`; `UiSnapshot.trace` (`CycleTrace { p, v, torque: Vec<f32> }` — **units: Pa, m³, Nm**, 512 bins over the 720° cycle, bin 0 = chamber-0 firing TDC).
- Produces: `pub(crate) struct PlotSpec`, `pub(crate) fn plot_line(ui, size, &PlotSpec, data: &[f32])`, `pub(crate) fn plot_xy(ui, size, &PlotSpec, series: &[(&[f32], &[f32], Color32)], closed: bool)`, `pub(crate) fn combustion_panel(ui, &UiSnapshot, w: f32)` (width param is new), `pub(crate) fn scope(ui, &[f32], w: f32)`. Task 3 reuses `plot_xy` for the dyno; Task 4 calls the new width-parameterized panels.

- [ ] **Step 1: Write the failing tick-math tests**

Append to `plots.rs`:

```rust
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
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cargo test -p catback-app`
Expected: FAIL to compile — `nice_step`/`ticks` not defined.

- [ ] **Step 3: Implement the plot widget**

Add to `plots.rs` (the two old helpers `trace_plot` and `pv_plot` get deleted in Step 4):

```rust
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
```

- [ ] **Step 4: Restyle the four existing plots onto the widget**

Delete `trace_plot` and `pv_plot`. Replace `combustion_panel` and `scope` with:

```rust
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
```

Update the two call sites in `mod.rs::draw`: `plots::scope(ui, &snap.scope, scope_w, 150.0)` and `plots::combustion_panel(ui, snap, 250.0)`. Ensure `plots.rs` imports: `use super::{mono, ACCENT, CYAN, DIM, PANEL, TEXT};` and `use egui::{pos2, vec2, Align2, Color32, FontId, Pos2, Sense, Shape, Stroke, Ui, Vec2};`.

- [ ] **Step 5: Run tests and build**

Run: `cargo test -p catback-app; cargo clippy -p catback-app --all-targets`
Expected: both tick tests PASS; no warnings.

- [ ] **Step 6: Visual check**

Run: `cargo run -p catback-app`, start the engine.
Expected: P(θ) shows bar-scale ticks and a PK readout; PV loop has cc/bar labeled axes; τ(θ) has a zero line and Nm ticks; scope has grid + centered zero line. Retro look unchanged (PANEL bg, DIM labels, same colors).

- [ ] **Step 7: Commit**

```bash
git add crates/catback-app/src/cockpit
git commit -m "feat: instrument-grade plot widget (grids, ticks, units, peak-hold)"
```

---

### Task 3: Dyno curve (torque + power vs RPM) and `CockpitState`

UI-side max-hold accumulation from existing gauge data. Introduces `CockpitState`, the persistent cockpit-side state bag that Task 9's 3D view also lives in.

**Files:**
- Modify: `crates/catback-app/src/cockpit/plots.rs` (DynoCurve + panel + tests)
- Modify: `crates/catback-app/src/cockpit/mod.rs` (`CockpitState`, `draw` signature)
- Modify: `crates/catback-app/src/main.rs` (own the state, pass it in)

**Interfaces:**
- Consumes: `plot_xy` from Task 2; `snap.gauges.{rpm, torque_nm, ignition, rev_limit_rpm}`; `snap.engine_name`.
- Produces: `pub(crate) struct DynoCurve` with `record(rpm: f64, torque_nm: f64)`, `clear()`, `series() -> (Vec<f32>, Vec<f32>, Vec<f32>)` (rpm, Nm, kW), `peaks() -> Option<((f32, f32), (f32, f32))>` ((kW, rpm), (Nm, rpm)); `pub struct CockpitState` (fields `pub(crate)`, `Default`-constructible); **new draw signature** `pub fn draw(root, snap, controls, state: &mut CockpitState, status, torque_scale, anim_theta, turbo_spin)`; `pub(crate) fn dyno_panel(ui, &mut DynoCurve, rev_limit: f64, w: f32, h: f32)`.

- [ ] **Step 1: Write the failing DynoCurve tests**

Append to the `tests` module in `plots.rs`:

```rust
#[test]
fn dyno_bins_max_hold_and_derives_power() {
    let mut d = DynoCurve::default();
    d.record(3010.0, 100.0);
    d.record(3020.0, 120.0); // same 50-rpm bin, higher torque wins
    d.record(3030.0, 90.0); // lower torque ignored
    let (xs, tq, kw) = d.series();
    assert_eq!(xs, vec![3025.0]); // bin 60 center
    assert_eq!(tq, vec![120.0]);
    // P = τω: 120 Nm · 3020 rpm · π/30 / 1000 = 37.95 kW
    assert!((kw[0] - 37.95).abs() < 0.05);
}

#[test]
fn dyno_ignores_cranking_and_overrun() {
    let mut d = DynoCurve::default();
    d.record(400.0, 50.0); // below 500 rpm: cranking noise
    d.record(3000.0, -20.0); // overrun / engine braking
    assert!(d.series().0.is_empty());
}

#[test]
fn dyno_peaks_and_clear() {
    let mut d = DynoCurve::default();
    d.record(3000.0, 200.0); // 62.8 kW
    d.record(6000.0, 150.0); // 94.2 kW
    let ((kw, kwr), (nm, nmr)) = d.peaks().unwrap();
    assert_eq!(nm, 200.0);
    assert_eq!(nmr, 3025.0);
    assert!((kw - 94.25).abs() < 0.1);
    assert_eq!(kwr, 6025.0);
    d.clear();
    assert!(d.peaks().is_none());
}
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cargo test -p catback-app`
Expected: FAIL to compile — `DynoCurve` not defined.

- [ ] **Step 3: Implement DynoCurve + panel**

Add to `plots.rs`:

```rust
const DYNO_BIN_RPM: f32 = 50.0;

#[derive(Clone, Copy)]
struct DynoBin {
    torque: f32,
    power_kw: f32,
}

/// Live dyno trace: max-hold torque per 50-rpm bin, power derived from the
/// same sample so the two curves stay physically consistent.
#[derive(Default)]
pub(crate) struct DynoCurve {
    bins: Vec<Option<DynoBin>>,
}

impl DynoCurve {
    pub fn record(&mut self, rpm: f64, torque_nm: f64) {
        if rpm < 500.0 || torque_nm <= 0.0 {
            return;
        }
        let bin = (rpm as f32 / DYNO_BIN_RPM) as usize;
        if bin >= self.bins.len() {
            self.bins.resize(bin + 1, None);
        }
        let held = self.bins[bin].map_or(f32::MIN, |b| b.torque);
        if torque_nm as f32 > held {
            let kw = (torque_nm * rpm * std::f64::consts::PI / 30.0 / 1000.0) as f32;
            self.bins[bin] = Some(DynoBin {
                torque: torque_nm as f32,
                power_kw: kw,
            });
        }
    }

    pub fn clear(&mut self) {
        self.bins.clear();
    }

    /// Parallel (rpm, torque Nm, power kW) samples at bin centers.
    pub fn series(&self) -> (Vec<f32>, Vec<f32>, Vec<f32>) {
        let (mut xs, mut tq, mut kw) = (Vec::new(), Vec::new(), Vec::new());
        for (i, b) in self.bins.iter().enumerate() {
            if let Some(b) = b {
                xs.push((i as f32 + 0.5) * DYNO_BIN_RPM);
                tq.push(b.torque);
                kw.push(b.power_kw);
            }
        }
        (xs, tq, kw)
    }

    /// ((peak kW, its rpm), (peak Nm, its rpm)).
    pub fn peaks(&self) -> Option<((f32, f32), (f32, f32))> {
        let (xs, tq, kw) = self.series();
        if xs.is_empty() {
            return None;
        }
        let imax = |v: &[f32]| {
            v.iter()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(b.1))
                .map(|(i, _)| i)
                .unwrap()
        };
        let (ik, it) = (imax(&kw), imax(&tq));
        Some(((kw[ik], xs[ik]), (tq[it], xs[it])))
    }
}

/// Dyno curve panel: torque (accent) + power (cyan) vs rpm, peak readouts.
pub(crate) fn dyno_panel(ui: &mut Ui, dyno: &mut DynoCurve, rev_limit: f64, w: f32, h: f32) {
    ui.vertical(|ui| {
        ui.set_width(w);
        ui.horizontal(|ui| {
            ui.label(mono("DYNO CURVE", 11.0, DIM));
            ui.label(mono("NM", 9.0, ACCENT));
            ui.label(mono("KW", 9.0, CYAN));
            if ui.button(mono("RESET", 9.0, DIM)).clicked() {
                dyno.clear();
            }
        });
        let (xs, tq, kw) = dyno.series();
        let x_max = ((rev_limit.max(1000.0) * 1.2) as f32 / 1000.0).ceil() * 1000.0;
        let peak = dyno.peaks().map(|((kwv, kwr), (nm, nmr))| {
            format!("{kwv:.0}KW@{kwr:.0} · {nm:.0}NM@{nmr:.0}")
        });
        plot_xy(
            ui,
            vec2(w, h),
            &PlotSpec {
                label: "",
                unit: "",
                color: ACCENT,
                x_range: (0.0, x_max),
                y_range: None,
                zero_line: false,
                x_ticks: true,
                peak,
            },
            &[(&xs, &tq, ACCENT), (&xs, &kw, CYAN)],
            false,
        );
    });
}
```

- [ ] **Step 4: Introduce `CockpitState` and wire recording**

In `mod.rs`:

```rust
/// Persistent cockpit-side state the App owns across frames.
#[derive(Default)]
pub struct CockpitState {
    pub(crate) dyno: plots::DynoCurve,
    pub(crate) last_engine: String,
}
```

Change `draw`'s signature to `pub fn draw(root: &mut Ui, snap: &UiSnapshot, controls: &mut Controls, state: &mut CockpitState, status: &str, torque_scale: f64, anim_theta: f64, turbo_spin: f64)` and add at its top (after `rpm_max`):

```rust
    if snap.engine_name != state.last_engine {
        state.last_engine = snap.engine_name.clone();
        state.dyno.clear();
    }
    if snap.gauges.ignition {
        state.dyno.record(snap.gauges.rpm, snap.gauges.torque_nm);
    }
```

Add the panel to the bottom row (after `combustion_panel`, before `audio_panel`): `plots::dyno_panel(ui, &mut state.dyno, rev_limit, 300.0, 120.0);` — `rev_limit` (f64) is already computed at the top of `draw`.

In `main.rs`: add `cockpit: cockpit::CockpitState` field to `App`, init with `cockpit::CockpitState::default()` in `App::new`, and pass `&mut self.cockpit` as the new fourth argument of `cockpit::draw`.

- [ ] **Step 5: Run tests and build**

Run: `cargo test -p catback-app; cargo clippy --workspace --all-targets`
Expected: all tests PASS, no warnings.

- [ ] **Step 6: Visual check**

Run: `cargo run -p catback-app`. Start the engine, enable HOLD RPM and sweep the RPM slider up (or just rev with `W`).
Expected: dyno panel fills in torque/power curves left→right, peak readout updates, RESET empties it. Hot-reload a different engine file (touch `engines/*.ron`) and confirm the curve auto-clears.

- [ ] **Step 7: Commit**

```bash
git add crates/catback-app/src
git commit -m "feat: live dyno curve (max-hold torque+power vs rpm) and CockpitState"
```

### Task 4: Responsive three-column layout + window options

Centers the engine view as the hero (still the 2D view until Task 9 swaps it), makes every size derive from the window, bumps the default window, and adds the depth buffer the 3D view will need.

**Files:**
- Modify: `crates/catback-app/src/main.rs` (viewport options)
- Modify: `crates/catback-app/src/cockpit/mod.rs` (new `draw` layout, `gauge_column`, `hero`)
- Modify: `crates/catback-app/src/cockpit/panels.rs` (`side_panel` → `controls_column`, vertical reflow)

**Interfaces:**
- Consumes: everything from Tasks 1–3.
- Produces: `fn hero(ui, size: Vec2, snap, state, anim_theta: f64, turbo_spin: f64)` in `mod.rs` — Task 9 replaces only this function's body with the 3D/2D dispatch; `pub(crate) fn controls_column(ui, snap, controls)` in `panels.rs`.

- [ ] **Step 1: Window options**

In `main.rs`:

```rust
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1600.0, 900.0])
            .with_min_inner_size([1200.0, 720.0])
            .with_title("CATBACK // ENGINE SIMULATOR"),
        // The 3D engine view renders with depth testing through a glow paint
        // callback; eframe allocates no depth buffer unless asked.
        depth_buffer: 24,
        ..Default::default()
    };
```

- [ ] **Step 2: Rewrite `draw`'s layout in `mod.rs`**

Keep the `rev_limit`/`rpm_max` computation and the Task-3 dyno-recording block, then replace the body of the `CentralPanel` closure:

```rust
        .show(root, |ui| {
            panels::header(ui, snap, status);
            ui.add_space(8.0);
            let avail = ui.available_size();
            let gap = 10.0;
            let bottom_h = 210.0;
            let main_h = (avail.y - bottom_h - gap).max(320.0);
            let left_w = avail.x * 0.24;
            let center_w = avail.x * 0.44;
            ui.horizontal(|ui| {
                ui.set_height(main_h);
                ui.vertical(|ui| {
                    ui.set_width(left_w);
                    gauge_column(ui, snap, left_w, main_h, rpm_max, rev_limit, torque_scale);
                });
                ui.vertical(|ui| {
                    ui.set_width(center_w);
                    hero(ui, vec2(center_w, main_h), snap, state, anim_theta, turbo_spin);
                });
                ui.vertical(|ui| {
                    panels::controls_column(ui, snap, controls);
                });
            });
            ui.add_space(gap * 0.5);
            ui.horizontal(|ui| {
                let (combustion_w, dyno_w, audio_w) = (240.0, 300.0, 220.0);
                let scope_w =
                    (ui.available_width() - combustion_w - dyno_w - audio_w - 3.0 * gap).max(240.0);
                plots::scope(ui, &snap.scope, scope_w, bottom_h - 14.0);
                plots::combustion_panel(ui, snap, combustion_w);
                plots::dyno_panel(ui, &mut state.dyno, rev_limit, dyno_w, bottom_h - 54.0);
                panels::audio_panel(ui, controls, &snap.mic_label);
            });
        });
```

Add the two new functions to `mod.rs`:

```rust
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
    let big = if driving { (w * 0.72).min(h * 0.34) } else { (w * 0.96).min(h * 0.46) };
    let small = (w * 0.47).min(h * 0.24);
    gauges::gauge(ui, big, "ENGINE SPEED", "RPM", snap.gauges.rpm, 0.0, rpm_max, Some(rev_limit));
    if let Some(d) = &snap.drive {
        gauges::gauge(ui, big, "ROAD SPEED", "KM/H", d.speed_kmh, 0.0, 300.0, None);
    }
    ui.horizontal(|ui| {
        let map_max = if snap.gauges.turbo.is_some() { 250.0 } else { 110.0 };
        gauges::gauge(ui, small, "MANIFOLD PRESSURE", "KPA", snap.gauges.map_kpa, 0.0, map_max, None);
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

/// Center hero: the engine view. Task 9 makes this dispatch 3D-with-fallback;
/// until then it hosts the 2D cross-section at hero size.
fn hero(
    ui: &mut Ui,
    size: Vec2,
    snap: &UiSnapshot,
    state: &mut CockpitState,
    anim_theta: f64,
    turbo_spin: f64,
) {
    let _ = state;
    engine2d::engine_view(ui, size, snap, anim_theta, turbo_spin);
}
```

(The `MANIFOLD PRESSURE`/`TORQUE`/`TURBO`/road-speed gauge calls move out of `draw` — delete them there.)

- [ ] **Step 3: Reflow `side_panel` into `controls_column` in `panels.rs`**

Rename and restack vertically (gear + assists side by side beneath the bars when driving; contents otherwise verbatim from today's `side_panel`):

```rust
/// Right column: LEDs, pedals/dyno, gear + assists, key hints.
pub(crate) fn controls_column(ui: &mut Ui, snap: &UiSnapshot, controls: &mut Controls) {
    gauges::led(ui, snap.gauges.ignition, "IGNITION");
    gauges::led(ui, snap.gauges.starter, "STARTER");
    ui.add_space(10.0);
    gauges::bar(ui, "THROTTLE", snap.gauges.throttle as f32, CYAN);
    match &snap.drive {
        Some(d) => {
            gauges::bar(ui, "CLUTCH", d.clutch as f32, ACCENT);
            gauges::bar(ui, "BRAKE", d.brake as f32, NEEDLE);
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
            gauges::bar(ui, "DYNO LOAD", controls.dyno / 60.0, ACCENT);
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
            for hint in [
                "[W]  THROTTLE",
                "[S]  STARTER (HOLD)",
                "[I]  IGNITION",
                "[V]  VIEW 3D/2D",
            ] {
                ui.label(mono(hint, 12.0, DIM));
            }
            if snap.can_toggle_rig {
                ui.label(mono("[G]  RIG: TO CAR", 12.0, DIM));
            }
        }
    }
}
```

(The `[V]` hint lands now; the key starts working in Task 9.) Update `mod.rs::draw` to call `panels::controls_column` — the old wrapping `ui.horizontal`/`ui.vertical` from `side_panel` is gone.

- [ ] **Step 4: Build clean**

Run: `cargo build -p catback-app; cargo clippy --workspace --all-targets`
Expected: success, no warnings.

- [ ] **Step 5: Visual check at three window sizes**

Run: `cargo run -p catback-app`
Expected: 1600×900 default — engine view centered as hero, gauges left, controls right, instrument strip along the bottom. Resize to fullscreen and down to the 1200×720 minimum: columns scale, nothing overlaps or clips, window refuses to shrink below the minimum. Repeat once with a car config (`cargo run -p catback-app -- cars/<any>.ron`) to check the driving variant (road speed gauge, gear + assists).

- [ ] **Step 6: Commit**

```bash
git add crates/catback-app/src
git commit -m "feat: responsive centered cockpit layout, 1600x900 default, depth buffer"
```

---

### Task 5: `glam` dependency and the orbit camera

Pure math, fully unit-tested. Creates the `engine3d` module skeleton.

**Files:**
- Modify: `crates/catback-app/Cargo.toml`
- Create: `crates/catback-app/src/cockpit/engine3d/mod.rs` (skeleton), `crates/catback-app/src/cockpit/engine3d/camera.rs`
- Modify: `crates/catback-app/src/cockpit/mod.rs` (add `mod engine3d;`)

**Interfaces:**
- Consumes: `glam::{Mat4, Vec3}`, `egui::Vec2` (drag deltas).
- Produces: `pub(crate) struct OrbitCamera` with `frame(center: Vec3, radius: f32) -> Self`, `update(&mut self, dt: f32)`, `drag(&mut self, delta: egui::Vec2)`, `zoom(&mut self, scroll: f32)`, `reset(&mut self)`, `eye(&self) -> Vec3`, `view_proj(&self, aspect: f32) -> Mat4`. Task 7 consumes `view_proj`; Task 9 wires the inputs.

- [ ] **Step 1: Add the dependency and module skeleton**

`Cargo.toml`: add `glam = "0.30"` under `[dependencies]`.

`cockpit/engine3d/mod.rs`:

```rust
//! True-3D hero engine view: procedural meshes, orbit camera, glow renderer.
// TODO(Task 9): remove this allow once the renderer consumes the module.
#![allow(dead_code)]

pub(crate) mod camera;
```

Add `mod engine3d;` to `cockpit/mod.rs`. (The `allow` keeps clippy green while the module grows across Tasks 5–8; Task 9 removes it.)

- [ ] **Step 2: Write the failing camera tests**

`cockpit/engine3d/camera.rs`, tests first:

```rust
#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Vec3, Vec4};

    #[test]
    fn eye_sits_at_dist_from_target() {
        let c = OrbitCamera::frame(Vec3::new(1.0, 2.0, 3.0), 2.0);
        assert!((c.eye().distance(Vec3::new(1.0, 2.0, 3.0)) - c.dist).abs() < 1e-4);
    }

    #[test]
    fn target_projects_to_clip_center() {
        let c = OrbitCamera::frame(Vec3::new(0.5, -0.2, 4.0), 1.5);
        let clip = c.view_proj(1.6) * Vec4::new(0.5, -0.2, 4.0, 1.0);
        let ndc = clip / clip.w;
        assert!(ndc.x.abs() < 1e-4 && ndc.y.abs() < 1e-4);
        assert!(ndc.z > -1.0 && ndc.z < 1.0);
    }

    #[test]
    fn drag_disables_auto_and_clamps_pitch() {
        let mut c = OrbitCamera::frame(Vec3::ZERO, 1.0);
        assert!(c.auto);
        c.drag(egui::vec2(0.0, 1e6));
        assert!(!c.auto);
        assert!((c.pitch - 1.35).abs() < 1e-4);
    }

    #[test]
    fn zoom_clamps_to_home_band() {
        let mut c = OrbitCamera::frame(Vec3::ZERO, 1.0);
        let home = c.dist;
        c.zoom(1e6);
        assert!((c.dist - home * 0.3).abs() < 1e-3);
        c.zoom(-1e6);
        assert!((c.dist - home * 4.0).abs() < 1e-2);
    }

    #[test]
    fn reset_restores_home_and_auto() {
        let mut c = OrbitCamera::frame(Vec3::ZERO, 1.0);
        let (yaw0, dist0) = (c.yaw, c.dist);
        c.drag(egui::vec2(50.0, 30.0));
        c.zoom(300.0);
        c.reset();
        assert!(c.auto && (c.yaw - yaw0).abs() < 1e-6 && (c.dist - dist0).abs() < 1e-6);
    }

    #[test]
    fn update_orbits_only_when_auto() {
        let mut c = OrbitCamera::frame(Vec3::ZERO, 1.0);
        let y0 = c.yaw;
        c.update(1.0);
        assert!((c.yaw - y0).abs() > 0.1);
        c.drag(egui::vec2(1.0, 0.0));
        let y1 = c.yaw;
        c.update(1.0);
        assert_eq!(c.yaw, y1);
    }
}
```

- [ ] **Step 3: Run tests to verify they fail**

Run: `cargo test -p catback-app`
Expected: FAIL to compile — `OrbitCamera` not defined.

- [ ] **Step 4: Implement the camera**

Top of `camera.rs`:

```rust
//! Orbit camera: slow auto-spin until the user grabs it.

use glam::{Mat4, Vec3};

const AUTO_RATE: f32 = 0.25; // rad/s
const PITCH_MAX: f32 = 1.35;

pub(crate) struct OrbitCamera {
    pub yaw: f32,
    pub pitch: f32,
    pub dist: f32,
    pub target: Vec3,
    pub auto: bool,
    home: (f32, f32, f32), // (yaw, pitch, dist)
}

impl OrbitCamera {
    /// Frame a bounding sphere: 3/4 view, distance scaled to fit.
    pub fn frame(center: Vec3, radius: f32) -> Self {
        let dist = (radius * 2.4).max(0.1);
        Self {
            yaw: 0.7,
            pitch: 0.32,
            dist,
            target: center,
            auto: true,
            home: (0.7, 0.32, dist),
        }
    }

    pub fn update(&mut self, dt: f32) {
        if self.auto {
            self.yaw = (self.yaw + AUTO_RATE * dt) % std::f32::consts::TAU;
        }
    }

    pub fn drag(&mut self, delta: egui::Vec2) {
        self.auto = false;
        self.yaw -= delta.x * 0.01;
        self.pitch = (self.pitch + delta.y * 0.01).clamp(-PITCH_MAX, PITCH_MAX);
    }

    /// Positive scroll zooms in. Clamped to [0.3, 4]× the framing distance.
    pub fn zoom(&mut self, scroll: f32) {
        let (_, _, d0) = self.home;
        self.dist = (self.dist * (-scroll * 0.0015).exp()).clamp(d0 * 0.3, d0 * 4.0);
    }

    pub fn reset(&mut self) {
        let (y, p, d) = self.home;
        (self.yaw, self.pitch, self.dist) = (y, p, d);
        self.auto = true;
    }

    pub fn eye(&self) -> Vec3 {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        self.target + Vec3::new(sy * cp, sp, cy * cp) * self.dist
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        let view = Mat4::look_at_rh(self.eye(), self.target, Vec3::Y);
        let proj = Mat4::perspective_rh_gl(
            45f32.to_radians(),
            aspect.max(0.1),
            self.dist * 0.02,
            self.dist * 20.0,
        );
        proj * view
    }
}
```

- [ ] **Step 5: Run tests**

Run: `cargo test -p catback-app; cargo clippy --workspace --all-targets`
Expected: all 6 camera tests PASS, no warnings.

- [ ] **Step 6: Commit**

```bash
git add crates/catback-app/Cargo.toml crates/catback-app/src Cargo.lock
git commit -m "feat: glam dep and unit-tested orbit camera for the 3D engine view"
```

### Task 6: Mesh primitives and slider-crank kinematics

Pure CPU geometry, fully unit-tested, no GL. Everything downstream (Tasks 7–9) builds on these.

**Files:**
- Create: `crates/catback-app/src/cockpit/engine3d/mesh.rs`
- Modify: `crates/catback-app/src/cockpit/engine3d/mod.rs` (add `pub(crate) mod mesh;`)

**Interfaces:**
- Consumes: `glam::{Mat4, Vec3}`.
- Produces: `pub(crate) struct MeshData { positions: Vec<Vec3>, normals: Vec<Vec3>, colors: Vec<[f32;4]>, tris: Vec<u32>, lines: Vec<u32>, seg_spans: Vec<(u32, u32)> }`; builders `box_mesh(half: Vec3, color) -> MeshData`, `cylinder_mesh(r, half_h, sides, color) -> MeshData` (axis Y), `sphere_mesh(r, color) -> MeshData`, `tube_mesh(path: &[Vec3], r, sides, color) -> MeshData`; helpers `transform(&mut MeshData, Mat4)`, `merge(&mut MeshData, MeshData)`, `rgba(Color32, a: f32) -> [f32;4]`; kinematics `ang_dir(a: f32) -> Vec3`, `crank_rot(theta: f32) -> Mat4`, `piston_travel(crank_r, rod, alpha) -> f32`, `rod_matrix(pin: Vec3, wrist: Vec3) -> Mat4`, `axial_slots(cylinders: &[(f64, f64)], bore: f32) -> Vec<f32>`.

- [ ] **Step 1: Write the failing tests**

`mesh.rs` test module:

```rust
#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Vec3, Vec4};

    /// Structural invariants every builder must satisfy.
    fn check(m: &MeshData) {
        assert_eq!(m.positions.len(), m.normals.len());
        assert_eq!(m.positions.len(), m.colors.len());
        assert_eq!(m.tris.len() % 3, 0);
        assert_eq!(m.lines.len() % 2, 0);
        let n = m.positions.len() as u32;
        assert!(m.tris.iter().chain(m.lines.iter()).all(|&i| i < n));
        assert!(m.normals.iter().all(|nm| (nm.length() - 1.0).abs() < 1e-3));
    }

    #[test]
    fn box_counts() {
        let m = box_mesh(Vec3::new(1.0, 2.0, 3.0), [1.0; 4]);
        check(&m);
        assert_eq!(m.positions.len(), 24); // 6 faces x 4 verts, flat-shaded
        assert_eq!(m.tris.len(), 36); // 12 tris
        assert_eq!(m.lines.len(), 48); // 6 faces x 4 outline edges
    }

    #[test]
    fn cylinder_and_sphere_are_wellformed() {
        check(&cylinder_mesh(0.5, 1.0, 8, [1.0; 4]));
        check(&sphere_mesh(0.5, [1.0; 4]));
    }

    #[test]
    fn tube_spans_map_one_per_segment() {
        let path: Vec<Vec3> = (0..5).map(|i| Vec3::new(0.0, 0.0, i as f32)).collect();
        let m = tube_mesh(&path, 0.1, 6, [1.0; 4]);
        check(&m);
        assert_eq!(m.seg_spans.len(), 4); // 5 points -> 4 segments
        for &(_, count) in &m.seg_spans {
            assert_eq!(count, 24); // 6 sides x 4 verts per quad
        }
        // First ring hugs the first path point.
        let (start, count) = m.seg_spans[0];
        let ring0: Vec<Vec3> = (start..start + count)
            .map(|i| m.positions[i as usize])
            .filter(|p| p.z < 0.5)
            .collect();
        let mean = ring0.iter().sum::<Vec3>() / ring0.len() as f32;
        assert!(mean.distance(path[0]) < 0.05);
    }

    #[test]
    fn merge_offsets_indices_and_spans() {
        let mut a = box_mesh(Vec3::ONE, [1.0; 4]);
        let base = a.positions.len() as u32;
        let path = [Vec3::ZERO, Vec3::Z, Vec3::Z * 2.0];
        merge(&mut a, tube_mesh(&path, 0.1, 6, [1.0; 4]));
        check(&a);
        assert_eq!(a.seg_spans.len(), 2);
        assert!(a.seg_spans[0].0 >= base);
    }

    #[test]
    fn piston_travel_hits_tdc_and_bdc() {
        let (r, rod) = (0.045_f32, 0.15_f32);
        assert!((piston_travel(r, rod, 0.0) - (rod + r)).abs() < 1e-6);
        assert!((piston_travel(r, rod, std::f32::consts::PI) - (rod - r)).abs() < 1e-6);
    }

    #[test]
    fn rod_matrix_maps_unit_rod_onto_pin_wrist() {
        let pin = Vec3::new(0.03, 0.02, 0.1);
        let wrist = pin + Vec3::new(-0.02, 0.14, 0.0);
        let len = (wrist - pin).length();
        let out = rod_matrix(pin, wrist) * Vec4::new(0.0, len, 0.0, 1.0);
        assert!(out.truncate().distance(wrist) < 1e-5);
    }

    #[test]
    fn crank_rot_advances_ang_dir() {
        let p = crank_rot(0.7) * ang_dir(0.3).extend(1.0);
        assert!(p.truncate().distance(ang_dir(1.0)) < 1e-5);
    }

    #[test]
    fn axial_slots_inline_symmetric_v_interleaved() {
        let bore = 0.08_f32;
        let i4: Vec<(f64, f64)> = (0..4).map(|i| (0.0, i as f64)).collect();
        let z = axial_slots(&i4, bore);
        assert!(z.iter().sum::<f32>().abs() < 1e-4); // centered
        assert!((z[1] - z[0] - 1.15 * bore).abs() < 1e-4); // slot spacing
        let v8: Vec<(f64, f64)> = (0..8)
            .map(|i| (if i % 2 == 0 { -0.7854 } else { 0.7854 }, i as f64))
            .collect();
        let zv = axial_slots(&v8, bore);
        assert!((zv[1] - zv[0] - 0.4 * 1.15 * bore).abs() < 1e-4); // bank offset
        assert!((zv[2] - zv[0] - 1.15 * bore).abs() < 1e-4); // same-bank spacing
    }
}
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cargo test -p catback-app`
Expected: FAIL to compile — `MeshData` etc. not defined.

- [ ] **Step 3: Implement**

`mesh.rs` body:

```rust
//! Procedural low-poly meshes + slider-crank kinematics for the 3D view.
//! Flat shading: vertices are duplicated per face with per-face normals.
//! Coordinate frame: Y up, crank axis = Z (+Z rearward), bore axis for bank
//! angle b is `ang_dir(b)` — the 2D view's convention with screen-Y flipped.

use egui::Color32;
use glam::{Mat4, Vec3};

pub(crate) struct MeshData {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub colors: Vec<[f32; 4]>,
    pub tris: Vec<u32>,
    pub lines: Vec<u32>,
    /// Tube segments as (first vertex, vertex count), for per-cell recolor.
    pub seg_spans: Vec<(u32, u32)>,
}

impl MeshData {
    pub fn new() -> Self {
        Self {
            positions: Vec::new(),
            normals: Vec::new(),
            colors: Vec::new(),
            tris: Vec::new(),
            lines: Vec::new(),
            seg_spans: Vec::new(),
        }
    }

    fn push_vert(&mut self, p: Vec3, n: Vec3, c: [f32; 4]) -> u32 {
        self.positions.push(p);
        self.normals.push(n);
        self.colors.push(c);
        (self.positions.len() - 1) as u32
    }

    /// Flat-shaded quad; `outline` adds its 4 edges to the line set.
    fn push_quad(&mut self, corners: [Vec3; 4], n: Vec3, c: [f32; 4], outline: bool) {
        let i: Vec<u32> = corners.iter().map(|&p| self.push_vert(p, n, c)).collect();
        self.tris.extend([i[0], i[1], i[2], i[0], i[2], i[3]]);
        if outline {
            self.lines
                .extend([i[0], i[1], i[1], i[2], i[2], i[3], i[3], i[0]]);
        }
    }

    fn push_tri(&mut self, corners: [Vec3; 3], n: Vec3, c: [f32; 4]) {
        let i: Vec<u32> = corners.iter().map(|&p| self.push_vert(p, n, c)).collect();
        self.tris.extend(i);
    }

    /// Standalone outline (ring boundaries etc.); adds its own vertices.
    fn push_poly_line(&mut self, pts: &[Vec3], closed: bool, c: [f32; 4]) {
        let idx: Vec<u32> = pts.iter().map(|&p| self.push_vert(p, Vec3::Y, c)).collect();
        for w in idx.windows(2) {
            self.lines.extend([w[0], w[1]]);
        }
        if closed && idx.len() > 2 {
            self.lines.extend([*idx.last().unwrap(), idx[0]]);
        }
    }
}

pub(crate) fn box_mesh(half: Vec3, c: [f32; 4]) -> MeshData {
    let mut m = MeshData::new();
    let faces: [(Vec3, Vec3, Vec3); 6] = [
        (Vec3::X, Vec3::Y, Vec3::Z),
        (Vec3::NEG_X, Vec3::Z, Vec3::Y),
        (Vec3::Y, Vec3::Z, Vec3::X),
        (Vec3::NEG_Y, Vec3::X, Vec3::Z),
        (Vec3::Z, Vec3::X, Vec3::Y),
        (Vec3::NEG_Z, Vec3::Y, Vec3::X),
    ];
    for (n, u, v) in faces {
        let (hn, hu, hv) = (n * (n.abs().dot(half)), u * (u.abs().dot(half)), v * (v.abs().dot(half)));
        m.push_quad(
            [hn - hu - hv, hn + hu - hv, hn + hu + hv, hn - hu + hv],
            n,
            c,
            true,
        );
    }
    m
}

/// Prism along Y with end caps and rim outlines.
pub(crate) fn cylinder_mesh(r: f32, half_h: f32, sides: usize, c: [f32; 4]) -> MeshData {
    let mut m = MeshData::new();
    let at = |i: usize, y: f32| {
        let a = std::f32::consts::TAU * i as f32 / sides as f32;
        Vec3::new(r * a.cos(), y, r * a.sin())
    };
    for i in 0..sides {
        let am = std::f32::consts::TAU * (i as f32 + 0.5) / sides as f32;
        let n = Vec3::new(am.cos(), 0.0, am.sin());
        m.push_quad(
            [at(i, -half_h), at(i + 1, -half_h), at(i + 1, half_h), at(i, half_h)],
            n,
            c,
            false,
        );
        for y in [-half_h, half_h] {
            let n_cap = Vec3::new(0.0, y.signum(), 0.0);
            m.push_tri([Vec3::new(0.0, y, 0.0), at(i, y), at(i + 1, y)], n_cap, c);
        }
    }
    for y in [-half_h, half_h] {
        let ring: Vec<Vec3> = (0..sides).map(|i| at(i, y)).collect();
        m.push_poly_line(&ring, true, c);
    }
    m
}

/// Low-poly UV sphere (emissive puffs — smooth normals, no outline).
pub(crate) fn sphere_mesh(r: f32, c: [f32; 4]) -> MeshData {
    let (rings, sectors) = (5usize, 8usize);
    let mut m = MeshData::new();
    let at = |ri: usize, si: usize| {
        let phi = std::f32::consts::PI * ri as f32 / rings as f32;
        let th = std::f32::consts::TAU * si as f32 / sectors as f32;
        Vec3::new(phi.sin() * th.cos(), phi.cos(), phi.sin() * th.sin()) * r
    };
    for ri in 0..rings {
        for si in 0..sectors {
            let quad = [at(ri, si), at(ri, si + 1), at(ri + 1, si + 1), at(ri + 1, si)];
            let n = (quad[0] + quad[2]).normalize_or(Vec3::Y);
            m.push_quad(quad, n, c, false);
        }
    }
    m
}

/// Sweep a ring along a polyline. One seg_span per path segment so exhaust
/// cells can be recolored individually each frame.
pub(crate) fn tube_mesh(path: &[Vec3], r: f32, sides: usize, c: [f32; 4]) -> MeshData {
    assert!(path.len() >= 2);
    let mut m = MeshData::new();
    let frame = |i: usize| {
        let a = path[i.saturating_sub(1)];
        let b = path[(i + 1).min(path.len() - 1)];
        let t = (b - a).normalize_or(Vec3::Z);
        let up_ref = if t.y.abs() < 0.95 { Vec3::Y } else { Vec3::X };
        let side = t.cross(up_ref).normalize_or(Vec3::X);
        (side, side.cross(t).normalize_or(Vec3::Y))
    };
    let ring = |i: usize| -> Vec<Vec3> {
        let (side, up) = frame(i);
        (0..=sides)
            .map(|k| {
                let a = std::f32::consts::TAU * k as f32 / sides as f32;
                path[i] + (side * a.cos() + up * a.sin()) * r
            })
            .collect()
    };
    for seg in 0..path.len() - 1 {
        let (r0, r1) = (ring(seg), ring(seg + 1));
        let start = m.positions.len() as u32;
        for k in 0..sides {
            let n = ((r0[k] - path[seg]) + (r1[k] - path[seg + 1])).normalize_or(Vec3::Y);
            m.push_quad([r0[k], r0[k + 1], r1[k + 1], r1[k]], n, c, false);
        }
        m.seg_spans.push((start, (sides * 4) as u32));
    }
    for i in 0..path.len() {
        m.push_poly_line(&ring(i)[..sides], true, c);
    }
    m
}

/// Rigid transform (rotation + translation + uniform scale).
pub(crate) fn transform(m: &mut MeshData, t: Mat4) {
    for p in &mut m.positions {
        *p = t.transform_point3(*p);
    }
    for n in &mut m.normals {
        *n = t.transform_vector3(*n).normalize_or(Vec3::Y);
    }
}

pub(crate) fn merge(dst: &mut MeshData, src: MeshData) {
    let base = dst.positions.len() as u32;
    dst.positions.extend(src.positions);
    dst.normals.extend(src.normals);
    dst.colors.extend(src.colors);
    dst.tris.extend(src.tris.iter().map(|i| i + base));
    dst.lines.extend(src.lines.iter().map(|i| i + base));
    dst.seg_spans
        .extend(src.seg_spans.iter().map(|&(s, n)| (s + base, n)));
}

pub(crate) fn rgba(c: Color32, a: f32) -> [f32; 4] {
    [
        c.r() as f32 / 255.0,
        c.g() as f32 / 255.0,
        c.b() as f32 / 255.0,
        a,
    ]
}

// --- slider-crank kinematics (3D twin of the 2D view's math) ---

/// Bore/pin direction for angle `a` from vertical, in the XY plane.
pub(crate) fn ang_dir(a: f32) -> Vec3 {
    Vec3::new(a.sin(), a.cos(), 0.0)
}

/// Crank rotation by `theta` about the Z crank axis. Advances `ang_dir`:
/// `crank_rot(t) * ang_dir(b) == ang_dir(b + t)` (see test).
pub(crate) fn crank_rot(theta: f32) -> Mat4 {
    Mat4::from_rotation_z(-theta)
}

/// Wrist-pin distance from crank center along the bore axis.
pub(crate) fn piston_travel(crank_r: f32, rod: f32, alpha: f32) -> f32 {
    crank_r * alpha.cos() + (rod * rod - (crank_r * alpha.sin()).powi(2)).max(0.0).sqrt()
}

/// Places a +Y-aligned rod (big end at origin) between pin and wrist.
/// Both points share a z (same cylinder plane), so this is a Z-rotation.
pub(crate) fn rod_matrix(pin: Vec3, wrist: Vec3) -> Mat4 {
    let d = wrist - pin;
    Mat4::from_translation(pin) * Mat4::from_rotation_z(f32::atan2(-d.x, d.y))
}

/// Synthesized crank-axis packaging (the sim doesn't model it): same-bank
/// cylinders spaced 1.15 bores apart; each further bank shifted +0.4 slot.
/// Centered so the mean z is 0.
pub(crate) fn axial_slots(cylinders: &[(f64, f64)], bore: f32) -> Vec<f32> {
    let spacing = bore * 1.15;
    let mut banks: Vec<f32> = Vec::new();
    let mut counts: Vec<usize> = Vec::new();
    let mut z: Vec<f32> = Vec::with_capacity(cylinders.len());
    for &(bank, _) in cylinders {
        let b = bank as f32;
        let bi = banks
            .iter()
            .position(|&x| (x - b).abs() < 1e-3)
            .unwrap_or_else(|| {
                banks.push(b);
                counts.push(0);
                banks.len() - 1
            });
        z.push(counts[bi] as f32 * spacing + bi as f32 * 0.4 * spacing);
        counts[bi] += 1;
    }
    let mean = z.iter().sum::<f32>() / z.len().max(1) as f32;
    for v in &mut z {
        *v -= mean;
    }
    z
}
```

Add `pub(crate) mod mesh;` to `engine3d/mod.rs`.

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-app; cargo clippy --workspace --all-targets`
Expected: all 8 mesh tests PASS (plus earlier suites), no warnings. Note: `normalize_or` requires glam ≥ 0.27 — present in 0.30; if the name differs on the resolved version, use `.try_normalize().unwrap_or(...)`.

- [ ] **Step 5: Commit**

```bash
git add crates/catback-app/src
git commit -m "feat: procedural mesh primitives + slider-crank kinematics (tested)"
```

### Task 7: Scene assembly — mechanism (crank, rods, pistons, valves, glow, ghost block)

Still no GL: `SceneLayout` (static meshes + ids) and `frame_scene` (per-frame `DrawItem` list) are plain data, unit-tested. The renderer in Task 9 just executes them.

**Files:**
- Modify: `crates/catback-app/src/cockpit/engine3d/mod.rs`

**Interfaces:**
- Consumes: `mesh::*`, `crate::cockpit::{heat_color, pressure_tint, ACCENT, CYAN}`, `catback_sim::{ViewState, BankView}` (re-exported at crate root like `DriveView`; if not, the compiler will point at `catback_sim::engine::...` — adjust the `use`, do not modify catback-sim), `catback_sim::mechanism::{DrawInfo, CYCLE}`.
- Produces: `pub(crate) struct DrawItem { mesh: usize, model: Mat4, override_color: Option<[f32;4]>, emissive: f32, translucent: bool }`; `pub(crate) struct Scene { items: Vec<DrawItem>, color_updates: Vec<(usize, Vec<[f32;4]>)>, view_proj: Mat4 }`; `pub(crate) struct SceneLayout` (fields below); `pub(crate) fn build_layout(m: &DrawInfo, banks: &[BankView]) -> SceneLayout`; `pub(crate) fn frame_scene(layout: &SceneLayout, view: &ViewState, theta: f64, turbo_spin: f32, view_proj: Mat4) -> Scene`. Task 8 extends both functions with exhaust/turbo; Task 9 renders `Scene`.

- [ ] **Step 1: Write the failing tests**

In `engine3d/mod.rs`:

```rust
#[cfg(test)]
mod tests {
    use super::*;
    use catback_sim::mechanism::DrawInfo;
    use glam::Vec4;

    fn i4() -> DrawInfo {
        DrawInfo {
            crank_r: 0.045,
            rod: 0.15,
            bore: 0.086,
            cylinders: (0..4)
                .map(|i| (0.0, i as f64 * std::f64::consts::PI))
                .collect(),
        }
    }

    fn view_of(m: &DrawInfo) -> catback_sim::ViewState {
        catback_sim::ViewState {
            mech: m.clone(),
            intake_window: (0.0, 3.0),
            exhaust_window: (9.0, 3.0),
            chambers: vec![(300.0, 101_325.0); m.cylinders.len()],
            ..Default::default()
        }
    }

    #[test]
    fn layout_dimensions() {
        let m = i4();
        let l = build_layout(&m, &[]);
        assert_eq!(l.slots.len(), 4);
        assert!((l.head_d - (0.15 + 0.045 + 0.086 * 0.55) as f32).abs() < 1e-6);
        assert!(!l.meshes.is_empty() && l.radius > 0.0);
    }

    #[test]
    fn piston_at_tdc_when_theta_equals_fire() {
        let m = i4();
        let l = build_layout(&m, &[]);
        let s = frame_scene(&l, &view_of(&m), 0.0, 0.0, glam::Mat4::IDENTITY);
        // Cylinder 0 fires at theta=0: piston crown-center at d_max + 0.17*bore.
        let piston0 = s.items.iter().find(|i| i.mesh == l.piston).unwrap();
        let want = (0.15 + 0.045 + 0.086 * 0.17) as f32;
        assert!((piston0.model.w_axis.y - want).abs() < 1e-4);
        assert!(piston0.model.w_axis.x.abs() < 1e-5); // bank 0: straight up
    }

    #[test]
    fn rod_spans_pin_to_wrist() {
        let m = i4();
        let l = build_layout(&m, &[]);
        let theta = 1.234_f64;
        let s = frame_scene(&l, &view_of(&m), theta, 0.0, glam::Mat4::IDENTITY);
        let rod0 = s.items.iter().find(|i| i.mesh == l.rod).unwrap();
        let small_end = rod0.model * Vec4::new(0.0, 0.15, 0.0, 1.0);
        let d = mesh::piston_travel(0.045, 0.15, theta as f32);
        assert!(small_end.truncate().distance(mesh::ang_dir(0.0) * d + glam::Vec3::Z * l.slots[0]) < 1e-4);
    }

    #[test]
    fn crank_item_rotates_with_theta() {
        let m = i4();
        let l = build_layout(&m, &[]);
        let s = frame_scene(&l, &view_of(&m), 0.9, 0.0, glam::Mat4::IDENTITY);
        let crank = s.items.iter().find(|i| i.mesh == l.crank).unwrap();
        let got = crank.model * mesh::ang_dir(0.0).extend(1.0);
        assert!(got.truncate().distance(mesh::ang_dir(0.9)) < 1e-5);
    }

    #[test]
    fn glow_only_when_hot() {
        let m = i4();
        let l = build_layout(&m, &[]);
        let mut v = view_of(&m);
        assert!(!frame_scene(&l, &v, 0.0, 0.0, glam::Mat4::IDENTITY)
            .items
            .iter()
            .any(|i| i.mesh == l.glow));
        v.chambers[0] = (2200.0, 4.0e6);
        let s = frame_scene(&l, &v, 0.0, 0.0, glam::Mat4::IDENTITY);
        let glow: Vec<_> = s.items.iter().filter(|i| i.mesh == l.glow).collect();
        assert_eq!(glow.len(), 1);
        assert!(glow[0].translucent && glow[0].emissive == 1.0);
    }
}
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cargo test -p catback-app`
Expected: FAIL to compile — `build_layout`/`frame_scene`/`SceneLayout` not defined. (If `catback_sim::ViewState` isn't a root re-export the compiler flags it here — fix the `use` path only.)

- [ ] **Step 3: Implement scene structs and mechanism assembly**

Add to `engine3d/mod.rs` (keep the `#![allow(dead_code)]` from Task 5):

```rust
use crate::cockpit::{heat_color, pressure_tint, ACCENT, CYAN};
use catback_sim::mechanism::{DrawInfo, CYCLE};
use catback_sim::{BankView, ViewState};
use glam::{Mat4, Vec3};
use self::mesh::{ang_dir, axial_slots, crank_rot, piston_travel, rgba, rod_matrix, MeshData};

pub(crate) struct DrawItem {
    pub mesh: usize,
    pub model: Mat4,
    /// Some = ignore vertex colors; used for live-tinted parts.
    pub override_color: Option<[f32; 4]>,
    /// 0 = lit flat shading, 1 = fully emissive/unlit.
    pub emissive: f32,
    pub translucent: bool,
}

pub(crate) struct Scene {
    pub items: Vec<DrawItem>,
    /// (mesh, one color per seg_span) — streamed into that mesh's color VBO.
    pub color_updates: Vec<(usize, Vec<[f32; 4]>)>,
    pub view_proj: Mat4,
}

pub(crate) struct TurboLayout {
    pub housing: usize,
    pub impeller: usize,
    pub center: Vec3,
    pub out_sign: f32,
}

pub(crate) struct BankLayout {
    pub bank: f32,
    pub out_sign: f32,
    /// (global cylinder/chamber index, primary tube mesh).
    pub primaries: Vec<(usize, usize)>,
    pub collector: usize,
    pub pipe: usize,
    pub muffler: Option<usize>,
    pub turbo: Option<TurboLayout>,
    pub puff_at: Vec3,
}

pub(crate) struct SceneLayout {
    pub meshes: Vec<MeshData>,
    pub ghost: usize,
    pub crank: usize,
    pub rod: usize,
    pub piston: usize,
    pub valve: usize,
    pub glow: usize,
    pub puff: usize,
    pub banks: Vec<BankLayout>,
    pub slots: Vec<f32>,
    pub head_d: f32,
    pub center: Vec3,
    pub radius: f32,
}

const STEEL: egui::Color32 = egui::Color32::from_rgb(150, 154, 164);
const IRON: egui::Color32 = egui::Color32::from_rgb(110, 114, 126);
const BLOCK: egui::Color32 = egui::Color32::from_rgb(62, 62, 72);

/// Static meshes + placement metadata for one engine. Rebuilt on hot-reload.
pub(crate) fn build_layout(m: &DrawInfo, banks: &[BankView]) -> SceneLayout {
    let bore = m.bore as f32;
    let crank_r = m.crank_r as f32;
    let rod_l = m.rod as f32;
    let slots = axial_slots(&m.cylinders, bore);
    let head_d = rod_l + crank_r + bore * 0.55;
    let span = slots.last().copied().unwrap_or(0.0) - slots.first().copied().unwrap_or(0.0);
    let mut meshes: Vec<MeshData> = Vec::new();
    let mut add = |md: MeshData| {
        meshes.push(md);
        meshes.len() - 1
    };

    // Ghost block: translucent bore liners + crankcase outline, merged.
    let mut ghost = MeshData::new();
    let liner_lo = (rod_l - crank_r) * 0.88;
    for (i, &(bank, _)) in m.cylinders.iter().enumerate() {
        let ba = bank as f32;
        let half = (head_d - liner_lo) * 0.5;
        let mut liner = mesh::cylinder_mesh(bore * 0.54, half, 10, rgba(BLOCK, 0.10));
        mesh::transform(
            &mut liner,
            Mat4::from_translation(ang_dir(ba) * (liner_lo + half) + Vec3::Z * slots[i])
                * Mat4::from_rotation_z(-ba),
        );
        mesh::merge(&mut ghost, liner);
    }
    let mut case = mesh::cylinder_mesh(crank_r * 1.35, span * 0.5 + bore * 0.8, 12, rgba(BLOCK, 0.05));
    mesh::transform(&mut case, Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2));
    mesh::merge(&mut ghost, case);
    let ghost = add(ghost);

    // Crank: one rigid body in crank-local frame (rotates via crank_rot).
    let mut crank = mesh::cylinder_mesh(bore * 0.14, span * 0.5 + bore * 0.5, 8, rgba(IRON, 1.0));
    mesh::transform(&mut crank, Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2));
    for (i, &(bank, fire)) in m.cylinders.iter().enumerate() {
        let b0 = (bank - fire) as f32; // pin's crank-local angle at theta=0
        let mut pin = mesh::cylinder_mesh(bore * 0.11, bore * 0.18, 8, rgba(STEEL, 1.0));
        mesh::transform(
            &mut pin,
            Mat4::from_translation(ang_dir(b0) * crank_r + Vec3::Z * slots[i])
                * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2),
        );
        mesh::merge(&mut crank, pin);
        let mut web = mesh::box_mesh(
            Vec3::new(bore * 0.07, crank_r * 0.5, bore * 0.07),
            rgba(IRON, 1.0),
        );
        mesh::transform(
            &mut web,
            Mat4::from_translation(ang_dir(b0) * (crank_r * 0.5) + Vec3::Z * slots[i])
                * Mat4::from_rotation_z(-b0),
        );
        mesh::merge(&mut crank, web);
        let mut weight = mesh::box_mesh(
            Vec3::new(bore * 0.16, crank_r * 0.35, bore * 0.10),
            rgba(IRON, 1.0),
        );
        mesh::transform(
            &mut weight,
            Mat4::from_translation(-ang_dir(b0) * (crank_r * 0.55) + Vec3::Z * slots[i])
                * Mat4::from_rotation_z(-b0),
        );
        mesh::merge(&mut crank, weight);
    }
    let crank = add(crank);

    // Unit parts, placed per frame.
    let mut rod = mesh::box_mesh(Vec3::new(bore * 0.08, rod_l * 0.5, bore * 0.06), rgba(STEEL, 0.9));
    mesh::transform(&mut rod, Mat4::from_translation(Vec3::Y * (rod_l * 0.5)));
    let rod = add(rod);
    let piston = add(mesh::cylinder_mesh(bore * 0.47, bore * 0.17, 10, rgba(STEEL, 0.9)));
    let mut valve = mesh::cylinder_mesh(bore * 0.09, bore * 0.015, 8, [1.0; 4]);
    let mut stem = mesh::cylinder_mesh(bore * 0.03, bore * 0.10, 6, [1.0; 4]);
    mesh::transform(&mut stem, Mat4::from_translation(Vec3::Y * (bore * 0.10)));
    mesh::merge(&mut valve, stem);
    let valve = add(valve);
    let mut glow = mesh::cylinder_mesh(bore * 0.5, 0.5, 10, [1.0; 4]);
    mesh::transform(&mut glow, Mat4::from_translation(Vec3::Y * 0.5)); // y in [0,1]
    let glow = add(glow);
    let puff = add(mesh::sphere_mesh(1.0, [1.0; 4]));

    let _ = banks; // exhaust/turbo assembly lands in Task 8
    let radius = (head_d.max(span * 0.6 + bore) * 1.2).max(0.05);
    SceneLayout {
        meshes,
        ghost,
        crank,
        rod,
        piston,
        valve,
        glow,
        puff,
        banks: Vec::new(),
        slots,
        head_d,
        center: Vec3::new(0.0, head_d * 0.3, 0.0),
        radius,
    }
}

fn valve_lift(phi: f64, win: (f64, f64)) -> f32 {
    let pos = (phi - win.0).rem_euclid(CYCLE);
    if pos < win.1 {
        (0.5 * (1.0 - (std::f64::consts::TAU * pos / win.1).cos())) as f32
    } else {
        0.0
    }
}

/// Per-frame item list: opaque mechanism, then translucent ghost + glow.
pub(crate) fn frame_scene(
    layout: &SceneLayout,
    view: &ViewState,
    theta: f64,
    turbo_spin: f32,
    view_proj: Mat4,
) -> Scene {
    let m = &view.mech;
    let bore = m.bore as f32;
    let crank_r = m.crank_r as f32;
    let rod_l = m.rod as f32;
    let mut items = Vec::new();
    let mut translucent = Vec::new();
    items.push(DrawItem {
        mesh: layout.crank,
        model: crank_rot((theta % std::f64::consts::TAU) as f32),
        override_color: None,
        emissive: 0.0,
        translucent: false,
    });
    for (i, &(bank, fire)) in m.cylinders.iter().enumerate() {
        let ba = bank as f32;
        let z = layout.slots[i];
        let axis = ang_dir(ba);
        let perp = Vec3::new(axis.y, -axis.x, 0.0);
        let alpha = (theta - fire) as f32;
        let d = piston_travel(crank_r, rod_l, alpha);
        let pin = ang_dir(ba + alpha) * crank_r + Vec3::Z * z;
        let wrist = axis * d + Vec3::Z * z;
        items.push(DrawItem {
            mesh: layout.rod,
            model: rod_matrix(pin, wrist),
            override_color: None,
            emissive: 0.0,
            translucent: false,
        });
        items.push(DrawItem {
            mesh: layout.piston,
            model: Mat4::from_translation(axis * (d + bore * 0.17) + Vec3::Z * z)
                * Mat4::from_rotation_z(-ba),
            override_color: None,
            emissive: 0.0,
            translucent: false,
        });
        // Valves: intake inboard (cyan), exhaust outboard (orange).
        let inboard = if axis.x >= 0.0 { -1.0f32 } else { 1.0 };
        let phi = (theta - fire).rem_euclid(CYCLE);
        for (side, win, col) in [
            (inboard, view.intake_window, CYAN),
            (-inboard, view.exhaust_window, ACCENT),
        ] {
            let l = valve_lift(phi, win);
            let seat = axis * layout.head_d + perp * (bore * 0.24 * side) + Vec3::Z * z;
            items.push(DrawItem {
                mesh: layout.valve,
                model: Mat4::from_translation(seat - axis * (l * bore * 0.2))
                    * Mat4::from_rotation_z(-ba),
                override_color: Some(rgba(col, 1.0)),
                emissive: 0.6,
                translucent: false,
            });
        }
        // Combustion glow between crown and head.
        let (t_k, _) = view.chambers.get(i).copied().unwrap_or((300.0, 0.0));
        if t_k > 700.0 {
            let crown = d + bore * 0.34;
            let h = layout.head_d - crown;
            if h > 0.0 {
                let a = ((t_k - 700.0) / 1800.0).clamp(0.0, 1.0) * 0.55;
                translucent.push(DrawItem {
                    mesh: layout.glow,
                    model: Mat4::from_translation(axis * crown + Vec3::Z * z)
                        * Mat4::from_rotation_z(-ba)
                        * Mat4::from_scale(Vec3::new(1.0, h, 1.0)),
                    override_color: Some(rgba(heat_color(t_k), a)),
                    emissive: 1.0,
                    translucent: true,
                });
            }
        }
    }
    let _ = turbo_spin; // consumed in Task 8
    items.push(DrawItem {
        mesh: layout.ghost,
        model: Mat4::IDENTITY,
        override_color: None,
        emissive: 0.4,
        translucent: true,
    });
    items.extend(translucent); // glows draw after the ghost
    Scene {
        items,
        color_updates: Vec::new(),
        view_proj,
    }
}
```

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-app; cargo clippy --workspace --all-targets`
Expected: all 5 scene tests PASS, no warnings.

- [ ] **Step 5: Commit**

```bash
git add crates/catback-app/src
git commit -m "feat: 3D scene assembly for the mechanism (tested, GL-free)"
```

---

### Task 8: Scene assembly — exhaust path and turbo

Extends `build_layout`/`frame_scene`: header primaries, collector, cell-mapped main pipe, muffler, tailpipe, turbo housing + impeller + BOV puff. Still GL-free and tested.

**Files:**
- Modify: `crates/catback-app/src/cockpit/engine3d/mod.rs`

**Interfaces:**
- Consumes: `BankView { collector_t, pipe_cells: Vec<(f32, f32)>, muffler_t: Option<f32>, turbo: Option<TurboBankView> }`, `TurboBankView { shaft_rpm, outlet_t, vent }`, Task 7's structs.
- Produces: `SceneLayout.banks: Vec<BankLayout>` populated; `frame_scene` emits exhaust items + `color_updates` (one entry per bank pipe, one color per cell). Assumption (document in code): `view.banks[i]` corresponds to the i-th **distinct bank angle** in cylinder order, and its primaries are that bank's cylinders in order — matches how `Engine` builds one `ExhaustBank` per bank. Verify once during implementation with `Grep "ExhaustBank" crates/catback-sim/src/engine.rs` and reading the constructor; if grouping differs, adjust only the `cyls_of_bank` selection below.

- [ ] **Step 1: Write the failing tests**

Append to the `tests` module in `engine3d/mod.rs`:

```rust
    fn bank_view(cells: usize, turbo: bool) -> catback_sim::BankView {
        catback_sim::BankView {
            collector_t: 900.0,
            pipe_cells: vec![(700.0, 101_325.0); cells],
            muffler_t: Some(500.0),
            turbo: turbo.then(|| catback_sim::TurboBankView {
                shaft_rpm: 80_000.0,
                outlet_t: 1000.0,
                vent: 0.0,
            }),
        }
    }

    #[test]
    fn exhaust_pipe_segments_match_cells_and_run_rearward() {
        let m = i4();
        let l = build_layout(&m, &[bank_view(12, false)]);
        assert_eq!(l.banks.len(), 1);
        let b = &l.banks[0];
        assert_eq!(b.primaries.len(), 4);
        let pipe = &l.meshes[b.pipe];
        assert_eq!(pipe.seg_spans.len(), 12);
        let (s0, _) = pipe.seg_spans[0];
        let (sl, nl) = pipe.seg_spans[11];
        let z_first = pipe.positions[s0 as usize].z;
        let z_last = pipe.positions[(sl + nl - 1) as usize].z;
        assert!(z_last > z_first); // rearward = +Z
        assert!(b.muffler.is_some() && b.turbo.is_none());
    }

    #[test]
    fn v_banks_mirror_and_carry_twin_turbos() {
        let v8: DrawInfo = DrawInfo {
            crank_r: 0.046,
            rod: 0.144,
            bore: 0.093,
            cylinders: (0..8)
                .map(|i| {
                    (
                        if i % 2 == 0 { -0.7854 } else { 0.7854 },
                        i as f64 * std::f64::consts::FRAC_PI_2,
                    )
                })
                .collect(),
        };
        let l = build_layout(&v8, &[bank_view(8, true), bank_view(8, true)]);
        assert_eq!(l.banks.len(), 2);
        assert_eq!(l.banks[0].out_sign, -l.banks[1].out_sign);
        assert_eq!(l.banks[0].primaries.len(), 4);
        assert!(l.banks.iter().all(|b| b.turbo.is_some()));
    }

    #[test]
    fn frame_streams_cell_colors_and_puffs_on_vent() {
        let m = i4();
        let mut bv = bank_view(6, true);
        let l = build_layout(&m, &[bv.clone()]);
        let mut v = view_of(&m);
        v.banks = vec![bv.clone()];
        let s = frame_scene(&l, &v, 0.0, 0.3, glam::Mat4::IDENTITY);
        let (pipe_mesh, colors) = &s.color_updates[0];
        assert_eq!(*pipe_mesh, l.banks[0].pipe);
        assert_eq!(colors.len(), 6);
        assert!(!s.items.iter().any(|i| i.mesh == l.puff)); // vent = 0
        bv.turbo.as_mut().unwrap().vent = 0.2;
        v.banks = vec![bv];
        let s = frame_scene(&l, &v, 0.0, 0.3, glam::Mat4::IDENTITY);
        assert!(s.items.iter().any(|i| i.mesh == l.puff && i.translucent));
    }
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cargo test -p catback-app`
Expected: first two FAIL (banks empty — assertions on `l.banks` fail), third FAILs on `color_updates[0]` (empty). Compile errors only if `TurboBankView` needs a different `use` path — fix the import, not the sim.

- [ ] **Step 3: Implement exhaust + turbo assembly**

In `build_layout`, replace `let _ = banks;` with:

```rust
    // Exhaust: one mirrored run per bank. view.banks[i] == i-th distinct bank
    // angle; its primaries are that bank's cylinders in order (matches how
    // Engine groups ExhaustBanks).
    let mut distinct: Vec<f32> = Vec::new();
    for &(bank, _) in &m.cylinders {
        let b = bank as f32;
        if !distinct.iter().any(|x| (x - b).abs() < 1e-3) {
            distinct.push(b);
        }
    }
    let z_rear = slots.iter().fold(0.0f32, |a, &z| a.max(z)) + bore * 1.6;
    let mut bank_layouts = Vec::new();
    for (bi, bv) in banks.iter().enumerate() {
        let ba = distinct.get(bi).copied().unwrap_or(0.0);
        let axis = ang_dir(ba);
        let perp = Vec3::new(axis.y, -axis.x, 0.0);
        let inboard = if axis.x >= 0.0 { -1.0f32 } else { 1.0 };
        // Outboard x-sign: follow the bank tilt; inlines/boxers alternate.
        let out_sign = if ba.sin().abs() > 0.01 {
            ba.sin().signum()
        } else if bi == 0 {
            1.0
        } else {
            -1.0
        };
        let cpos = Vec3::new(out_sign * (head_d * 0.55), crank_r * 0.6, z_rear);
        // Header primaries: port -> kick outboard -> sweep down/back -> collector.
        let cyls: Vec<usize> = m
            .cylinders
            .iter()
            .enumerate()
            .filter(|(_, &(b, _))| ((b as f32) - ba).abs() < 1e-3)
            .map(|(i, _)| i)
            .collect();
        let mut primaries = Vec::new();
        for &ci in &cyls {
            let port = axis * head_d + perp * (bore * 0.24 * -inboard) + Vec3::Z * slots[ci];
            let kick = port + perp * (bore * 0.55 * -inboard) + axis * (bore * 0.05);
            let mid = Vec3::new(
                cpos.x,
                (port.y + cpos.y) * 0.5,
                slots[ci] + (z_rear - slots[ci]) * 0.55,
            );
            let path = [port, kick, mid, cpos];
            primaries.push((ci, add(mesh::tube_mesh(&path, bore * 0.11, 8, [1.0; 4]))));
        }
        let mut coll = mesh::cylinder_mesh(bore * 0.22, bore * 0.5, 8, [1.0; 4]);
        mesh::transform(
            &mut coll,
            Mat4::from_translation(cpos) * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2),
        );
        let collector = add(coll);
        // Turbo volute on the outboard side of the collector.
        let turbo = bv.turbo.as_ref().map(|_| {
            let hc = cpos + Vec3::X * (out_sign * bore * 0.75);
            let mut housing = mesh::cylinder_mesh(bore * 0.42, bore * 0.26, 10, [1.0; 4]);
            mesh::transform(
                &mut housing,
                Mat4::from_translation(hc)
                    * Mat4::from_rotation_z(-std::f32::consts::FRAC_PI_2 * out_sign),
            );
            let mut imp = MeshData::new();
            for k in 0..4 {
                let mut blade =
                    mesh::box_mesh(Vec3::new(bore * 0.30, bore * 0.03, bore * 0.02), rgba(IRON, 1.0));
                mesh::transform(
                    &mut blade,
                    Mat4::from_rotation_y(k as f32 * std::f32::consts::FRAC_PI_2 * 0.5),
                );
                mesh::merge(&mut imp, blade);
            }
            TurboLayout {
                housing: add(housing),
                impeller: add(imp),
                center: hc,
                out_sign,
            }
        });
        // Main pipe: straight run rearward, one tube segment per sim cell.
        let n_cells = bv.pipe_cells.len().max(1);
        let start = cpos + Vec3::Z * (bore * 0.6);
        let path: Vec<Vec3> = (0..=n_cells)
            .map(|k| start + Vec3::Z * (k as f32 * bore * 0.45))
            .collect();
        let pipe = add(mesh::tube_mesh(&path, bore * 0.16, 8, [1.0; 4]));
        let pipe_end = *path.last().unwrap();
        let muffler = bv.muffler_t.map(|_| {
            let mut muf = mesh::cylinder_mesh(bore * 0.40, bore * 0.75, 10, [1.0; 4]);
            mesh::transform(
                &mut muf,
                Mat4::from_translation(pipe_end + Vec3::Z * (bore * 0.75))
                    * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2),
            );
            let tail = [
                pipe_end + Vec3::Z * (bore * 1.5),
                pipe_end + Vec3::Z * (bore * 2.2),
            ];
            mesh::merge(&mut muf, mesh::tube_mesh(&tail, bore * 0.13, 8, [1.0; 4]));
            add(muf)
        });
        let puff_at = turbo
            .as_ref()
            .map(|t| t.center + Vec3::Y * (bore * 0.9))
            .unwrap_or(cpos);
        bank_layouts.push(BankLayout {
            bank: ba,
            out_sign,
            primaries,
            collector,
            pipe,
            muffler,
            turbo,
            puff_at,
        });
    }
```

Then update the tail of `build_layout`: replace Task 7's `let radius = ...;` line with the block below, and in the returned struct set `banks: bank_layouts` and use these `center`/`radius` values (the camera must frame the exhaust run, not just the block):

```rust
    let max_cells = banks.iter().map(|b| b.pipe_cells.len()).max().unwrap_or(0) as f32;
    let z_far = z_rear + bore * (0.6 + 0.45 * max_cells + 3.0);
    let radius = (head_d.max(span * 0.6 + bore).max(z_far * 0.55) * 1.2).max(0.05);
    // Center shifts rearward so the whole pipe run stays in frame.
    let center = Vec3::new(
        0.0,
        head_d * 0.25,
        if banks.is_empty() { 0.0 } else { z_far * 0.3 },
    );
```

In `frame_scene`, replace `let _ = turbo_spin;` with the exhaust/turbo items (before the ghost push so opaque exhaust draws with the mechanism):

```rust
    let mut color_updates = Vec::new();
    for (bl, bv) in layout.banks.iter().zip(view.banks.iter()) {
        for &(ci, mid) in &bl.primaries {
            let (t, p) = view.chambers.get(ci).copied().unwrap_or((300.0, 101_325.0));
            items.push(DrawItem {
                mesh: mid,
                model: Mat4::IDENTITY,
                override_color: Some(rgba(pressure_tint(heat_color(t), p), 1.0)),
                emissive: 0.8,
                translucent: false,
            });
        }
        items.push(DrawItem {
            mesh: bl.collector,
            model: Mat4::IDENTITY,
            override_color: Some(rgba(heat_color(bv.collector_t), 1.0)),
            emissive: 0.8,
            translucent: false,
        });
        color_updates.push((
            bl.pipe,
            bv.pipe_cells
                .iter()
                .map(|&(t, p)| rgba(pressure_tint(heat_color(t), p), 1.0))
                .collect(),
        ));
        items.push(DrawItem {
            mesh: bl.pipe,
            model: Mat4::IDENTITY,
            override_color: None, // vertex colors carry the live cell state
            emissive: 0.8,
            translucent: false,
        });
        if let (Some(mid), Some(mt)) = (bl.muffler, bv.muffler_t) {
            items.push(DrawItem {
                mesh: mid,
                model: Mat4::IDENTITY,
                override_color: Some(rgba(heat_color(mt), 1.0)),
                emissive: 0.8,
                translucent: false,
            });
        }
        if let (Some(tl), Some(tb)) = (&bl.turbo, &bv.turbo) {
            // Housing is translucent so the spinning impeller reads through
            // it (spec: "visible through wireframe").
            translucent.push(DrawItem {
                mesh: tl.housing,
                model: Mat4::IDENTITY,
                override_color: Some(rgba(heat_color(tb.outlet_t), 0.55)),
                emissive: 0.85,
                translucent: true,
            });
            items.push(DrawItem {
                mesh: tl.impeller,
                model: Mat4::from_translation(tl.center)
                    * Mat4::from_rotation_z(-std::f32::consts::FRAC_PI_2 * tl.out_sign)
                    * Mat4::from_rotation_y(turbo_spin),
                override_color: None,
                emissive: 0.3,
                translucent: false,
            });
            if tb.vent > 0.01 {
                let bore = view.mech.bore as f32;
                let a = (tb.vent * 6.0).min(1.0) * 0.8;
                translucent.push(DrawItem {
                    mesh: layout.puff,
                    model: Mat4::from_translation(bl.puff_at)
                        * Mat4::from_scale(Vec3::splat(bore * (0.35 + tb.vent.min(0.4) * 2.5))),
                    override_color: Some([0.9, 0.92, 0.96, a]),
                    emissive: 1.0,
                    translucent: true,
                });
            }
        }
    }
```

and return `color_updates` in the `Scene` instead of `Vec::new()`.

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-app; cargo clippy --workspace --all-targets`
Expected: all 8 engine3d tests PASS, no warnings.

- [ ] **Step 5: Verify the bank-grouping assumption**

Read the `ExhaustBank` construction in `crates/catback-sim/src/engine.rs` (search `ExhaustBank`): confirm banks are built one per distinct bank angle with that bank's chambers in cylinder order. If it differs (e.g. one bank total), adjust only the `cyls`/`distinct` selection logic and rerun tests.

- [ ] **Step 6: Commit**

```bash
git add crates/catback-app/src
git commit -m "feat: 3D exhaust path + turbo scene assembly (cell-mapped pipes, tested)"
```

### Task 9: GL renderer, paint callback, `[V]` toggle, fallback, hot-reload rebuild

The only GL-touching task, deliberately thin: it executes the tested `Scene` and nothing else. GL cannot be unit-tested headless — verification is visual, per the spec's test section. The `GeomKey` rebuild logic IS pure and gets a test.

**Files:**
- Create: `crates/catback-app/src/cockpit/engine3d/renderer.rs`
- Modify: `crates/catback-app/src/cockpit/engine3d/mod.rs` (`Engine3d`, `GeomKey`, `show`; remove the Task-5 `#![allow(dead_code)]`)
- Modify: `crates/catback-app/src/cockpit/mod.rs` (`CockpitState` fields, `hero` dispatch)
- Modify: `crates/catback-app/src/main.rs` (`[V]` key)

**Interfaces:**
- Consumes: `Scene`/`SceneLayout`/`build_layout`/`frame_scene` (Tasks 7–8), `OrbitCamera` (Task 5), `eframe::glow` + `eframe::egui_glow::CallbackFn`.
- Produces: `pub(crate) struct Renderer { pending_meshes: Option<Vec<MeshData>>, scene: Option<Scene>, failed: bool, .. }` with `new()` and `paint(&mut self, gl: &glow::Context)`; `pub(crate) struct Engine3d` with `new()`, `failed(&self) -> bool`, and `show(&mut self, ui, size: Vec2, view: &ViewState, theta: f64, turbo_spin: f64) -> bool` (false = GL failed, caller falls back); `CockpitState { view3d: bool (default true), engine3d, dyno, last_engine }`.

- [ ] **Step 1: Write the failing GeomKey test**

Append to `engine3d/mod.rs` tests:

```rust
    #[test]
    fn geom_key_detects_engine_swaps() {
        let m = i4();
        let mut v = view_of(&m);
        v.banks = vec![bank_view(12, false)];
        let k1 = geom_key(&v);
        assert!(k1 == geom_key(&v));
        let mut v2 = v.clone();
        v2.mech.bore = 0.09;
        assert!(k1 != geom_key(&v2));
        let mut v3 = v.clone();
        v3.banks[0].pipe_cells.push((300.0, 101_325.0));
        assert!(k1 != geom_key(&v3));
    }
```

Run: `cargo test -p catback-app` → FAIL to compile (`geom_key` undefined).

- [ ] **Step 2: Implement `GeomKey` in `engine3d/mod.rs`**

```rust
/// Fingerprint of everything the static meshes depend on; a change means
/// hot-reload swapped engines and the scene must be rebuilt.
#[derive(Clone, PartialEq)]
pub(crate) struct GeomKey {
    crank_r: u64,
    rod: u64,
    bore: u64,
    cylinders: Vec<(u64, u64)>,
    banks: Vec<(usize, bool, bool)>, // (cells, muffler?, turbo?)
}

pub(crate) fn geom_key(view: &ViewState) -> GeomKey {
    let m = &view.mech;
    GeomKey {
        crank_r: m.crank_r.to_bits(),
        rod: m.rod.to_bits(),
        bore: m.bore.to_bits(),
        cylinders: m
            .cylinders
            .iter()
            .map(|&(a, b)| (a.to_bits(), b.to_bits()))
            .collect(),
        banks: view
            .banks
            .iter()
            .map(|b| (b.pipe_cells.len(), b.muffler_t.is_some(), b.turbo.is_some()))
            .collect(),
    }
}
```

Run: `cargo test -p catback-app` → PASSES.

- [ ] **Step 3: Implement the renderer**

`engine3d/renderer.rs` in full (every `glow` call is `unsafe`; the whole body sits in `unsafe` blocks):

```rust
//! Thin GL executor for `Scene`: one shader pair, static geometry VBOs, a
//! dynamic color VBO per mesh for live exhaust-cell tints. No scene logic
//! lives here — build_layout/frame_scene are the tested source of truth.

use super::mesh::MeshData;
use super::Scene;
use eframe::glow::{self, HasContext};

const VS: &str = r#"#version 330 core
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_normal;
layout(location = 2) in vec4 a_color;
uniform mat4 u_vp;
uniform mat4 u_model;
out vec3 v_normal;
out vec4 v_color;
void main() {
    v_normal = mat3(u_model) * a_normal;
    v_color = a_color;
    gl_Position = u_vp * u_model * vec4(a_pos, 1.0);
}"#;

const FS: &str = r#"#version 330 core
uniform float u_emissive;
uniform float u_edge;
uniform vec4 u_override; // a < 0 disables the override
in vec3 v_normal;
in vec4 v_color;
out vec4 frag;
const vec3 L = normalize(vec3(0.45, 0.8, 0.35));
void main() {
    vec4 c = (u_override.a >= 0.0) ? u_override : v_color;
    float lit = mix(0.35 + 0.65 * max(dot(normalize(v_normal), L), 0.0),
                    1.0, clamp(u_emissive, 0.0, 1.0));
    vec3 rgb = c.rgb * lit;
    if (u_edge > 0.5) { rgb = min(c.rgb * 1.45 + 0.06, vec3(1.0)); }
    frag = vec4(rgb, c.a);
}"#;

struct GpuMesh {
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    cbo: glow::Buffer,
    ebo_tris: glow::Buffer,
    ebo_lines: glow::Buffer,
    n_tris: i32,
    n_lines: i32,
    seg_spans: Vec<(u32, u32)>,
}

pub(crate) struct Renderer {
    program: Option<glow::Program>,
    meshes: Vec<GpuMesh>,
    /// Set by Engine3d on (re)build; uploaded lazily inside the GL callback.
    pub pending_meshes: Option<Vec<MeshData>>,
    /// Set every frame before the paint callback runs.
    pub scene: Option<Scene>,
    /// Latched on any GL error; the UI thread reads it and falls back to 2D.
    pub failed: bool,
}

impl Renderer {
    pub fn new() -> Self {
        Self {
            program: None,
            meshes: Vec::new(),
            pending_meshes: None,
            scene: None,
            failed: false,
        }
    }

    pub fn paint(&mut self, gl: &glow::Context) {
        if self.failed {
            return;
        }
        unsafe {
            if self.program.is_none() {
                match compile(gl) {
                    Ok(p) => self.program = Some(p),
                    Err(e) => {
                        eprintln!("engine3d: shader init failed: {e}");
                        self.failed = true;
                        return;
                    }
                }
            }
            if let Some(datas) = self.pending_meshes.take() {
                for m in self.meshes.drain(..) {
                    gl.delete_vertex_array(m.vao);
                    for b in [m.vbo, m.cbo, m.ebo_tris, m.ebo_lines] {
                        gl.delete_buffer(b);
                    }
                }
                for d in &datas {
                    match upload(gl, d) {
                        Ok(g) => self.meshes.push(g),
                        Err(e) => {
                            eprintln!("engine3d: mesh upload failed: {e}");
                            self.failed = true;
                            return;
                        }
                    }
                }
            }
            let Some(scene) = self.scene.take() else { return };
            let Some(program) = self.program else { return };

            // Stream live exhaust-cell colors into the pipes' color VBOs.
            for (mid, colors) in &scene.color_updates {
                let Some(gm) = self.meshes.get(*mid) else { continue };
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(gm.cbo));
                for (k, &(start, count)) in gm.seg_spans.iter().enumerate() {
                    let Some(col) = colors.get(k) else { break };
                    let one: Vec<u8> = col.iter().flat_map(|f| f.to_ne_bytes()).collect();
                    gl.buffer_sub_data_u8_slice(
                        glow::ARRAY_BUFFER,
                        start as i32 * 16,
                        &one.repeat(count as usize),
                    );
                }
            }

            gl.use_program(Some(program));
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LEQUAL);
            gl.clear(glow::DEPTH_BUFFER_BIT); // egui_glow scissors us to the panel
            gl.disable(glow::CULL_FACE);
            gl.enable(glow::BLEND);
            gl.blend_func(glow::SRC_ALPHA, glow::ONE_MINUS_SRC_ALPHA);
            let u = |n: &str| gl.get_uniform_location(program, n);
            gl.uniform_matrix_4_f32_slice(
                u("u_vp").as_ref(),
                false,
                &scene.view_proj.to_cols_array(),
            );
            // Pass 0: opaque with depth writes; pass 1: translucent without.
            for pass in 0..2 {
                let translucent = pass == 1;
                gl.depth_mask(!translucent);
                for item in scene.items.iter().filter(|i| i.translucent == translucent) {
                    let Some(gm) = self.meshes.get(item.mesh) else { continue };
                    gl.bind_vertex_array(Some(gm.vao));
                    gl.uniform_matrix_4_f32_slice(
                        u("u_model").as_ref(),
                        false,
                        &item.model.to_cols_array(),
                    );
                    gl.uniform_1_f32(u("u_emissive").as_ref(), item.emissive);
                    let ov = item.override_color.unwrap_or([0.0, 0.0, 0.0, -1.0]);
                    gl.uniform_4_f32(u("u_override").as_ref(), ov[0], ov[1], ov[2], ov[3]);
                    gl.uniform_1_f32(u("u_edge").as_ref(), 0.0);
                    gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(gm.ebo_tris));
                    gl.draw_elements(glow::TRIANGLES, gm.n_tris, glow::UNSIGNED_INT, 0);
                    if !translucent && gm.n_lines > 0 {
                        gl.uniform_1_f32(u("u_edge").as_ref(), 1.0);
                        gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(gm.ebo_lines));
                        gl.draw_elements(glow::LINES, gm.n_lines, glow::UNSIGNED_INT, 0);
                    }
                }
            }
            gl.depth_mask(true);
            gl.disable(glow::DEPTH_TEST);
            gl.bind_vertex_array(None);
            // egui_glow re-establishes its own pipeline state after callbacks.
        }
    }
}

unsafe fn compile(gl: &glow::Context) -> Result<glow::Program, String> {
    let program = gl.create_program()?;
    for (kind, src) in [(glow::VERTEX_SHADER, VS), (glow::FRAGMENT_SHADER, FS)] {
        let sh = gl.create_shader(kind)?;
        gl.shader_source(sh, src);
        gl.compile_shader(sh);
        if !gl.get_shader_compile_status(sh) {
            return Err(gl.get_shader_info_log(sh));
        }
        gl.attach_shader(program, sh);
        gl.delete_shader(sh); // deferred by GL until detach/link
    }
    gl.link_program(program);
    if !gl.get_program_link_status(program) {
        return Err(gl.get_program_info_log(program));
    }
    Ok(program)
}

unsafe fn upload(gl: &glow::Context, d: &MeshData) -> Result<GpuMesh, String> {
    let vao = gl.create_vertex_array()?;
    gl.bind_vertex_array(Some(vao));
    let vbo = gl.create_buffer()?;
    let mut inter: Vec<f32> = Vec::with_capacity(d.positions.len() * 6);
    for (p, n) in d.positions.iter().zip(&d.normals) {
        inter.extend([p.x, p.y, p.z, n.x, n.y, n.z]);
    }
    let bytes: Vec<u8> = inter.iter().flat_map(|f| f.to_ne_bytes()).collect();
    gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
    gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &bytes, glow::STATIC_DRAW);
    gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 24, 0);
    gl.enable_vertex_attrib_array(0);
    gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, 24, 12);
    gl.enable_vertex_attrib_array(1);
    let cbo = gl.create_buffer()?;
    let cbytes: Vec<u8> = d
        .colors
        .iter()
        .flatten()
        .flat_map(|f| f.to_ne_bytes())
        .collect();
    gl.bind_buffer(glow::ARRAY_BUFFER, Some(cbo));
    gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &cbytes, glow::DYNAMIC_DRAW);
    gl.vertex_attrib_pointer_f32(2, 4, glow::FLOAT, false, 16, 0);
    gl.enable_vertex_attrib_array(2);
    let idx_bytes = |v: &[u32]| -> Vec<u8> { v.iter().flat_map(|i| i.to_ne_bytes()).collect() };
    let ebo_tris = gl.create_buffer()?;
    gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ebo_tris));
    gl.buffer_data_u8_slice(glow::ELEMENT_ARRAY_BUFFER, &idx_bytes(&d.tris), glow::STATIC_DRAW);
    let ebo_lines = gl.create_buffer()?;
    gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ebo_lines));
    gl.buffer_data_u8_slice(glow::ELEMENT_ARRAY_BUFFER, &idx_bytes(&d.lines), glow::STATIC_DRAW);
    gl.bind_vertex_array(None);
    Ok(GpuMesh {
        vao,
        vbo,
        cbo,
        ebo_tris,
        ebo_lines,
        n_tris: d.tris.len() as i32,
        n_lines: d.lines.len() as i32,
        seg_spans: d.seg_spans.clone(),
    })
}
```

Add `pub(crate) mod renderer;` to `engine3d/mod.rs`.

- [ ] **Step 4: Implement `Engine3d::show`**

In `engine3d/mod.rs` (also delete the `#![allow(dead_code)]` line and its TODO comment now):

```rust
use self::camera::OrbitCamera;
use self::renderer::Renderer;
use std::sync::{Arc, Mutex};

pub(crate) struct Engine3d {
    renderer: Arc<Mutex<Renderer>>,
    camera: Option<OrbitCamera>,
    layout: Option<SceneLayout>,
    key: Option<GeomKey>,
}

impl Engine3d {
    pub fn new() -> Self {
        Self {
            renderer: Arc::new(Mutex::new(Renderer::new())),
            camera: None,
            layout: None,
            key: None,
        }
    }

    pub fn failed(&self) -> bool {
        self.renderer.lock().map(|r| r.failed).unwrap_or(true)
    }

    /// Draw the 3D hero panel. Returns false if GL has failed (caller shows
    /// the 2D fallback instead).
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        size: egui::Vec2,
        view: &ViewState,
        theta: f64,
        turbo_spin: f64,
    ) -> bool {
        if self.failed() {
            return false;
        }
        let (resp, painter) = ui.allocate_painter(size, egui::Sense::click_and_drag());
        let rect = resp.rect;
        painter.rect_filled(rect, egui::CornerRadius::same(8), crate::cockpit::PANEL);
        if view.mech.cylinders.is_empty() {
            return true; // empty panel, matches the 2D early-return
        }
        let key = geom_key(view);
        if self.key.as_ref() != Some(&key) {
            self.key = Some(key);
            let mut layout = build_layout(&view.mech, &view.banks);
            self.camera = Some(OrbitCamera::frame(layout.center, layout.radius));
            if let Ok(mut r) = self.renderer.lock() {
                r.pending_meshes = Some(std::mem::take(&mut layout.meshes));
            }
            self.layout = Some(layout);
        }
        let (Some(cam), Some(layout)) = (self.camera.as_mut(), self.layout.as_ref()) else {
            return true;
        };
        if resp.dragged() {
            cam.drag(resp.drag_delta());
        }
        if resp.double_clicked() {
            cam.reset();
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                cam.zoom(scroll);
            }
        }
        cam.update(ui.input(|i| i.stable_dt).min(0.1));
        let aspect = rect.width() / rect.height().max(1.0);
        let scene = frame_scene(layout, view, theta, turbo_spin as f32, cam.view_proj(aspect));
        if let Ok(mut r) = self.renderer.lock() {
            r.scene = Some(scene);
        }
        let renderer = self.renderer.clone();
        painter.add(egui::PaintCallback {
            rect,
            callback: Arc::new(eframe::egui_glow::CallbackFn::new(move |_info, glow_painter| {
                if let Ok(mut r) = renderer.lock() {
                    r.paint(glow_painter.gl());
                }
            })),
        });
        painter.text(
            egui::pos2(rect.left() + 12.0, rect.top() + 14.0),
            egui::Align2::LEFT_CENTER,
            "ENGINE · DRAG ORBIT · SCROLL ZOOM · 2×CLICK RESET",
            egui::FontId::monospace(10.0),
            crate::cockpit::DIM,
        );
        true
    }
}
```

- [ ] **Step 5: Wire `CockpitState`, `hero`, and the `[V]` key**

`mod.rs` — replace the `CockpitState` definition (manual `Default` since `Engine3d` has none):

```rust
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
```

Replace `hero`'s body:

```rust
    if state.view3d
        && state
            .engine3d
            .show(ui, size, &snap.view, anim_theta, turbo_spin)
    {
        return;
    }
    engine2d::engine_view(ui, size, snap, anim_theta, turbo_spin);
    if state.view3d && state.engine3d.failed() {
        ui.label(mono("3D VIEW UNAVAILABLE — 2D FALLBACK", 10.0, WARN));
    }
```

`main.rs::handle_input`, next to the `[G]` handler:

```rust
        if ctx.input(|i| i.key_pressed(egui::Key::V)) {
            self.cockpit.view3d = !self.cockpit.view3d;
        }
```

- [ ] **Step 6: Build and test clean**

Run: `cargo test -p catback-app; cargo clippy --workspace --all-targets`
Expected: all tests PASS (camera, mesh, scene, geom-key, plots), no warnings — the dead-code allow is gone, so anything genuinely unused must be deleted, not silenced.

- [ ] **Step 7: Visual verification across engine shapes**

For each of an inline (`cargo run -p catback-app -- engines/thumper.ron`), a V8, and a turbo config from `engines/` (pick by filename; the turbo one references a turbo section in its `.ron`):

1. 3D hero renders: spinning crank, rods/pistons stroking, valves blinking cyan/orange, ghost block readable, auto-orbit slowly circling.
2. Start the engine — combustion glow fires in order; exhaust primaries flash with each exhaust stroke; pulses run down the main pipe; collector/muffler glow warms up.
3. Turbo config: volute glows, impeller spins up with load, throttle-lift produces the white BOV puff.
4. Drag orbits (auto-orbit stops), scroll zooms, double-click resets and resumes auto-orbit.
5. `[V]` flips to the old 2D view (heat strips return) and back.
6. Touch the loaded `.ron` (hot reload): meshes rebuild, camera reframes, no crash; dyno curve cleared.
7. Watch `RT/DT` in the header: same range as before the 3D view (sim thread untouched).

- [ ] **Step 8: Commit**

```bash
git add crates/catback-app/src
git commit -m "feat: true-3D hero engine view with live exhaust + turbo (glow renderer)"
```

---

### Task 10: Final integration pass

**Files:**
- Modify: only what the checks below surface (plus `CONTEXT.md`/`README.md` if they describe the cockpit).

- [ ] **Step 1: Full-workspace hygiene**

Run: `cargo test --workspace; cargo clippy --workspace --all-targets; cargo build --release -p catback-app`
Expected: everything green, no warnings. Fix anything that isn't.

- [ ] **Step 2: Docs touch-up**

`Grep "cockpit" README.md CONTEXT.md` — if either describes the old layout (2D engine view, exhaust strips), update those sentences to mention the 3D hero view, `[V]` fallback, and dyno curve. Skip if they don't go into UI detail.

- [ ] **Step 3: Sweep the full checklist once more**

- Resize from fullscreen down to minimum 1200×720 — no clipping/overlap in either dyno or car rig mode.
- Car config drive: gear panel, assists, road-speed gauge fine in the new right column.
- Dyno pull with HOLD RPM sweep: curve accumulates, peaks read sensibly against the engine's spec.
- All plots show ticks/units; P(θ) peak-hold moves with load.
- One final look at the thing that started this: the exhaust+turbo in 3D — pulses visible, turbo alive. That's the acceptance bar.

- [ ] **Step 4: Commit (if anything changed) and wrap up**

```bash
git add -A
git commit -m "chore: cockpit overhaul final pass (docs, polish)"
```

Then use the superpowers:finishing-a-development-branch skill if this ran on a branch.

