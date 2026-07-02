# Cockpit UI Overhaul — Design

**Date:** 2026-07-02
**Status:** Approved by Allen (engine view option A: true 3D; exhaust + turbo moved into the 3D scene; dyno curve in)

## Goal

A hard visual update to the cockpit. Keep the retro vector aesthetic (dark palette,
monospace, red needles, cyan/orange accents) — Allen loves the look. Change what it
shows and how it's arranged:

1. The engine view becomes the centered hero, rendered in true 3D — including the
   full exhaust path and turbo, replacing the 2D heat strips Allen dislikes.
2. The layout centers and scales proportionally with the window instead of
   hardcoded pixel sizes.
3. The graphs become real instruments: grids, axis ticks, units, peak-hold — plus a
   new live dyno curve.

## Scope

**In:** `catback-app` only. This is presentation-layer work; `catback-sim` and
`catback-audio` are untouched. All data needed already ships in `UiSnapshot`
(mechanism geometry, per-chamber T/P, per-bank exhaust `pipe_cells` T/P, turbo
state, gauges, cycle traces).

**Out:** New sim telemetry, intake-side 3D plumbing (no visual intake path in v1),
sound-reactive visuals, themes/skins.

## Architecture

`cockpit.rs` (~800 lines) becomes a module:

| File | Responsibility |
|---|---|
| `cockpit/mod.rs` | Layout shell, shared palette + style constants |
| `cockpit/engine3d/mesh.rs` | Procedural meshes from `DrawInfo` + bank topology |
| `cockpit/engine3d/camera.rs` | Orbit camera (auto-orbit, drag, zoom, reset) |
| `cockpit/engine3d/renderer.rs` | glow GL state: shaders, buffers, paint callback |
| `cockpit/engine2d.rs` | Today's 2D cross-section + heat strips, kept as fallback |
| `cockpit/gauges.rs` | Gauge, knob, LED, bar widgets (moved, not redesigned) |
| `cockpit/panels.rs` | Header, side/controls, gear, assists, audio panels |
| `cockpit/plots.rs` | Shared plot widget, combustion panel, dyno curve |

**Render path:** eframe 0.35's default glow (OpenGL) backend. The 3D view draws via
`egui::PaintCallback` + `egui_glow::CallbackFn` — the documented eframe pattern —
with one small GLSL shader pair. GL resources live in an `Arc<Mutex<Renderer>>`
created lazily on first frame. `NativeOptions` sets `depth_buffer: 24` (eframe
allocates no depth buffer by default; without this nothing sorts).

## 3D engine view

One scene contains the whole machine: mechanism, exhaust, turbo.

**Mechanism meshes**, built procedurally from `DrawInfo` (`crank_r`, `rod`, `bore`,
per-cylinder `(bank tilt, firing offset)`): crank journals/webs/pins, rods, pistons,
valves, and a translucent wireframe ghost of block and bores so the action reads
through the metal. Cylinder spacing along the crank axis is synthesized (the sim
doesn't model it): even spacing for inlines; V/boxer banks interleave with
half-slot offsets. Meshes rebuild when hot-reload changes the engine (detected by
comparing `DrawInfo` + bank topology).

**Exhaust meshes:** tube geometry swept along a synthesized, plausible route —
header primaries curve out of each cylinder's exhaust port down the bank's outboard
side, merge into a collector behind the engine, run rearward as a long pipe,
through a fatter muffler body, to an open tailpipe. One mirrored run per bank,
matching sim topology. The rearward pipe is segmented 1:1 to that bank's
`pipe_cells`; each frame the cells' temperature (black-body ramp, same `heat_color`
stops as today) and pressure (brighten/darken tint, same mapping as today's
`pressure_tint`) stream into the tube's per-segment colors — exhaust pulses
visibly travel down glowing 3D pipes. Primaries tint from their cylinder's chamber
(T, P), so each exhaust stroke flushes fire into its header tube. Collector and
muffler bodies glow from `collector_t` / `muffler_t`.

**Turbo:** at the collector, where the sim puts it (per bank — twin-turbo V engines
get two automatically). A stylized volute housing glowing with turbine-outlet
temperature, an impeller visible through wireframe spinning with the existing
`turbo_spin` display angle, and the BOV/surge puff as a translucent white billboard
scaled/faded by `vent`.

**Combustion:** an emissive translucent volume between piston crown and head,
color/alpha from chamber temperature via the same heat ramp. Intake valves cyan,
exhaust valves orange, as today.

**Style:** flat-shaded low-poly in the existing palette with a wireframe edge
overlay — retro vector, not PBR. Poly budget well under 20k triangles; static
geometry in VBOs, per-frame updates limited to transforms and per-segment colors.

**Animation:** identical slider-crank math to the 2D view, driven by the
already-smoothed `anim_theta`. Valve lifts reuse the existing window math.

**Camera:** 3/4 perspective framing the engine+exhaust bounding box, slow
auto-orbit; drag to orbit, scroll to zoom, double-click to reset and resume
auto-orbit.

**Fallback:** `[V]` toggles 3D ↔ 2D at runtime. If GL setup fails, auto-fall back
to the 2D view with a status note — never crash. The 2D view keeps its heat strips;
in 3D mode the strips do not appear anywhere.

## Layout

Per the approved mockup: header on top; three proportional columns — gauges left
(~25%), engine hero center (~45%, full column height), controls right (~30%) — and
a fixed-height (~220 px) instrument strip across the bottom (tailpipe scope,
combustion trio, dyno curve, audio knobs). All sizes derive from available space.
Default window 1600×900; minimum 1200×720 enforced via viewport min size.

Gauge cluster (left column): RPM big on top, road speed below it when driving,
then MAP / torque / turbo smalls. Controls column keeps LEDs, throttle/clutch/
brake bars, dyno load + hold-RPM controls, gear panel, assists, key hints.

## Graphs

A single shared plot widget replaces the ad-hoc painters: panel background, subtle
grid, axis ticks with units, series in palette colors, optional zero line, optional
peak-hold readout.

- **P(θ):** bar vs crank angle 0–720°, peak-hold ("PK 62 bar").
- **τ(θ):** Nm vs crank angle, zero line.
- **PV loop:** closed indicator diagram, axis extents labeled.
- **Tailpipe scope:** keeps its normalized waveform, gains grid + label treatment.
- **Dyno curve (new):** torque (Nm) and power (kW) vs RPM. UI-side max-hold
  accumulation into 50-RPM bins from existing gauge data each frame while ignition
  is on; no sim changes. Displays peak figures ("182 kW @ 6400 / 310 Nm @ 4900").
  Reset button on the panel; auto-clears on engine load/reload.

## Error handling

- Engine with no cylinders: 3D scene skipped, panel shows label only (matches
  today's early-return).
- GL init/compile failure: log to status line, permanent fallback to 2D for the
  session.
- Degenerate windows: viewport minimum prevents layout collapse; plot/panel
  widths clamp to sane minimums.
- Performance: sim runs on its own thread, so `RT/DT` cannot regress from UI work;
  the 3D scene is one shader, few draw calls, tiny poly count to keep the UI at
  refresh rate.

## Testing

- Unit tests for pure logic: mesh generation (vertex/index counts, piston/crank
  positions cross-checked against the slider-crank math), exhaust tube sweep
  (segment count == `pipe_cells` len, continuity), dyno binning (max-hold, bin
  edges, reset).
- `cargo clippy` clean, `cargo build` across the workspace.
- Manual visual verification: run the app on at least an inline-4, a V8, and a
  turbo engine config; screenshot each; verify orbit/zoom/reset, `[V]` toggle,
  hot-reload mesh rebuild, dyno curve accumulation during a pull.
