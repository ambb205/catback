# Turbo Phase Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Forced induction as shaft-coupled gas-network elements (spec: `docs/superpowers/specs/2026-07-02-turbo-design.md`, ADR-0011/0012) — audible spool whine, BOV psshh, surge flutter, muffled turbo exhaust, emergent lag, on two badge-free showcases (big-single turbo I6, small recirc-valve turbo commuter).

**Architecture:** A `Turbo` per Exhaust Bank: turbine orifice (collector → outlet volume, extracts enthalpy to a shaft state) + compressor (ambient → shared Charge Volume, analytic map, consumes shaft power) + proportional wastegate/BOV orifices. Intake draws from the Charge Volume instead of ambient when a turbo exists. Whine/vent sounds are chain-synthesized from physical turbo state (post-convolution, pre-AGC).

**Tech Stack:** Rust workspace (crates: catback-sim, catback-audio, catback-app), RON configs, egui cockpit. No new dependencies.

## Global Constraints

- Sim math is `f64` at fixed `SIM_RATE = 48_000` (`DT = 1/48000`); the presentation chain is `f32`.
- **NA invariance is a hard requirement:** an engine config without a `turbo:` section must build today's exact gas network (no new Volumes/flow elements), and `ExhaustChain` with `turbo == TurboKeys::default()` must produce **bit-identical** output to the pre-change chain (guarded by a test in Task 7).
- RT/DT must stay < 1.0 everywhere; the turbo I6 should land ≤ 0.6 (NA V8 watermark is ~0.4).
- No badge names anywhere (configs, UI copy, comments): generic archetypes only — "Turbo I6", "Hot Hatch". This is a recorded user decision.
- All numeric values in the new RON configs are starting points; the harness bands (Tasks 8, 11) are the contract — tune configs to the bands, not bands to the configs.
- Every angle/unit convention follows `config.rs` precedent: `_mm`, `_l`, `_kpa` (gauge), `_kgm2`, rpm for shaft speeds.
- Run all commands from the workspace root `D:\fable\engine_sim`. `cargo fmt` before every commit. Commit messages follow repo style (`Add …`, `Fix …`, `Docs: …`) and end with the `Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>` footer.
- The plan writes complete code, but line numbers are anchors from the planning read — match on the quoted code, not the number, if the file has drifted.

## File Structure

| File | Responsibility |
| --- | --- |
| `crates/catback-sim/src/turbo.rs` (new) | The Turbo element: shaft state, analytic compressor, turbine work extraction, wastegate + BOV valves, telemetry fields |
| `crates/catback-sim/src/config.rs` | `TurboConfig` schema (per exhaust bank) + `whine` audio knob |
| `crates/catback-sim/src/gas.rs` | `Volume::withdraw`/`deposit` — enthalpy-explicit transfer primitives for machines that do work on gas |
| `crates/catback-sim/src/engine.rs` | Conditional wiring (charge volume, throttle source, bank turbine step), `turbo_state()`, new MicTaps, Gauges/ViewState extensions |
| `crates/catback-audio/src/lib.rs` | `TurboKeys`, whine synth + vent hiss (post-conv, pre-AGC), `whine` param |
| `crates/catback-app/*` | Whine knob, per-sample turbo keys, TURBO gauge, MAP gauge range, engine-view turbo glyph |
| `engines/i6_turbo.ron`, `engines/i4_commuter_turbo.ron` (new) | Showcase + control turbo engines |
| `cars/turbo_sedan.ron`, `cars/hot_hatch.ron` (new) | Cars around them |
| `crates/catback-sim/examples/spool.rs` (new) | Turbo acceptance harness (lag, boost hold, BOV, flutter, overspeed) |
| `crates/catback-sim/tests/turbo_config.rs` (new) | Config schema + new-engine parse guards |
| `crates/catback-sim/examples/pull.rs` | Two new car scenarios with archetype bands |

Task order: 1 config → 2 gas primitives → 3–4 turbo element → 5 engine wiring → 6 mic taps → 7 chain voices → 8 spool harness → 9 app wiring → 10 engine view → 11 cars/pull → 12 docs + full sweep.

---

### Task 1: Config schema — `TurboConfig`, `whine` knob, and the two turbo engine RONs

**Files:**
- Modify: `crates/catback-sim/src/config.rs` (ExhaustBankConfig ~line 120, AudioConfig ~line 28)
- Create: `engines/i6_turbo.ron`, `engines/i4_commuter_turbo.ron`
- Test: `crates/catback-sim/tests/turbo_config.rs`

**Interfaces:**
- Consumes: existing `ExhaustBankConfig`, `AudioConfig`, `PipeConfig` in `config.rs`.
- Produces (later tasks rely on these exact names):
  - `pub struct TurboConfig { pub shaft: TurboShaftConfig, pub compressor: CompressorConfig, pub turbine: TurbineConfig, pub wastegate: WastegateConfig, pub bov: BovConfig, pub charge_volume_l: f64, pub intercooler_effectiveness: f64 }`
  - `pub struct TurboShaftConfig { pub inertia_kgm2: f64, pub friction_nms: f64, pub rpm_max: f64 }`
  - `pub struct CompressorConfig { pub pr_max: f64, pub flow_max_kgs: f64, pub efficiency: f64 }`
  - `pub struct TurbineConfig { pub area_mm2: f64, pub efficiency: f64 }`
  - `pub struct WastegateConfig { pub boost_target_kpa: f64, pub area_mm2: f64 }`
  - `pub enum BovConfig { None, Vented(BovValveConfig), Recirc(BovValveConfig) }` (Default = `None`)
  - `pub struct BovValveConfig { pub threshold_kpa: f64, pub area_mm2: f64 }`
  - `ExhaustBankConfig.turbo: Option<TurboConfig>` (serde default)
  - `AudioConfig.whine: f64` (default 0.0)

- [ ] **Step 1: Write the failing test**

Create `crates/catback-sim/tests/turbo_config.rs`:

```rust
//! Schema guards for the turbo config section (ADR-0011) and the two
//! turbo engine files. NA configs must keep parsing with no turbo section.

use catback_sim::config::BovConfig;
use catback_sim::EngineConfig;

#[test]
fn turbo_engines_parse_with_expected_shape() {
    let i6 = EngineConfig::from_ron_str(include_str!("../../../engines/i6_turbo.ron"))
        .expect("parse i6_turbo");
    let t = i6.exhaust.banks[0]
        .turbo
        .as_ref()
        .expect("i6_turbo has a turbo");
    assert!(t.shaft.rpm_max > 50_000.0);
    assert!(t.compressor.pr_max > 1.0);
    assert!(t.wastegate.boost_target_kpa > 0.0);
    assert!(matches!(t.bov, BovConfig::Vented(_)), "showcase vents to atmosphere");
    assert!(i6.audio.whine > 0.0);

    let i4 = EngineConfig::from_ron_str(include_str!("../../../engines/i4_commuter_turbo.ron"))
        .expect("parse i4_commuter_turbo");
    let t = i4.exhaust.banks[0].turbo.as_ref().expect("commuter turbo");
    assert!(matches!(t.bov, BovConfig::Recirc(_)), "commuter recirculates (quiet)");
    assert!(
        t.wastegate.boost_target_kpa < i6.exhaust.banks[0].turbo.as_ref().unwrap().wastegate.boost_target_kpa,
        "control runs less boost than the showcase"
    );
}

#[test]
fn na_configs_still_parse_without_turbo() {
    let cfg = EngineConfig::from_ron_str(include_str!("../../../engines/i4_commuter.ron"))
        .expect("parse NA commuter");
    assert!(cfg.exhaust.banks[0].turbo.is_none());
    assert_eq!(cfg.audio.whine, 0.0);
}
```

- [ ] **Step 2: Run it to make sure it fails**

Run: `cargo test -p catback-sim --test turbo_config`
Expected: FAIL — `no field turbo` / `cannot find BovConfig` compile errors.

- [ ] **Step 3: Add the schema to `config.rs`**

In `crates/catback-sim/src/config.rs`, add to `ExhaustBankConfig` (after the `muffler` field):

```rust
    /// Optional Turbo on this bank (ADR-0011). The turbine sits between this
    /// bank's collector and its pipe; every turbo's compressor feeds the
    /// engine's single shared Charge Volume.
    #[serde(default)]
    pub turbo: Option<TurboConfig>,
```

Add the new types after `MufflerConfig`:

```rust
/// One Turbo: turbine + compressor coupled by a shaft state (ADR-0011).
/// All values are starting points to be tuned against `examples/spool.rs`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TurboConfig {
    pub shaft: TurboShaftConfig,
    pub compressor: CompressorConfig,
    pub turbine: TurbineConfig,
    pub wastegate: WastegateConfig,
    /// `None` invites Surge (flutter) on lift; Vented is the loud psshh.
    #[serde(default)]
    pub bov: BovConfig,
    /// Intercooler + piping between compressor and throttle. Boost lives here.
    pub charge_volume_l: f64,
    /// 0 = no intercooling, 1 = charge cools hard toward ambient.
    pub intercooler_effectiveness: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TurboShaftConfig {
    pub inertia_kgm2: f64,
    /// Viscous bearing drag, Nm·s/rad.
    pub friction_nms: f64,
    pub rpm_max: f64,
}

/// Analytic compressor map: capable pressure ratio rises with shaft speed²
/// and the flow relaxes toward conductance × (capable − actual head).
/// Deliberately not digitized turbo data (no badges).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CompressorConfig {
    /// Pressure ratio the map tops out at, at rpm_max and zero flow.
    pub pr_max: f64,
    /// Flow at rpm_max into an ambient-pressure receiver, kg/s.
    pub flow_max_kgs: f64,
    pub efficiency: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TurbineConfig {
    pub area_mm2: f64,
    pub efficiency: f64,
}

/// Bypass around the turbine, servoed to hold the boost target.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct WastegateConfig {
    /// Gauge pressure in the Charge Volume the gate holds, kPa.
    pub boost_target_kpa: f64,
    pub area_mm2: f64,
}

/// Blow-Off Valve on the Charge Volume. Gas-path-wise Vented and Recirc are
/// identical (the compressor inlet IS ambient in this network); they differ
/// in the chain: Recirc suppresses the vent voice (quiet, like real
/// economy-car recirc valves).
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub enum BovConfig {
    #[default]
    None,
    Vented(BovValveConfig),
    Recirc(BovValveConfig),
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BovValveConfig {
    /// Opens when (charge − plenum) differential exceeds this, kPa.
    pub threshold_kpa: f64,
    pub area_mm2: f64,
}
```

In `AudioConfig`, add after `brightness`:

```rust
    /// Turbo whine level, 0..1 (chain-synthesized from shaft state, ADR-0012).
    /// NA engines leave this 0.
    pub whine: f64,
```

and in `impl Default for AudioConfig` add `whine: 0.0,`.

- [ ] **Step 4: Write `engines/i6_turbo.ron`**

Model on `engines/s54.ron` layout (same firing order for an I6); mild-overlap turbo cams, lower compression, one big dramatic turbo:

```ron
// Turbo I6 — the turbo-phase Showcase Engine (see CONTEXT.md): a generic
// ~3.0 L inline-6 with one deliberately BIG single turbo. No badge; the bar
// is archetype character (docs/reference-recordings.md): real lag, loud
// vented BOV, prominent whine. Tuning contract: examples/spool.rs bands.
EngineConfig(
    name: "TURBO I6 // 3.0L SINGLE",
    mechanism: CrankSlider((
        bore_mm: 84.0,
        stroke_mm: 90.0,
        rod_mm: 145.0,
        compression_ratio: 9.0, // boosted engines run low static CR
        cylinders: [
            (fire_deg: 0.0),   // 1-5-3-6-2-4
            (fire_deg: 480.0),
            (fire_deg: 240.0),
            (fire_deg: 600.0),
            (fire_deg: 120.0),
            (fire_deg: 360.0),
        ],
    )),
    crank: (
        inertia_kgm2: 0.24,
        friction_constant_nm: 9.0,
        friction_viscous_nms: 0.055,
    ),
    valvetrain: (
        // Mild overlap: big overlap + boost blows fresh charge straight
        // through to a hot turbine (afterburn chaos).
        intake: (diameter_mm: 36.0, max_lift_mm: 9.5, open_deg: 350.0, close_deg: 592.0, cd: 0.65),
        exhaust: (diameter_mm: 30.0, max_lift_mm: 9.0, open_deg: 138.0, close_deg: 372.0, cd: 0.65),
    ),
    intake: (
        plenum_volume_l: 3.5,
        throttle_diameter_mm: 70.0,
        idle_bleed: 0.0030,
        idle_rpm_target: 800.0,
        runner: (length_m: 0.32, diameter_mm: 38.0),
    ),
    exhaust: (
        banks: [
            (
                cylinders: [0, 1, 2, 3, 4, 5],
                primary: (length_m: 0.45, diameter_mm: 38.0),
                collector_volume_l: 1.2,
                pipe: (length_m: 2.8, diameter_mm: 70.0), // fat downpipe/catback
                muffler: Some((
                    volume_l: 14.0,
                    absorption: 0.0,
                    tailpipe: (length_m: 0.5, diameter_mm: 60.0),
                )),
                turbo: Some((
                    shaft: (inertia_kgm2: 0.00015, friction_nms: 0.000002, rpm_max: 140000.0),
                    compressor: (pr_max: 2.6, flow_max_kgs: 0.30, efficiency: 0.72),
                    turbine: (area_mm2: 1200.0, efficiency: 0.65),
                    wastegate: (boost_target_kpa: 90.0, area_mm2: 800.0),
                    bov: Vented((threshold_kpa: 20.0, area_mm2: 400.0)),
                    charge_volume_l: 9.0,
                    intercooler_effectiveness: 0.75,
                )),
            ),
        ],
    ),
    ignition: (
        timing_deg_btdc: 16.0, // boosted charge burns fast; conservative timing
        burn_duration_deg: 50.0,
        rev_limit_rpm: 7000.0,
    ),
    fuel: (afr: 14.7, lhv_mj_per_kg: 44.0, combustion_efficiency: 0.85),
    starter: (torque_nm: 130.0, max_rpm: 400.0),
    audio: (
        impulse_response: Some("assets/ange/smooth_39.wav"),
        convolution: 1.0,
        volume: 1.0,
        lf_noise: 0.8,
        hf_noise: 0.1,
        brightness: 0.9,
        whine: 0.5,
    ),
)
```

- [ ] **Step 5: Write `engines/i4_commuter_turbo.ron`**

Copy `engines/i4_commuter.ron` verbatim, then apply ONLY these deltas (the control doctrine: everything else stays boring-identical):

```ron
// Header comment: this is the Turbo Control Engine — the NA commuter with a
// small, fast-spooling turbo and a RECIRCULATING valve, which is why real
// economy turbos never psshh. Keep it boring; its diagnostic value dies if
// it gets tuned interesting. Tuning contract: examples/spool.rs bands.
    name: "COMMUTER 1.8T // 1.8L I4 TURBO",
    // mechanism: compression_ratio: 9.5 (was 10.0) — mild boost headroom
    // ignition: timing_deg_btdc: 18.0 (was 20.0)
    // exhaust bank gains:
                turbo: Some((
                    shaft: (inertia_kgm2: 0.000025, friction_nms: 0.000001, rpm_max: 200000.0),
                    compressor: (pr_max: 1.9, flow_max_kgs: 0.12, efficiency: 0.70),
                    turbine: (area_mm2: 550.0, efficiency: 0.62),
                    wastegate: (boost_target_kpa: 55.0, area_mm2: 400.0),
                    bov: Recirc((threshold_kpa: 15.0, area_mm2: 250.0)),
                    charge_volume_l: 5.0,
                    intercooler_effectiveness: 0.70,
                )),
    // audio: whine: 0.15 — subtle; every other audio value identical to the NA file
```

(Write the full file — the deltas above spliced into a copy of `i4_commuter.ron`.)

- [ ] **Step 6: Run the test and existing suite**

Run: `cargo test -p catback-sim --test turbo_config`
Expected: PASS (2 tests).
Run: `cargo test --workspace`
Expected: PASS — no existing test touches the new optional fields.

- [ ] **Step 7: Commit**

```powershell
cargo fmt
git add crates/catback-sim/src/config.rs engines/i6_turbo.ron engines/i4_commuter_turbo.ron crates/catback-sim/tests/turbo_config.rs
git commit -m "Add the turbo config schema and the two badge-free turbo engine configs"
```

---

### Task 2: `Volume::withdraw` / `Volume::deposit` — enthalpy-explicit transfer

Machines that do work on gas (compressor heats it, turbine extracts from it) can't use `gas::transfer`, which always carries donor enthalpy. These two primitives expose the accumulator pattern with an explicit enthalpy.

**Files:**
- Modify: `crates/catback-sim/src/gas.rs` (impl Volume, after `burn_fresh` ~line 65)
- Test: `crates/catback-sim/src/gas.rs` (mod tests)

**Interfaces:**
- Produces:
  - `Volume::withdraw(&mut self, dm: f64) -> (f64, f64, f64)` — queues removal of up to `dm` kg (capped at 0.25·mass, the same guard as `transfer`); returns `(dm_actual, enthalpy_j_per_kg, fresh_frac)`.
  - `Volume::deposit(&mut self, dm: f64, h_per_kg: f64, fresh_frac: f64)` — queues arrival carrying the given enthalpy.
  - Both are accumulator-based: effects land on the next `apply()`, like all flows.

- [ ] **Step 1: Write the failing tests** (append inside `mod tests` in `gas.rs`)

```rust
    #[test]
    fn withdraw_deposit_round_trip_conserves() {
        let mut a = Volume::new(1e-3, 2.0 * P_ATM, 600.0);
        let mut b = Volume::new_ambient(1e-3);
        let (m0, e0) = (a.mass + b.mass, a.energy + b.energy);
        let (dm, h, fresh) = a.withdraw(1e-4);
        b.deposit(dm, h, fresh);
        a.apply();
        b.apply();
        assert!((a.mass + b.mass - m0).abs() < 1e-15);
        assert!((a.energy + b.energy - e0).abs() < 1e-9);
    }

    #[test]
    fn deposit_with_extra_enthalpy_adds_energy() {
        // A compressor deposits hotter gas than it withdrew: the difference
        // is shaft work appearing as gas energy.
        let mut a = Volume::new_ambient(1e-3);
        let mut b = Volume::new_ambient(1e-3);
        let e0 = a.energy + b.energy;
        let (dm, h, fresh) = a.withdraw(1e-5);
        let work_per_kg = 50_000.0;
        b.deposit(dm, h + work_per_kg, fresh);
        a.apply();
        b.apply();
        assert!((a.energy + b.energy - e0 - dm * work_per_kg).abs() < 1e-9);
    }

    #[test]
    fn withdraw_respects_stability_cap() {
        let mut a = Volume::new_ambient(1e-6);
        let (dm, _, _) = a.withdraw(1.0);
        assert!(dm <= 0.25 * a.mass + 1e-18, "capped at a quarter of the source");
    }
```

- [ ] **Step 2: Run to verify failure**

Run: `cargo test -p catback-sim withdraw`
Expected: FAIL — `no method named withdraw`.

- [ ] **Step 3: Implement** (in `impl Volume`, after `burn_fresh`)

```rust
    /// Queue removal of up to `dm` kg (capped at a quarter of current mass —
    /// the same stability guard as `transfer`). Returns (actual kg, enthalpy
    /// J/kg, fresh fraction) so a machine can deposit it elsewhere with work
    /// added or extracted en route (compressor, turbine).
    pub fn withdraw(&mut self, dm: f64) -> (f64, f64, f64) {
        let dm = dm.clamp(0.0, 0.25 * self.mass);
        let h = CP * self.temperature();
        let fresh = (self.fresh / self.mass).clamp(0.0, 1.0);
        self.dm -= dm;
        self.de -= dm * h;
        self.dfresh -= dm * fresh;
        (dm, h, fresh)
    }

    /// Queue arrival of `dm` kg carrying `h_per_kg` enthalpy.
    pub fn deposit(&mut self, dm: f64, h_per_kg: f64, fresh_frac: f64) {
        self.dm += dm;
        self.de += dm * h_per_kg;
        self.dfresh += dm * fresh_frac.clamp(0.0, 1.0);
    }
```

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-sim withdraw deposit`
Expected: 3 new tests PASS; run `cargo test -p catback-sim` — all pass.

- [ ] **Step 5: Commit**

```powershell
cargo fmt
git add crates/catback-sim/src/gas.rs
git commit -m "Add enthalpy-explicit Volume withdraw/deposit for gas machines"
```

---

### Task 3: `turbo.rs` — shaft, compressor, BOV (the intake side)

**Files:**
- Create: `crates/catback-sim/src/turbo.rs`
- Modify: `crates/catback-sim/src/lib.rs` (add `pub mod turbo;`)
- Test: inline `mod tests` in `turbo.rs`

**Interfaces:**
- Consumes: `TurboConfig`/`BovConfig` (Task 1), `Volume::withdraw/deposit` (Task 2), `gas::{exchange, orifice_mass_flow, CP, GAMMA, P_ATM}`.
- Produces (Task 4 adds `step_exhaust`; Task 5 wires into Engine):
  - `pub struct Turbo` with public telemetry fields `compressor_flow: f64` (kg/s, negative = surge backflow), `vent_flow: f64` (kg/s), `w_turbine: f64` (W), and `pub outlet: Volume`.
  - `Turbo::from_config(cfg: &TurboConfig) -> Result<Turbo, String>`
  - `Turbo::step_intake(&mut self, ambient: &mut Volume, charge: &mut Volume, plenum_p: f64, dt: f64)` — compressor flow + delivery heating, BOV, shaft integration (uses `w_turbine` stored by the previous step's exhaust phase — a one-step lag, 20 µs, irrelevant).
  - `Turbo::shaft_rpm(&self) -> f64`, `Turbo::rpm_max(&self) -> f64`, `Turbo::load(&self) -> f64` (0..1, `(ω/ω_max)·(flow⁺/flow_max)` — the whine key), `Turbo::bov_is_recirc(&self) -> bool`, `Turbo::boost_target_kpa(&self) -> f64`.

- [ ] **Step 1: Write the file with failing tests first**

Create `crates/catback-sim/src/turbo.rs` with the struct skeleton, `todo!()` bodies, and this test module (tests live in-module so they can set private fields):

```rust
//! The Turbo: turbine + compressor flow elements coupled by a shaft state
//! (ADR-0011). One Turbo attaches per Exhaust Bank; every turbo's compressor
//! feeds the engine's single shared Charge Volume. Lag, boost torque, and
//! Surge (flutter) are emergent; nothing here scripts a sound.

use crate::config::{BovConfig, TurboConfig};
use crate::gas::{self, Volume, CP, GAMMA, P_ATM};
use std::f64::consts::TAU;

/// Discharge coefficient for turbine/wastegate/BOV orifices.
const CD: f64 = 0.8;
/// Compressor duct gas inertance as a relaxation time (s). Together with the
/// Charge Volume compliance this sets the surge (flutter) rate.
const COMP_TAU: f64 = 0.003;
/// Deep-surge hysteresis: past the surge line the map cannot hold its head —
/// capability collapses to this fraction (gauge) until backflow has relieved
/// the charge below the re-arm fraction. A linear conductance map alone is
/// overdamped and cannot limit-cycle; this collapse is the spec's sanctioned
/// relaxation-oscillation surge model (the gas dynamics still set the rate).
const SURGE_COLLAPSE: f64 = 0.3;
const SURGE_REARM: f64 = 0.85;
const SURGE_FLOW_FRAC: f64 = 0.1;
/// Torque = power / max(ω, this fraction of ω_max): a stalled turbine has
/// large but finite torque (blade impulse); bare P/ω would spool the shaft
/// instantly from rest.
const TORQUE_OMEGA_FLOOR_FRAC: f64 = 0.25;
/// Wastegate proportional band (fraction of boost target) and slew (1/s).
const WG_PBAND: f64 = 0.15;
const WG_SLEW: f64 = 10.0;
/// BOV proportional band (fraction of threshold) and slew (1/s) — spring
/// valves move in milliseconds.
const BOV_PBAND: f64 = 0.5;
const BOV_SLEW: f64 = 40.0;
/// Hard overspeed clamp headroom; hitting it in a harness is a failure
/// (the wastegate must prevent it).
const OVERSPEED: f64 = 1.05;
```

Test module (bottom of file):

```rust
#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{
        BovValveConfig, CompressorConfig, TurbineConfig, TurboShaftConfig, WastegateConfig,
    };
    use crate::gas::T_ATM;
    use crate::DT;

    fn cfg(bov: BovConfig) -> TurboConfig {
        TurboConfig {
            shaft: TurboShaftConfig {
                inertia_kgm2: 1.5e-4,
                friction_nms: 2e-6,
                rpm_max: 140_000.0,
            },
            compressor: CompressorConfig {
                pr_max: 2.6,
                flow_max_kgs: 0.30,
                efficiency: 0.72,
            },
            turbine: TurbineConfig {
                area_mm2: 1200.0,
                efficiency: 0.65,
            },
            wastegate: WastegateConfig {
                boost_target_kpa: 90.0,
                area_mm2: 800.0,
            },
            bov,
            charge_volume_l: 9.0,
            intercooler_effectiveness: 0.75,
        }
    }

    #[test]
    fn spinning_compressor_builds_boost() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        t.omega = t.omega_max; // full spin, held (no turbine power needed)
        let mut amb = Volume::new_ambient(1000.0);
        let mut charge = Volume::new_ambient(0.009);
        for _ in 0..48_000 {
            t.omega = t.omega_max; // hold against compressor load
            t.step_intake(&mut amb, &mut charge, P_ATM, DT);
            amb.apply();
            charge.apply();
        }
        let pr = charge.pressure() / P_ATM;
        assert!(pr > 2.0, "full-speed map should near pr_max, got {pr:.2}");
        assert!(pr < 2.7, "cannot exceed the map, got {pr:.2}");
        assert!(
            charge.temperature() > T_ATM + 20.0,
            "compression heats the charge (got {:.0} K)",
            charge.temperature()
        );
    }

    #[test]
    fn unpowered_shaft_spins_down() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        t.omega = 0.5 * t.omega_max;
        let w0 = t.omega;
        let mut amb = Volume::new_ambient(1000.0);
        let mut charge = Volume::new_ambient(0.009);
        let mut sink = Volume::new_ambient(1000.0);
        for _ in 0..48_000 {
            t.step_intake(&mut amb, &mut charge, P_ATM, DT);
            // Drain the charge (an open throttle): sustained flow means
            // sustained compressor work; a dead-headed charge would let the
            // flow — and the deceleration — stall out.
            gas::exchange(&mut charge, &mut sink, 2e-3, 0.7, DT);
            amb.apply();
            charge.apply();
            sink.apply();
        }
        assert!(t.omega < 0.7 * w0, "compressor work + friction must decelerate it");
    }

    #[test]
    fn bov_vents_when_throttle_closes_on_boost() {
        let mut t = Turbo::from_config(&cfg(BovConfig::Vented(BovValveConfig {
            threshold_kpa: 20.0,
            area_mm2: 400.0,
        })))
        .unwrap();
        let mut amb = Volume::new_ambient(1000.0);
        let mut charge = Volume::new(0.009, 1.8 * P_ATM, 330.0);
        // Closed throttle: plenum deep in vacuum.
        let plenum_p = 0.35 * P_ATM;
        let mut vent_peak = 0.0f64;
        for _ in 0..(0.5 / DT) as usize {
            t.step_intake(&mut amb, &mut charge, plenum_p, DT);
            amb.apply();
            charge.apply();
            vent_peak = vent_peak.max(t.vent_flow);
        }
        assert!(vent_peak > 0.02, "vent flow must spike, got {vent_peak:.3} kg/s");
        assert!(
            charge.pressure() < 1.15 * P_ATM,
            "charge must blow down, got {:.0} Pa",
            charge.pressure()
        );
    }

    #[test]
    fn no_bov_surges_in_a_limit_cycle() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        t.omega = 0.6 * t.omega_max;
        let mut amb = Volume::new_ambient(1000.0);
        // Charge pumped well above what 0.6·ω_max can hold: surge territory.
        let mut charge = Volume::new(0.009, 2.2 * P_ATM, 330.0);
        let mut onsets = 0;
        let mut prev = 0.0f64;
        for _ in 0..(1.0 / DT) as usize {
            t.omega = 0.6 * t.omega_max; // hold speed; we test the flow cycle
            t.step_intake(&mut amb, &mut charge, 2.0 * P_ATM, DT);
            amb.apply();
            charge.apply();
            if prev >= 0.0 && t.compressor_flow < 0.0 {
                onsets += 1;
            }
            prev = t.compressor_flow;
        }
        assert!(
            (2..=80).contains(&onsets),
            "expected a flutter limit cycle, got {onsets} backflow onsets"
        );
    }
}
```

- [ ] **Step 2: Register the module and verify tests fail**

Add `pub mod turbo;` to `crates/catback-sim/src/lib.rs` (after `pub mod powertrain;`) and `pub use turbo::Turbo;` to the re-exports.

Run: `cargo test -p catback-sim turbo::`
Expected: FAIL — `todo!()` panics (or compile errors until the skeleton is complete).

- [ ] **Step 3: Implement the struct and `step_intake`**

```rust
pub struct Turbo {
    // Shaft.
    omega: f64,
    inertia: f64,
    friction: f64,
    omega_max: f64,
    // Compressor map.
    pr_max: f64,
    flow_max: f64,
    eff_c: f64,
    // Turbine (used by step_exhaust, Task 4).
    turbine_area: f64,
    eff_t: f64,
    /// Small downpipe-entry volume between turbine and the bank pipe.
    pub outlet: Volume,
    // Wastegate.
    boost_target: f64, // Pa gauge
    wg_area: f64,
    wg: f64,
    // BOV.
    bov: BovConfig,
    bov_open: f64,
    /// Deep-surge latch (see SURGE_COLLAPSE).
    surging: bool,
    // Telemetry, read by Engine for gauges/audio/view.
    pub compressor_flow: f64,
    pub vent_flow: f64,
    pub w_turbine: f64,
}

impl Turbo {
    pub fn from_config(cfg: &TurboConfig) -> Result<Self, String> {
        for (what, v) in [
            ("turbo shaft inertia_kgm2", cfg.shaft.inertia_kgm2),
            ("turbo shaft rpm_max", cfg.shaft.rpm_max),
            ("compressor pr_max - 1", cfg.compressor.pr_max - 1.0),
            ("compressor flow_max_kgs", cfg.compressor.flow_max_kgs),
            ("compressor efficiency", cfg.compressor.efficiency),
            ("turbine area_mm2", cfg.turbine.area_mm2),
            ("turbine efficiency", cfg.turbine.efficiency),
            ("wastegate boost_target_kpa", cfg.wastegate.boost_target_kpa),
            ("wastegate area_mm2", cfg.wastegate.area_mm2),
            ("charge_volume_l", cfg.charge_volume_l),
        ] {
            if v <= 0.0 {
                return Err(format!("{what} must be positive"));
            }
        }
        Ok(Self {
            omega: 0.0,
            inertia: cfg.shaft.inertia_kgm2,
            friction: cfg.shaft.friction_nms,
            omega_max: cfg.shaft.rpm_max * TAU / 60.0,
            pr_max: cfg.compressor.pr_max,
            flow_max: cfg.compressor.flow_max_kgs,
            eff_c: cfg.compressor.efficiency.min(1.0),
            turbine_area: cfg.turbine.area_mm2 * 1e-6,
            eff_t: cfg.turbine.efficiency.min(1.0),
            outlet: Volume::new_ambient(2.0 / 1000.0),
            boost_target: cfg.wastegate.boost_target_kpa * 1000.0,
            wg_area: cfg.wastegate.area_mm2 * 1e-6,
            wg: 0.0,
            bov: cfg.bov.clone(),
            bov_open: 0.0,
            surging: false,
            compressor_flow: 0.0,
            vent_flow: 0.0,
            w_turbine: 0.0,
        })
    }

    pub fn shaft_rpm(&self) -> f64 {
        self.omega * 60.0 / TAU
    }

    pub fn rpm_max(&self) -> f64 {
        self.omega_max * 60.0 / TAU
    }

    /// Whine key, 0..1: spin × forward flow. Collapses to 0 during surge
    /// backflow, which is what amplitude-modulates the whine into flutter.
    pub fn load(&self) -> f64 {
        (self.omega / self.omega_max).clamp(0.0, 1.0)
            * (self.compressor_flow.max(0.0) / self.flow_max).clamp(0.0, 1.0)
    }

    pub fn bov_is_recirc(&self) -> bool {
        matches!(self.bov, BovConfig::Recirc(_))
    }

    pub fn boost_target_kpa(&self) -> f64 {
        self.boost_target / 1000.0
    }

    /// Compressor + BOV + shaft integration. Uses `w_turbine` from the
    /// previous step's exhaust phase (one-step lag, 20 µs at SIM_RATE).
    pub fn step_intake(&mut self, ambient: &mut Volume, charge: &mut Volume, plenum_p: f64, dt: f64) {
        // Analytic map: capable delivery pressure rises with spin²; flow
        // relaxes toward conductance × (capable − actual) head. Charge
        // pressure above capability drives the flow NEGATIVE: surge backflow.
        let spin = (self.omega / self.omega_max).clamp(0.0, 1.2);
        let mut p_cap = P_ATM * (1.0 + (self.pr_max - 1.0) * spin * spin);
        // Deep-surge hysteresis: crossing the surge line collapses the
        // capability until backflow relieves the charge — the relaxation
        // limit cycle whose rate the charge volume + conductance set. This
        // is the flutter (chu-chu-chu).
        if self.surging {
            if charge.pressure() < P_ATM + SURGE_REARM * (p_cap - P_ATM) {
                self.surging = false;
            }
        } else if charge.pressure() > p_cap
            && self.compressor_flow < SURGE_FLOW_FRAC * self.flow_max
        {
            self.surging = true;
        }
        if self.surging {
            p_cap = P_ATM + SURGE_COLLAPSE * (p_cap - P_ATM);
        }
        let g = self.flow_max / (P_ATM * (self.pr_max - 1.0));
        let target = g * (p_cap - charge.pressure());
        let k = (dt / COMP_TAU).min(1.0);
        self.compressor_flow += (target - self.compressor_flow) * k;

        let pr = (charge.pressure() / P_ATM).max(1.0);
        let ideal_w = CP * ambient.temperature() * (pr.powf((GAMMA - 1.0) / GAMMA) - 1.0);
        let mut w_c = 0.0;
        if self.compressor_flow > 0.0 {
            // Forward: pump ambient air in, heated by compression work.
            let (dm, h, fresh) = ambient.withdraw(self.compressor_flow * dt);
            charge.deposit(dm, h + ideal_w / self.eff_c, fresh);
            w_c = self.compressor_flow * ideal_w / self.eff_c;
        } else if self.compressor_flow < 0.0 {
            // Surge: the charge blows back out through the compressor.
            let (dm, h, fresh) = charge.withdraw(-self.compressor_flow * dt);
            ambient.deposit(dm, h, fresh);
        }

        // BOV: spring valve on (charge − plenum) differential. Gas-path-wise
        // Vented and Recirc are identical here (compressor inlet is ambient);
        // Recirc only quiets the chain voice (Engine::turbo_state).
        self.vent_flow = 0.0;
        if let BovConfig::Vented(v) | BovConfig::Recirc(v) = &self.bov {
            let thr = v.threshold_kpa * 1000.0;
            let target = ((charge.pressure() - plenum_p - thr) / (BOV_PBAND * thr)).clamp(0.0, 1.0);
            let s = BOV_SLEW * dt;
            self.bov_open += (target - self.bov_open).clamp(-s, s);
            if self.bov_open > 1e-4 {
                let area = v.area_mm2 * 1e-6 * self.bov_open;
                self.vent_flow = gas::exchange(charge, ambient, area, CD, dt).max(0.0);
            }
        }

        // Shaft: I·dω/dt = (W_t − W_c)/ω_eff − friction·ω. Turbo lag IS this
        // line. ω_eff floors at a fraction of ω_max so stall torque is large
        // but finite (see TORQUE_OMEGA_FLOOR_FRAC).
        let w_eff = self.omega.max(TORQUE_OMEGA_FLOOR_FRAC * self.omega_max);
        let torque = (self.w_turbine - w_c) / w_eff - self.friction * self.omega;
        self.omega = (self.omega + torque / self.inertia * dt).clamp(0.0, self.omega_max * OVERSPEED);
    }
}
```

- [ ] **Step 4: Run the tests**

Run: `cargo test -p catback-sim turbo::`
Expected: all 4 PASS. If `no_bov_surges_in_a_limit_cycle` gives 0 or >80 onsets, tune `COMP_TAU` (larger = slower flutter) — the band is deliberately wide; record the final value in the constant's comment.

- [ ] **Step 5: Commit**

```powershell
cargo fmt
git add crates/catback-sim/src/turbo.rs crates/catback-sim/src/lib.rs
git commit -m "Add the Turbo element: shaft state, analytic compressor, BOV, emergent surge"
```

---

### Task 4: `turbo.rs` — turbine work extraction and wastegate

**Files:**
- Modify: `crates/catback-sim/src/turbo.rs`
- Test: inline `mod tests`

**Interfaces:**
- Produces:
  - `Turbo::step_exhaust(&mut self, collector: &mut Volume, boost_gauge_pa: f64, dt: f64)` — turbine orifice flow with enthalpy extraction into `self.outlet`, wastegate bypass, stores `w_turbine` for the next `step_intake`. Does NOT call `self.outlet.apply()` — the Engine applies it in the plena loop (Task 5), matching the collector's one-step-lag pattern.
  - `Turbo::wg_open(&self) -> f64` (0..1, for gauges).

- [ ] **Step 1: Write the failing tests** (append to `mod tests`)

```rust
    #[test]
    fn hot_exhaust_spins_the_shaft_up() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        let mut amb = Volume::new_ambient(1000.0);
        let mut charge = Volume::new_ambient(0.009);
        let mut sink = Volume::new_ambient(1000.0);
        for _ in 0..(2.0 / DT) as usize {
            // A fresh hot high-pressure collector every step: a WOT feed.
            let mut coll = Volume::new(0.0012, 1.8 * P_ATM, 950.0);
            t.step_exhaust(&mut coll, 0.0, DT);
            t.outlet.apply();
            coll.apply();
            // Outlet drains to ambient so backpressure doesn't build.
            gas::exchange(&mut t.outlet, &mut sink, 3.5e-3, 0.8, DT);
            t.outlet.apply();
            sink.apply();
            t.step_intake(&mut amb, &mut charge, P_ATM, DT);
            amb.apply();
            charge.apply();
        }
        assert!(
            t.shaft_rpm() > 20_000.0,
            "2 s of hot flow must spool it, got {:.0} rpm",
            t.shaft_rpm()
        );
        assert!(t.shaft_rpm() <= t.rpm_max() * OVERSPEED + 1.0, "clamped");
        assert!(
            charge.pressure() > 1.1 * P_ATM,
            "spooled shaft must be making boost"
        );
    }

    #[test]
    fn turbine_cools_the_gas_it_passes() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        let mut coll = Volume::new(0.0012, 2.0 * P_ATM, 900.0);
        for _ in 0..2000 {
            t.step_exhaust(&mut coll, 0.0, DT);
            coll.apply();
            t.outlet.apply();
        }
        assert!(
            t.outlet.temperature() < 890.0,
            "work extraction leaves the outlet cooler than the feed, got {:.0} K",
            t.outlet.temperature()
        );
        assert!(t.w_turbine > 0.0);
    }

    #[test]
    fn wastegate_opens_above_target_and_closes_below() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        let mut coll = Volume::new(0.0012, 1.5 * P_ATM, 800.0);
        for _ in 0..(0.5 / DT) as usize {
            t.step_exhaust(&mut coll, 120_000.0, DT); // 120 kPa boost > 90 target
            coll.apply();
            t.outlet.apply();
        }
        assert!(t.wg_open() > 0.9, "well over target: gate open, got {}", t.wg_open());
        for _ in 0..(0.5 / DT) as usize {
            t.step_exhaust(&mut coll, 40_000.0, DT); // under target
            coll.apply();
            t.outlet.apply();
        }
        assert!(t.wg_open() < 0.1, "under target: gate closed, got {}", t.wg_open());
    }
```

- [ ] **Step 2: Run to verify failure**

Run: `cargo test -p catback-sim turbo::`
Expected: FAIL — `no method named step_exhaust`.

- [ ] **Step 3: Implement**

```rust
    pub fn wg_open(&self) -> f64 {
        self.wg
    }

    /// Turbine + wastegate for one step. `boost_gauge_pa` is the Charge
    /// Volume gauge pressure (the engine reads it before the bank loop).
    /// `self.outlet` is applied by the engine's plena loop, like collectors.
    pub fn step_exhaust(&mut self, collector: &mut Volume, boost_gauge_pa: f64, dt: f64) {
        // Wastegate: proportional above the boost target, slewed like an
        // actuator. A small overboost spike before it settles is physical
        // (spring preload) and audible — keep it.
        let err = (boost_gauge_pa - self.boost_target) / (WG_PBAND * self.boost_target);
        let s = WG_SLEW * dt;
        self.wg += (err.clamp(0.0, 1.0) - self.wg).clamp(-s, s);

        // Turbine: orifice flow, enthalpy extracted to the shaft; the parcel
        // arrives in the outlet cooler and calmer (the muffled turbo note).
        self.w_turbine = 0.0;
        let (p_up, p_dn) = (collector.pressure(), self.outlet.pressure());
        if p_up > p_dn {
            let t_up = collector.temperature();
            let mdot = gas::orifice_mass_flow(p_up, t_up, p_dn, self.turbine_area, CD);
            let (dm, h, fresh) = collector.withdraw(mdot * dt);
            let pr = (p_dn / p_up).clamp(1e-3, 1.0);
            let w_per_kg = self.eff_t * CP * t_up * (1.0 - pr.powf((GAMMA - 1.0) / GAMMA));
            self.outlet.deposit(dm, (h - w_per_kg).max(0.1 * h), fresh);
            self.w_turbine = w_per_kg * dm / dt;
        } else {
            // Brief reverse puff (wave reflection); no work either way.
            gas::exchange(&mut self.outlet, collector, self.turbine_area, CD, dt);
        }

        // Wastegate bypass around the turbine, collector → outlet.
        if self.wg > 1e-4 {
            gas::exchange(collector, &mut self.outlet, self.wg_area * self.wg, CD, dt);
        }
    }
```

- [ ] **Step 4: Run the tests**

Run: `cargo test -p catback-sim turbo::`
Expected: all 7 PASS.

- [ ] **Step 5: Commit**

```powershell
cargo fmt
git add crates/catback-sim/src/turbo.rs
git commit -m "Add turbine work extraction and the wastegate to the Turbo element"
```

---

### Task 5: Engine wiring — charge volume, throttle source, bank turbine, `turbo_state`

**Files:**
- Modify: `crates/catback-sim/src/engine.rs` (ExhaustBank ~line 107, Engine struct ~line 121, `from_config` ~line 171, `step_gas` ~line 335, plena loop ~line 454, `audio_signal` ~line 492, `gauges` ~line 596)
- Test: `crates/catback-sim/tests/turbo_engine.rs` (new)

**Interfaces:**
- Consumes: `Turbo` (Tasks 3–4), `TurboConfig` (Task 1).
- Produces:
  - `ExhaustBank.turbo: Option<Turbo>` (private, like the other bank fields).
  - `Engine.charge: Option<Volume>` + `Engine.charge_cool_rate: f64` (private).
  - `pub struct TurboState { pub shaft_rpm: f64, pub shaft_rpm_max: f64, pub boost_kpa: f64, pub boost_target_kpa: f64, pub load: f64, pub vent_kgs: f64, pub surge_kgs: f64, pub outlet_t: f64, pub wastegate: f64, pub recirc: bool }` (derive `Clone, Debug, Default`), re-exported from `lib.rs`.
  - `Engine::turbo_state(&self) -> Option<TurboState>` — `None` for NA engines.
  - `Gauges.turbo: Option<TurboState>`.
  - `audio_signal()` sums per-bank audio nodes: turbine outlet for turbo banks, collector for NA banks (ADR-0012).

- [ ] **Step 1: Write the failing integration test**

Create `crates/catback-sim/tests/turbo_engine.rs`:

```rust
//! The turbo I6 must idle, then build boost toward the wastegate target at
//! held WOT on the dyno — lag, boost, and regulation emerging end-to-end.

use catback_sim::{Engine, EngineConfig, Powertrain, DT};

#[test]
fn turbo_i6_idles_then_boosts_to_target() {
    let cfg = EngineConfig::from_ron_str(include_str!("../../../engines/i6_turbo.ron"))
        .expect("parse i6_turbo");
    let engine = Engine::from_config(&cfg).expect("build turbo engine");
    let mut pt = Powertrain::dyno(engine);

    // Crank and catch.
    let mut caught = false;
    let mut t = 0.0;
    while t < 4.0 {
        pt.engine.inputs.ignition = t >= 0.2;
        if !caught && pt.engine.rpm() > 1000.0 {
            caught = true;
        }
        pt.engine.inputs.starter = t >= 0.2 && !caught;
        pt.step(DT);
        t += DT;
    }
    assert!(caught, "turbo engine never caught");

    let ts = pt.engine.turbo_state().expect("turbo engine exposes state");
    assert!(ts.boost_kpa < 10.0, "no boost at idle, got {:.1} kPa", ts.boost_kpa);

    // WOT against a PI-held dyno load (a fixed load would either stall the
    // pre-boost engine or let the boosted one hit the limiter — the
    // steady.rs lesson: never measure a pegged-throttle free-rev).
    pt.engine.inputs.throttle = 1.0;
    let mut boost_peak = 0.0f64;
    let mut shaft_peak = 0.0f64;
    let mut brake = 0.0f64;
    for _ in 0..(6.0 / DT) as usize {
        let err = pt.engine.rpm() - 4200.0;
        brake = (brake + 8.0 * err * DT).clamp(0.0, 900.0);
        pt.set_dyno((brake + 0.4 * err).clamp(0.0, 900.0));
        pt.step(DT);
        let ts = pt.engine.turbo_state().unwrap();
        boost_peak = boost_peak.max(ts.boost_kpa);
        shaft_peak = shaft_peak.max(ts.shaft_rpm);
    }
    let target = pt.engine.turbo_state().unwrap().boost_target_kpa;
    assert!(
        boost_peak > 0.6 * target,
        "6 s of loaded WOT must approach target ({target:.0} kPa), peaked {boost_peak:.1}"
    );
    assert!(
        shaft_peak <= pt.engine.turbo_state().unwrap().shaft_rpm_max * 1.05 + 1.0,
        "overspeed clamp respected"
    );
    let rpm = pt.engine.rpm();
    assert!(rpm > 3000.0 && rpm < 5500.0, "dyno hold sane, got {rpm:.0} rpm");
}

#[test]
fn na_engine_has_no_turbo_state() {
    let cfg = EngineConfig::from_ron_str(include_str!("../../../engines/i4_commuter.ron")).unwrap();
    let engine = Engine::from_config(&cfg).unwrap();
    assert!(engine.turbo_state().is_none());
    assert!(engine.gauges().turbo.is_none());
}
```

- [ ] **Step 2: Run to verify failure**

Run: `cargo test -p catback-sim --test turbo_engine`
Expected: FAIL — `no method named turbo_state`.

- [ ] **Step 3: Wire the engine.** All edits in `engine.rs`:

(a) Imports: add `use crate::turbo::Turbo;` and extend the config import if needed.

(b) `ExhaustBank` gains a field:

```rust
struct ExhaustBank {
    primaries: Vec<(usize, gas::Pipe)>,
    collector: Volume,
    pipe: gas::Pipe,
    muffler: Option<(Volume, gas::Pipe)>,
    /// Turbine + shaft + this bank's compressor (ADR-0011); the compressor
    /// feeds the engine's shared `charge` volume.
    turbo: Option<Turbo>,
}
```

(c) `Engine` gains two fields (after `plenum`):

```rust
    /// Shared Charge Volume when any bank has a Turbo (intercooler + piping);
    /// the throttle draws from it instead of ambient. `None` = NA: today's
    /// exact wiring, zero new elements.
    charge: Option<Volume>,
    /// Intercooler strength: charge cools toward ambient at this rate (1/s).
    charge_cool_rate: f64,
```

(d) `from_config`: inside the bank-building `.map(...)`, add to the `ExhaustBank` literal:

```rust
                    turbo: b.turbo.as_ref().map(Turbo::from_config).transpose()?,
```

After `banks` are built, derive the charge volume from the first turbo config found (validate consistency):

```rust
        let turbo_cfgs: Vec<_> = cfg.exhaust.banks.iter().filter_map(|b| b.turbo.as_ref()).collect();
        let (charge, charge_cool_rate) = match turbo_cfgs.first() {
            Some(tc) => {
                if tc.charge_volume_l <= 0.0 {
                    return Err("turbo charge_volume_l must be positive".into());
                }
                (
                    Some(Volume::new_ambient(tc.charge_volume_l / 1000.0)),
                    12.0 * tc.intercooler_effectiveness.clamp(0.0, 1.0),
                )
            }
            None => (None, 0.0),
        };
```

and set `charge, charge_cool_rate` in the `Ok(Self { ... })` literal.

(e) `step_gas`, intake side — immediately before the existing `gas::exchange(&mut self.ambient, &mut self.plenum, ...)` call (~line 367), insert the compressor/BOV phase and switch the throttle source:

```rust
        // Turbo intake phase: compressors pump ambient into the shared
        // charge volume; the BOV protects it; shafts integrate (ADR-0011).
        let plenum_p = self.plenum.pressure();
        if let Some(charge) = &mut self.charge {
            for bank in &mut self.banks {
                if let Some(t) = &mut bank.turbo {
                    t.step_intake(&mut self.ambient, charge, plenum_p, dt);
                }
            }
        }
        let intake_src: &mut Volume = match &mut self.charge {
            Some(c) => c,
            None => &mut self.ambient,
        };
        gas::exchange(intake_src, &mut self.plenum, thr_area, THROTTLE_CD, dt);
```

(replacing the old `gas::exchange(&mut self.ambient, &mut self.plenum, thr_area, THROTTLE_CD, dt);`).

(f) `step_gas`, bank loop — read boost once before the loop, then step the turbine between the collector afterburn and the pipe:

```rust
        let boost_gauge = self.charge.as_ref().map_or(0.0, |c| c.pressure() - P_ATM);
```

Inside `for bank in &mut self.banks { ... }`, after `gas::afterburn(&mut bank.collector, ...)` and before the `match &mut bank.muffler`:

```rust
            if let Some(t) = &mut bank.turbo {
                t.step_exhaust(&mut bank.collector, boost_gauge, dt);
            }
```

Then change the pipe inlet to draw from the turbine outlet when present. Replace the `match &mut bank.muffler` block with:

```rust
            let pipe_src: &mut Volume = match &mut bank.turbo {
                Some(t) => &mut t.outlet,
                None => &mut bank.collector,
            };
            match &mut bank.muffler {
                Some((chamber, tailpipe)) => {
                    bank.pipe.step(Some(pipe_src), Some(chamber), dt);
                    gas::afterburn(chamber, self.combustion.q_per_kg(), dt);
                    tail_flow += tailpipe.step(Some(chamber), Some(&mut self.ambient), dt);
                }
                None => {
                    tail_flow += bank.pipe.step(Some(pipe_src), Some(&mut self.ambient), dt);
                }
            }
```

(g) Plena cooling/apply loop (~line 454): include turbine outlets in the existing chain, and handle the charge volume with its own rate just before it:

```rust
        if let Some(charge) = &mut self.charge {
            let t = charge.temperature();
            charge.add_heat(-self.charge_cool_rate * charge.mass * gas::CV * (t - T_ATM) * dt);
            charge.apply();
        }
        let plena = std::iter::once(&mut self.plenum).chain(self.banks.iter_mut().flat_map(|b| {
            std::iter::once(&mut b.collector)
                .chain(b.muffler.as_mut().map(|(v, _)| v))
                .chain(b.turbo.as_mut().map(|t| &mut t.outlet))
        }));
```

(h) `audio_signal` becomes bank-aware (ADR-0012):

```rust
    /// The default audio source: each bank's audio node, summed — the
    /// collector for NA banks, the turbine outlet for turbo banks (the
    /// turbine's pulse-energy extraction IS the muffled turbo note, and a
    /// mic upstream of it cannot hear that). ADR-0010/0012.
    pub fn audio_signal(&self) -> f64 {
        self.banks
            .iter()
            .map(|b| {
                let node = match &b.turbo {
                    Some(t) => t.outlet.pressure(),
                    None => b.collector.pressure(),
                };
                (node - P_ATM) * MIC_P_SCALE
            })
            .sum()
    }
```

(i) `TurboState` + accessor + gauges. Add near `Gauges`:

```rust
/// Aggregated turbo telemetry for gauges, harnesses, and the audio keys.
#[derive(Clone, Debug, Default)]
pub struct TurboState {
    pub shaft_rpm: f64,
    pub shaft_rpm_max: f64,
    /// Charge Volume gauge pressure, kPa (the plenum is the driver's gauge).
    pub boost_kpa: f64,
    pub boost_target_kpa: f64,
    /// Whine key, 0..1 (max across turbos).
    pub load: f64,
    pub vent_kgs: f64,
    /// Surge backflow magnitude, kg/s (summed): the flutter key.
    pub surge_kgs: f64,
    pub outlet_t: f64,
    pub wastegate: f64,
    /// True when every BOV present recirculates (chain quiets the vent voice).
    pub recirc: bool,
}
```

Add to `Gauges`: `pub turbo: Option<TurboState>,` and in `gauges()`: `turbo: self.turbo_state(),`.

Implement the accessor in `impl Engine`:

```rust
    pub fn turbo_state(&self) -> Option<TurboState> {
        let charge = self.charge.as_ref()?;
        let mut s = TurboState {
            boost_kpa: (charge.pressure() - P_ATM) / 1000.0,
            recirc: true,
            ..Default::default()
        };
        for b in &self.banks {
            if let Some(t) = &b.turbo {
                s.shaft_rpm = s.shaft_rpm.max(t.shaft_rpm());
                s.shaft_rpm_max = s.shaft_rpm_max.max(t.rpm_max());
                s.boost_target_kpa = s.boost_target_kpa.max(t.boost_target_kpa());
                s.load = s.load.max(t.load());
                s.vent_kgs += t.vent_flow;
                s.surge_kgs += (-t.compressor_flow).max(0.0);
                s.outlet_t = s.outlet_t.max(t.outlet.temperature());
                s.wastegate = s.wastegate.max(t.wg_open());
                s.recirc &= t.bov_is_recirc();
            }
        }
        Some(s)
    }
```

Re-export `TurboState` from `lib.rs` alongside `Gauges`.

- [ ] **Step 4: Run the new test, then the full NA regression**

Run: `cargo test -p catback-sim --test turbo_engine`
Expected: both PASS. If `boost_peak` misses, first check the dyno hold rpm (a stalled or limiter-bouncing engine makes no exhaust power); adjust the `set_dyno` load before touching turbo config values.
Run: `cargo test --workspace`
Expected: ALL existing tests pass untouched — NA invariance.

- [ ] **Step 5: NA bring-up spot check**

Run: `cargo run --release -p catback-sim --example bringup -- engines/s54.ron`
Expected: catches, RT/DT in the usual ~0.15–0.4 range, no behavior change (this exercises the refactored bank loop on an NA engine).

Run: `cargo run --release -p catback-sim --example bringup -- engines/i6_turbo.ron`
Expected: catches and idles (turbo inert at idle); prints RT/DT < 0.6. The wav will not yet have whine (chain lands in Task 7).

- [ ] **Step 6: Commit**

```powershell
cargo fmt
git add crates/catback-sim/src/engine.rs crates/catback-sim/src/lib.rs crates/catback-sim/tests/turbo_engine.rs
git commit -m "Wire the Turbo into the Engine: charge volume, turbine bank step, TurboState"
```

---

### Task 6: MicTaps for the turbo nodes

**Files:**
- Modify: `crates/catback-sim/src/engine.rs` (MicTap enum ~line 58, `mic_taps` ~line 501, `mic_sample` ~line 534)
- Test: `crates/catback-sim/tests/mic_taps.rs`

**Interfaces:**
- Produces: `MicTap::Charge` and `MicTap::TurbineOut(usize)` variants; taps appear in `mic_taps()` only when the hardware exists (like `Muffler`).

- [ ] **Step 1: Extend the test** (append to `tests/mic_taps.rs`)

```rust
#[test]
fn turbo_engine_exposes_turbo_taps() {
    let cfg = EngineConfig::from_ron_str(include_str!("../../../engines/i6_turbo.ron"))
        .expect("parse i6_turbo");
    let engine = Engine::from_config(&cfg).expect("build engine");
    let labels: Vec<String> = engine.mic_taps().into_iter().map(|(_, l)| l).collect();
    assert!(labels.iter().any(|l| l.contains("CHARGE")), "{labels:?}");
    assert!(labels.iter().any(|l| l.contains("TURBINE OUT")), "{labels:?}");

    let na = EngineConfig::from_ron_str(include_str!("../../../engines/i4_commuter.ron")).unwrap();
    let na_engine = Engine::from_config(&na).unwrap();
    let na_labels: Vec<String> = na_engine.mic_taps().into_iter().map(|(_, l)| l).collect();
    assert!(!na_labels.iter().any(|l| l.contains("CHARGE") || l.contains("TURBINE")));
}
```

Also make the existing `every_tap_is_live_and_in_range` walk run against the turbo I6 too: extract its body into `fn walk_all_taps(cfg_str: &str)` and add a second `#[test] fn every_turbo_tap_is_live()` calling it with `include_str!("../../../engines/i6_turbo.ron")`. Keep the `taps.len() >= 10` assert in the commuter variant only (the turbo engine asserts `>= 12`). Note: the turbo walk holds 0.3 throttle like the NA walk — that makes little boost, but the Charge/TurbineOut taps still see AC (compressor ripple, exhaust pulses), which is all "live" requires.

- [ ] **Step 2: Run to verify failure**

Run: `cargo test -p catback-sim --test mic_taps`
Expected: FAIL — no CHARGE/TURBINE labels.

- [ ] **Step 3: Implement.** In `MicTap` add:

```rust
    /// Charge Volume (between compressor and throttle) — Boost lives here.
    Charge,
    /// Turbine outlet of a bank: the turbo bank's audio node (ADR-0012).
    TurbineOut(usize),
```

In `mic_taps()`, after the `Plenum` push, add (charge exists at most once):

```rust
        if self.charge.is_some() {
            v.insert(3, (MicTap::Charge, "CHARGE VOLUME (BOOST)".into()));
        }
```

(insert index 3 keeps gas-path order: HeaderSum, TailFlow, Plenum, Charge, Runner…). In the per-bank loop, after the `Collector` push:

```rust
            if bank.turbo.is_some() {
                v.push((MicTap::TurbineOut(bi), b("TURBINE OUT".into())));
            }
```

In `mic_sample()` add arms:

```rust
            MicTap::Charge => self.charge.as_ref().map_or(0.0, |c| p(c.pressure())),
            MicTap::TurbineOut(b) => self
                .banks
                .get(b)
                .and_then(|bk| bk.turbo.as_ref())
                .map_or(0.0, |t| p(t.outlet.pressure())),
```

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-sim --test mic_taps`
Expected: all PASS (including the turbo tap walk).

- [ ] **Step 5: Commit**

```powershell
cargo fmt
git add crates/catback-sim/src/engine.rs crates/catback-sim/tests/mic_taps.rs
git commit -m "Add Charge and TurbineOut virtual-mic taps"
```

---

### Task 7: Chain voices — whine synth and vent hiss, keyed to physical state

**Files:**
- Modify: `crates/catback-audio/src/lib.rs` (AudioParams ~line 90, ExhaustChain struct ~line 128, `process` ~line 248)
- Modify (compile-driven, same task): every `AudioParams` literal in the workspace — `crates/catback-app/src/main.rs` (`params_from`), `crates/catback-sim/examples/{bringup,pull,steady,blip,drone,spectrum}.rs` — add `whine: cfg.audio.whine as f32,` (or `whine: 0.0,` where no config is in scope). `cargo build --workspace` lists them all.
- Test: inline `mod tests` in `catback-audio/src/lib.rs`

**Interfaces:**
- Consumes: `AudioConfig.whine` (Task 1). Nothing from the sim crate — the chain stays sim-agnostic.
- Produces:
  - `pub struct TurboKeys { pub shaft_hz: f32, pub load: f32, pub vent: f32 }` (derive `Clone, Copy, Debug, Default`) — `vent` is kg/s of BOV + surge flow.
  - `ExhaustChain.turbo: TurboKeys` — public field, set per sample by the caller; `Default` = silent.
  - `AudioParams.whine: f32` (default 0.0).
  - **Bit-identity guarantee:** with `turbo == TurboKeys::default()` the process path is byte-for-byte the old one (the turbo branch is skipped entirely, including its RNG draw).

- [ ] **Step 1: Write the failing tests** (append to `mod tests` in `catback-audio/src/lib.rs`)

```rust
    fn drive(chain: &mut ExhaustChain, n: usize) -> Vec<f32> {
        // Deterministic pseudo-engine input.
        (0..n)
            .map(|i| {
                let t = i as f32 / 48_000.0;
                chain.process(0.2 * (t * 90.0 * std::f32::consts::TAU).sin())
            })
            .collect()
    }

    #[test]
    fn zero_turbo_keys_is_bit_identical() {
        let p = AudioParams { whine: 1.0, ..Default::default() };
        let mut a = ExhaustChain::new(48_000, p, None);
        let mut b = ExhaustChain::new(48_000, p, None);
        b.turbo = TurboKeys::default(); // explicit no-op
        let (ya, yb) = (drive(&mut a, 4800), drive(&mut b, 4800));
        assert_eq!(ya, yb, "NA path must be untouched");
    }

    #[test]
    fn whine_and_vent_add_energy() {
        let p = AudioParams { whine: 1.0, ..Default::default() };
        let mut quiet = ExhaustChain::new(48_000, p, None);
        let mut loud = ExhaustChain::new(48_000, p, None);
        loud.turbo = TurboKeys { shaft_hz: 1500.0, load: 1.0, vent: 0.0 };
        let rms = |v: &[f32]| (v.iter().map(|s| s * s).sum::<f32>() / v.len() as f32).sqrt();
        let (yq, yl) = (drive(&mut quiet, 9600), drive(&mut loud, 9600));
        assert!(rms(&yl) > rms(&yq) * 1.02, "whine must be audible: {} vs {}", rms(&yl), rms(&yq));

        let mut vent = ExhaustChain::new(48_000, p, None);
        vent.turbo = TurboKeys { shaft_hz: 0.0, load: 0.0, vent: 0.25 };
        let yv = drive(&mut vent, 9600);
        assert!(rms(&yv) > rms(&yq) * 1.02, "vent hiss must be audible");
    }

    #[test]
    fn whine_knob_gates_the_whine() {
        let p = AudioParams { whine: 0.0, ..Default::default() };
        let mut a = ExhaustChain::new(48_000, p, None);
        let mut b = ExhaustChain::new(48_000, p, None);
        b.turbo = TurboKeys { shaft_hz: 1500.0, load: 1.0, vent: 0.0 };
        // whine=0 and vent=0: the turbo branch may run but must contribute ~0.
        let (ya, yb) = (drive(&mut a, 4800), drive(&mut b, 4800));
        let diff: f32 = ya.iter().zip(&yb).map(|(x, y)| (x - y).abs()).sum();
        assert!(diff < 1e-3, "whine knob at 0 silences the voice, diff {diff}");
    }
```

- [ ] **Step 2: Run to verify failure**

Run: `cargo test -p catback-audio`
Expected: FAIL — `no field turbo` / `no field whine`.

- [ ] **Step 3: Implement.**

(a) `AudioParams` gains `pub whine: f32,` (doc: "Turbo whine level 0..1; the voice is keyed to TurboKeys"), `Default` adds `whine: 0.0,`.

(b) New types + fields:

```rust
/// Per-sample physical turbo state driving the chain's turbo voices
/// (ADR-0012): whine partials at shaft harmonics, hiss keyed to vent/surge
/// flow. Zero keys = the voices are skipped entirely (NA bit-identity).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TurboKeys {
    /// Shaft rotation frequency, Hz (rpm / 60).
    pub shaft_hz: f32,
    /// 0..1: spin × forward flow. Collapses during surge — flutter AM for free.
    pub load: f32,
    /// BOV + surge backflow, kg/s.
    pub vent: f32,
}
```

`ExhaustChain` gains:

```rust
    /// Set by the caller each sample when a turbo exists; Default = silent.
    pub turbo: TurboKeys,
    whine_ph: [f32; 2],
    vent_env: f32,
```

(init in `new()`: `turbo: TurboKeys::default(), whine_ph: [0.0; 2], vent_env: 0.0,`). Constants near the others:

```rust
/// Turbo voices (ADR-0012). Whine partials at low shaft harmonics — the
/// blade-pass fundamental is ultrasonic; what an ear calls "spool whine" is
/// this harmonic cluster sweeping up with shaft speed. Levels are taste
/// constants; the per-engine `whine` knob scales the whole voice.
const WHINE_PARTIALS: [(f32, f32); 2] = [(2.0, 1.0), (3.0, 0.55)];
const WHINE_GAIN: f32 = 0.05;
const WHINE_F_MAX: f32 = 9_000.0;
/// Vent hiss: envelope smoothing and level per kg/s of vent/surge flow.
const A_VENT: f32 = 0.02;
const VENT_GAIN: f32 = 1.4;
/// Steady intake whoosh under boost, keyed to load and scaled by the same
/// `whine` knob (the knob owns the whole intake-side turbo voice; the vent
/// psshh stays independent — it's an event, and Recirc already quiets it).
const WHOOSH_GAIN: f32 = 0.02;
```

(c) In `process()`, insert between the convolution mix and the AGC (`// AGC toward a constant perceived level`), so the voices are leveled but not exhaust-IR-colored (they radiate from the intake side):

```rust
        // Turbo voices: whine partials + vent hiss, keyed to physical state
        // (ADR-0012). Skipped entirely at zero keys so the NA path stays
        // bit-identical (including the RNG sequence).
        let tk = self.turbo;
        if tk.load > 0.0 || tk.vent > 0.0 || self.vent_env > 1e-5 {
            self.vent_env += (tk.vent.min(1.0) - self.vent_env) * A_VENT;
            let g = self.params.whine * tk.load * tk.load * WHINE_GAIN;
            if g > 0.0 {
                let mut whine = 0.0;
                for (i, (mult, lvl)) in WHINE_PARTIALS.iter().enumerate() {
                    let f = tk.shaft_hz * mult;
                    if f > 0.0 && f < WHINE_F_MAX {
                        self.whine_ph[i] = (self.whine_ph[i] + f * self.dt).fract();
                        whine += lvl * (std::f32::consts::TAU * self.whine_ph[i]).sin();
                    }
                }
                y += whine * g;
            }
            let whoosh = self.params.whine * tk.load * WHOOSH_GAIN;
            let hiss_env = self.vent_env * VENT_GAIN + whoosh;
            if hiss_env > 1e-6 {
                let w = self.white();
                y += w * hiss_env;
            }
        }
```

(d) Fix every `AudioParams` literal (`cargo build --workspace` finds them): config-driven sites use `whine: cfg.audio.whine as f32,` (bringup.rs ~line 23, pull.rs ~line 65, main.rs `params_from` ~line 59); analysis examples with hardcoded params use `whine: 0.0,`.

- [ ] **Step 4: Run tests + workspace build**

Run: `cargo test -p catback-audio`
Expected: all PASS (3 new + 2 existing).
Run: `cargo build --workspace` then `cargo test --workspace`
Expected: clean; no sim-side test moves.

- [ ] **Step 5: Commit**

```powershell
cargo fmt
git add crates/catback-audio/src/lib.rs crates/catback-app/src/main.rs crates/catback-sim/examples
git commit -m "Add chain turbo voices: shaft-keyed whine and vent hiss (ADR-0012)"
```

---

### Task 8: `examples/spool.rs` — the turbo acceptance harness (+ config tuning)

This is the task where the RON starting values get tuned until the bands pass. Bands are the contract; change config values, not band edges, unless a band is physically wrong (then adjust it and say why in the code comment).

**Files:**
- Create: `crates/catback-sim/examples/spool.rs`
- Modify (tuning only): `engines/i6_turbo.ron`, `engines/i4_commuter_turbo.ron`

**Interfaces:**
- Consumes: `Engine::turbo_state()` (Task 5), `TurboKeys`/chain (Task 7), `BovConfig` (Task 1), the dyno rig.
- Produces: `spool.wav` (wet chain, for the ear) and hard asserts. Usage: `cargo run --release -p catback-sim --example spool [-- engines/i6_turbo.ron]`.

- [ ] **Step 1: Write the harness**

```rust
//! Turbo acceptance harness (spec 2026-07-02): lag, boost regulation, BOV
//! event, flutter (forced-None variant), overspeed — on a dyno-held engine so
//! the limiter never contaminates the measurement (the steady.rs lesson).
//! Writes spool.wav (wet chain, incl. whine/vent voices) for the ear.
//!
//! Usage: cargo run --release -p catback-sim --example spool [-- engines/i6_turbo.ron]

use catback_audio::{AudioParams, ExhaustChain, TurboKeys};
use catback_sim::config::BovConfig;
use catback_sim::{Engine, EngineConfig, Powertrain, DT, SIM_RATE};
use std::path::{Path, PathBuf};

/// Dyno hold: PI on rpm error. Slow integrator + light proportional is
/// stable against the boost-torque ramp.
const HOLD_RPM: f64 = 3600.0;
const KP: f64 = 0.4;
const KI: f64 = 8.0;

fn main() {
    let path = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../engines/i6_turbo.ron"));
    let cfg = EngineConfig::load(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let turbo_cfg = cfg.exhaust.banks[0]
        .turbo
        .clone()
        .expect("spool.rs needs a turbo engine");
    let target = turbo_cfg.wastegate.boost_target_kpa;
    // Control (small turbo) vs showcase (big single) bands.
    let control = cfg.name.contains("COMMUTER");
    let (lag_lo, lag_hi) = if control { (0.03, 0.8) } else { (0.3, 2.5) };

    println!("=== SPOOL: {} (boost target {target:.0} kPa) ===", cfg.name);

    // ---- scenario 1: spool + hold + lift (BOV as configured) ----
    let mut pt = rig(&cfg);
    let (chain_params, ir) = chain_setup(&cfg, &path);
    let mut chain = ExhaustChain::new(SIM_RATE, chain_params, ir.as_deref());
    let mut wav: Vec<f32> = Vec::new();

    hold_at(&mut pt, HOLD_RPM, 3.0, 0.12, &mut chain, &mut wav); // settle at part throttle
    pt.engine.inputs.throttle = 1.0; // the step; lag clock starts now
    let mut t = 0.0f64;
    let mut t_boost = f64::NAN;
    let mut shaft_peak = 0.0f64;
    let mut boost_tail = Vec::new(); // last second of the WOT hold
    let wall = std::time::Instant::now();
    while t < 6.0 {
        step_held(&mut pt, HOLD_RPM, &mut chain, &mut wav);
        t += DT;
        let ts = pt.engine.turbo_state().unwrap();
        shaft_peak = shaft_peak.max(ts.shaft_rpm);
        if t_boost.is_nan() && ts.boost_kpa >= 0.9 * target {
            t_boost = t;
        }
        if t > 5.0 {
            boost_tail.push(ts.boost_kpa);
        }
    }
    let boost_held = boost_tail.iter().sum::<f64>() / boost_tail.len() as f64;

    // Lift: BOV event.
    pt.engine.inputs.throttle = 0.0;
    let (mut vent_peak, mut boost_after) = (0.0f64, f64::NAN);
    let mut t_lift = 0.0;
    while t_lift < 1.0 {
        step_held(&mut pt, HOLD_RPM, &mut chain, &mut wav);
        t_lift += DT;
        let ts = pt.engine.turbo_state().unwrap();
        vent_peak = vent_peak.max(ts.vent_kgs + ts.surge_kgs);
        if t_lift >= 0.8 && boost_after.is_nan() {
            boost_after = ts.boost_kpa;
        }
    }
    let rt = wall.elapsed().as_secs_f64() / (t + t_lift);

    println!("  time to 90% boost: {t_boost:5.2} s   (band {lag_lo}-{lag_hi})");
    println!("  boost held (5-6s): {boost_held:5.1} kPa (target {target:.0})");
    println!("  shaft peak: {shaft_peak:7.0} rpm (max {:.0})", turbo_cfg.shaft.rpm_max);
    println!("  lift: vent+surge peak {vent_peak:.3} kg/s, boost at +0.8s {boost_after:5.1} kPa");
    println!("  compute RT/DT = {rt:.2}");

    assert!(rt < 1.0, "slower than real time");
    assert!(
        (lag_lo..=lag_hi).contains(&t_boost),
        "time-to-boost {t_boost:.2}s outside [{lag_lo}, {lag_hi}] — tune shaft inertia / turbine area"
    );
    assert!(
        (0.85 * target..=1.15 * target).contains(&boost_held),
        "held boost {boost_held:.1} kPa vs target {target:.0} — tune wastegate area / WG_PBAND"
    );
    assert!(
        shaft_peak <= turbo_cfg.shaft.rpm_max * 1.04,
        "shaft grazed the overspeed clamp — wastegate too small"
    );
    assert!(vent_peak > 0.02, "no vent event on lift ({vent_peak:.3} kg/s)");
    assert!(
        boost_after < 0.3 * target,
        "boost must collapse after lift, still {boost_after:.1} kPa"
    );

    // ---- scenario 2: flutter (BOV forced off) ----
    let mut cfg2 = cfg.clone();
    cfg2.exhaust.banks[0].turbo.as_mut().unwrap().bov = BovConfig::None;
    let mut pt = rig(&cfg2);
    let mut chain2 = ExhaustChain::new(SIM_RATE, chain_params, ir.as_deref());
    hold_at(&mut pt, HOLD_RPM, 3.0, 0.12, &mut chain2, &mut wav);
    pt.engine.inputs.throttle = 1.0;
    for _ in 0..(4.0 / DT) as usize {
        step_held(&mut pt, HOLD_RPM, &mut chain2, &mut wav);
    }
    pt.engine.inputs.throttle = 0.0;
    let (mut onsets, mut prev_surge) = (0usize, 0.0f64);
    let mut t_f = 0.0;
    while t_f < 1.2 {
        step_held(&mut pt, HOLD_RPM, &mut chain2, &mut wav);
        t_f += DT;
        let s = pt.engine.turbo_state().unwrap().surge_kgs;
        if prev_surge <= 1e-4 && s > 1e-4 {
            onsets += 1;
        }
        prev_surge = s;
    }
    let rate = onsets as f64 / t_f;
    println!("  flutter (bov: None): {onsets} surge onsets in {t_f:.1}s ({rate:.0} Hz)");
    assert!(onsets >= 3, "no flutter with the BOV removed");
    assert!((3.0..=80.0).contains(&rate), "flutter rate {rate:.0} Hz implausible");

    write_wav_mono16(Path::new("spool.wav"), &wav, SIM_RATE);
    println!("  wrote spool.wav ({:.1}s) — LISTEN to it", wav.len() as f64 * DT);
}
```

Helper functions in the same file (complete code):

```rust
fn rig(cfg: &EngineConfig) -> Powertrain {
    let engine = Engine::from_config(cfg).expect("build engine");
    let mut pt = Powertrain::dyno(engine);
    // Crank and catch (bringup pattern).
    let mut caught = false;
    let mut t = 0.0;
    while t < 4.0 {
        pt.engine.inputs.ignition = t >= 0.2;
        if !caught && pt.engine.rpm() > 1000.0 {
            caught = true;
        }
        pt.engine.inputs.starter = t >= 0.2 && !caught;
        pt.step(DT);
        t += DT;
    }
    assert!(caught, "engine never caught");
    pt
}

/// One dyno-held step: PI brake toward `rpm`, chain fed with turbo keys.
fn step_held(pt: &mut Powertrain, rpm: f64, chain: &mut ExhaustChain, wav: &mut Vec<f32>) {
    let err = pt.engine.rpm() - rpm;
    let brake = (pt.dyno_nm() + KI * err * DT).clamp(0.0, 900.0);
    pt.set_dyno((brake + KP * err).clamp(0.0, 900.0));
    pt.step(DT);
    if let Some(ts) = pt.engine.turbo_state() {
        let vent_key = if ts.recirc { 0.15 } else { 1.0 } * (ts.vent_kgs + ts.surge_kgs);
        chain.turbo = TurboKeys {
            shaft_hz: (ts.shaft_rpm / 60.0) as f32,
            load: ts.load as f32,
            vent: vent_key as f32,
        };
    }
    wav.push(chain.process(pt.engine.audio_signal() as f32));
}

fn hold_at(pt: &mut Powertrain, rpm: f64, secs: f64, throttle: f64, chain: &mut ExhaustChain, wav: &mut Vec<f32>) {
    pt.engine.inputs.throttle = throttle;
    for _ in 0..(secs / DT) as usize {
        step_held(pt, rpm, chain, wav);
    }
}

fn chain_setup(cfg: &EngineConfig, path: &Path) -> (AudioParams, Option<Vec<f32>>) {
    let params = AudioParams {
        volume: cfg.audio.volume as f32,
        convolution: cfg.audio.convolution as f32,
        lf_noise: cfg.audio.lf_noise as f32,
        hf_noise: cfg.audio.hf_noise as f32,
        brightness: cfg.audio.brightness as f32,
        whine: cfg.audio.whine as f32,
    };
    let ir = cfg.audio.impulse_response.as_ref().and_then(|rel| {
        let root = path.parent().and_then(|p| p.parent()).unwrap_or(Path::new("."));
        let ir_path = if Path::new(rel).is_file() { PathBuf::from(rel) } else { root.join(rel) };
        catback_audio::load_ir_wav(&ir_path, SIM_RATE).ok()
    });
    (params, ir)
}
```

plus the `write_wav_mono16` helper copied verbatim from `bringup.rs:125-147`. Note: the vent key scales by 0.15 when `recirc` — this exact rule is reused by `sim_thread` in Task 9; keep them identical.

- [ ] **Step 2: Run on the showcase, tune to the bands**

Run: `cargo run --release -p catback-sim --example spool -- engines/i6_turbo.ron`
Expected: asserts fail on first run — that's the tuning loop starting. Tuning levers, in order of directness: time-to-boost too slow → smaller `shaft.inertia_kgm2` or bigger `turbine.area_mm2`; boost overshoots/undershoots → `wastegate.area_mm2` up/down; shaft overspeeds → wastegate area up or `pr_max` down; no vent event → BOV `threshold_kpa` down. Iterate until all asserts pass. Record final values in the RON comments.

- [ ] **Step 3: Run on the commuter turbo, tune its band**

Run: `cargo run --release -p catback-sim --example spool -- engines/i4_commuter_turbo.ron`
Expected: PASS after tuning (small turbo: lag band 0.03–0.8 s). The recirc valve still registers a vent event (the gas path is identical; only the chain voice is quieter).

- [ ] **Step 4: Listen**

Open `spool.wav`. Expected ear-checklist: whine sweeps up during spool; the exhaust note is noticeably smoother/quieter than an NA engine at the same rpm; the lift produces a psshh (scenario 1) and a chu-chu-chu (scenario 2). This is Allen's checkpoint — flag the wav in the task report.

- [ ] **Step 5: NA regression + commit**

Run: `cargo test --workspace` — all pass.

```powershell
cargo fmt
git add crates/catback-sim/examples/spool.rs engines/i6_turbo.ron engines/i4_commuter_turbo.ron
git commit -m "Add the spool acceptance harness; tune both turbo engines to its bands"
```

---

### Task 9: App wiring — turbo keys per sample, TURBO gauge, MAP range, WHINE knob

**Files:**
- Modify: `crates/catback-app/src/sim_thread.rs` (sample loop ~line 172)
- Modify: `crates/catback-app/src/cockpit.rs` (gauge row ~line 93, `audio_panel` ~line 361)

**Interfaces:**
- Consumes: `Engine::turbo_state()` (Task 5), `TurboKeys` + `AudioParams.whine` (Task 7), `Gauges.turbo` (Task 5).
- Produces: nothing new for later tasks; Task 10 touches the same files.

- [ ] **Step 1: Feed the chain in `sim_thread.rs`.** In the sample loop, after `let flow = pt.step(DT);` and before `mic_sample` (the direct accessor, not `gauges()` — no per-sample allocation). Same 0.15 recirc rule as spool.rs:

```rust
                    if let Some(ts) = pt.engine.turbo_state() {
                        let vent_key =
                            if ts.recirc { 0.15 } else { 1.0 } * (ts.vent_kgs + ts.surge_kgs);
                        chain.turbo = catback_audio::TurboKeys {
                            shaft_hz: (ts.shaft_rpm / 60.0) as f32,
                            load: ts.load as f32,
                            vent: vent_key as f32,
                        };
                    }
```

- [ ] **Step 2: Cockpit gauges.** In `cockpit::draw`, the MAP gauge max becomes turbo-aware and a TURBO gauge appears after TORQUE:

```rust
                        let map_max = if snap.gauges.turbo.is_some() { 250.0 } else { 110.0 };
                        gauge(ui, small, "MANIFOLD PRESSURE", "KPA", snap.gauges.map_kpa, 0.0, map_max, None);
                        gauge(ui, small, "TORQUE", "NM", snap.gauges.torque_nm, -0.25 * torque_scale, torque_scale, None);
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
```

(The MAP gauge is the driver's boost gauge per the spec — plenum pressure, vacuum at idle, boost under load; only its range changes.)

- [ ] **Step 3: WHINE knob.** In `audio_panel`, second knob row becomes:

```rust
        ui.horizontal(|ui| {
            changed |= knob(ui, "~MOD", &mut a.lf_noise, 0.0, 1.0);
            changed |= knob(ui, "~HF", &mut a.hf_noise, 0.0, 0.5);
            changed |= knob(ui, "WHINE", &mut a.whine, 0.0, 1.0);
        });
```

- [ ] **Step 4: Smoke test in the app**

Run: `cargo run --release -p catback-app -- engines/i6_turbo.ron`
Expected: engine idles (TURBO gauge near zero, MAP in vacuum); throttle + dyno load → TURBO needle sweeps up, MAP crosses 100 kPa into boost, whine audible and the WHINE knob scales it; lift → psshh and the needle falls. `[M]` walks to CHARGE VOLUME and TURBINE OUT taps. RT/DT < 0.6.

- [ ] **Step 5: Commit**

```powershell
cargo fmt
git add crates/catback-app/src/sim_thread.rs crates/catback-app/src/cockpit.rs
git commit -m "Wire turbo audio keys, TURBO gauge, boost-range MAP, and the WHINE knob into the app"
```

---

### Task 10: Engine view — turbo glyph with heat, spin, and BOV puff

**Files:**
- Modify: `crates/catback-sim/src/engine.rs` (`BankView` ~line 100, `view()` ~line 568)
- Modify: `crates/catback-app/src/main.rs` (App struct ~line 32, `ui()` ~line 313)
- Modify: `crates/catback-app/src/cockpit.rs` (`draw` signature ~line 46, `engine_view` ~line 129)

**Interfaces:**
- Produces: `pub struct TurboBankView { pub shaft_rpm: f32, pub outlet_t: f32, pub vent: f32 }`; `BankView.turbo: Option<TurboBankView>`; `cockpit::draw(..., turbo_spin: f64)` (new trailing param).

- [ ] **Step 1: Extend the view snapshot.** In `engine.rs`:

```rust
#[derive(Clone, Debug, Default)]
pub struct TurboBankView {
    pub shaft_rpm: f32,
    /// Turbine-outlet temperature — the housing glow.
    pub outlet_t: f32,
    /// BOV + surge flow, kg/s — the puff.
    pub vent: f32,
}
```

`BankView` gains `pub turbo: Option<TurboBankView>,`; in `view()`'s bank map:

```rust
                        turbo: b.turbo.as_ref().map(|t| TurboBankView {
                            shaft_rpm: t.shaft_rpm() as f32,
                            outlet_t: t.outlet.temperature() as f32,
                            vent: (t.vent_flow + (-t.compressor_flow).max(0.0)) as f32,
                        }),
```

Re-export `TurboBankView` from `lib.rs` next to `BankView`.

- [ ] **Step 2: Spin state in `main.rs`.** `App` gains `turbo_spin: f64` (init 0.0). In `ui()`, next to the `anim_theta` advance:

```rust
        // Turbo impeller display spin: real shaft speed is a strobing blur at
        // frame rate, so show it geared down — readable, visual-only.
        if let Some(tb) = snap.view.banks.iter().find_map(|b| b.turbo.as_ref()) {
            let disp_rpm = tb.shaft_rpm as f64 / 50.0;
            self.turbo_spin =
                catback_sim::wrap(self.turbo_spin + disp_rpm / 60.0 * std::f64::consts::TAU * dt, std::f64::consts::TAU);
        }
```

Pass it: `cockpit::draw(ui, &snap, &mut self.controls, &self.status, self.torque_scale, self.anim_theta, self.turbo_spin);`

- [ ] **Step 3: Paint it.** `cockpit::draw` and `engine_view` gain the `turbo_spin: f64` parameter. In `engine_view`'s per-bank strip loop, before the collector chip is drawn (the strip's `let mut x = x0;`):

```rust
        let mut x = x0;
        if let Some(tb) = &bank.turbo {
            // Turbine housing: heat-glow circle with a spinning 4-spoke
            // impeller; a white puff above it on BOV/surge events.
            let cc = pos2(x + 9.0, y + h * 0.5);
            p.circle_filled(cc, 9.0, heat_color(tb.outlet_t));
            p.circle_stroke(cc, 9.0, Stroke::new(1.0, DIM));
            for k in 0..4 {
                let a = turbo_spin as f32 + k as f32 * std::f32::consts::FRAC_PI_2;
                p.line_segment([cc, cc + vec2(a.cos(), a.sin()) * 7.0], Stroke::new(1.5, PANEL));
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
```

(the existing `cells_w` computation already keys off `x`, so the strip shortens to fit.)

- [ ] **Step 4: Verify visually**

Run: `cargo run --release -p catback-app -- engines/i6_turbo.ron`
Expected: a glowing housing with spinning spokes at the head of the exhaust strip; it brightens under load (outlet runs hot), the spokes speed up with spool, and a puff flashes on lift. NA engines (`engines/s54.ron` hot-reload or launch) show no glyph.

- [ ] **Step 5: Commit**

```powershell
cargo fmt
git add crates/catback-sim/src/engine.rs crates/catback-sim/src/lib.rs crates/catback-app/src/main.rs crates/catback-app/src/cockpit.rs
git commit -m "Draw the turbo in the engine view: heat glow, impeller spin, BOV puff"
```

---

### Task 11: Cars and pull scenarios — Turbo Sedan and Hot Hatch

**Files:**
- Create: `cars/turbo_sedan.ron`, `cars/hot_hatch.ron`
- Modify: `crates/catback-sim/examples/pull.rs` (band selection ~lines 52-63, control asserts ~lines 202-214)

**Interfaces:**
- Consumes: everything upstream. Band selection keys on `car_cfg.name` — the four names are exactly `"E46 M3"`-style existing, `"Commuter Hatch"`, `"Turbo Sedan"`, `"Hot Hatch 1.8T"`.

- [ ] **Step 1: Write `cars/turbo_sedan.ron`**

```ron
// Turbo Sedan — the turbo-phase showcase car: a generic ~1.55 t RWD sports
// sedan around the Turbo I6. No badge, no published figures; pull.rs asserts
// archetype bands (0-100 4.0-6.5 s, quarter 12.5-15.0 s). Rigid tires mean
// no traction limit, so it launches unrealistically clean — same caveat as
// the E46 (ADR-0008).
CarConfig(
    name: "Turbo Sedan",
    engine: "engines/i6_turbo.ron",

    mass_kg: 1550.0,
    wheel_radius_m: 0.318,  // 255/40 R18
    drag_cda_m2: 0.70,
    rolling_coeff: 0.012,
    brake_force_n: 16000.0,

    gearbox: (
        ratios: [4.06, 2.40, 1.58, 1.19, 1.00, 0.87],
        final_drive: 3.15,
        input_inertia_kgm2: 0.02,
    ),
    clutch: (
        capacity_nm: 700.0, // ~1.5x boosted peak torque
        engage_gate: 0.25,
    ),
    driveline: (
        stiffness_nm_per_rad: 24000.0,
        damping_nms_per_rad: 180.0,
    ),
)
```

- [ ] **Step 2: Write `cars/hot_hatch.ron`**

```ron
// Hot Hatch 1.8T — the Commuter Hatch with the turbo commuter engine and a
// stiffer clutch; everything else deliberately identical to cars/commuter.ron
// so the engine is the only variable (control doctrine). Bands: 0-100
// 6.5-10.0 s, quarter 15.0-17.8 s.
CarConfig(
    name: "Hot Hatch 1.8T",
    engine: "engines/i4_commuter_turbo.ron",

    mass_kg: 1150.0,        // +50 kg of turbo plumbing
    wheel_radius_m: 0.30,
    drag_cda_m2: 0.66,
    rolling_coeff: 0.012,
    brake_force_n: 10000.0,

    gearbox: (
        ratios: [3.17, 1.90, 1.39, 1.03, 0.82],
        final_drive: 4.31,
        input_inertia_kgm2: 0.015,
    ),
    clutch: (
        capacity_nm: 380.0, // boosted torque needs more plate
        engage_gate: 0.25,
    ),
    driveline: (
        stiffness_nm_per_rad: 15000.0,
        damping_nms_per_rad: 110.0,
    ),
)
```

- [ ] **Step 3: Band selection in `pull.rs`.** Replace the `let control = ...` / `(note_60, note_quarter)` block with name-keyed bands, and generalize the assert block:

```rust
    // Archetype bands per car (control-car doctrine: wide on purpose — they
    // catch a broken config or solver regression, not tenths).
    struct Bands {
        note_60: &'static str,
        note_quarter: &'static str,
        t100: Option<(f64, f64)>,
        quarter: Option<(f64, f64)>,
    }
    let name = car_cfg.name.as_str();
    let bands = if name.contains("Commuter") {
        Bands {
            note_60: "(econobox archetype; rigid tires = no traction limit)",
            note_quarter: "(econobox archetype ~16.5-19.5 s)",
            t100: Some((9.0, 13.0)),
            quarter: Some((16.5, 19.5)),
        }
    } else if name.contains("Turbo Sedan") {
        Bands {
            note_60: "(turbo sports-sedan archetype)",
            note_quarter: "(turbo sedan archetype ~12.5-15.0 s)",
            t100: Some((4.0, 6.5)),
            quarter: Some((12.5, 15.0)),
        }
    } else if name.contains("Hot Hatch") {
        Bands {
            note_60: "(hot-hatch archetype)",
            note_quarter: "(hot-hatch archetype ~15.0-17.8 s)",
            t100: Some((6.5, 10.0)),
            quarter: Some((15.0, 17.8)),
        }
    } else {
        Bands {
            note_60: "(E46 M3 ~4.9-5.2; rigid tires = no traction limit)",
            note_quarter: "(E46 M3 ~13.5 s @ ~171 km/h)",
            t100: None, // showcase judged against published figures by eye
            quarter: None,
        }
    };
```

Use `bands.note_60` / `bands.note_quarter` at the existing print sites, and replace the `if control { ... }` assert block with:

```rust
    if let Some((lo, hi)) = bands.t100 {
        assert!((lo..=hi).contains(&t_100), "0-100 km/h {t_100:.2} s outside {lo}-{hi} s band");
    }
    if let Some((lo, hi)) = bands.quarter {
        assert!((lo..=hi).contains(&t_quarter), "quarter {t_quarter:.2} s outside {lo}-{hi} s band");
        println!("  archetype bands: PASS");
    }
```

One more change: the pull's WOT phases must feed the chain turbo keys the same way spool.rs does (whine in pull.wav). In the main scenario loop, after `pt.step(DT);` insert the same `if let Some(ts) = pt.engine.turbo_state() { chain.turbo = ... }` block used in Task 8 (with the 0.15 recirc rule).

- [ ] **Step 4: Run all four pulls; tune the cars, not the engines**

```powershell
cargo run --release -p catback-sim --example pull -- cars/turbo_sedan.ron
cargo run --release -p catback-sim --example pull -- cars/hot_hatch.ron
cargo run --release -p catback-sim --example pull -- cars/e46_m3.ron
cargo run --release -p catback-sim --example pull -- cars/commuter.ron
```

Expected: all complete their quarter, turbo cars inside their bands, E46/commuter unchanged. If a turbo car misses its band, tune gearing/mass in the CAR file first — the engines are already pinned to the spool bands; only touch an engine's `boost_target_kpa` as a last resort (then re-run spool). The turbo cars will show lag on launch and between shifts — listen to pull.wav for the whine sweep + shift psshh (the free win: every lift is a BOV event).

- [ ] **Step 5: Commit**

```powershell
cargo fmt
git add cars/turbo_sedan.ron cars/hot_hatch.ron crates/catback-sim/examples/pull.rs
git commit -m "Add the Turbo Sedan and Hot Hatch cars with archetype pull bands"
```

---

### Task 12: Reference recordings, full regression sweep, wrap-up

**Files:**
- Modify: `docs/reference-recordings.md`
- No code changes expected — this is the verification gate.

- [ ] **Step 1: Add turbo ear-truth section to `docs/reference-recordings.md`** (follow the file's existing format — candidate clips with search queries; Allen listens and pins):

```markdown
## Turbo I6 (big single, vented BOV)
Candidates (badge-free listening — judge the KIND of sound):
- "2JZ single turbo pull exhaust" — big-single spool + psshh archetype
- "turbo inline 6 dyno pull blow off valve" — spool whine under load
- "turbo flutter no bov chu chu" — the surge flutter reference

## Hot Hatch (small turbo, recirc valve)
- "stock hot hatch 1.8t pov drive" — note how LITTLE turbo you hear: faint
  whoosh, no psshh. If our commuter turbo sounds like a rally car, the
  turbo model is systemically too loud (control doctrine).
```

- [ ] **Step 2: Full sweep** (every command, fresh):

```powershell
cargo test --workspace
cargo run --release -p catback-sim --example bringup -- engines/s54.ron
cargo run --release -p catback-sim --example bringup -- engines/v8_crossplane.ron
cargo run --release -p catback-sim --example bringup -- engines/i4_commuter.ron
cargo run --release -p catback-sim --example bringup -- engines/i6_turbo.ron
cargo run --release -p catback-sim --example spool -- engines/i6_turbo.ron
cargo run --release -p catback-sim --example spool -- engines/i4_commuter_turbo.ron
cargo run --release -p catback-sim --example blip -- engines/s54.ron
cargo run --release -p catback-sim --example pull -- cars/e46_m3.ron
cargo run --release -p catback-sim --example pull -- cars/commuter.ron
cargo run --release -p catback-sim --example pull -- cars/turbo_sedan.ron
cargo run --release -p catback-sim --example pull -- cars/hot_hatch.ron
```

Expected: every assert green; note each RT/DT in the task report (i6_turbo ≤ 0.6, NA engines unchanged from their pre-phase values).

- [ ] **Step 3: Ear gate.** Collect `spool.wav` (both engines) and `pull.wav` (turbo sedan) for Allen. The phase is not "done" until his ear signs off on whine/psshh/flutter/muffled-note — expect a tuning iteration on `WHINE_GAIN` / `VENT_GAIN` / `WHINE_PARTIALS` levels (chain constants) and `whine` knob values (configs).

- [ ] **Step 4: Commit docs + report**

```powershell
git add docs/reference-recordings.md
git commit -m "Docs: turbo reference-recording candidates"
```

Report to the user: RT/DT table, band results, wav paths, and any config values that moved during tuning.

---

## Plan Self-Review Notes

- **Spec coverage:** topology/shaft/map (Tasks 3–5), surge (Task 3 — a pure conductance map is overdamped and cannot limit-cycle, so the implementation uses the spec's sanctioned relaxation-oscillation model from the start: a capability-collapse hysteresis whose blowdown/refill rates the gas dynamics still set), muffled note via bank audio node (Task 5), whine/whoosh/vent voices (Task 7), config bolt-on + BOV variants (Task 1), boost gauge/shaft gauge (Task 9), engine-view visuals (Task 10), spool harness (Task 8), cars + loose bands (Task 11), reference recordings + NA regression + RT/DT (Task 12), MicTaps (Task 6).
- **Known simplifications, on purpose:** Vented/Recirc identical in the gas path (compressor inlet is ambient); wastegate senses charge (not manifold) pressure; one shared charge volume even for future twins; impeller display spin geared 50:1 (visual only). All are noted in code comments where they live.
- **Numbers:** every RON value and band is a starting point; Tasks 8 and 11 are the tuning loops with explicit lever lists.




