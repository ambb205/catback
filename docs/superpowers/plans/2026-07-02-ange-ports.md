# Ange Ports Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task (inline execution is Allen's standing preference — do NOT dispatch subagents). Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Port the ten improvements from the Ange engine-sim comparison (spec: `docs/superpowers/specs/2026-07-02-ange-ports-design.md`) in tier order: species chemistry + port injection (T3), data hooks/coupling/instruments/dyno hold (T2), limiter/advance/tests/clamp (T1).

**Architecture:** `Volume` gains fuel/O₂ species masses (inert implicit); a `react` primitive owns all burning; fuel is injected at the throttle→plenum boundary. Tier 2 adds opt-in flow tables, burn-duration coupling, load friction, a 512-bin cycle sampler + cockpit combustion panel, and a PI dyno-hold mode. Tier 1 adds a timed rev limiter, rpm→advance curves, conservation tests, and an equilibrium flow clamp.

**Tech Stack:** Rust workspace (`catback-sim`, `catback-audio`, `catback-app`), RON configs, egui cockpit. No new dependencies.

## Global Constraints

- Gas properties stay fixed air constants (R=287, γ=1.4): composition drives chemistry only, never the EOS.
- Injection is unconditional (no DFCO): the engine must never become a pure periodic pump (ADR-0010 invariant).
- Harness bands hold; **configs** get retuned, never bands (without physical justification).
- Every task leaves `cargo test -p catback-sim -p catback-audio` green and the workspace compiling (`cargo check --workspace`).
- Shell is PowerShell: chain with `;`, not `&&`.
- All commits end with `Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>`.
- Ear gates (Allen listens) after Task 5 (T3 done) and Task 17 (all done). Do not skip WAV renders.

**Key existing symbols** (for orientation; exact lines may drift):
- `crates/catback-sim/src/gas.rs`: `Volume { geom, mass, energy, fresh, dm, de, dfresh }`, `burn_fresh`, `withdraw -> (f64, f64, f64)`, `deposit(dm, h, fresh_frac)`, `transfer`, `exchange`, `orifice_mass_flow`, `afterburn(v, q_per_kg, dt)`, `Pipe::new(len, dia, q_afterburn)`.
- `crates/catback-sim/src/combustion.rs`: `Combustion::new(ign, fuel, chambers)`, `step(i, phi_prev, phi, chamber, ignition_on, omega)`, `q_per_kg()`.
- `crates/catback-sim/src/engine.rs`: `step_gas(dt) -> (torque, tail_flow)`, premix fiat at `step_gas` top (`ambient.fresh = ambient.mass`), `q_charge` in `from_config`, afterburn calls on collectors/mufflers, `Gauges`, `mic_taps`.
- `crates/catback-sim/src/turbo.rs`: `step_exhaust` + `step_intake` call `withdraw`/`deposit` (3-tuple with fresh frac).
- `crates/catback-sim/src/powertrain.rs`: `Rig::Dyno { brake_nm }`, `Powertrain::step`, `set_dyno`.
- `crates/catback-app/src/sim_thread.rs`: `Command`, `UiSnapshot`, snapshot every 4 chunks; `cockpit.rs`: `Controls`, `side_panel` (dyno slider), `scope` painter.

---

# Tier 3 — species chemistry + port injection (P10)

### Task 1: Species in `Volume` (behavior-preserving)

Replace `fresh` with `fuel` + `o2` masses everywhere, keeping today's premix-by-fiat behavior exactly, so every existing test/harness still passes. Fuel enters for real in Task 2.

**Files:**
- Modify: `crates/catback-sim/src/gas.rs`
- Modify: `crates/catback-sim/src/combustion.rs`
- Modify: `crates/catback-sim/src/engine.rs`
- Modify: `crates/catback-sim/src/turbo.rs`

**Interfaces:**
- Produces: `Volume { pub fuel: f64, pub o2: f64 }` (inert = `mass − fuel − o2`, implicit); `pub const O2_MASS_FRAC_AIR: f64 = 0.232`; `pub fn ofr_stoich(afr: f64) -> f64`; `MixFrac { pub fuel: f64, pub o2: f64 }`; `Volume::react(&mut self, dm_fuel, ofr, q_per_kg_fuel) -> f64`; `Volume::withdraw -> (f64, f64, MixFrac)`; `Volume::deposit(dm, h_per_kg, mix: MixFrac)`; `gas::afterburn(v, ofr, q_per_kg_fuel, dt)`; `Pipe::new(len, dia, q_afterburn_per_kg_fuel, ofr)`; `Engine` fields `afr`, `ofr`, `q_fuel`.
- Consumes: existing gas/engine/turbo code above.

- [ ] **Step 1: Write the failing species tests** (append to `gas.rs` tests)

```rust
#[test]
fn react_is_fuel_and_o2_limited() {
    let ofr = ofr_stoich(14.7); // ≈ 3.41 kg O2 per kg fuel
    // Fuel-limited: plenty of O2.
    let mut v = Volume::new_ambient(1e-3);
    v.fuel = 1e-6;
    let burned = v.react(1.0, ofr, 44e6);
    v.apply();
    assert!((burned - 1e-6).abs() < 1e-18);
    assert!(v.fuel < 1e-15, "all fuel consumed");
    // O2-limited: rich charge cannot burn out.
    let mut v = Volume::new_ambient(1e-3);
    let o2_0 = v.o2;
    v.fuel = v.o2; // far richer than stoich
    let burned = v.react(v.fuel, ofr, 44e6);
    v.apply();
    assert!((burned - o2_0 / ofr).abs() < 1e-15, "O2 caps the burn");
    assert!(v.fuel > 1e-9, "unburned fuel remains");
    assert!(v.o2 < 1e-12, "O2 exhausted");
}

#[test]
fn transfer_carries_species_conservatively() {
    let mut a = Volume::new(1e-3, 2.0 * P_ATM, 600.0);
    a.fuel = 0.1 * a.mass;
    a.o2 = 0.2 * a.mass;
    let mut b = Volume::new_ambient(1e-3);
    let (f0, o0) = (a.fuel + b.fuel, a.o2 + b.o2);
    for _ in 0..200 {
        exchange(&mut a, &mut b, 1e-4, 0.7, 1.0 / 48_000.0);
        a.apply();
        b.apply();
    }
    assert!((a.fuel + b.fuel - f0).abs() < 1e-12);
    assert!((a.o2 + b.o2 - o0).abs() < 1e-12);
    assert!(b.fuel > 0.0, "species advected");
}

#[test]
fn ambient_is_air() {
    let v = Volume::new_ambient(1.0);
    assert_eq!(v.fuel, 0.0);
    assert!((v.o2 / v.mass - O2_MASS_FRAC_AIR).abs() < 1e-12);
}
```

- [ ] **Step 2: Run to verify failure**

Run: `cargo test -p catback-sim react_is_fuel`
Expected: compile error (`react`, `ofr_stoich`, `o2` not defined).

- [ ] **Step 3: Rewrite `gas.rs` species core**

In `gas.rs`, header comment: change "Composition is tracked as one scalar" to "Composition is tracked as two species masses (unburned fuel and O₂); inert (N₂ + products) is the remainder, so species sum to mass by construction." Then:

```rust
/// Mass fraction of O2 in dry air.
pub const O2_MASS_FRAC_AIR: f64 = 0.232;

/// Stoichiometric oxygen demand, kg O2 per kg fuel, for an air:fuel mass
/// ratio `afr`: the O2 carried by a stoichiometric charge's air.
pub fn ofr_stoich(afr: f64) -> f64 {
    O2_MASS_FRAC_AIR * afr
}

/// Species fractions of a withdrawn parcel (fractions of its mass).
#[derive(Clone, Copy, Debug, Default)]
pub struct MixFrac {
    pub fuel: f64,
    pub o2: f64,
}
```

`Volume`: replace `pub fresh: f64` with `pub fuel: f64` + `pub o2: f64`, and `dfresh` with `dfuel` + `do2`. `new()` sets `fuel: 0.0, o2: O2_MASS_FRAC_AIR * mass`. Replace `burn_fresh` with:

```rust
/// Burn up to `dm_fuel` kg of fuel against available O2 (`ofr` kg-O2 per
/// kg-fuel), releasing `q_per_kg_fuel` J per kg burned. Products join the
/// implicit inert pool. Returns the fuel actually burned.
pub fn react(&mut self, dm_fuel: f64, ofr: f64, q_per_kg_fuel: f64) -> f64 {
    let burned = dm_fuel.min(self.fuel).min(self.o2 / ofr).max(0.0);
    self.dfuel -= burned;
    self.do2 -= burned * ofr;
    self.de += burned * q_per_kg_fuel;
    burned
}
```

`withdraw`/`deposit` swap the `fresh` fraction for `MixFrac` (donor fractions of both species). `apply` replaces the fresh clamp with:

```rust
self.fuel = (self.fuel + self.dfuel).clamp(0.0, self.mass);
self.o2 = (self.o2 + self.do2).clamp(0.0, (self.mass - self.fuel).max(0.0));
```

`transfer` carries both donor fractions (same pattern as `fresh` today). `afterburn` becomes:

```rust
pub fn afterburn(v: &mut Volume, ofr: f64, q_per_kg_fuel: f64, dt: f64) {
    if q_per_kg_fuel > 0.0 && v.fuel > 1e-12 {
        let t = v.temperature();
        if t > AFTERBURN_TEMP && t < AFTERBURN_T_CAP {
            let dm = v.fuel * (AFTERBURN_RATE * dt).min(1.0);
            let dm_cap = v.mass * CV * (AFTERBURN_T_CAP - t) / q_per_kg_fuel;
            v.react(dm.min(dm_cap.max(0.0)), ofr, q_per_kg_fuel);
        }
    }
}
```

(`AFTERBURN_RATE` is now a fraction of the cell's *fuel* per second and `q` is per kg fuel — the heat rate is unchanged because the fuel pool is `1/(1+afr)` of the old charge pool while q is `(1+afr)×` larger.)

`Pipe`: field `q_afterburn` keeps its name but is per-kg-fuel; add field `ofr: f64`; `Pipe::new(length, diameter, q_afterburn, ofr)`; the cell loop calls `afterburn(cell, self.ofr, self.q_afterburn, dt)`. Update `Pipe::new` call sites in gas tests to pass `0.0, ofr_stoich(14.7)`.

- [ ] **Step 4: Adapt call sites (behavior-preserving)**

`engine.rs` — in `from_config`: keep `q_charge` name out; compute and store on `Engine`:

```rust
let afr = cfg.fuel.afr;
let ofr = gas::ofr_stoich(afr);
let q_fuel = cfg.fuel.lhv_mj_per_kg * 1e6 * cfg.fuel.combustion_efficiency;
```

Add `afr: f64, ofr: f64, q_fuel: f64` fields (init in the struct literal). All `gas::Pipe::new(...)` calls gain `self`-free `ofr` as 4th arg (primaries/pipe/tailpipe get `q_fuel`; runners get `0.0`). The two collector/muffler afterburn calls become `gas::afterburn(&mut bank.collector, ofr_field, q_fuel_field, dt)` (store locals before the bank loop to satisfy borrows: `let (ofr, q_fuel) = (self.ofr, self.q_fuel);`).

Premix fiat at the top of `step_gas` (Task 2 removes this):

```rust
self.ambient = Volume::new_ambient(1000.0);
// Premix fiat (until port injection lands): all ambient air carries a
// stoichiometric fuel fraction.
let fuel_frac = 1.0 / (1.0 + self.afr);
self.ambient.fuel = self.ambient.mass * fuel_frac;
self.ambient.o2 = self.ambient.mass * (1.0 - fuel_frac) * gas::O2_MASS_FRAC_AIR;
```

`combustion.rs` — keep the exact heat/mass behavior of today, expressed in fuel terms. `Combustion` gains `afr: f64` and `ofr: f64` fields (from `FuelConfig` in `new`); `q_per_kg` field becomes `q_fuel = lhv * 1e6 * efficiency` (rename getter `q_per_kg()` → `q_fuel()` and fix the two call sites in `engine.rs`, or keep the getter name — pick rename). In `step`:
- `fresh_frac` → `charge_frac = (chamber.fuel * (1.0 + self.afr) / chamber.mass).clamp(0.0, 1.0)` (numerically identical under the fiat).
- `fresh_at_spark` → `fuel_at_spark: chamber.fuel`.
- The Wiebe release: `let dm = (burn.fuel_at_spark * (x - burn.x_prev)).max(0.0); chamber.react(dm, self.ofr, self.q_fuel * burn.q_mult);` — q_mult still scales heat here (Task 3 moves it to fuel consumed).

`turbo.rs` — mechanical: `let (dm, h, mix) = collector.withdraw(...); self.outlet.deposit(dm, ..., mix);` (three sites: turbine forward, compressor forward, surge backflow).

- [ ] **Step 5: Run the full sim test suite**

Run: `cargo test -p catback-sim; cargo check --workspace`
Expected: all tests pass including the three new ones (existing tests updated where they touched `fresh`/`withdraw` tuples — `withdraw_deposit_round_trip_conserves` etc. now destructure `MixFrac`).

- [ ] **Step 6: Behavior-identity spot check**

Run: `cargo run --release -p catback-sim --example bringup`
Expected: same qualitative printout as before this task (engine catches, idles ~750–930, decel clean). If idle RPM or decel behavior visibly changed, the fiat conversion is wrong — stop and fix before proceeding.

- [ ] **Step 7: Commit**

```powershell
git add -A; git commit -m @'
Species tracking in Volume: fuel + O2 masses, react() primitive

Behavior-preserving: ambient premix fiat keeps today's stoich charge.

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 2: Port injection at the throttle

**Files:**
- Modify: `crates/catback-sim/src/engine.rs`
- Test: `crates/catback-sim/tests/injection.rs` (create)

**Interfaces:**
- Produces: `Engine::fuel_flow_gs() -> f64`, `Engine::fuel_total_g() -> f64`, `pub afr: f64` on `Engine` (live input). Ambient is pure air; plenum mixture forms from injection.
- Consumes: Task 1's species/`MixFrac`/`react`.

- [ ] **Step 1: Write the failing test** (`crates/catback-sim/tests/injection.rs`)

```rust
//! Port injection: ambient is air, fuel is metered at the throttle, and the
//! running mixture lands near the configured AFR.
use catback_sim::{Engine, EngineConfig, Powertrain, DT};

#[test]
fn plenum_mixture_approaches_config_afr() {
    let cfg = EngineConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../engines/i4_commuter.ron"
    )))
    .unwrap();
    let afr = cfg.fuel.afr;
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).unwrap());
    // Crank, catch, settle at part throttle.
    let mut t = 0.0;
    while t < 6.0 {
        pt.engine.inputs.ignition = t >= 0.2;
        pt.engine.inputs.starter = t >= 0.2 && pt.engine.rpm() < 400.0;
        pt.engine.inputs.throttle = if t > 3.0 { 0.3 } else { 0.0 };
        pt.step(DT);
        t += DT;
    }
    assert!(pt.engine.rpm() > 500.0, "engine must run, got {}", pt.engine.rpm());
    // Mixture: fuel-to-air mass ratio in the plenum ≈ 1/afr (±25% — wall
    // film / transport slop is fine, an order-of-magnitude check is not).
    let (fuel, air) = pt.engine.plenum_mix();
    let got_afr = air / fuel.max(1e-12);
    assert!(
        (got_afr - afr).abs() / afr < 0.25,
        "plenum AFR {got_afr:.1} vs config {afr:.1}"
    );
    assert!(pt.engine.fuel_total_g() > 0.0);
    assert!(pt.engine.fuel_flow_gs() > 0.0);
}
```

- [ ] **Step 2: Run to verify failure**

Run: `cargo test -p catback-sim --test injection`
Expected: compile error (`plenum_mix`, `fuel_total_g` not defined).

- [ ] **Step 3: Implement injection**

In `engine.rs`:
- Delete the premix fiat block; `self.ambient = Volume::new_ambient(1000.0);` stays (pure air).
- Make `afr` public on `Engine` (`pub afr: f64`) — the live mixture input; config-initialized.
- Capture the throttle exchange's return value and meter fuel on forward flow:

```rust
let mdot_throttle = gas::exchange(intake_src, &mut self.plenum, thr_area, THROTTLE_CD, dt);
// Port injection: fuel rides the air entering the plenum, targeting `afr`.
// Unconditional (no DFCO): the idle bleed + IAC air always carries fuel,
// so the engine never becomes a pure periodic pump (ADR-0010).
if mdot_throttle > 0.0 {
    let dm_fuel = mdot_throttle * dt / self.afr;
    let h = gas::CP * self.plenum.temperature();
    self.plenum
        .deposit(dm_fuel, h, gas::MixFrac { fuel: 1.0, o2: 0.0 });
    self.fuel_total += dm_fuel;
    self.fuel_flow += (dm_fuel / dt - self.fuel_flow) * (dt / 0.25).min(1.0);
} else {
    self.fuel_flow += (0.0 - self.fuel_flow) * (dt / 0.25).min(1.0);
}
```

- New fields `fuel_flow: f64, fuel_total: f64` (init 0.0); accessors:

```rust
/// Injector flow, g/s (EMA ~0.25 s).
pub fn fuel_flow_gs(&self) -> f64 {
    self.fuel_flow * 1000.0
}
/// Fuel used since engine build, g.
pub fn fuel_total_g(&self) -> f64 {
    self.fuel_total * 1000.0
}
/// (fuel kg, air kg = mass − fuel) in the plenum, for tests/telemetry.
pub fn plenum_mix(&self) -> (f64, f64) {
    (self.plenum.fuel, self.plenum.mass - self.plenum.fuel)
}
```

No vaporization cooling (documented simplification, spec §Tier 3).

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-sim`
Expected: PASS, including the new injection test. Watch `tests/mic_taps.rs` — it must still pass unchanged (taps read pressure, not composition).

- [ ] **Step 5: Harness spot check (cranking must still work)**

Run: `cargo run --release -p catback-sim --example bringup`
Expected: engine catches from the starter (fuel now has to *arrive* via cranking airflow — a couple of extra revolutions to catch is acceptable; failure to catch is not). Idle settles in its usual band.

- [ ] **Step 6: Commit**

```powershell
git add -A; git commit -m @'
Port injection: ambient is air, fuel metered at the throttle

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 3: Combustion gating — φ window + partial burns leave fuel

**Files:**
- Modify: `crates/catback-sim/src/combustion.rs`
- Test: same file's test module

**Interfaces:**
- Produces: `Combustion::last_phi(&self) -> f64` (equivalence ratio at the most recent chamber-0 spark); q_mult now scales *fuel consumed*, not heat per kg.
- Consumes: Task 1's `react`/species.

- [ ] **Step 1: Write the failing tests** (append to `combustion.rs` tests; the module currently only tests `wiebe`, so add a helper that builds a `Combustion` from literal configs)

```rust
use crate::config::{FuelConfig, IgnitionConfig};
use crate::gas::{Volume, P_ATM};

fn combustion() -> super::Combustion {
    super::Combustion::new(
        &IgnitionConfig {
            timing_deg_btdc: 20.0,
            burn_duration_deg: 60.0,
            rev_limit_rpm: 8000.0,
        },
        &FuelConfig {
            afr: 14.7,
            lhv_mj_per_kg: 44.0,
            combustion_efficiency: 0.85,
        },
        1,
    )
}

/// Drive one chamber through a full spark+burn window at fixed omega.
fn run_burn(c: &mut super::Combustion, ch: &mut Volume) {
    let omega = 300.0; // rad/s
    let dt = 1.0 / 48_000.0;
    let mut phi = 0.0;
    for _ in 0..48_000 {
        let phi_prev = phi;
        phi += omega * dt;
        c.step(0, phi_prev, phi, ch, true, omega);
        ch.apply();
        if phi > crate::mechanism::CYCLE {
            break;
        }
    }
}

#[test]
fn stoich_charge_burns_and_leaves_little_fuel() {
    let mut c = combustion();
    let mut ch = Volume::new(3e-4, 10.0 * P_ATM, 700.0);
    let fuel_frac = 1.0 / (1.0 + 14.7);
    ch.fuel = ch.mass * fuel_frac;
    ch.o2 = ch.mass * (1.0 - fuel_frac) * crate::gas::O2_MASS_FRAC_AIR;
    let e0 = ch.energy;
    let f0 = ch.fuel;
    run_burn(&mut c, &mut ch);
    assert!(ch.energy > e0 * 1.5, "combustion released heat");
    assert!(ch.fuel < 0.35 * f0, "most fuel consumed (q_mult may trim some)");
    let phi = c.last_phi();
    assert!((phi - 1.0).abs() < 0.05, "stoich charge reads phi≈1, got {phi}");
}

#[test]
fn out_of_window_mixture_refuses_to_light() {
    let mut c = combustion();
    // Absurdly rich: phi far above 1.9.
    let mut ch = Volume::new(3e-4, 10.0 * P_ATM, 700.0);
    ch.fuel = 0.5 * ch.mass;
    ch.o2 = 0.05 * ch.mass;
    let e0 = ch.energy;
    run_burn(&mut c, &mut ch);
    assert!(ch.energy < e0 * 1.05, "no meaningful heat release");
    assert!(ch.fuel > 0.45 * ch.mass, "charge passes unburned");
}
```

- [ ] **Step 2: Run to verify failure**

Run: `cargo test -p catback-sim stoich_charge`
Expected: FAIL (`last_phi` undefined; rich charge currently lights).

- [ ] **Step 3: Implement**

In `combustion.rs`:
- New const near the misfire ones: `/// Ange's ignition window: equivalence ratios outside this refuse to light.` `const PHI_MIN: f64 = 0.5; const PHI_MAX: f64 = 1.9;`
- Field `last_phi: f64` (init 1.0), getter `pub fn last_phi(&self) -> f64`.
- In the spark-crossing branch, before the misfire draw:

```rust
let phi_eq = (chamber.fuel / chamber.o2.max(1e-15)) * self.ofr;
if i == 0 {
    self.last_phi = phi_eq;
}
let in_window = (PHI_MIN..=PHI_MAX).contains(&phi_eq);
if !in_window || (charge_frac < MISFIRE_FRESH_FRAC && self.rand_unit() < MISFIRE_CHANCE) {
    // Refuses to light (or misfires): the charge passes to the exhaust unburned.
} else { ... }
```

- q_mult moves from heat to fuel: the Wiebe release becomes

```rust
let dm = (burn.fuel_at_spark * (x - burn.x_prev)).max(0.0);
chamber.react(dm * burn.q_mult, self.ofr, self.q_fuel);
```

(A weak cycle now consumes less fuel at full heat-per-kg — the same heat distribution as before, but the remainder survives to feed exhaust burble.)

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-sim`
Expected: PASS.

- [ ] **Step 5: Commit**

```powershell
git add -A; git commit -m @'
Combustion: equivalence-ratio ignition window; weak burns leave fuel

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 4: Fuel telemetry in Gauges + minimal cockpit readout

**Files:**
- Modify: `crates/catback-sim/src/engine.rs` (Gauges)
- Modify: `crates/catback-app/src/cockpit.rs` (readout)
- Test: extend `crates/catback-sim/tests/injection.rs`

**Interfaces:**
- Produces: `Gauges { pub afr: f64, pub phi: f64, pub fuel_gs: f64, pub fuel_total_g: f64 }` (new fields).
- Consumes: Task 2 accessors, Task 3 `last_phi`.

- [ ] **Step 1: Failing test** (append to `tests/injection.rs`)

```rust
#[test]
fn gauges_carry_fuel_block() {
    let cfg = EngineConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../engines/i4_commuter.ron"
    )))
    .unwrap();
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).unwrap());
    let mut t = 0.0;
    while t < 5.0 {
        pt.engine.inputs.ignition = t >= 0.2;
        pt.engine.inputs.starter = t >= 0.2 && pt.engine.rpm() < 400.0;
        pt.step(DT);
        t += DT;
    }
    let g = pt.engine.gauges();
    assert!((g.afr - cfg.fuel.afr).abs() < 1e-9);
    assert!(g.fuel_gs > 0.0 && g.fuel_total_g > 0.0);
    assert!(g.phi > 0.3 && g.phi < 2.5, "phi plausible, got {}", g.phi);
}
```

- [ ] **Step 2: Verify failure**

Run: `cargo test -p catback-sim --test injection gauges_carry`
Expected: compile error (fields missing).

- [ ] **Step 3: Implement**

`Gauges` gains the four fields; `Engine::gauges()` fills them (`afr: self.afr`, `phi: self.combustion.last_phi()`, `fuel_gs: self.fuel_flow_gs()`, `fuel_total_g: self.fuel_total_g()`). Cockpit: in `side_panel` below the MAP gauge, a two-line mono readout (this is the Tier 3 stopgap; Task 10's cluster replaces it):

```rust
ui.label(mono(
    &format!("AFR {:>4.1}  φ {:>4.2}", snap.gauges.afr, snap.gauges.phi),
    12.0,
    TEXT_DIM,
));
ui.label(mono(
    &format!("FUEL {:>5.2} g/s  Σ {:>6.1} g", snap.gauges.fuel_gs, snap.gauges.fuel_total_g),
    12.0,
    TEXT_DIM,
));
```

(Use the file's existing dim-text color constant; if it's named differently, match it.)

- [ ] **Step 4: Run tests + build app**

Run: `cargo test -p catback-sim --test injection; cargo check --workspace`
Expected: PASS / clean.

- [ ] **Step 5: Commit**

```powershell
git add -A; git commit -m @'
Fuel telemetry: AFR/phi/flow in Gauges, cockpit readout

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 5: Tier 3 validation sweep, ADR, ear gate

**Files:**
- Create: `docs/adr/0013-species-tracking-and-port-injection.md`
- Modify: engine RON configs only if a band slips.

**Interfaces:** none (validation + docs).

- [ ] **Step 1: Full test suite**

Run: `cargo test -p catback-sim -p catback-audio`
Expected: all green.

- [ ] **Step 2: Harness sweep — run each, compare to its own asserts/bands**

```powershell
cargo run --release -p catback-sim --example bringup
cargo run --release -p catback-sim --example pull
cargo run --release -p catback-sim --example spool
cargo run --release -p catback-sim --example steady -- engines/s54.ron
cargo run --release -p catback-sim --example steady -- engines/i4_commuter.ron
cargo run --release -p catback-sim --example blip
cargo run --release -p catback-sim --example drone
```

Expected: `pull` bands (E46 ≈ 4.4 s / 13.0 s, commuter 10–12 s / 17–18 s loose bands, money-shift, stall scenarios) and `spool` bands pass as asserted in those files; `steady` HNR/band tables in family with pre-change values (S54 keeps its 400 Hz–1 kHz concentration at 6400; commuter stays LF-dominated); `blip`/`drone` detectors clean. If a pull band slips because torque moved: first check mixture (plenum AFR test), then retune the affected engine's `idle_bleed`/`volume`-class knobs minimally; document what moved in the commit message.

- [ ] **Step 3: Render ear-gate WAVs**

The steady/blip runs above already write `steady_*.wav` / `blip_*.wav`. Confirm fresh timestamps:
Run: `Get-ChildItem *.wav | Sort-Object LastWriteTime -Descending | Select-Object -First 6 Name, LastWriteTime`

- [ ] **Step 4: Write ADR-0013**

`docs/adr/0013-species-tracking-and-port-injection.md`:

```markdown
# 13. Species tracking and port injection

Date: 2026-07-02

## Status
Accepted. Refines the composition model of ADR-0003.

## Context
Composition was one scalar: the mass of premixed "fresh" charge, created by
fiat at the ambient boundary. That cannot express air-fuel ratio as an
operating variable, O2-limited burning, or residual-gas dilution measured
against oxygen — all of which matter for forced induction (boost enrichment,
lean/rich behavior) and honest exhaust chemistry. The reference simulator
(engine-sim) tracks fuel/inert/O2 molar fractions with stoichiometric
react(); its model is the direct inspiration.

## Decision
Volumes track two species masses — unburned fuel and O2 — with inert
(N2 + combustion products) as the implicit remainder, so species sum to
total mass by construction. A single react() primitive owns all burning
(chamber and exhaust afterburn): fuel consumption requires O2 at the
stoichiometric ratio derived from the config AFR; heat release is per kg of
fuel (LHV × efficiency). Fuel enters the network as a metered mass flow at
the throttle → plenum boundary, proportional to the air that flowed, targeting
the engine's live `afr` input. Injection is unconditional — the no-DFCO
invariant of ADR-0010 holds by construction. Ignition refuses equivalence
ratios outside ~[0.5, 1.9]; cycle variability scales the fuel actually
burned, so weak cycles leave real unburned fuel for the exhaust.

Gas *properties* remain fixed air constants (R = 287, γ = 1.4): composition
drives chemistry only, never the equation of state. No vaporization cooling.

## Consequences
- AFR is now an input: boost enrichment and lean cruise become config/logic
  changes, not model changes.
- Afterburn is O2- and fuel-limited; partial burns feed burble honestly.
- The turbo compresses pure air; fuel joins downstream (port injection).
- Molar effects (mole-count growth pushing pressure, composition-dependent
  gas constants) are deliberately not modeled.
```

- [ ] **Step 5: Commit and pause for Allen's ear**

```powershell
git add -A; git commit -m @'
Tier 3 validation sweep + ADR-0013 (species + injection)

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

**CHECKPOINT: tell Allen Tier 3 is in and which WAVs to listen to (steady_s54, steady_i4_commuter, blip, pull). Wait for his verdict before Tier 2 physics changes stack on top.**

---

# Tier 2 — data hooks, coupling, instruments, dyno hold

### Task 6: Head flow tables (P5)

**Files:**
- Modify: `crates/catback-sim/src/config.rs` (`ValveConfig`)
- Modify: `crates/catback-sim/src/valvetrain.rs`
- Test: `valvetrain.rs` test module

**Interfaces:**
- Produces: `ValveConfig { #[serde(default)] pub flow_table: Option<Vec<(f64, f64)>> }` — points of (lift mm, CFM @ 28 inH₂O). When present, `Valve::area(phi)` returns bench-derived *effective* area (cd subsumed → the valve's `cd` used by callers is forced to 1.0).
- Consumes: `gas::orifice_mass_flow` (to invert at the bench condition).

- [ ] **Step 1: Failing tests** (append to `valvetrain.rs` tests)

```rust
#[test]
fn flow_table_overrides_geometry() {
    // A deliberately tiny bench table: high-lift plateau at 100 CFM.
    let v = Valve::from_config(&ValveConfig {
        diameter_mm: 40.0,
        max_lift_mm: 10.0,
        open_deg: 340.0,
        close_deg: 600.0,
        cd: 0.65, // must be ignored when a table is present
        flow_table: Some(vec![(0.0, 0.0), (5.0, 80.0), (10.0, 100.0)]),
    })
    .unwrap();
    assert_eq!(v.cd, 1.0, "table subsumes cd");
    let a_mid = v.area(470.0f64.to_radians()); // full lift → 100 CFM point
    let a_low = v.area(365.0f64.to_radians()); // early lift
    assert!(a_mid > a_low && a_low > 0.0);
    // Effective area for 100 CFM @ 28 inH2O is on the order of 1e-3 m²;
    // assert the conversion is in a physical ballpark, not off by 1000x.
    assert!(a_mid > 2e-4 && a_mid < 3e-3, "got {a_mid}");
}

#[test]
fn no_table_keeps_geometric_curtain() {
    let v = Valve::from_config(&ValveConfig {
        diameter_mm: 40.0,
        max_lift_mm: 9.0,
        open_deg: 340.0,
        close_deg: 600.0,
        cd: 0.65,
        flow_table: None,
    })
    .unwrap();
    assert_eq!(v.cd, 0.65);
    let lift = 0.009 * 0.5 * (1.0 - (std::f64::consts::TAU * 0.5).cos());
    let expected = (std::f64::consts::PI * 0.040 * lift).min(std::f64::consts::PI / 4.0 * 0.040 * 0.040);
    assert!((v.area(470.0f64.to_radians()) - expected).abs() < 1e-9);
}
```

- [ ] **Step 2: Verify failure**

Run: `cargo test -p catback-sim flow_table`
Expected: compile error (`flow_table` field missing).

- [ ] **Step 3: Implement**

`config.rs` — add to `ValveConfig`:

```rust
/// Optional flow-bench table: (lift mm, CFM at 28 inH2O). When present it
/// defines effective flow area vs lift directly (subsuming `cd`), which
/// captures the high-lift port plateau the geometric curtain misses.
/// Published head data pastes in as-is.
#[serde(default)]
pub flow_table: Option<Vec<(f64, f64)>>,
```

`valvetrain.rs` — bench-condition conversion and interpolation:

```rust
use crate::gas::{orifice_mass_flow, P_ATM};

/// 28 inH2O in Pa, the flow-bench standard depression.
const BENCH_DROP_PA: f64 = 6_985.0;
/// Bench air density at 293 K, kg/m³, and CFM→m³/s.
const RHO_STD: f64 = 1.204;
const CFM_TO_M3S: f64 = 4.719474e-4;

/// Effective area (m², cd folded in) that flows `cfm` at the bench condition.
fn bench_area(cfm: f64) -> f64 {
    let mdot = cfm * CFM_TO_M3S * RHO_STD;
    // Per unit cd·area at the bench pressure ratio:
    let per_area = orifice_mass_flow(P_ATM, 293.0, P_ATM - BENCH_DROP_PA, 1.0, 1.0);
    mdot / per_area
}
```

`Valve` gains `area_of_lift: Option<Vec<(f64, f64)>>` (lift m → effective m², converted once in `from_config`, sorted by lift, validated: at least 2 points, lifts strictly increasing, CFM non-negative — else `Err`). When the table is present set `cd: 1.0`. In `area(phi)`, after computing `lift`:

```rust
if let Some(table) = &self.area_of_lift {
    return interp(table, lift);
}
```

with a small clamped-ends linear `fn interp(pts: &[(f64, f64)], x: f64) -> f64` at module level.

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-sim`
Expected: PASS (all RON configs still parse — the field defaults to `None`).

- [ ] **Step 5: Commit**

```powershell
git add -A; git commit -m @'
Optional flow-bench tables on valves (lift -> CFM @ 28 inH2O)

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 7: Load-coupled burn duration (P6)

**Files:**
- Modify: `crates/catback-sim/src/combustion.rs`
- Modify: `crates/catback-sim/src/engine.rs` (pass MAP)
- Test: `combustion.rs` test module

**Interfaces:**
- Produces: `Combustion::step(i, phi_prev, phi, chamber, ignition_on, omega, map_pa)` — one new trailing parameter.
- Consumes: `self.plenum.pressure()` in `engine.rs`.

- [ ] **Step 1: Failing test**

```rust
#[test]
fn burn_angle_grows_with_rpm_and_shrinks_with_boost() {
    // Probe the duration model directly.
    let c = combustion();
    let low = c.burn_angle(100.0, P_ATM, 0.0);   // ~955 rpm
    let high = c.burn_angle(800.0, P_ATM, 0.0);  // ~7640 rpm
    assert!(low < high, "turbulence stand-in: angle rises toward asymptote");
    assert!(high < c.burn_dur_config() * 1.01, "asymptote is the config value");
    let boosted = c.burn_angle(400.0, 1.8 * P_ATM, 0.0);
    let na = c.burn_angle(400.0, P_ATM, 0.0);
    assert!(boosted < na, "boost tightens the burn");
    let dilute = c.burn_angle(400.0, P_ATM, 0.5);
    assert!(dilute > na, "dilution stretch survives");
}
```

- [ ] **Step 2: Verify failure**

Run: `cargo test -p catback-sim burn_angle_grows`
Expected: compile error (`burn_angle` undefined).

- [ ] **Step 3: Implement**

`combustion.rs`:

```rust
/// Turbulence knee: flame speed scales with piston speed, so the burn's
/// crank-angle span rises from short (laminar-ish) at low rpm toward the
/// configured asymptote. Shared constant, tuned at the harness/ear gate.
const OMEGA_KNEE: f64 = 1000.0 * TAU / 60.0;
/// Metghalchi–Keck-flavored load exponent: denser charge burns faster.
const LOAD_EXP: f64 = -0.2;

/// Burn duration (cycle rad) at engine state. `burn_dur` config is the
/// high-rpm, atmospheric-MAP asymptote.
pub fn burn_angle(&self, omega: f64, map_pa: f64, dilution: f64) -> f64 {
    self.burn_dur
        * (omega / (omega + OMEGA_KNEE)).max(0.05)
        * (map_pa / crate::gas::P_ATM).clamp(0.2, 3.0).powf(LOAD_EXP)
        * (1.0 + 1.2 * dilution)
}

pub fn burn_dur_config(&self) -> f64 {
    self.burn_dur
}
```

`step` gains `map_pa: f64`; the `Burn` init uses `dur: self.burn_angle(omega, map_pa, dilution)`. `engine.rs`: cache `let map_pa = self.plenum.pressure();` before the combustion loop and pass it.

- [ ] **Step 4: Run tests + idle sanity**

Run: `cargo test -p catback-sim; cargo run --release -p catback-sim --example bringup`
Expected: tests PASS. Bringup: engine still catches and idles in band — the idle burn is now angularly shorter (sharper pops); if idle *stalls* (IAC hunting), raise `OMEGA_KNEE`'s floor factor from 0.05 upward (0.1, 0.15) until stable, and note the value.

- [ ] **Step 5: Commit**

```powershell
git add -A; git commit -m @'
Burn duration couples to rpm, MAP, and dilution

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 8: Load-dependent friction (P7)

**Files:**
- Modify: `crates/catback-sim/src/config.rs` (`CrankConfig`)
- Modify: `crates/catback-sim/src/engine.rs`
- Modify: all 6 `engines/*.ron` (set the coefficient)
- Test: `crates/catback-sim/tests/injection.rs` (append — it already boots an engine)

**Interfaces:**
- Produces: `CrankConfig { #[serde(default)] pub friction_load_nm_per_bar: f64 }`; friction torque gains `k_load · p_peak_bar` (mean of per-chamber cycle peaks, EMA ≈ 2 cycles).
- Consumes: chamber pressures in `step_gas`.

- [ ] **Step 1: Failing test**

```rust
#[test]
fn friction_grows_with_cylinder_pressure() {
    // Same engine, same speed, wide-open vs closed throttle: peak cylinder
    // pressure differs hugely, so the load-friction term must too.
    let mut cfg = EngineConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../engines/i4_commuter.ron"
    )))
    .unwrap();
    cfg.crank.friction_load_nm_per_bar = 0.2;
    let mut e = Engine::from_config(&cfg).unwrap();
    // Motor it externally at fixed speed, throttle open then closed.
    let spin = |e: &mut Engine, throttle: f64| -> f64 {
        e.inputs.throttle = throttle;
        let (mut th, om) = (0.0, 300.0);
        let mut last = 0.0;
        for _ in 0..48_000 {
            e.set_crank(th, om);
            let _ = e.step_gas(DT);
            th = (th + om * DT) % (2.0 * std::f64::consts::TAU);
            last = e.friction_load_nm();
        }
        last
    };
    let open = spin(&mut e, 1.0);
    let closed = spin(&mut e, 0.0);
    assert!(open > closed * 1.5, "WOT peaks must cost more: {open} vs {closed}");
}
```

- [ ] **Step 2: Verify failure**

Run: `cargo test -p catback-sim --test injection friction_grows`
Expected: compile error (field/method missing).

- [ ] **Step 3: Implement**

`config.rs`: add to `CrankConfig`:

```rust
/// Chen–Flynn-style load friction: Nm of extra crank friction per bar of
/// peak cylinder pressure (mean across chambers, EMA'd). 0 disables.
#[serde(default)]
pub friction_load_nm_per_bar: f64,
```

`engine.rs`: fields `fric_load: f64` (from config), `peak_cur: Vec<f64>` (per chamber running max, gauge Pa), `p_peak_ema_bar: f64`. In the combustion loop (which already computes `phi_prev`/`phi` per chamber): `self.peak_cur[i] = self.peak_cur[i].max(ch.pressure() - P_ATM);` and on cycle wrap (`phi < phi_prev` after wrapping — detect with `wrap(phi, CYCLE) < wrap(phi_prev, CYCLE)` using the existing wrap idiom in that loop):

```rust
let peak_bar = self.peak_cur[i] / 1e5;
self.p_peak_ema_bar += (peak_bar - self.p_peak_ema_bar) * 0.4;
self.peak_cur[i] = 0.0;
```

Friction line becomes:

```rust
let t_friction = self.fric_const * smooth_sign
    + self.fric_visc * self.omega
    + self.fric_load * self.p_peak_ema_bar * smooth_sign;
```

Accessor for the test: `pub fn friction_load_nm(&self) -> f64 { self.fric_load * self.p_peak_ema_bar }`.

Config values (starting points, refined in Step 5): `s54.ron: 0.12`, `v8_crossplane.ron: 0.20`, `i4_commuter.ron: 0.07`, `thumper.ron: 0.03`, `i6_turbo.ron: 0.10`, `i4_commuter_turbo.ron: 0.07`.

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-sim`
Expected: PASS.

- [ ] **Step 5: Re-verify pulls and spool**

Run: `cargo run --release -p catback-sim --example pull; cargo run --release -p catback-sim --example spool`
Expected: bands hold. The E46 pull was slightly *quick* vs published (4.45 vs real ~4.8, rigid tires) — added friction nudges the right direction. If the commuter slips under its 0-100 band's slow edge, halve its coefficient; if turbo spool bands shift, prefer trimming the turbo engines' coefficients over touching turbo configs.

- [ ] **Step 6: Commit**

```powershell
git add -A; git commit -m @'
Chen-Flynn load friction: crank drag scales with peak cylinder pressure

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 9: 512-bin cycle sampler (P8 sim side)

**Files:**
- Modify: `crates/catback-sim/src/engine.rs`
- Test: `crates/catback-sim/tests/injection.rs` (append)

**Interfaces:**
- Produces: `pub struct CycleTrace { pub p: Vec<f32>, pub v: Vec<f32>, pub torque: Vec<f32> }` (512 bins over the 720° cycle, running averages; chamber 0's pressure/volume, total instantaneous `t_gas − t_friction`); `Engine::cycle_trace(&self) -> CycleTrace`.
- Consumes: `step_gas` internals.

- [ ] **Step 1: Failing test**

```rust
#[test]
fn cycle_trace_fills_with_combustion_shape() {
    let cfg = EngineConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../engines/i4_commuter.ron"
    )))
    .unwrap();
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).unwrap());
    let mut t = 0.0;
    while t < 6.0 {
        pt.engine.inputs.ignition = t >= 0.2;
        pt.engine.inputs.starter = t >= 0.2 && pt.engine.rpm() < 400.0;
        pt.engine.inputs.throttle = if t > 3.0 { 0.4 } else { 0.0 };
        pt.step(DT);
        t += DT;
    }
    let tr = pt.engine.cycle_trace();
    assert_eq!(tr.p.len(), 512);
    let p_max = tr.p.iter().cloned().fold(0.0f32, f32::max);
    let p_min = tr.p.iter().cloned().fold(f32::MAX, f32::min);
    assert!(p_max > 8e5, "combustion peak visible, got {p_max}");
    assert!(p_min > 0.0 && p_min < 2e5, "intake stroke near ambient");
    // Peak pressure must sit just after TDC-fire (bin 0): within the first
    // eighth of the cycle.
    let peak_bin = tr.p.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1)).unwrap().0;
    assert!(peak_bin < 64 || peak_bin > 480, "peak near TDC, got bin {peak_bin}");
    let t_max = tr.torque.iter().cloned().fold(f32::MIN, f32::max);
    assert!(t_max > 0.0, "power strokes show positive torque");
}
```

- [ ] **Step 2: Verify failure**

Run: `cargo test -p catback-sim --test injection cycle_trace`
Expected: compile error.

- [ ] **Step 3: Implement**

`engine.rs`:

```rust
/// 512-bin cycle-angle traces (running averages, Ange's dyno-cluster
/// pattern): chamber 0's pressure/volume plus total shaft torque.
#[derive(Clone, Debug, Default)]
pub struct CycleTrace {
    pub p: Vec<f32>,
    pub v: Vec<f32>,
    pub torque: Vec<f32>,
}
```

Fields: `trace_p: [f64; 512], trace_v: [f64; 512], trace_tq: [f64; 512], trace_seen: [bool; 512]` (init zero/false). At the end of `step_gas`, after `t_gas`/`t_friction` exist:

```rust
let phi0 = wrap(self.theta - self.mech.fire_angle(0), CYCLE);
let bin = ((phi0 / CYCLE * 512.0) as usize).min(511);
let w = if self.trace_seen[bin] { 0.1 } else { 1.0 };
self.trace_seen[bin] = true;
self.trace_p[bin] += (self.chambers[0].pressure() - self.trace_p[bin]) * w;
self.trace_v[bin] += (self.chambers[0].geom - self.trace_v[bin]) * w;
self.trace_tq[bin] += ((t_gas - t_friction) - self.trace_tq[bin]) * w;
```

Accessor `pub fn cycle_trace(&self) -> CycleTrace` maps to `f32` vecs. Export `CycleTrace` from `lib.rs` alongside `Gauges`.

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-sim`
Expected: PASS.

- [ ] **Step 5: Commit**

```powershell
git add -A; git commit -m @'
512-bin cycle sampler: chamber-0 P/V and torque vs cycle angle

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 10: Cockpit combustion panel (P8 UI side)

**Files:**
- Modify: `crates/catback-app/src/sim_thread.rs` (snapshot)
- Modify: `crates/catback-app/src/cockpit.rs` (panel)

**Interfaces:**
- Produces: `UiSnapshot { pub trace: CycleTrace }`; `combustion_panel(ui, snap)` drawing pressure-vs-angle, PV loop, torque-vs-angle, fuel/AFR cluster (replacing Task 4's stopgap readout).
- Consumes: Task 9's `cycle_trace`, Task 4's gauge fields.

- [ ] **Step 1: Plumb the snapshot**

`UiSnapshot` gains `pub trace: CycleTrace` (import from `catback_sim`); in the 4-chunk snapshot block: `snap.trace = pt.engine.cycle_trace();`.

- [ ] **Step 2: Draw the panel**

In `cockpit.rs`, remove Task 4's two stopgap labels from `side_panel` and add `combustion_panel` (called from `draw` where the layout has room — follow how `audio_panel` is slotted in):

```rust
fn combustion_panel(ui: &mut Ui, snap: &UiSnapshot) {
    let tr = &snap.trace;
    if tr.p.len() != 512 {
        return;
    }
    ui.label(mono("COMBUSTION", 11.0, TEXT_DIM));
    // 1. Pressure vs cycle angle.
    trace_plot(ui, &tr.p, "P(θ)", |p| p);
    // 2. PV loop: x = volume normalized, y = log-ish pressure normalized.
    pv_plot(ui, &tr.p, &tr.v);
    // 3. Torque vs cycle angle (bipolar).
    trace_plot_bipolar(ui, &tr.torque, "τ(θ)");
    // 4. Fuel / AFR cluster.
    ui.label(mono(
        &format!(
            "AFR {:>4.1}  φ {:>4.2}  FUEL {:>5.2} g/s  Σ {:>6.1} g",
            snap.gauges.afr, snap.gauges.phi, snap.gauges.fuel_gs, snap.gauges.fuel_total_g
        ),
        12.0,
        TEXT,
    ));
}
```

The painter helpers (reuse the file's existing color constants; match `scope`'s allocated size so the layout holds — `trace_plot_bipolar` is `trace_plot` with the zero line drawn and normalization symmetric about 0):

```rust
fn trace_plot(ui: &mut Ui, data: &[f32], label: &str, map: impl Fn(f32) -> f32) {
    let (resp, painter) = ui.allocate_painter(Vec2::new(ui.available_width(), 56.0), egui::Sense::hover());
    let r = resp.rect;
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    for &d in data {
        let y = map(d);
        lo = lo.min(y);
        hi = hi.max(y);
    }
    let span = (hi - lo).max(1e-6);
    let pts: Vec<egui::Pos2> = data
        .iter()
        .enumerate()
        .map(|(i, &d)| {
            let x = r.left() + r.width() * i as f32 / (data.len() - 1) as f32;
            let y = r.bottom() - r.height() * (map(d) - lo) / span;
            egui::pos2(x, y)
        })
        .collect();
    painter.rect_filled(r, 2.0, PANEL_BG);
    painter.add(egui::Shape::line(pts, egui::Stroke::new(1.0, ACCENT)));
    painter.text(r.left_top() + Vec2::new(4.0, 2.0), egui::Align2::LEFT_TOP, label, egui::FontId::monospace(9.0), TEXT_DIM);
}

fn pv_plot(ui: &mut Ui, p: &[f32], v: &[f32]) {
    let (resp, painter) = ui.allocate_painter(Vec2::new(ui.available_width(), 84.0), egui::Sense::hover());
    let r = resp.rect;
    let norm = |data: &[f32], x: f32| {
        let (lo, hi) = data.iter().fold((f32::MAX, f32::MIN), |(l, h), &d| (l.min(d), h.max(d)));
        (x - lo) / (hi - lo).max(1e-9)
    };
    let pts: Vec<egui::Pos2> = (0..p.len())
        .map(|i| {
            egui::pos2(
                r.left() + r.width() * norm(v, v[i]),
                r.bottom() - r.height() * norm(p, p[i]),
            )
        })
        .collect();
    painter.rect_filled(r, 2.0, PANEL_BG);
    painter.add(egui::Shape::closed_line(pts, egui::Stroke::new(1.0, ACCENT)));
    painter.text(r.left_top() + Vec2::new(4.0, 2.0), egui::Align2::LEFT_TOP, "PV", egui::FontId::monospace(9.0), TEXT_DIM);
}
```

(`PANEL_BG`/`ACCENT`/`TEXT_DIM`: substitute this file's actual constant names — `ACCENT` exists; check the header for the background/dim-text names.)

- [ ] **Step 3: Build + eyeball**

Run: `cargo run --release -p catback-app` (briefly)
Expected: panel renders; pressure trace shows the compression/fire spike near bin 0; PV loop is a recognizable loop at load; torque trace shows four positive lobes on the commuter. Close the app.

- [ ] **Step 4: Commit**

```powershell
git add -A; git commit -m @'
Cockpit combustion panel: P(theta), PV loop, torque trace, fuel cluster

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 11: Dyno speed-hold (P9)

**Files:**
- Modify: `crates/catback-sim/src/powertrain.rs`
- Modify: `crates/catback-sim/examples/steady.rs` (use it)
- Modify: `crates/catback-app/src/sim_thread.rs`, `cockpit.rs`, `main.rs` (control)
- Test: `powertrain.rs` test module (or `tests/injection.rs` if none exists)

**Interfaces:**
- Produces: `Rig::Dyno(Dyno)`; `pub struct Dyno { pub brake_nm: f64, pub hold: Option<DynoHold>, i_acc: f64 }`; `pub struct DynoHold { pub rpm: f64, pub max_nm: f64 }`; `Powertrain::set_dyno_hold(rpm: f64, max_nm: f64)`, `Powertrain::clear_dyno_hold()`; `Command::DynoHold(Option<f64>)`.
- Consumes: existing `Rig`/`step` structure; steady.rs PI constants (0.35 P, 0.9 I, i-clamp ±4000, brake clamp 2000).

- [ ] **Step 1: Failing test**

```rust
#[test]
fn dyno_hold_pins_rpm_under_wot() {
    let cfg = EngineConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../engines/i4_commuter.ron"
    )))
    .unwrap();
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).unwrap());
    let mut t = 0.0;
    while t < 3.0 {
        pt.engine.inputs.ignition = t >= 0.2;
        pt.engine.inputs.starter = t >= 0.2 && pt.engine.rpm() < 400.0;
        pt.step(DT);
        t += DT;
    }
    pt.engine.inputs.throttle = 0.85;
    pt.set_dyno_hold(3500.0, 2000.0);
    while t < 8.0 {
        pt.step(DT);
        t += DT;
    }
    assert!(
        (pt.engine.rpm() - 3500.0).abs() < 150.0,
        "hold missed: {:.0} rpm",
        pt.engine.rpm()
    );
    assert!(pt.dyno_nm() > 10.0, "brake is doing work");
}
```

- [ ] **Step 2: Verify failure**

Run: `cargo test -p catback-sim dyno_hold_pins`
Expected: compile error (`set_dyno_hold` missing).

- [ ] **Step 3: Implement**

`powertrain.rs`:

```rust
/// Speed-hold setpoint: PI-servoed brake, absorb-only (no motoring).
#[derive(Clone, Copy, Debug)]
pub struct DynoHold {
    pub rpm: f64,
    pub max_nm: f64,
}

#[derive(Default)]
pub struct Dyno {
    pub brake_nm: f64,
    pub hold: Option<DynoHold>,
    i_acc: f64,
}
```

`Rig::Dyno { brake_nm: f64 }` → `Rig::Dyno(Dyno)`. In `step`'s dyno arm, before applying the brake:

```rust
if let Some(h) = dyno.hold {
    let err = self.engine.rpm() - h.rpm;
    dyno.i_acc = (dyno.i_acc + err * dt).clamp(-4000.0, 4000.0);
    dyno.brake_nm = (0.35 * err + 0.9 * dyno.i_acc).clamp(0.0, h.max_nm);
}
let t_net = t_shaft - dyno.brake_nm.max(0.0) * (omega * 2.0).tanh();
```

`set_dyno` clears `hold` (manual brake takes over); add `set_dyno_hold(rpm, max_nm)` (sets hold, resets `i_acc`) and `clear_dyno_hold()`. Fix pattern-match sites: `Powertrain::dyno` ctor, `set_dyno`, `dyno_nm`, and `sim_thread.rs`'s `ToggleRig` (`Rig::Dyno(Dyno::default())`). Export `Dyno`/`DynoHold` from `lib.rs`.

`steady.rs`: delete the inline PI (the `err/i_acc/dyno` lines); before each point: `pt.set_dyno_hold(target, 2000.0);` and read `let dyno = pt.dyno_nm();` for the printout. Constants live in one place now.

App: `Command::DynoHold(Option<f64>)` (Some(rpm) engages at max 2000 Nm, None reverts to the manual slider). `Controls` gains `dyno_hold: bool, dyno_rpm: f32` (default false / 3000.0). In `side_panel`'s dyno block: a `HOLD` checkbox + rpm slider `500.0..=8000.0`; `main.rs` sends `Command::DynoHold(controls.dyno_hold.then(|| controls.dyno_rpm as f64))` when either changes (follow the `assists_changed` pattern).

- [ ] **Step 4: Run tests + steady**

Run: `cargo test -p catback-sim; cargo run --release -p catback-sim --example steady -- engines/s54.ron`
Expected: test PASS; steady holds all four points within 5% as before (it prints a warning if the controller misses).

- [ ] **Step 5: Commit**

```powershell
git add -A; git commit -m @'
Dyno speed-hold mode: PI brake servo, promoted from steady.rs

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 12: Tier 2 validation sweep

**Files:** engine RON configs only if a band slips.

- [ ] **Step 1: Full suite + harness sweep** (same commands as Task 5 Steps 1–2)

Expected: everything green/in-band. Tier 2's physics movers are Task 7 (burn) and Task 8 (friction) — if steady's S54 band table shifted character (energy leaving 400 Hz–1 kHz at 6400), tune `OMEGA_KNEE`'s floor / the config `burn_duration_deg` values to restore, and re-run.

- [ ] **Step 2: Commit any retunes**

```powershell
git add -A; git commit -m @'
Tier 2 validation sweep: retunes after burn/friction coupling

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

---

# Tier 1 — limiter, advance curve, tests, clamp

### Task 13: Timed rev limiter (P1)

**Files:**
- Modify: `crates/catback-sim/src/config.rs` (`IgnitionConfig`)
- Modify: `crates/catback-sim/src/combustion.rs`
- Modify: `crates/catback-sim/src/engine.rs` (pass `dt`)
- Test: `combustion.rs` test module

**Interfaces:**
- Produces: `IgnitionConfig { #[serde(default = "default_limiter_hold")] pub limiter_hold_s: f64 }` (default 0.10); `Combustion::step(..., omega, map_pa, dt)` — one new trailing parameter.
- Consumes: Task 7's step signature.

- [ ] **Step 1: Failing test**

```rust
#[test]
fn limiter_holds_sparks_after_rpm_falls_back() {
    let mut c = combustion(); // rev_limit 8000 rpm ≈ 838 rad/s
    let dt = 1.0 / 48_000.0;
    let mut ch = Volume::new(3e-4, 10.0 * P_ATM, 700.0);
    let fuel_frac = 1.0 / (1.0 + 14.7);
    ch.fuel = ch.mass * fuel_frac;
    ch.o2 = ch.mass * (1.0 - fuel_frac) * crate::gas::O2_MASS_FRAC_AIR;
    // One step over the limit arms the timer.
    c.step(0, 0.0, 900.0 * dt, &mut ch, true, 900.0, P_ATM, dt);
    // Now well below the limit but inside the hold: crossing the spark
    // angle must NOT light. Advance right across a full cycle in chunks.
    let e0 = ch.energy;
    let omega = 400.0;
    let mut phi = 0.0;
    for _ in 0..((0.05 / dt) as usize) {
        let p = phi;
        phi += omega * dt;
        c.step(0, p, phi, &mut ch, true, omega, P_ATM, dt);
        ch.apply();
    }
    assert!(ch.energy < e0 * 1.02, "hold window suppresses the spark");
    // After the hold expires, the same sweep lights.
    for _ in 0..((0.2 / dt) as usize) {
        let p = phi;
        phi += omega * dt;
        c.step(0, p, phi, &mut ch, true, omega, P_ATM, dt);
        ch.apply();
    }
    assert!(ch.energy > e0 * 1.2, "sparks resume after the hold");
}
```

- [ ] **Step 2: Verify failure**

Run: `cargo test -p catback-sim limiter_holds`
Expected: compile error (`dt` param missing).

- [ ] **Step 3: Implement**

`config.rs`:

```rust
/// Spark-cut hold after touching the rev limit, seconds. The dwell —
/// sparks stay off even as rpm falls back — is the limiter's bounce-bark
/// texture (Ange ships 0.5 s; that reads slow, we start at 0.1).
#[serde(default = "default_limiter_hold")]
pub limiter_hold_s: f64,
```

with `fn default_limiter_hold() -> f64 { 0.10 }` beside the struct.

`combustion.rs`: fields `limiter_hold: f64` (from config), `limit_timer: f64` (0.0). `step` gains `dt: f64`. At the top of `step`:

```rust
if omega >= self.rev_limit {
    self.limit_timer = self.limiter_hold;
} else {
    self.limit_timer = (self.limit_timer - dt).max(0.0);
}
```

Fire condition drops `omega < self.rev_limit` in favor of `self.limit_timer <= 0.0` (keep `omega > 0.0`). `engine.rs` passes `dt` through.

- [ ] **Step 4: Run tests + limiter feel check**

Run: `cargo test -p catback-sim; cargo run --release -p catback-sim --example blip`
Expected: tests PASS. Blip's existing detectors stay green (the limiter now bangs at ~1/limiter_hold_s instead of per-cycle — overrun RMS must not regress past blip's asserts; if the bark is too violent, the afterburn caps are the guard rails, not the hold time).

- [ ] **Step 5: Commit**

```powershell
git add -A; git commit -m @'
Timed rev limiter: spark-cut hold with dwell (limiter bark)

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 14: Ignition advance curve (P2)

**Files:**
- Modify: `crates/catback-sim/src/config.rs` (`IgnitionConfig`)
- Modify: `crates/catback-sim/src/combustion.rs`
- Modify: `engines/s54.ron`, `engines/v8_crossplane.ron`, `engines/i4_commuter.ron`, `engines/thumper.ron`
- Test: `combustion.rs` test module

**Interfaces:**
- Produces: `IgnitionConfig { #[serde(default)] pub timing_curve: Option<Vec<(f64, f64)>> }` — (rpm, deg BTDC), overrides the scalar when present; `Combustion::spark_angle(&self, omega: f64) -> f64`.
- Consumes: nothing new.

- [ ] **Step 1: Failing test**

```rust
#[test]
fn advance_curve_interpolates_and_clamps() {
    let mut ign = IgnitionConfig {
        timing_deg_btdc: 24.0,
        burn_duration_deg: 60.0,
        rev_limit_rpm: 8000.0,
        limiter_hold_s: 0.1,
        timing_curve: Some(vec![(800.0, 10.0), (3000.0, 25.0), (6000.0, 34.0)]),
    };
    let fuel = FuelConfig { afr: 14.7, lhv_mj_per_kg: 44.0, combustion_efficiency: 0.85 };
    let c = super::Combustion::new(&ign, &fuel, 1);
    let to_omega = |rpm: f64| rpm * std::f64::consts::TAU / 60.0;
    let adv = |rpm: f64| {
        crate::wrap(crate::mechanism::CYCLE - c.spark_angle(to_omega(rpm)), crate::mechanism::CYCLE)
            .to_degrees()
    };
    assert!((adv(800.0) - 10.0).abs() < 0.1);
    assert!((adv(1900.0) - 17.5).abs() < 0.2, "midpoint interpolates");
    assert!((adv(400.0) - 10.0).abs() < 0.1, "clamps below");
    assert!((adv(9000.0) - 34.0).abs() < 0.1, "clamps above");
    // No curve → the scalar.
    ign.timing_curve = None;
    let c = super::Combustion::new(&ign, &fuel, 1);
    assert!((adv_of(&c, 3000.0) - 24.0).abs() < 0.1);
}
```

(Hoist the `adv` closure into a small `fn adv_of(c: &Combustion, rpm: f64) -> f64` helper so both halves use it.)

- [ ] **Step 2: Verify failure**

Run: `cargo test -p catback-sim advance_curve`
Expected: compile error (`timing_curve`, `spark_angle` missing).

- [ ] **Step 3: Implement**

`config.rs`:

```rust
/// Optional advance curve: (rpm, deg BTDC), linear interpolation with
/// clamped ends. Overrides `timing_deg_btdc` when present.
#[serde(default)]
pub timing_curve: Option<Vec<(f64, f64)>>,
```

`combustion.rs`: store `curve: Option<Vec<(f64, f64)>>` (validated sorted-by-rpm in `new`, `Err`-free — sort it); replace the fixed `spark` field with:

```rust
/// Cycle angle of the spark at engine speed `omega`.
pub fn spark_angle(&self, omega: f64) -> f64 {
    let advance = match &self.curve {
        Some(c) => {
            let rpm = omega * 60.0 / TAU;
            interp_clamped(c, rpm)
        }
        None => self.timing_deg,
    };
    wrap(CYCLE - advance.to_radians(), CYCLE)
}
```

(with `timing_deg` stored raw and a module-level `interp_clamped`). In `step`, `let spark = self.spark_angle(omega);` replaces uses of `self.spark` (crossing detection and `since`; the per-step spark drift at 48 kHz is negligible relative to `dphi`).

Config curves (starting points — verify Step 5):
- `s54.ron`: `timing_curve: Some([(800.0, 12.0), (2500.0, 24.0), (5500.0, 32.0)])` (scalar was 24)
- `v8_crossplane.ron`: `[(700.0, 10.0), (2500.0, 22.0), (5000.0, 30.0)]`
- `i4_commuter.ron`: `[(750.0, 10.0), (2500.0, 22.0), (5000.0, 28.0)]`
- `thumper.ron`: `[(900.0, 12.0), (3000.0, 24.0), (6000.0, 30.0)]`
- Turbo engines: leave on scalar (boost timing interacts with knock we don't model; revisit with enrichment).

- [ ] **Step 4: Run tests + bands**

Run: `cargo test -p catback-sim; cargo run --release -p catback-sim --example pull; cargo run --release -p catback-sim --example bringup`
Expected: PASS / in-band. Idle retard makes idle slightly lazier (physical); if commuter idle sags below the IAC's grip, raise its 750-rpm curve point toward the old scalar.

- [ ] **Step 5: Commit**

```powershell
git add -A; git commit -m @'
Ignition advance curves (rpm -> deg BTDC) on NA engines

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 15: Gas conservation tests (P3)

**Files:**
- Modify: `crates/catback-sim/src/gas.rs` (tests only)

**Interfaces:** none (tests).

- [ ] **Step 1: Write the tests** (append to `gas.rs` tests)

```rust
#[test]
fn adiabatic_compression_work_matches_energy() {
    // Compress a sealed volume to half size in many small steps, doing
    // piston work bookkeeping exactly as Engine::set_crank does.
    let mut v = Volume::new(1e-3, P_ATM, T_ATM);
    let (mut work, e0) = (0.0, v.energy);
    let steps = 20_000;
    for i in 0..steps {
        let g_new = 1e-3 * (1.0 - 0.5 * (i + 1) as f64 / steps as f64);
        let p = v.pressure();
        let dv = g_new - v.geom;
        v.energy -= p * dv;
        work -= p * dv;
        v.geom = g_new;
    }
    // Bookkeeping identity is exact by construction:
    assert!((v.energy - e0 - work).abs() < 1e-9);
    // And the end state matches the analytic adiabat p·V^γ = const:
    let p_expect = P_ATM * (1e-3 / v.geom).powf(GAMMA);
    assert!(
        (v.pressure() - p_expect).abs() / p_expect < 1e-3,
        "adiabat: {} vs {}",
        v.pressure(),
        p_expect
    );
}

#[test]
fn ideal_gas_identity_holds() {
    for &(p, t) in &[(P_ATM, T_ATM), (3.0 * P_ATM, 900.0), (0.4 * P_ATM, 320.0)] {
        let v = Volume::new(2e-3, p, t);
        assert!((v.pressure() * v.geom - v.mass * R_AIR * v.temperature()).abs()
            / (p * 2e-3) < 1e-12);
        assert!((v.pressure() - p).abs() / p < 1e-12);
        assert!((v.temperature() - t).abs() / t < 1e-12);
    }
}

#[test]
fn exchange_run_to_equalization_conserves_everything() {
    let mut a = Volume::new(5e-4, 4.0 * P_ATM, 1200.0);
    a.fuel = 0.05 * a.mass;
    a.o2 = 0.15 * a.mass;
    let mut b = Volume::new(2e-3, P_ATM, T_ATM);
    let (m0, e0) = (a.mass + b.mass, a.energy + b.energy);
    let (f0, o0) = (a.fuel + b.fuel, a.o2 + b.o2);
    for _ in 0..200_000 {
        exchange(&mut a, &mut b, 5e-5, 0.7, 1.0 / 48_000.0);
        a.apply();
        b.apply();
    }
    assert!((a.mass + b.mass - m0).abs() / m0 < 1e-12);
    assert!((a.energy + b.energy - e0).abs() / e0 < 1e-9);
    assert!((a.fuel + b.fuel - f0).abs() < 1e-12);
    assert!((a.o2 + b.o2 - o0).abs() < 1e-12);
    assert!((a.pressure() - b.pressure()).abs() < 500.0, "fully equalized");
}

#[test]
fn react_conserves_mass_and_element_ratio() {
    let ofr = ofr_stoich(14.7);
    let mut v = Volume::new(1e-3, 5.0 * P_ATM, 800.0);
    v.fuel = 0.04 * v.mass;
    v.o2 = 0.2 * v.mass;
    let (m0, f0, o0) = (v.mass, v.fuel, v.o2);
    let burned = v.react(0.5 * f0, ofr, 44e6);
    v.apply();
    assert!((v.mass - m0).abs() < 1e-15, "react moves no mass");
    assert!((f0 - v.fuel - burned).abs() < 1e-15);
    assert!((o0 - v.o2 - burned * ofr).abs() < 1e-15, "O2 consumed at stoich ratio");
}
```

- [ ] **Step 2: Run**

Run: `cargo test -p catback-sim`
Expected: PASS first try (these verify existing behavior; a failure is a real bug — investigate, don't loosen the tolerance).

- [ ] **Step 3: Commit**

```powershell
git add -A; git commit -m @'
Gas node conservation tests: adiabat, ideal gas, equalization, react

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 16: Pressure-equilibrium flow clamp (P4)

**Files:**
- Modify: `crates/catback-sim/src/gas.rs` (`exchange`)
- Test: `gas.rs` test module

**Interfaces:**
- Produces: `exchange` clamps per-step moved mass at the closed-form equalizing value.
- Consumes: nothing new.

- [ ] **Step 1: Failing test**

```rust
#[test]
fn one_giant_step_cannot_overshoot_equalization() {
    // Enormous orifice, long dt: unclamped orifice flow would slam far past
    // pressure equality in a single step.
    let mut a = Volume::new(1e-4, 6.0 * P_ATM, 1500.0);
    let mut b = Volume::new(1e-4, P_ATM, T_ATM);
    exchange(&mut a, &mut b, 1e-2, 1.0, 1e-3);
    a.apply();
    b.apply();
    assert!(
        a.pressure() >= b.pressure() - 1.0,
        "donor may reach but never undershoot the receiver: {} vs {}",
        a.pressure(),
        b.pressure()
    );
}
```

- [ ] **Step 2: Verify failure**

Run: `cargo test -p catback-sim one_giant_step`
Expected: FAIL (today only the 0.25·mass cap limits it; with these volumes it overshoots).

- [ ] **Step 3: Implement**

In `exchange`, replace `transfer(a, b, mdot * dt)` (both directions) with a clamped move; for the `pa >= pb` branch:

```rust
// Never move past pressure equality in one step (the analog of the
// reference's pressureEquilibriumMaxFlow): moving dm with enthalpy
// cp·T_a equalizes when dm = (E_a·V_b − E_b·V_a) / (cp·T_a·(V_a+V_b)).
let dm_eq = (a.energy * b.geom - b.energy * a.geom)
    / (CP * a.temperature() * (a.geom + b.geom));
transfer(a, b, (mdot * dt).min(dm_eq.max(0.0)));
```

(mirror with roles swapped in the `else` branch). The 0.25·mass guard inside `transfer` remains the outer bound.

- [ ] **Step 4: Run everything**

Run: `cargo test -p catback-sim`
Expected: all PASS — including the equalization/conservation tests from Task 15 (the clamp must not break convergence, only overshoot).

- [ ] **Step 5: Commit**

```powershell
git add -A; git commit -m @'
Clamp 0D orifice exchange at pressure equality per step

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

### Task 17: Final validation sweep + ear gate

**Files:** configs only if retuned.

- [ ] **Step 1: Full suite + all harnesses** (same commands as Task 5 Steps 1–2, plus)

```powershell
cargo run --release -p catback-sim --example steady -- engines/v8_crossplane.ron
cargo run --release -p catback-sim --example spectrum
```

Expected: all green/in-band; RT/DT printed by harnesses stays comfortably < 1.0 (species adds two f64 per Volume — if RT/DT rose >10% from pre-plan values, flag it to Allen rather than optimizing speculatively).

- [ ] **Step 2: Render the ear-gate set**

steady (s54, commuter, v8), blip, pull WAVs are written by Step 1. Confirm timestamps as in Task 5.

- [ ] **Step 3: Final commit**

```powershell
git add -A; git commit -m @'
Ange-ports final sweep: all tiers validated

Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
'@
```

**CHECKPOINT: report results to Allen — per-tier deltas, any retunes made, RT/DT movement — and hand over the WAV list for the final ear verdict.**

---

## Self-review notes

- Spec coverage: P10 → Tasks 1–5; P5 → 6; P6 → 7; P7 → 8; P8 → 9–10; P9 → 11; P1 → 13; P2 → 14; P3 → 15 (+species tests in 1); P4 → 16; validation/ear/ADR → 5, 12, 17. Non-goals honored (no enrichment logic, no motoring dyno, no vaporization cooling).
- Signature evolution across tasks (intentional, in order): `Combustion::step(..., omega)` → `+ map_pa` (Task 7) → `+ dt` (Task 13). Task 13's test shows the final 9-arg form; when executing Task 7's test, `dt` does not exist yet — Task 7's test code omits it (as written).
- `IgnitionConfig` literals in tests gain fields as tasks add them (`limiter_hold_s` exists from Task 13 on, `timing_curve` from Task 14 on); update earlier tests' literals when compilation demands it — that churn is expected, not a defect.
- Exact cockpit line numbers are omitted deliberately (file will drift); anchor points are named functions (`side_panel`, `audio_panel`, `scope`).
