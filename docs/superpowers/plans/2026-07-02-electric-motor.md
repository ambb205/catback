# Electric Motor Phase Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Pure-EV support — a Motor as a second Power Source with one-pedal regen, a state-keyed additive EV Voice, an EV cockpit cluster, and a badge-free Model-3-class showcase (spec: `docs/superpowers/specs/2026-07-02-electric-motor-design.md`, ADR-0014/0015).

**Architecture:** A `PowerSource` enum (Engine | Motor) replaces `Powertrain.engine` at the ADR-0007 seam; the existing Driveline is reused for EVs with one ratio and a permanently locked clutch. Audio is a new `MotorChain` in catback-audio — additive partials keyed per-sample to simulated speed/torque, following the turbo-whine precedent.

**Tech Stack:** Rust workspace (`crates/catback-sim`, `catback-audio`, `catback-app`), RON configs, egui/eframe cockpit, cpal audio.

## Global Constraints

- Run cargo through **PowerShell**, never Git Bash (project convention).
- Sim rate is fixed: `catback_sim::SIM_RATE = 48_000`, `DT = 1/48_000`.
- ICE regression is sacred: with no motor config, behavior must be unchanged — all existing tests and harnesses pass; `pull.rs` E46 numbers match the pre-refactor baseline captured in Task 3.
- No digitized data, no badges: the showcase is "EV Sedan" (Model-3-*class*), archetype bands only.
- Numeric acceptance bands are pinned from the first measured run (turbo-phase practice) — the plan's starting bands are deliberately loose; tighten to measurement, never to published figures.
- Config paths in car files are workspace-root-relative with fall-back beside the file (matches IR/engine resolution).
- CONTEXT.md glossary terms and ADR-0014/0015 already exist — code comments reference them, don't restate them.
- Commit style: `feat:`/`fix:`/`docs:` one-liners, `Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>` footer.
- Audio taste constants (gains, orders) are *starting points*; Allen's ear against the pinned reference recording is the final judge (Task 9). Keep the knob surface exactly: per-layer levels, tooth counts, pole pairs, carrier Hz.

---

### Task 1: MotorConfig + CarConfig power reference

**Files:**
- Modify: `crates/catback-sim/src/config.rs` (append after `StarterConfig` impl block ~line 275; modify `CarConfig` at lines 292-306)
- Test: `crates/catback-sim/tests/motor_config.rs` (new)
- Modify: `crates/catback-sim/src/lib.rs:10` (exports)

**Interfaces:**
- Consumes: nothing new.
- Produces: `MotorConfig { name, torque_max_nm, power_max_kw, rpm_max, rotor_inertia_kgm2, command_lag_s, regen: RegenConfig, one_pedal: OnePedalConfig, battery: BatteryConfig, voice: MotorVoiceConfig, audio: MotorAudioConfig }` with `from_ron_str`, `load`, `validate() -> Result<(), String>`, `base_rpm() -> f64`, `reduction() -> f64` (voice tooth product); `CarConfig.engine: Option<String>`, `CarConfig.motor: Option<String>`, `CarConfig::power_ref() -> Result<PowerRef, String>` with `enum PowerRef<'a> { Engine(&'a str), Motor(&'a str) }`; `CarConfig.clutch: Option<ClutchConfig>`.

- [ ] **Step 1: Write the failing tests**

```rust
// crates/catback-sim/tests/motor_config.rs
use catback_sim::config::{CarConfig, MotorConfig, PowerRef};

const MOTOR_RON: &str = r#"
MotorConfig(
    name: "test motor",
    torque_max_nm: 420.0,
    power_max_kw: 200.0,
    rpm_max: 14000.0,
    rotor_inertia_kgm2: 0.05,
    regen: ( torque_max_nm: 200.0, power_max_kw: 75.0 ),
    battery: ( capacity_kwh: 60.0, discharge_kw: 250.0, regen_kw: 75.0 ),
    voice: (
        gear_stages: [ ( teeth_in: 21, teeth_out: 63 ), ( teeth_in: 27, teeth_out: 81 ) ],
        pole_pairs: 3,
        carrier_hz: 10000.0,
    ),
)
"#;

#[test]
fn motor_config_parses_and_validates() {
    let cfg = MotorConfig::from_ron_str(MOTOR_RON).expect("parse");
    cfg.validate().expect("valid");
    // Base speed = P/T: 200 kW / 420 Nm = 476 rad/s ≈ 4547 rpm.
    assert!((cfg.base_rpm() - 4547.0).abs() < 5.0, "base rpm {}", cfg.base_rpm());
    // Defaults fill in.
    assert!((cfg.one_pedal.zero_point - 0.18).abs() < 1e-9);
    assert!((cfg.command_lag_s - 0.008).abs() < 1e-9);
    // Voice tooth product: (63/21)·(81/27) = 9.0.
    assert!((cfg.reduction() - 9.0).abs() < 1e-9);
}

#[test]
fn rpm_max_below_base_speed_is_rejected() {
    let bad = MOTOR_RON.replace("rpm_max: 14000.0", "rpm_max: 3000.0");
    let cfg = MotorConfig::from_ron_str(&bad).expect("parse");
    let err = cfg.validate().unwrap_err();
    assert!(err.contains("rpm_max"), "message names the field: {err}");
}

#[test]
fn negative_caps_are_rejected() {
    let bad = MOTOR_RON.replace("discharge_kw: 250.0", "discharge_kw: -1.0");
    let cfg = MotorConfig::from_ron_str(&bad).expect("parse");
    let err = cfg.validate().unwrap_err();
    assert!(err.contains("discharge_kw"), "message names the field: {err}");
}

#[test]
fn car_power_ref_is_exactly_one() {
    // Existing engine cars parse unchanged.
    let e46 = CarConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"), "/../../cars/e46_m3.ron"
    ))).expect("e46 parses");
    assert!(matches!(e46.power_ref(), Ok(PowerRef::Engine(_))));

    let ev = r#"CarConfig(
        name: "EV", motor: "motors/x.ron",
        mass_kg: 1750.0, wheel_radius_m: 0.334, drag_cda_m2: 0.51,
        rolling_coeff: 0.010, brake_force_n: 16000.0,
        gearbox: ( ratios: [9.0], final_drive: 1.0, input_inertia_kgm2: 0.01 ),
        driveline: ( stiffness_nm_per_rad: 40000.0, damping_nms_per_rad: 300.0 ),
    )"#;
    let ev = CarConfig::from_ron_str(ev).expect("EV car parses without clutch");
    assert!(matches!(ev.power_ref(), Ok(PowerRef::Motor(_))));

    let neither = ev_with(r#""#);
    assert!(neither.power_ref().is_err(), "neither engine nor motor must error");
    let both = ev_with(r#"engine: "engines/s54.ron", motor: "motors/x.ron","#);
    assert!(both.power_ref().is_err(), "both set must error");
}

fn ev_with(power_lines: &str) -> CarConfig {
    CarConfig::from_ron_str(&format!(
        r#"CarConfig(
            name: "T", {power_lines}
            mass_kg: 1750.0, wheel_radius_m: 0.334, drag_cda_m2: 0.51,
            rolling_coeff: 0.010, brake_force_n: 16000.0,
            gearbox: ( ratios: [9.0], final_drive: 1.0, input_inertia_kgm2: 0.01 ),
            driveline: ( stiffness_nm_per_rad: 40000.0, damping_nms_per_rad: 300.0 ),
        )"#
    )).expect("parses")
}
```

- [ ] **Step 2: Run tests to verify they fail**

Run (PowerShell): `cargo test -p catback-sim --test motor_config`
Expected: FAIL to compile — `MotorConfig`/`PowerRef` unresolved.

- [ ] **Step 3: Implement the config types**

Append to `crates/catback-sim/src/config.rs` (after the `EngineConfig` impl, before `CarConfig`):

```rust
/// Declarative description of one electric motor. See `motors/*.ron`.
/// The Motor is a Power Source (ADR-0014); its sound is the EV Voice
/// (ADR-0015) — every voice parameter here is audible.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MotorConfig {
    pub name: String,
    pub torque_max_nm: f64,
    pub power_max_kw: f64,
    pub rpm_max: f64,
    pub rotor_inertia_kgm2: f64,
    /// First-order lag on the torque command (inverter current loop), s.
    #[serde(default = "default_command_lag")]
    pub command_lag_s: f64,
    pub regen: RegenConfig,
    #[serde(default)]
    pub one_pedal: OnePedalConfig,
    pub battery: BatteryConfig,
    pub voice: MotorVoiceConfig,
    /// Presentation-chain settings (consumed by the app, not the sim).
    #[serde(default)]
    pub audio: MotorAudioConfig,
}

fn default_command_lag() -> f64 {
    0.008
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RegenConfig {
    pub torque_max_nm: f64,
    pub power_max_kw: f64,
}

/// Accelerator travel below `zero_point` commands Regen, above it drive.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct OnePedalConfig {
    pub zero_point: f64,
}

impl Default for OnePedalConfig {
    fn default() -> Self {
        Self { zero_point: 0.18 }
    }
}

/// Power caps + state of charge. Not a range or thermal model.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BatteryConfig {
    pub capacity_kwh: f64,
    pub discharge_kw: f64,
    pub regen_kw: f64,
}

/// EV Voice parameters (ADR-0015): every field moves the sound.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MotorVoiceConfig {
    /// Reduction stages, motor side first. Mesh whine lives at
    /// (shaft speed × teeth_in) per stage.
    pub gear_stages: Vec<GearStageConfig>,
    pub pole_pairs: u32,
    /// Inverter switching carrier, Hz.
    pub carrier_hz: f64,
    #[serde(default = "default_level")]
    pub gear_level: f64,
    #[serde(default = "default_level")]
    pub magnetic_level: f64,
    #[serde(default = "default_level")]
    pub inverter_level: f64,
}

fn default_level() -> f64 {
    1.0
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct GearStageConfig {
    pub teeth_in: u32,
    pub teeth_out: u32,
}

/// How the Motor is *heard* beyond the synth itself.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct MotorAudioConfig {
    /// Path to an impulse-response WAV, workspace-root-relative.
    pub impulse_response: Option<String>,
    pub convolution: f64,
    pub volume: f64,
}

impl Default for MotorAudioConfig {
    fn default() -> Self {
        Self {
            impulse_response: None,
            convolution: 0.4,
            volume: 1.0,
        }
    }
}

impl MotorConfig {
    pub fn from_ron_str(s: &str) -> Result<Self, String> {
        ron::from_str(s).map_err(|e| e.to_string())
    }

    pub fn load(path: &std::path::Path) -> Result<Self, String> {
        let s = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        Self::from_ron_str(&s)
    }

    /// Rpm at which the power cap takes over from the torque cap.
    pub fn base_rpm(&self) -> f64 {
        let w = self.power_max_kw * 1000.0 / self.torque_max_nm; // rad/s
        w * 60.0 / std::f64::consts::TAU
    }

    /// Overall reduction implied by the voice tooth counts; checked against
    /// the car's gearbox at load (a whine that disagrees with road speed is
    /// subtly, corrosively wrong).
    pub fn reduction(&self) -> f64 {
        self.voice
            .gear_stages
            .iter()
            .map(|s| s.teeth_out as f64 / s.teeth_in as f64)
            .product()
    }

    pub fn validate(&self) -> Result<(), String> {
        for (what, v) in [
            ("torque_max_nm", self.torque_max_nm),
            ("power_max_kw", self.power_max_kw),
            ("rpm_max", self.rpm_max),
            ("rotor_inertia_kgm2", self.rotor_inertia_kgm2),
            ("command_lag_s", self.command_lag_s),
            ("regen torque_max_nm", self.regen.torque_max_nm),
            ("regen power_max_kw", self.regen.power_max_kw),
            ("battery capacity_kwh", self.battery.capacity_kwh),
            ("battery discharge_kw", self.battery.discharge_kw),
            ("battery regen_kw", self.battery.regen_kw),
            ("voice carrier_hz", self.voice.carrier_hz),
        ] {
            if v <= 0.0 {
                return Err(format!("{}: {what} must be positive", self.name));
            }
        }
        if self.rpm_max <= self.base_rpm() {
            return Err(format!(
                "{}: rpm_max ({:.0}) must exceed base speed ({:.0} rpm = power/torque)",
                self.name,
                self.rpm_max,
                self.base_rpm()
            ));
        }
        if !(0.02..=0.5).contains(&self.one_pedal.zero_point) {
            return Err(format!(
                "{}: one_pedal zero_point must be in 0.02..0.5",
                self.name
            ));
        }
        if self.voice.pole_pairs == 0 {
            return Err(format!("{}: voice pole_pairs must be ≥ 1", self.name));
        }
        if self.voice.gear_stages.is_empty() {
            return Err(format!("{}: voice needs at least one gear stage", self.name));
        }
        for (i, s) in self.voice.gear_stages.iter().enumerate() {
            if s.teeth_in == 0 || s.teeth_out == 0 {
                return Err(format!("{}: gear stage {i} teeth must be ≥ 1", self.name));
            }
        }
        Ok(())
    }
}
```

Then modify `CarConfig` (lines 292-306): change the two power fields and make the clutch optional (EV cars omit it; the driveline is constructed locked):

```rust
pub struct CarConfig {
    pub name: String,
    /// Path to an Engine Config. Exactly one of `engine`/`motor` is set.
    #[serde(default)]
    pub engine: Option<String>,
    /// Path to a Motor Config (ADR-0014).
    #[serde(default)]
    pub motor: Option<String>,
    pub mass_kg: f64,
    pub wheel_radius_m: f64,
    /// Aerodynamic drag area Cd·A, m².
    pub drag_cda_m2: f64,
    pub rolling_coeff: f64,
    /// Total braking force at full pedal, N.
    pub brake_force_n: f64,
    pub gearbox: GearboxConfig,
    /// Required for engine cars; ignored for motor cars (driveline locked).
    #[serde(default)]
    pub clutch: Option<ClutchConfig>,
    pub driveline: DrivelineConfig,
}

/// Which Power Source a car mounts (ADR-0014).
pub enum PowerRef<'a> {
    Engine(&'a str),
    Motor(&'a str),
}

impl CarConfig {
    pub fn power_ref(&self) -> Result<PowerRef<'_>, String> {
        match (self.engine.as_deref(), self.motor.as_deref()) {
            (Some(e), None) => Ok(PowerRef::Engine(e)),
            (None, Some(m)) => Ok(PowerRef::Motor(m)),
            (Some(_), Some(_)) => Err(format!(
                "{}: set exactly one of `engine` or `motor`, not both",
                self.name
            )),
            (None, None) => Err(format!("{}: set `engine` or `motor`", self.name)),
        }
    }
}
```

(Keep the existing `from_ron_str`/`load` impl block.) Add to `crates/catback-sim/src/lib.rs` line 10:

```rust
pub use config::{CarConfig, EngineConfig, MotorConfig};
```

**Note:** making `clutch` an `Option` breaks `Driveline::from_config` (powertrain.rs:96-131 reads `cfg.clutch.capacity_nm`). To keep this task compiling *without* pulling Task 4 forward, patch it minimally now:

```rust
// in Driveline::from_config, replace the clutch reads:
let clutch = cfg
    .clutch
    .as_ref()
    .ok_or_else(|| format!("{}: engine car needs a clutch section", cfg.name))?;
// ...and use clutch.capacity_nm / clutch.engage_gate below where
// cfg.clutch.capacity_nm / cfg.clutch.engage_gate appeared.
```

Also `pull.rs:37` and `main.rs:163,216` read `car_cfg.engine` as `String` — they now fail to compile. Patch each to the engine-only form for now (Task 6/7 generalize):

```rust
// pull.rs / main.rs: wherever `&car_cfg.engine` was used:
let engine_ref = match car_cfg.power_ref() {
    Ok(catback_sim::config::PowerRef::Engine(e)) => e.to_string(),
    Ok(catback_sim::config::PowerRef::Motor(_)) => panic!("motor cars: Task 6/7"),
    Err(e) => panic!("{e}"),
};
```

- [ ] **Step 4: Run tests to verify they pass**

Run: `cargo test -p catback-sim --test motor_config`
Expected: 4 passed.
Run: `cargo test --workspace`
Expected: all existing tests still pass (the clutch/engine patches compile).

- [ ] **Step 5: Commit**

```powershell
git add crates/catback-sim/src/config.rs crates/catback-sim/src/lib.rs crates/catback-sim/src/powertrain.rs crates/catback-sim/tests/motor_config.rs crates/catback-sim/examples/pull.rs crates/catback-app/src/main.rs
git commit -m "feat: MotorConfig + CarConfig power reference (ADR-0014)"
```

---

### Task 2: The Motor model

**Files:**
- Create: `crates/catback-sim/src/motor.rs`
- Modify: `crates/catback-sim/src/lib.rs` (module + exports)
- Test: inline `#[cfg(test)]` in `motor.rs` (house style: gas.rs, turbo.rs)

**Interfaces:**
- Consumes: `MotorConfig` (Task 1).
- Produces:
  - `Motor::from_config(&MotorConfig) -> Result<Motor, String>` (runs `validate`)
  - `Motor.inputs: MotorInputs { pedal: f64 }` (0..1 accelerator travel)
  - `Motor::step_shaft(&mut self, dt: f64) -> f64` — shaft torque, Nm, signed; also integrates battery SOC
  - `Motor::crank(&self) -> (f64, f64)`, `set_crank(&mut self, theta, omega)` (θ wraps TAU), `inertia() -> f64`, `rpm() -> f64`, `name: String`
  - `Motor::state(&self) -> MotorState { rpm, torque_nm, power_kw, soc, cmd, torque_max_nm, power_max_kw, regen_power_max_kw, rpm_max }` (all f64, `Clone + Default`)
  - `Motor::carry_from(&mut self, old: &Motor)` (θ, ω, lagged command, SOC, pedal)
  - `pub const SOC_START: f64 = 0.80;`

- [ ] **Step 1: Write the failing tests** (bottom of the new `motor.rs`)

```rust
#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::MotorConfig;

    fn cfg() -> MotorConfig {
        MotorConfig::from_ron_str(
            r#"MotorConfig(
                name: "t", torque_max_nm: 420.0, power_max_kw: 200.0,
                rpm_max: 14000.0, rotor_inertia_kgm2: 0.05,
                regen: ( torque_max_nm: 200.0, power_max_kw: 75.0 ),
                battery: ( capacity_kwh: 60.0, discharge_kw: 250.0, regen_kw: 75.0 ),
                voice: ( gear_stages: [ (teeth_in: 21, teeth_out: 63) ],
                         pole_pairs: 3, carrier_hz: 10000.0 ),
            )"#,
        )
        .unwrap()
    }

    /// Settle the command lag at a fixed operating point.
    fn settled_torque(m: &mut Motor, pedal: f64, omega: f64) -> f64 {
        m.inputs.pedal = pedal;
        m.set_crank(0.0, omega);
        let mut t = 0.0;
        for _ in 0..2000 {
            t = m.step_shaft(1.0 / 48_000.0);
            m.set_crank(0.0, omega); // hold ω; the solver owns integration
        }
        t
    }

    #[test]
    fn envelope_crossover() {
        let mut m = Motor::from_config(&cfg()).unwrap();
        // Below base speed (476 rad/s): full torque at full pedal.
        let t = settled_torque(&mut m, 1.0, 200.0);
        assert!((t - 420.0).abs() < 1.0, "torque cap: {t}");
        // Above base speed: power-limited, T ≈ P/ω.
        let t = settled_torque(&mut m, 1.0, 1000.0);
        assert!((t - 200_000.0 / 1000.0).abs() < 2.0, "power cap: {t}");
        // At rpm_max: no drive torque.
        let w_max = 14_000.0 / 60.0 * std::f64::consts::TAU;
        let t = settled_torque(&mut m, 1.0, w_max);
        assert!(t.abs() < 1.0, "cut at rpm_max: {t}");
    }

    #[test]
    fn one_pedal_map_monotonic_with_zero_point() {
        let mut m = Motor::from_config(&cfg()).unwrap();
        let at = |m: &mut Motor, p| settled_torque(m, p, 300.0);
        let zero = at(&mut m, 0.18);
        assert!(zero.abs() < 1.0, "zero point commands ~0: {zero}");
        assert!(at(&mut m, 0.0) < -100.0, "released pedal = strong regen");
        let mut last = f64::NEG_INFINITY;
        for i in 0..=10 {
            let t = at(&mut m, i as f64 / 10.0);
            assert!(t >= last - 1e-6, "monotonic in pedal");
            last = t;
        }
    }

    #[test]
    fn regen_tapers_to_zero_at_rest() {
        let mut m = Motor::from_config(&cfg()).unwrap();
        let t = settled_torque(&mut m, 0.0, 0.0);
        assert!(t.abs() < 1e-6, "no regen at standstill: {t}");
        // ...and is strong at speed.
        let t = settled_torque(&mut m, 0.0, 300.0);
        assert!(t < -150.0, "regen at speed: {t}");
    }

    #[test]
    fn battery_integrates_and_clamps() {
        let mut m = Motor::from_config(&cfg()).unwrap();
        let s0 = m.state().soc;
        settled_torque(&mut m, 1.0, 500.0); // drive
        assert!(m.state().soc < s0, "drive discharges");
        let s1 = m.state().soc;
        settled_torque(&mut m, 0.0, 500.0); // regen
        assert!(m.state().soc > s1, "regen charges");
        // Full battery clamps regen torque to zero.
        m.soc = 1.0;
        let t = settled_torque(&mut m, 0.0, 500.0);
        assert!(t.abs() < 1e-6, "regen clamped at 100% SOC: {t}");
    }
}
```

- [ ] **Step 2: Run to verify failure**

Run: `cargo test -p catback-sim motor`
Expected: FAIL to compile — `Motor` undefined.

- [ ] **Step 3: Implement the Motor** (top of `motor.rs`)

```rust
//! The Motor: the electric Power Source (ADR-0014). A torque envelope —
//! constant torque to base speed, constant power beyond — commanded by the
//! accelerator through a brief inverter lag. One-pedal mapping lives here
//! (it is drive-unit firmware, not the driver's foot); the Powertrain
//! solver owns θ/ω integration exactly as it does for the Engine.

use crate::config::MotorConfig;
use std::f64::consts::TAU;

/// Session-start state of charge: high, but with regen headroom.
pub const SOC_START: f64 = 0.80;
/// Battery round-trip efficiency, applied half per direction. A code
/// constant, not config — nobody tunes a sim by battery efficiency.
const ONE_WAY_EFF: f64 = 0.95;
/// Regen tapers linearly to zero below this motor speed (rad/s ≈ 10 km/h
/// through a Model-3-class reduction) so the car settles at rest.
const REGEN_TAPER_W: f64 = 80.0;
/// Drive torque fades to zero over the last 2% of speed before rpm_max.
const CUT_BAND: f64 = 0.02;

#[derive(Clone, Copy, Debug, Default)]
pub struct MotorInputs {
    /// Accelerator travel 0..1 (one-pedal: below zero_point = regen).
    pub pedal: f64,
}

/// Per-frame motor telemetry: gauges, harness asserts, and the EV Voice
/// keys (ADR-0015) all read from here — the turbo_state pattern.
#[derive(Clone, Debug, Default)]
pub struct MotorState {
    pub rpm: f64,
    /// Shaft torque, Nm, signed (negative = regen).
    pub torque_nm: f64,
    /// Mechanical shaft power, kW, signed.
    pub power_kw: f64,
    /// Battery state of charge, 0..1.
    pub soc: f64,
    /// |lagged torque command| / torque_max — the inverter current proxy.
    pub cmd: f64,
    pub torque_max_nm: f64,
    pub power_max_kw: f64,
    pub regen_power_max_kw: f64,
    pub rpm_max: f64,
}

pub struct Motor {
    pub name: String,
    theta: f64,
    omega: f64,
    inertia: f64,
    t_max: f64,
    p_max: f64,
    w_max: f64,
    lag_s: f64,
    zero_point: f64,
    regen_t: f64,
    regen_p: f64,
    batt_capacity_j: f64,
    batt_discharge_w: f64,
    batt_regen_w: f64,
    pub(crate) soc: f64,
    /// Lagged torque command, Nm, signed.
    t_cmd: f64,
    last_torque: f64,
    pub inputs: MotorInputs,
}

impl Motor {
    pub fn from_config(cfg: &MotorConfig) -> Result<Self, String> {
        cfg.validate()?;
        Ok(Self {
            name: cfg.name.clone(),
            theta: 0.0,
            omega: 0.0,
            inertia: cfg.rotor_inertia_kgm2,
            t_max: cfg.torque_max_nm,
            p_max: cfg.power_max_kw * 1000.0,
            w_max: cfg.rpm_max / 60.0 * TAU,
            lag_s: cfg.command_lag_s,
            zero_point: cfg.one_pedal.zero_point,
            regen_t: cfg.regen.torque_max_nm,
            regen_p: cfg.regen.power_max_kw * 1000.0,
            batt_capacity_j: cfg.battery.capacity_kwh * 3.6e6,
            batt_discharge_w: cfg.battery.discharge_kw * 1000.0,
            batt_regen_w: cfg.battery.regen_kw * 1000.0,
            soc: SOC_START,
            t_cmd: 0.0,
            last_torque: 0.0,
            inputs: MotorInputs::default(),
        })
    }

    /// Max drive torque available at ω: torque cap, power cap, battery cap,
    /// fading to zero approaching rpm_max. C0-continuous by construction.
    fn drive_envelope(&self, w: f64) -> f64 {
        let w = w.max(1e-6);
        let cut = ((self.w_max - w) / (CUT_BAND * self.w_max)).clamp(0.0, 1.0);
        self.t_max
            .min(self.p_max / w)
            .min(self.batt_discharge_w / w)
            * cut
    }

    /// Max regen torque at ω: own caps, taper to rest, clamp when full.
    fn regen_envelope(&self, w: f64) -> f64 {
        if self.soc >= 1.0 {
            return 0.0;
        }
        let w = w.max(1e-6);
        let taper = (w / REGEN_TAPER_W).clamp(0.0, 1.0);
        self.regen_t.min(self.regen_p / w).min(self.batt_regen_w / w) * taper
    }

    /// One tick: one-pedal map → envelope-limited command → inverter lag →
    /// battery integration. Returns shaft torque at the ω it was given;
    /// the Powertrain solver integrates (ADR-0007).
    pub fn step_shaft(&mut self, dt: f64) -> f64 {
        let w = self.omega;
        let p = self.inputs.pedal.clamp(0.0, 1.0);
        let z = self.zero_point;
        let frac = if p >= z {
            (p - z) / (1.0 - z)
        } else {
            -((z - p) / z)
        };
        let target = if frac >= 0.0 {
            frac * self.drive_envelope(w)
        } else {
            frac * self.regen_envelope(w)
        };
        self.t_cmd += (target - self.t_cmd) * (dt / self.lag_s).min(1.0);
        let torque = self.t_cmd;

        // Battery: mech power through one-way efficiency each direction.
        let p_mech = torque * w;
        let p_batt = if p_mech >= 0.0 {
            p_mech / ONE_WAY_EFF
        } else {
            p_mech * ONE_WAY_EFF
        };
        self.soc = (self.soc - p_batt * dt / self.batt_capacity_j).clamp(0.0, 1.0);

        self.last_torque = torque;
        torque
    }

    pub fn crank(&self) -> (f64, f64) {
        (self.theta, self.omega)
    }

    pub fn set_crank(&mut self, theta: f64, omega: f64) {
        self.theta = crate::wrap(theta, TAU);
        self.omega = omega;
    }

    pub fn inertia(&self) -> f64 {
        self.inertia
    }

    pub fn rpm(&self) -> f64 {
        self.omega * 60.0 / TAU
    }

    pub fn state(&self) -> MotorState {
        MotorState {
            rpm: self.rpm(),
            torque_nm: self.last_torque,
            power_kw: self.last_torque * self.omega / 1000.0,
            soc: self.soc,
            cmd: (self.t_cmd.abs() / self.t_max).min(1.0),
            torque_max_nm: self.t_max,
            power_max_kw: self.p_max / 1000.0,
            regen_power_max_kw: self.regen_p / 1000.0,
            rpm_max: self.w_max * 60.0 / TAU,
        }
    }

    /// Preserve motion and charge across a hot reload of the config.
    pub fn carry_from(&mut self, old: &Motor) {
        self.theta = old.theta;
        self.omega = old.omega;
        self.t_cmd = old.t_cmd;
        self.soc = old.soc;
        self.inputs = old.inputs;
    }
}
```

Add to `lib.rs`:

```rust
pub mod motor;
pub use motor::{Motor, MotorInputs, MotorState};
```

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-sim motor`
Expected: motor_config (4) + motor unit tests (4) pass.

- [ ] **Step 5: Commit**

```powershell
git add crates/catback-sim/src/motor.rs crates/catback-sim/src/lib.rs
git commit -m "feat: Motor model — envelope, one-pedal map, inverter lag, battery"
```

---

### Task 3: PowerSource enum — the seam refactor (no behavior change)

**Files:**
- Modify: `crates/catback-sim/src/powertrain.rs` (Driveline::step 205-287, Car 292-375, Powertrain 400-496)
- Modify: `crates/catback-sim/src/lib.rs` (export `PowerSource`)
- Modify (mechanical `pt.engine.` sweep): `crates/catback-app/src/sim_thread.rs`, `crates/catback-app/src/driver.rs`, `crates/catback-sim/examples/{bringup,spectrum,drone,blip,mufflerx,spool,pipefr,steady,pull}.rs`

**Interfaces:**
- Consumes: `Engine` (unchanged), `Motor` (Task 2).
- Produces:
  - `pub enum PowerSource { Engine(Engine), Motor(Motor) }` + `From<Engine>` / `From<Motor>`
  - methods: `step_shaft(&mut self, dt) -> (f64, f64)` (torque, tailpipe flow — 0.0 for Motor), `crank()`, `set_crank(theta, omega)`, `inertia()`, `rpm()`, `set_pedal(&mut self, v: f64)` (engine throttle / motor pedal), `name() -> &str`, `as_engine()/as_engine_mut() -> Option<&/&mut Engine>`, `as_motor()/as_motor_mut() -> Option<&/&mut Motor>`, `motor_state() -> Option<MotorState>`
  - `Powertrain.source: PowerSource` (field `engine` is GONE); panicking harness accessors `Powertrain::engine(&self) -> &Engine` / `engine_mut(&mut self) -> &mut Engine` ("engine-only harnesses; panics on a Motor source"); `Powertrain::motor_state() -> Option<MotorState>`
  - `Powertrain::dyno(source: impl Into<PowerSource>)`, `Powertrain::with_car(source: impl Into<PowerSource>, cfg)` — existing call sites compile unchanged
  - `Driveline::step(&mut self, source: &mut PowerSource, omega_axle, dt) -> AxleStep`

- [ ] **Step 1: Capture the ICE baseline**

Run: `cargo run --release -p catback-sim --example pull`
Record the printed 0-60 / 0-100 / quarter numbers in the commit message of Step 5 — they are the regression reference for the whole phase.

- [ ] **Step 2: Implement PowerSource and swap the Powertrain field**

In `powertrain.rs`, add above `Powertrain`:

```rust
use crate::motor::{Motor, MotorState};

/// The torque-producing unit a Rig loads (ADR-0014). Exactly one per
/// session; the solver drives either through the same seam.
pub enum PowerSource {
    Engine(Engine),
    Motor(Motor),
}

impl From<Engine> for PowerSource {
    fn from(e: Engine) -> Self {
        PowerSource::Engine(e)
    }
}

impl From<Motor> for PowerSource {
    fn from(m: Motor) -> Self {
        PowerSource::Motor(m)
    }
}

impl PowerSource {
    /// Advance internal state (gas network / inverter lag) and return
    /// (shaft torque, tailpipe mass flow). Motors have no tailpipe: flow 0.
    pub fn step_shaft(&mut self, dt: f64) -> (f64, f64) {
        match self {
            PowerSource::Engine(e) => e.step_gas(dt),
            PowerSource::Motor(m) => (m.step_shaft(dt), 0.0),
        }
    }

    pub fn crank(&self) -> (f64, f64) {
        match self {
            PowerSource::Engine(e) => e.crank(),
            PowerSource::Motor(m) => m.crank(),
        }
    }

    pub fn set_crank(&mut self, theta: f64, omega: f64) {
        match self {
            PowerSource::Engine(e) => e.set_crank(theta, omega),
            PowerSource::Motor(m) => m.set_crank(theta, omega),
        }
    }

    pub fn inertia(&self) -> f64 {
        match self {
            PowerSource::Engine(e) => e.inertia(),
            PowerSource::Motor(m) => m.inertia(),
        }
    }

    pub fn rpm(&self) -> f64 {
        match self {
            PowerSource::Engine(e) => e.rpm(),
            PowerSource::Motor(m) => m.rpm(),
        }
    }

    /// The accelerator, whatever it commands: engine throttle / motor pedal.
    pub fn set_pedal(&mut self, v: f64) {
        match self {
            PowerSource::Engine(e) => e.inputs.throttle = v,
            PowerSource::Motor(m) => m.inputs.pedal = v,
        }
    }

    pub fn name(&self) -> &str {
        match self {
            PowerSource::Engine(e) => &e.name,
            PowerSource::Motor(m) => &m.name,
        }
    }

    pub fn as_engine(&self) -> Option<&Engine> {
        match self {
            PowerSource::Engine(e) => Some(e),
            _ => None,
        }
    }

    pub fn as_engine_mut(&mut self) -> Option<&mut Engine> {
        match self {
            PowerSource::Engine(e) => Some(e),
            _ => None,
        }
    }

    pub fn as_motor(&self) -> Option<&Motor> {
        match self {
            PowerSource::Motor(m) => Some(m),
            _ => None,
        }
    }

    pub fn as_motor_mut(&mut self) -> Option<&mut Motor> {
        match self {
            PowerSource::Motor(m) => Some(m),
            _ => None,
        }
    }

    pub fn motor_state(&self) -> Option<MotorState> {
        self.as_motor().map(|m| m.state())
    }
}
```

Change `Powertrain`:

```rust
pub struct Powertrain {
    pub source: PowerSource,
    pub rig: Rig,
}

impl Powertrain {
    pub fn dyno(source: impl Into<PowerSource>) -> Self {
        Self {
            source: source.into(),
            rig: Rig::Dyno(Dyno::default()),
        }
    }

    pub fn with_car(source: impl Into<PowerSource>, cfg: &CarConfig) -> Result<Self, String> {
        Ok(Self {
            source: source.into(),
            rig: Rig::Car(Car::from_config(cfg)?),
        })
    }

    /// The mounted Engine, for engine-only harnesses and examples.
    /// Panics on a Motor source — app code uses `as_engine` instead.
    pub fn engine(&self) -> &Engine {
        self.source.as_engine().expect("power source is not an Engine")
    }

    pub fn engine_mut(&mut self) -> &mut Engine {
        self.source
            .as_engine_mut()
            .expect("power source is not an Engine")
    }

    pub fn motor_state(&self) -> Option<MotorState> {
        self.source.motor_state()
    }
    // ... set_dyno / set_dyno_hold / clear_dyno_hold / dyno_nm / car /
    // car_mut keep their existing bodies unchanged.
}
```

In `Powertrain::step` (Dyno arm, lines 424-445) and `Driveline::step` (205-287) and `Car::step` (358-374), replace the engine calls mechanically:

- `self.engine.step_gas(dt)` → `self.source.step_shaft(dt)`
- `self.engine.crank()` / `.inertia()` / `.rpm()` / `.set_crank(..)` → `self.source.` equivalents
- `Driveline::step(&mut self, engine: &mut Engine, ...)` → `(&mut self, source: &mut PowerSource, ...)`; inside: `engine.step_gas(dt)` → `source.step_shaft(dt)`, `engine.crank()` → `source.crank()`, `engine.inertia()` → `source.inertia()`, `engine.set_crank(..)` → `source.set_crank(..)`
- `Car::step(&mut self, engine: &mut Engine, dt)` → `(&mut self, source: &mut PowerSource, dt)`; `Rig::Car(car) => car.step(&mut self.engine, dt)` → `car.step(&mut self.source, dt)`

Export in `lib.rs`:

```rust
pub use powertrain::{
    AxleStep, Car, DriveInputs, DriveView, Driveline, Dyno, DynoHold, GearRequest, PowerSource,
    Powertrain, Rig,
};
```

- [ ] **Step 3: Sweep the call sites**

In every file listed above, textually replace `pt.engine.` → `pt.engine_mut().` when the expression *mutates or calls a `&mut self` method* (`inputs.`, `set_crank`, `afr =`), else `pt.engine().` (reads: `rpm()`, `crank()`, `gauges()`, `view()`, `mic_taps()`, `mic_sample(..)`, `audio_signal()`, `turbo_state()`, `cycle_trace()`, `name`, `inertia()`, `fuel_*`). In `sim_thread.rs` also: `Engine::from_config` block at line 140 — `fresh.carry_from(&pt.engine)` → `fresh.carry_from(pt.engine())`, `pt.engine = fresh` → `pt.source = PowerSource::Engine(fresh)` (import `PowerSource`). In `driver.rs:106,195` `pt.engine.inputs.throttle = ...` → `pt.source.set_pedal(...)`; `pt.engine.rpm()` → `pt.source.rpm()`.

Let the compiler drive: `cargo check --workspace` repeatedly until clean. Do NOT change any logic — this task is a pure re-plumbing.

- [ ] **Step 4: Verify no behavior change**

Run: `cargo test --workspace`
Expected: everything passes.
Run: `cargo run --release -p catback-sim --example pull`
Expected: 0-60 / 0-100 / quarter identical to Step 1's baseline (same tenths).

- [ ] **Step 5: Commit** (include baseline numbers in the body)

```powershell
git add -A
git commit -m "refactor: PowerSource enum at the Powertrain seam (ADR-0014); ICE baseline 0-100 X.XX s, quarter X.XX s"
```

---

### Task 4: EV Driveline — locked clutch, single ratio, one-pedal driving

**Files:**
- Modify: `crates/catback-sim/src/powertrain.rs` (`Driveline::from_config`, `Car`)
- Test: `crates/catback-sim/tests/ev_powertrain.rs` (new)

**Interfaces:**
- Consumes: `PowerSource`, `Motor`, `CarConfig` (motor cars: `clutch: None`, one ratio).
- Produces: `Driveline::from_config` branches on `cfg.motor.is_some()` → locked-single construction; `Car.fixed_gear: bool` (gear requests no-op); EV car drives on pedal alone.

- [ ] **Step 1: Write the failing tests**

```rust
// crates/catback-sim/tests/ev_powertrain.rs
use catback_sim::{CarConfig, GearRequest, Motor, MotorConfig, Powertrain, DT};

const MOTOR: &str = r#"MotorConfig(
    name: "test drive unit", torque_max_nm: 420.0, power_max_kw: 200.0,
    rpm_max: 14000.0, rotor_inertia_kgm2: 0.05,
    regen: ( torque_max_nm: 200.0, power_max_kw: 75.0 ),
    battery: ( capacity_kwh: 60.0, discharge_kw: 250.0, regen_kw: 75.0 ),
    voice: ( gear_stages: [ (teeth_in: 21, teeth_out: 63), (teeth_in: 27, teeth_out: 81) ],
             pole_pairs: 3, carrier_hz: 10000.0 ),
)"#;

const CAR: &str = r#"CarConfig(
    name: "test EV", motor: "unused-by-test.ron",
    mass_kg: 1750.0, wheel_radius_m: 0.334, drag_cda_m2: 0.51,
    rolling_coeff: 0.010, brake_force_n: 16000.0,
    gearbox: ( ratios: [9.0], final_drive: 1.0, input_inertia_kgm2: 0.01 ),
    driveline: ( stiffness_nm_per_rad: 40000.0, damping_nms_per_rad: 300.0 ),
)"#;

fn ev() -> Powertrain {
    let m = Motor::from_config(&MotorConfig::from_ron_str(MOTOR).unwrap()).unwrap();
    Powertrain::with_car(m, &CarConfig::from_ron_str(CAR).unwrap()).unwrap()
}

fn drive(pt: &mut Powertrain, pedal: f64, secs: f64) {
    pt.source.set_pedal(pedal);
    for _ in 0..(secs / DT) as usize {
        pt.step(DT);
    }
}

#[test]
fn ev_car_accelerates_on_pedal_alone() {
    let mut pt = ev();
    drive(&mut pt, 1.0, 3.0);
    let v = pt.car().unwrap().view().speed_kmh;
    assert!(v > 60.0, "3 s of full pedal from rest: {v:.1} km/h");
}

#[test]
fn one_pedal_regen_stops_the_car() {
    let mut pt = ev();
    drive(&mut pt, 1.0, 4.0);
    let soc_before = pt.motor_state().unwrap().soc;
    drive(&mut pt, 0.0, 25.0); // lift; no brake
    let v = pt.car().unwrap().view().speed_kmh;
    assert!(v < 3.0, "regen alone must bring it to rest: {v:.1} km/h");
    assert!(
        pt.motor_state().unwrap().soc > soc_before,
        "regen must charge the battery"
    );
    // ...and it stays at rest (taper reaches zero — no creep, no hunting).
    drive(&mut pt, 0.0, 2.0);
    assert!(pt.car().unwrap().view().speed_kmh.abs() < 1.0);
}

#[test]
fn gear_requests_are_inert_in_an_ev() {
    let mut pt = ev();
    pt.car_mut().unwrap().request_gear(GearRequest::Neutral);
    drive(&mut pt, 1.0, 2.0);
    assert!(
        pt.car().unwrap().view().speed_kmh > 30.0,
        "Neutral must not disengage a fixed-gear EV"
    );
}

#[test]
fn dyno_hold_works_on_a_motor() {
    let m = Motor::from_config(&MotorConfig::from_ron_str(MOTOR).unwrap()).unwrap();
    let mut pt = Powertrain::dyno(m);
    pt.set_dyno_hold(5000.0, 2000.0);
    pt.source.set_pedal(0.6);
    for _ in 0..(6.0 / DT) as usize {
        pt.step(DT);
    }
    let rpm = pt.source.rpm();
    assert!((rpm - 5000.0).abs() < 100.0, "hold pins rpm: {rpm:.0}");
    assert!(pt.dyno_nm() > 50.0, "brake absorbs the motor's torque");
}
```

- [ ] **Step 2: Run to verify failure**

Run: `cargo test -p catback-sim --test ev_powertrain`
Expected: FAIL — `with_car` on a motor errors ("engine car needs a clutch section") or gear/Neutral test fails.

- [ ] **Step 3: Implement the EV driveline path**

In `Driveline::from_config`, branch at the top:

```rust
pub fn from_config(cfg: &CarConfig) -> Result<Self, String> {
    if cfg.motor.is_some() {
        return Self::locked_single(cfg);
    }
    // ... existing body, with the Task-1 clutch unwrap.
}

/// EV driveline: one fixed reduction, clutch permanently locked (ADR-0014).
/// Compliance (ADR-0008) still applies — the launch shudder is real.
fn locked_single(cfg: &CarConfig) -> Result<Self, String> {
    if cfg.gearbox.ratios.len() != 1 {
        return Err(format!(
            "{}: motor cars need exactly one gearbox ratio (got {})",
            cfg.name,
            cfg.gearbox.ratios.len()
        ));
    }
    for (what, v) in [
        ("gear ratio", cfg.gearbox.ratios[0]),
        ("final_drive", cfg.gearbox.final_drive),
        ("input_inertia_kgm2", cfg.gearbox.input_inertia_kgm2),
        ("driveline stiffness", cfg.driveline.stiffness_nm_per_rad),
    ] {
        if v <= 0.0 {
            return Err(format!("{}: {what} must be positive", cfg.name));
        }
    }
    Ok(Self {
        ratios: cfg.gearbox.ratios.clone(),
        final_drive: cfg.gearbox.final_drive,
        input_inertia: cfg.gearbox.input_inertia_kgm2,
        // Locked forever: capacity no real torque reaches, pedal at 1.
        clutch_capacity: 1e9,
        engage_gate: 0.25,
        k_drive: cfg.driveline.stiffness_nm_per_rad,
        c_drive: cfg.driveline.damping_nms_per_rad,
        clutch: 1.0,
        gear: Some(0),
        omega_shaft: 0.0,
        twist: 0.0,
        locked: true,
        pending: None,
        slipping_vis: false,
    })
}
```

In `Car`: add field `fixed_gear: bool`, set `fixed_gear: cfg.motor.is_some()` in `from_config`; guard the request:

```rust
pub fn request_gear(&mut self, req: GearRequest) {
    if self.fixed_gear {
        return; // an EV has no shifter (ADR-0014)
    }
    self.driveline.request_gear(req);
}
```

In `Car::step`, keep `self.driveline.clutch = self.inputs.clutch.clamp(0.0, 1.0)` from overriding the lock — guard it:

```rust
if !self.fixed_gear {
    self.driveline.clutch = self.inputs.clutch.clamp(0.0, 1.0);
}
```

Also guard `Driveline::reset` clearing the EV's gear: in `Car::reset`, after `self.driveline.reset()`, restore the lock for fixed-gear cars:

```rust
pub fn reset(&mut self) {
    self.v = 0.0;
    self.distance = 0.0;
    self.driveline.reset();
    if self.fixed_gear {
        self.driveline.clutch = 1.0;
        self.driveline.gear = Some(0);
        self.driveline.locked = true;
    }
}
```

(`Driveline` fields are private to the module — `Car` lives in the same file, this compiles as-is.)

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-sim`
Expected: all pass, including the 4 new EV tests.
Sanity-read the one-pedal test's behavior: if the stop oscillates (spring + regen zero-crossing clunk — spec Risk 1), add a command deadband in `Motor::step_shaft`: `if target.abs() < 2.0 { target = 0.0 }` (Nm) and note it in the commit.

- [ ] **Step 5: Commit**

```powershell
git add crates/catback-sim/src/powertrain.rs crates/catback-sim/tests/ev_powertrain.rs
git commit -m "feat: EV driveline — locked single reduction, one-pedal regen driving"
```

---

### Task 5: MotorChain — the EV Voice (catback-audio)

**Files:**
- Modify: `crates/catback-audio/src/lib.rs` (append after `ExhaustChain` impl, ~line 393)
- Test: extend the existing `#[cfg(test)] mod tests` in the same file

**Interfaces:**
- Consumes: `Convolver` (existing).
- Produces:
  - `pub struct MotorKeys { pub rotor_hz: f32, pub torque: f32 /* signed, /t_max */, pub cmd: f32 /* 0..1 */ }` (`Clone + Copy + Default`)
  - `pub struct MotorChainParams { pub mesh_orders: Vec<f32>, pub mag_orders: [f32; 2], pub pole_pairs: f32, pub carrier_hz: f32, pub levels: MotorLevels }`
  - `pub struct MotorLevels { pub volume: f32, pub convolution: f32, pub gear: f32, pub magnetic: f32, pub inverter: f32 }` (`Clone + Copy`)
  - `MotorChain::new(sim_rate: u32, params: MotorChainParams, ir: Option<&[f32]>) -> MotorChain`; `MotorChain.keys: MotorKeys` (set per sample); `process(&mut self) -> f32` (no input signal — the keys ARE the source); `set_levels(&mut self, MotorLevels)`
  - The app computes `mesh_orders` from config: stage 1 order = `teeth_in[0]`; stage 2 order = `teeth_in[1] × teeth_in[0]/teeth_out[0]`; etc. `mag_orders = [2·pole_pairs, 4·pole_pairs]`.

- [ ] **Step 1: Write the failing tests** (append to the tests module)

```rust
fn motor_params() -> MotorChainParams {
    MotorChainParams {
        mesh_orders: vec![21.0, 27.0 * 21.0 / 63.0],
        mag_orders: [6.0, 12.0],
        pole_pairs: 3.0,
        carrier_hz: 10_000.0,
        levels: MotorLevels {
            volume: 1.0,
            convolution: 0.0,
            gear: 1.0,
            magnetic: 1.0,
            inverter: 1.0,
        },
    }
}

fn drive_motor(chain: &mut MotorChain, keys: MotorKeys, n: usize) -> Vec<f32> {
    chain.keys = keys;
    (0..n).map(|_| chain.process()).collect()
}

#[test]
fn ev_voice_is_exactly_silent_at_zero_keys() {
    let mut c = MotorChain::new(48_000, motor_params(), None);
    let y = drive_motor(&mut c, MotorKeys::default(), 4800);
    assert!(y.iter().all(|&s| s == 0.0), "zero keys must be digital silence");
}

#[test]
fn mesh_line_tracks_speed_and_torque() {
    // 100 rotor Hz × order 21 = 2100 Hz mesh line under load.
    let keys = MotorKeys { rotor_hz: 100.0, torque: 0.8, cmd: 0.8 };
    let mut c = MotorChain::new(48_000, motor_params(), None);
    let y = drive_motor(&mut c, keys, 9600);
    let on = goertzel(&y, 2100.0, 48_000.0);
    let off = goertzel(&y, 2700.0, 48_000.0); // no partial lives here
    assert!(on > 10.0 * off, "mesh line at 2100 Hz: {on:.2e} vs {off:.2e}");

    // Regen (negative torque) sings the same line — |torque| keys the gain.
    let regen = MotorKeys { rotor_hz: 100.0, torque: -0.8, cmd: 0.8 };
    let mut c2 = MotorChain::new(48_000, motor_params(), None);
    let y2 = drive_motor(&mut c2, regen, 9600);
    assert!(goertzel(&y2, 2100.0, 48_000.0) > 10.0 * off, "regen voice");
}

#[test]
fn partials_above_nyquist_guard_are_culled() {
    // 1000 rotor Hz × 21 = 21 kHz > 18 kHz cull → the line must NOT fold
    // back; check no energy stands at the alias image (48k − 21k = 27k is
    // above Nyquist; the folded image would land at 48000−21000=27000 →
    // 21000 aliases to 27000−24000... simply assert total output stays low
    // with only the mesh layer active).
    let mut p = motor_params();
    p.levels.magnetic = 0.0;
    p.levels.inverter = 0.0;
    p.mesh_orders = vec![21.0];
    let keys = MotorKeys { rotor_hz: 1000.0, torque: 1.0, cmd: 0.0 };
    let mut c = MotorChain::new(48_000, p, None);
    let y = drive_motor(&mut c, keys, 9600);
    let rms = (y.iter().map(|s| s * s).sum::<f32>() / y.len() as f32).sqrt();
    assert!(rms < 1e-4, "culled partial must not sound: rms {rms:.2e}");
}
```

- [ ] **Step 2: Run to verify failure**

Run: `cargo test -p catback-audio`
Expected: FAIL to compile — `MotorChain` undefined.

- [ ] **Step 3: Implement the MotorChain**

```rust
/// Per-sample physical motor state driving the EV Voice (ADR-0015).
/// Zero keys = digital silence — an EV at rest is quiet.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorKeys {
    /// Rotor mechanical rotation, Hz (rpm / 60).
    pub rotor_hz: f32,
    /// Shaft torque / torque_max, signed (−1..1). |torque| keys gear and
    /// magnetic gain, so regen sings the same voice descending.
    pub torque: f32,
    /// |torque command| / torque_max, 0..1 — the inverter current proxy.
    pub cmd: f32,
}

/// Live-tweakable EV Voice levels (cockpit knobs + config trims).
#[derive(Clone, Copy, Debug)]
pub struct MotorLevels {
    pub volume: f32,
    pub convolution: f32,
    pub gear: f32,
    pub magnetic: f32,
    pub inverter: f32,
}

/// Static voice layout, derived from MotorVoiceConfig by the app:
/// mesh_orders[i] = mesh cycles per rotor revolution for stage i,
/// mag_orders = [2p, 4p] (dominant magnetic-force harmonics).
#[derive(Clone, Debug)]
pub struct MotorChainParams {
    pub mesh_orders: Vec<f32>,
    pub mag_orders: [f32; 2],
    pub pole_pairs: f32,
    pub carrier_hz: f32,
    pub levels: MotorLevels,
}

/// EV Voice partial ceiling — everything at or above is culled, so high
/// rotor speeds never alias through the resampler.
const EV_F_MAX: f32 = 18_000.0;
/// Taste constants (starting points; Allen's ear is the instrument):
const EV_GEAR_GAIN: f32 = 0.030;
const EV_GEAR_H2: f32 = 0.4;
const EV_MAG_GAIN: f32 = 0.012;
const EV_INV_GAIN: f32 = 0.006;
const EV_INV_SIDEBAND: f32 = 0.5;

/// The EV Voice (ADR-0015): additive partials, every frequency and gain a
/// function of the keys. Reuses the exhaust chain's tail — optional room IR,
/// AGC leveler, volume/tanh, output LP — so an EV is "recorded" in the same
/// space as an engine.
pub struct MotorChain {
    params: MotorChainParams,
    dt: f32,
    /// mesh (2 per stage) + magnetic (2) + carrier (3) oscillator phases.
    phases: Vec<f32>,
    conv: Option<Convolver>,
    lev_peak: f32,
    lev_gain: f32,
    out_lp: f32,
    out_lp2: f32,
    pub keys: MotorKeys,
}

impl MotorChain {
    pub fn new(sim_rate: u32, params: MotorChainParams, ir: Option<&[f32]>) -> Self {
        let n = params.mesh_orders.len() * 2 + 2 + 3;
        Self {
            params,
            dt: 1.0 / sim_rate as f32,
            phases: vec![0.0; n],
            conv: ir.and_then(|ir| Convolver::new(ir, CONV_BLOCK)),
            lev_peak: 0.0,
            lev_gain: 1.0,
            out_lp: 0.0,
            out_lp2: 0.0,
            keys: MotorKeys::default(),
        }
    }

    pub fn set_levels(&mut self, levels: MotorLevels) {
        self.params.levels = levels;
    }

    /// Advance one oscillator and return its contribution, or 0 if culled.
    fn osc(phase: &mut f32, f: f32, dt: f32) -> f32 {
        if f <= 20.0 || f >= EV_F_MAX {
            return 0.0;
        }
        *phase = (*phase + f * dt).fract();
        (std::f32::consts::TAU * *phase).sin()
    }

    pub fn process(&mut self) -> f32 {
        let k = self.keys;
        let lv = self.params.levels;
        let load = k.torque.abs().min(1.0);
        let mut y = 0.0f32;
        let mut i = 0;

        // Gear whine: fundamental + 2nd harmonic per mesh, gain ∝ torque.
        for &ord in &self.params.mesh_orders {
            for (mult, lvl) in [(1.0, 1.0), (2.0, EV_GEAR_H2)] {
                let f = k.rotor_hz * ord * mult;
                y += Self::osc(&mut self.phases[i], f, self.dt)
                    * lvl
                    * lv.gear
                    * load
                    * EV_GEAR_GAIN;
                i += 1;
            }
        }
        // Magnetic whine: dominant force harmonics, grows with speed & load.
        let spd = (k.rotor_hz / 250.0).min(1.0);
        for &ord in &self.params.mag_orders {
            let f = k.rotor_hz * ord;
            y += Self::osc(&mut self.phases[i], f, self.dt)
                * lv.magnetic
                * (0.25 + 0.75 * load)
                * spd
                * EV_MAG_GAIN;
            i += 1;
        }
        // Inverter: carrier + sidebands spreading at ±2·f_elec, gain ∝ cmd.
        let fe = self.params.pole_pairs * k.rotor_hz;
        for (df, lvl) in [(0.0, 1.0), (2.0 * fe, EV_INV_SIDEBAND), (-2.0 * fe, EV_INV_SIDEBAND)] {
            let f = self.params.carrier_hz + df;
            y += Self::osc(&mut self.phases[i], f, self.dt) * lvl * lv.inverter * k.cmd * EV_INV_GAIN;
            i += 1;
        }

        if let Some(conv) = &mut self.conv {
            let wet = conv.process(y);
            let mix = lv.convolution.clamp(0.0, 1.0);
            y = y * (1.0 - mix) + wet * mix;
        }
        // Same leveler/limiter/LP tail as the exhaust chain — but bypassed
        // in true silence so zero keys stay digitally zero.
        if y == 0.0 && self.lev_peak < 1e-9 {
            return 0.0;
        }
        self.lev_peak *= LEVELER_PEAK_DECAY;
        if y.abs() > self.lev_peak {
            self.lev_peak = y.abs();
        }
        let target =
            (LEVELER_TARGET / self.lev_peak.max(1e-9)).clamp(LEVELER_MIN_GAIN, LEVELER_MAX_GAIN);
        self.lev_gain = 0.9 * self.lev_gain + 0.1 * target;
        y *= self.lev_gain;
        y = (y * MASTER * lv.volume).tanh();
        self.out_lp += (y - self.out_lp) * A_OUT;
        self.out_lp2 += (self.out_lp - self.out_lp2) * A_OUT;
        self.out_lp2
    }
}
```

Note on the silence test: the `y == 0.0 && lev_peak < 1e-9` early-out is what makes zero keys *exactly* zero (the leveler would otherwise amplify denormals). If the test still sees residue from `out_lp` state after nonzero use, that's fine — the test starts from a fresh chain.

- [ ] **Step 4: Run tests**

Run: `cargo test -p catback-audio`
Expected: existing 3 + new 3 pass.

- [ ] **Step 5: Commit**

```powershell
git add crates/catback-audio/src/lib.rs
git commit -m "feat: MotorChain — state-keyed additive EV Voice (ADR-0015)"
```

---

### Task 6: Showcase configs + pull.rs EV scenario

**Files:**
- Create: `motors/ev_sedan.ron`, `cars/ev_sedan.ron`
- Modify: `crates/catback-sim/examples/pull.rs`

**Interfaces:**
- Consumes: everything above.
- Produces: the badge-free showcase; `pull.rs` runs the EV scenario when `car_cfg.power_ref()` is `Motor`, asserts archetype bands + regen stop + SOC rise, writes `pull_ev.wav` through MotorChain; ICE path untouched.

- [ ] **Step 1: Write the configs**

`motors/ev_sedan.ron`:

```ron
// EV Sedan drive unit — Model-3-CLASS archetype, deliberately badge-free
// (post-S54 doctrine). Voice tooth counts multiply out to 9.0, matching
// the car's reduction: mesh 1 sings at rotor × 21 (3.5 kHz at 10 krpm).
MotorConfig(
    name: "EV Sedan Drive Unit",
    torque_max_nm: 420.0,
    power_max_kw: 200.0,
    rpm_max: 14000.0,
    rotor_inertia_kgm2: 0.05,
    command_lag_s: 0.008,
    regen: ( torque_max_nm: 200.0, power_max_kw: 75.0 ),
    one_pedal: ( zero_point: 0.18 ),
    battery: ( capacity_kwh: 60.0, discharge_kw: 250.0, regen_kw: 75.0 ),
    voice: (
        gear_stages: [ ( teeth_in: 21, teeth_out: 63 ), ( teeth_in: 27, teeth_out: 81 ) ],
        pole_pairs: 3,
        carrier_hz: 10000.0,
        gear_level: 1.0,
        magnetic_level: 0.6,
        inverter_level: 0.4,
    ),
    audio: ( impulse_response: None, convolution: 0.4, volume: 1.0 ),
)
```

`cars/ev_sedan.ron`:

```ron
// EV Sedan — the Showcase EV (archetype bands, not published figures).
// Model-3-class: ~1750 kg, 9:1 single reduction, low drag. No clutch
// section: motor cars run a permanently locked driveline (ADR-0014).
CarConfig(
    name: "EV Sedan",
    motor: "motors/ev_sedan.ron",

    mass_kg: 1750.0,
    wheel_radius_m: 0.334,  // 235/45 R18, loaded
    drag_cda_m2: 0.51,      // Cd ~0.23 × A ~2.22 m²
    rolling_coeff: 0.010,
    brake_force_n: 16000.0,

    gearbox: (
        ratios: [9.0],
        final_drive: 1.0,
        input_inertia_kgm2: 0.01,
    ),
    driveline: (
        stiffness_nm_per_rad: 40000.0,
        damping_nms_per_rad: 300.0,
    ),
)
```

- [ ] **Step 2: Add the EV scenario to pull.rs**

At the top of `main`, after loading `car_cfg`, branch on the power ref (replacing the Task-1 panic stub):

```rust
use catback_sim::config::PowerRef;
use catback_sim::{Motor, MotorConfig};

let engine_ref = match car_cfg.power_ref().unwrap_or_else(|e| panic!("{e}")) {
    PowerRef::Engine(e) => e.to_string(),
    PowerRef::Motor(m) => {
        let motor_path = resolve_ref(&root, m);
        let motor_cfg = MotorConfig::load(&motor_path)
            .unwrap_or_else(|e| panic!("{}: {e}", motor_path.display()));
        return ev_pull(&car_cfg, &motor_cfg);
    }
};
```

with a small path helper (extract the existing inline logic), and replace the
old `engine_path` computation at pull.rs:37-41 with it:

```rust
fn resolve_ref(root: &Path, r: &str) -> PathBuf {
    if Path::new(r).is_file() {
        PathBuf::from(r)
    } else {
        root.join(r)
    }
}

// where lines 37-41 stood:
let engine_path = resolve_ref(&root, &engine_ref);
```

and the scenario:

```rust
fn ev_pull(car_cfg: &CarConfig, motor_cfg: &MotorConfig) {
    use catback_audio::{MotorChain, MotorChainParams, MotorKeys, MotorLevels};
    println!("=== EV PULL: {} // {} ===", car_cfg.name, motor_cfg.name);

    // Voice/reduction coherence (spec): warn, don't fail.
    let mech = car_cfg.gearbox.ratios[0] * car_cfg.gearbox.final_drive;
    if (motor_cfg.reduction() - mech).abs() / mech > 0.02 {
        println!(
            "  WARNING: voice tooth product {:.2} vs gearbox reduction {mech:.2} — whine pitch will disagree with road speed",
            motor_cfg.reduction()
        );
    }

    let motor = Motor::from_config(motor_cfg).expect("build motor");
    let mut pt = Powertrain::with_car(motor, car_cfg).expect("build car");

    // Chain params from the voice config (same derivation as the app).
    let v = &motor_cfg.voice;
    let mut mesh_orders = Vec::new();
    let mut shaft_per_rotor = 1.0f32;
    for s in &v.gear_stages {
        mesh_orders.push(shaft_per_rotor * s.teeth_in as f32);
        shaft_per_rotor *= s.teeth_in as f32 / s.teeth_out as f32;
    }
    let p = v.pole_pairs as f32;
    let mut chain = MotorChain::new(
        SIM_RATE,
        MotorChainParams {
            mesh_orders,
            mag_orders: [2.0 * p, 4.0 * p],
            pole_pairs: p,
            carrier_hz: v.carrier_hz as f32,
            levels: MotorLevels {
                volume: motor_cfg.audio.volume as f32,
                convolution: motor_cfg.audio.convolution as f32,
                gear: v.gear_level as f32,
                magnetic: v.magnetic_level as f32,
                inverter: v.inverter_level as f32,
            },
        },
        None,
    );
    let mut wav: Vec<f32> = Vec::new();
    let mut tick = |pt: &mut Powertrain, wav: &mut Vec<f32>, chain: &mut MotorChain| {
        pt.step(DT);
        let m = pt.motor_state().unwrap();
        chain.keys = MotorKeys {
            rotor_hz: (m.rpm / 60.0) as f32,
            torque: (m.torque_nm / m.torque_max_nm) as f32,
            cmd: m.cmd as f32,
        };
        wav.push(chain.process());
    };

    // Launch: pedal to the floor from rest. No clutch, no shifts.
    let wall = std::time::Instant::now();
    let (mut t, mut t_100, mut t_quarter, mut trap_kmh) = (0.0f64, f64::NAN, f64::NAN, 0.0);
    pt.source.set_pedal(1.0);
    while t < 30.0 {
        tick(&mut pt, &mut wav, &mut chain);
        t += DT;
        let view = pt.car().unwrap().view();
        if t_100.is_nan() && view.speed_kmh / 3.6 >= KMH100 {
            t_100 = t;
        }
        if t_quarter.is_nan() && view.distance_m >= QUARTER_M {
            t_quarter = t;
            trap_kmh = view.speed_kmh;
            break;
        }
    }
    let peak_rpm = pt.motor_state().unwrap().rpm;

    // Lift: one-pedal regen to rest — no brake.
    let soc_lift = pt.motor_state().unwrap().soc;
    pt.source.set_pedal(0.0);
    let mut t_stop = f64::NAN;
    let t0 = t;
    while t - t0 < 30.0 {
        tick(&mut pt, &mut wav, &mut chain);
        t += DT;
        if t_stop.is_nan() && pt.car().unwrap().view().speed_kmh < 3.0 {
            t_stop = t - t0;
            break;
        }
    }
    let soc_rest = pt.motor_state().unwrap().soc;
    let rt = wall.elapsed().as_secs_f64() / t;

    println!("\n--- EV pull results ---");
    println!("  0-100 kmh: {t_100:6.2} s   (EV-sedan archetype)");
    println!("  1/4 mile : {t_quarter:6.2} s @ {trap_kmh:5.1} km/h");
    println!("  peak motor rpm: {peak_rpm:.0}");
    println!("  lift at {:.0} km/h -> rest in {t_stop:.1} s on regen alone", trap_kmh);
    println!("  SOC: {:.1}% at lift -> {:.1}% at rest", soc_lift * 100.0, soc_rest * 100.0);
    println!("  compute RT/DT = {rt:.2}");
    write_wav_mono16(Path::new("pull_ev.wav"), &wav, SIM_RATE);
    println!("  wrote pull_ev.wav ({:.1}s)", wav.len() as f64 * DT);

    // Archetype bands — STARTING values; pin to the first measured run.
    assert!((4.5..=7.5).contains(&t_100), "0-100 {t_100:.2} s outside EV-sedan band");
    assert!((13.0..=15.5).contains(&t_quarter), "quarter {t_quarter:.2} s outside band");
    assert!(!t_stop.is_nan(), "regen alone must bring the car to rest");
    assert!(soc_rest > soc_lift, "regen must charge the battery");
    println!("  archetype bands: PASS");
}
```

Update the harness doc-comment usage line: `[-- cars/e46_m3.ron | cars/commuter.ron | cars/ev_sedan.ron]`.

- [ ] **Step 3: Run, measure, pin the bands**

Run: `cargo run --release -p catback-sim --example pull -- cars/ev_sedan.ron`
Expected: completes; note the measured 0-100 / quarter / stop time. **Pin**: tighten the asserted bands to measured ±15% (e.g. measured 5.8 s → band 5.0–6.7) and re-run to green. If 0-100 lands outside 4.5–7.5 entirely, the car/motor numbers are wrong — check reduction, mass, envelope before touching bands.
Listen: `pull_ev.wav` — rising whine under power, falling whine on lift, silence at rest. (Taste-tuning happens in Task 9 — here only confirm the *kind* of sound.)
Run: `cargo run --release -p catback-sim --example pull`
Expected: E46 numbers still match the Task 3 baseline.

- [ ] **Step 4: Commit**

```powershell
git add motors/ev_sedan.ron cars/ev_sedan.ron crates/catback-sim/examples/pull.rs
git commit -m "feat: EV Sedan showcase + pull.rs EV scenario (bands pinned to first run)"
```

---

### Task 7: App integration — sim thread, driver, loading, hot reload

**Files:**
- Modify: `crates/catback-app/src/sim_thread.rs` (Command enum 19-46, UiSnapshot 48-67, loop 96-233)
- Modify: `crates/catback-app/src/driver.rs` (`apply`, 105-200)
- Modify: `crates/catback-app/src/main.rs` (load/reload/build-chain paths)

**Interfaces:**
- Consumes: `PowerSource`, `Motor`, `MotorConfig`, `MotorChain`, `MotorKeys`, `MotorLevels`, `MotorChainParams`.
- Produces:
  - `pub enum Chain { Exhaust(ExhaustChain), Motor(MotorChain) }` (sim_thread)
  - `pub enum SourceCfg { Engine(Box<EngineConfig>), Motor(Box<MotorConfig>) }` (sim_thread)
  - Commands: `LoadEngine` → renamed `LoadSource(SourceCfg, Box<Chain>)`; `LoadCar(Box<CarConfig>, SourceCfg, Box<Chain>)`; new `MotorAudio(MotorLevels)`
  - `UiSnapshot.motor: Option<MotorState>`
  - `main.rs`: `LoadedConfig::Motor(Box<MotorConfig>)` parse fallback; `build_motor_chain(cfg, path) -> (MotorChain, String)`; `motor_chain_params(cfg) -> MotorChainParams` (the mesh/mag-order derivation — same math as pull.rs); motors dir watched for hot reload; reduction-coherence warning in status on car+motor load.

- [ ] **Step 1: sim_thread — Chain enum, commands, loop**

```rust
use catback_audio::{
    AudioParams, ExhaustChain, MotorChain, MotorKeys, MotorLevels, Resampler,
};
use catback_sim::{Motor, MotorConfig, MotorState, PowerSource, /* existing */};

/// The presentation chain for whichever Power Source is mounted.
pub enum Chain {
    Exhaust(ExhaustChain),
    Motor(MotorChain),
}

pub enum SourceCfg {
    Engine(Box<EngineConfig>),
    Motor(Box<MotorConfig>),
}
```

`spawn`'s signature changes with it: `pub fn spawn(mut pt: Powertrain, mut chain: Chain, ...)` — main.rs wraps the initial chain in the right variant (`Chain::Exhaust(..)` / `Chain::Motor(..)`).

Command changes: replace `Audio(AudioParams)`'s sibling set with

```rust
    /// Live audio-chain knob change from the cockpit (engine chains).
    Audio(AudioParams),
    /// Live EV Voice level change (motor chains).
    MotorAudio(MotorLevels),
    /// New power source plus its ready-built presentation chain.
    LoadSource(SourceCfg, Box<Chain>),
    /// New car (with its power source and chain); drive state carries over.
    LoadCar(Box<CarConfig>, SourceCfg, Box<Chain>),
```

UiSnapshot: add `pub motor: Option<MotorState>,`.

Command handling replacements inside the loop:

```rust
Command::Ignition(b) => {
    if let Some(e) = pt.source.as_engine_mut() {
        e.inputs.ignition = b;
    }
}
Command::Starter(b) => {
    if let Some(e) = pt.source.as_engine_mut() {
        e.inputs.starter = b;
    }
}
Command::Audio(p) => {
    if let Chain::Exhaust(ch) = &mut chain {
        ch.set_params(p);
    }
}
Command::MotorAudio(lv) => {
    if let Chain::Motor(ch) = &mut chain {
        ch.set_levels(lv);
    }
}
Command::MicCycle(delta) => {
    if !mic_taps.is_empty() {
        let n = mic_taps.len() as i32;
        mic_idx = ((mic_idx as i32 + delta).rem_euclid(n)) as usize;
        status = format!("mic: {}", mic_taps[mic_idx].1);
    }
}
Command::LoadSource(src, new_chain) => match build_source(src, &pt.source) {
    Ok(fresh) => {
        pt.source = fresh;
        chain = *new_chain;
        refresh_mics(&pt, &mut mic_taps, &mut mic_idx);
        status = format!("hot-reloaded: {}", pt.source.name());
    }
    Err(e) => status = format!("CONFIG ERROR: {e}"),
},
Command::LoadCar(car_cfg, src, new_chain) => {
    match (build_source(src, &pt.source), Car::from_config(&car_cfg)) {
        (Ok(fresh), Ok(mut car)) => {
            if let Some(old) = pt.car().or(parked_car.as_ref()) {
                car.carry_from(old);
            }
            parked_car = None;
            pt.source = fresh;
            pt.rig = Rig::Car(car);
            chain = *new_chain;
            refresh_mics(&pt, &mut mic_taps, &mut mic_idx);
            status = format!("hot-reloaded car: {}", car_cfg.name);
        }
        (Err(e), _) | (_, Err(e)) => status = format!("CONFIG ERROR: {e}"),
    }
}
```

with two helpers (bottom of sim_thread.rs):

```rust
/// Build a fresh source from config, carrying state from a same-kind old
/// source (engine→engine keeps crank + heat; motor→motor keeps ω + SOC;
/// a kind swap starts fresh).
fn build_source(src: SourceCfg, old: &PowerSource) -> Result<PowerSource, String> {
    match src {
        SourceCfg::Engine(cfg) => {
            let mut fresh = Engine::from_config(&cfg)?;
            if let Some(e) = old.as_engine() {
                fresh.carry_from(e);
            }
            Ok(PowerSource::Engine(fresh))
        }
        SourceCfg::Motor(cfg) => {
            let mut fresh = Motor::from_config(&cfg)?;
            if let Some(m) = old.as_motor() {
                fresh.carry_from(m);
            }
            Ok(PowerSource::Motor(fresh))
        }
    }
}

fn refresh_mics(
    pt: &Powertrain,
    mic_taps: &mut Vec<(catback_sim::MicTap, String)>,
    mic_idx: &mut usize,
) {
    *mic_taps = pt.source.as_engine().map(|e| e.mic_taps()).unwrap_or_default();
    *mic_idx = (*mic_idx).min(mic_taps.len().saturating_sub(1));
}
```

Initialization: `let mut mic_taps = pt.source.as_engine().map(|e| e.mic_taps()).unwrap_or_default();` and the sample loop becomes:

```rust
let mic = mic_taps.get(mic_idx).map(|t| t.0);
in_buf.clear();
for _ in 0..n_in {
    let flow = pt.step(DT);
    let s = match &mut chain {
        Chain::Exhaust(ch) => {
            if let Some(ts) = pt.source.as_engine().and_then(|e| e.turbo_state()) {
                let vent_key =
                    if ts.recirc { 0.15 } else { 1.0 } * (ts.vent_kgs + ts.surge_kgs);
                ch.turbo = catback_audio::TurboKeys {
                    shaft_hz: (ts.shaft_rpm / 60.0) as f32,
                    load: ts.load as f32,
                    vent: vent_key as f32,
                };
            }
            let sig = match (pt.source.as_engine(), mic) {
                (Some(e), Some(m)) => e.mic_sample(m, flow) as f32,
                _ => 0.0,
            };
            ch.process(sig)
        }
        Chain::Motor(ch) => {
            if let Some(m) = pt.motor_state() {
                ch.keys = MotorKeys {
                    rotor_hz: (m.rpm / 60.0) as f32,
                    torque: (m.torque_nm / m.torque_max_nm) as f32,
                    cmd: m.cmd as f32,
                };
            }
            ch.process()
        }
    };
    in_buf.push(s);
}
```

Snapshot block: engine fields when an engine is mounted, synthesized minimal gauges for a motor (the cluster reads `snap.motor` for the rest):

```rust
snap.motor = pt.motor_state();
match pt.source.as_engine() {
    Some(e) => {
        snap.gauges = e.gauges();
        snap.view = e.view();
        snap.trace = e.cycle_trace();
        snap.mic_label = mic_taps.get(mic_idx).map(|t| t.1.clone()).unwrap_or_default();
    }
    None => {
        let m = snap.motor.clone().unwrap_or_default();
        snap.gauges = Gauges {
            rpm: m.rpm,
            torque_nm: m.torque_nm,
            throttle: driver.intent.throttle,
            ignition: true, // a mounted Motor is READY; also gates dyno-curve recording
            rev_limit_rpm: m.rpm_max,
            ..Default::default()
        };
        snap.view = Default::default();
        snap.trace = Default::default();
        snap.mic_label = String::new();
    }
}
snap.engine_name = pt.source.name().to_string();
// ...rest unchanged.
```

- [ ] **Step 2: driver.rs — the motor branch of apply()**

At the top of `apply` (replacing line 106's blanket throttle write):

```rust
pub fn apply(&mut self, pt: &mut Powertrain, dt: f64) {
    // One-pedal EVs: the accelerator goes straight through (the map lives
    // in the Motor — drive-unit firmware, not the foot). No clutch, no
    // shifts, no stall to guard; the brake pedal still slews like a foot.
    if pt.source.as_motor().is_some() {
        pt.source.set_pedal(self.intent.throttle);
        let brake_target = if self.intent.brake_key { 1.0 } else { 0.0 };
        self.brake += (brake_target - self.brake).clamp(-BRAKE_RATE * dt, BRAKE_RATE * dt);
        if let Some(car) = pt.car_mut() {
            car.inputs.brake = self.brake;
        }
        return;
    }
    pt.source.set_pedal(self.intent.throttle);
    // ... existing engine body (with pt.engine() accessors from Task 3).
}
```

`request_gear` needs no change (EV `Car::request_gear` already no-ops).

- [ ] **Step 3: main.rs — loading, chains, hot reload, spin**

Add `LoadedConfig::Motor(Box<MotorConfig>)`; extend `load_config` (line 143):

```rust
fn load_config(path: &Path) -> Result<LoadedConfig, String> {
    let s = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    if let Ok(car) = CarConfig::from_ron_str(&s) {
        return Ok(LoadedConfig::Car(Box::new(car), path.to_path_buf()));
    }
    if let Ok(e) = EngineConfig::from_ron_str(&s) {
        return Ok(LoadedConfig::Engine(Box::new(e)));
    }
    MotorConfig::from_ron_str(&s).map(|m| LoadedConfig::Motor(Box::new(m)))
}
```

Chain builder + param derivation (this is the one shared derivation — pull.rs Task 6 duplicated it deliberately so the example stays self-contained; keep the math identical):

```rust
fn motor_chain_params(cfg: &MotorConfig) -> MotorChainParams {
    let v = &cfg.voice;
    let mut mesh_orders = Vec::new();
    let mut shaft_per_rotor = 1.0f32;
    for s in &v.gear_stages {
        mesh_orders.push(shaft_per_rotor * s.teeth_in as f32);
        shaft_per_rotor *= s.teeth_in as f32 / s.teeth_out as f32;
    }
    let p = v.pole_pairs as f32;
    MotorChainParams {
        mesh_orders,
        mag_orders: [2.0 * p, 4.0 * p],
        pole_pairs: p,
        carrier_hz: v.carrier_hz as f32,
        levels: motor_levels_from(cfg),
    }
}

fn motor_levels_from(cfg: &MotorConfig) -> MotorLevels {
    MotorLevels {
        volume: cfg.audio.volume as f32,
        convolution: cfg.audio.convolution as f32,
        gear: cfg.voice.gear_level as f32,
        magnetic: cfg.voice.magnetic_level as f32,
        inverter: cfg.voice.inverter_level as f32,
    }
}

fn build_motor_chain(cfg: &MotorConfig, motor_path: &Path) -> (MotorChain, String) {
    let ir = cfg.audio.impulse_response.as_ref().and_then(|rel| {
        let candidate = PathBuf::from(rel);
        let path = if candidate.is_file() {
            candidate
        } else {
            motor_path
                .parent()
                .and_then(|p| p.parent())
                .map(|root| root.join(rel))
                .unwrap_or(candidate)
        };
        catback_audio::load_ir_wav(&path, SIM_RATE).ok()
    });
    let note = if ir.is_some() { "IR loaded" } else { "dry (no IR)" };
    (
        MotorChain::new(SIM_RATE, motor_chain_params(cfg), ir.as_deref()),
        note.into(),
    )
}
```

Generalize `resolve_engine_path` → `resolve_ref_path(base: &Path, r: &str)` (same body). In `App::new` and `poll_hot_reload`, handle all three `LoadedConfig` arms; for `Car`, match `car_cfg.power_ref()`:

- `PowerRef::Engine(e)` → existing path, wrapping the chain `Box::new(Chain::Exhaust(chain))` and cfg in `SourceCfg::Engine`.
- `PowerRef::Motor(m)` → load `MotorConfig`, `build_motor_chain`, send `SourceCfg::Motor`; set `controls.motor_audio = motor_levels_from(&cfg)`. The `App::new` arm concretely:

```rust
LoadedConfig::Car(car_cfg, car_path) => match car_cfg.power_ref().map_err(|e| anyhow!(e))? {
    PowerRef::Engine(e) => { /* existing body, engine_path = resolve_ref_path(&car_path, e) */ }
    PowerRef::Motor(mref) => {
        let motor_path = resolve_ref_path(&car_path, mref);
        let cfg = MotorConfig::load(&motor_path)
            .map_err(|e| anyhow!("{}: {e}", motor_path.display()))?;
        let motor = Motor::from_config(&cfg).map_err(|e| anyhow!(e))?;
        let pt = Powertrain::with_car(motor, &car_cfg).map_err(|e| anyhow!(e))?;
        let (chain, chain_note) = build_motor_chain(&cfg, &motor_path);
        // status/controls/spawn wiring as in the engine arm, with
        // Chain::Motor(chain) and controls.motor_audio = motor_levels_from(&cfg).
        ...
    }
},
```

  and compute the reduction warning:

```rust
let mech = car_cfg.gearbox.ratios[0] * car_cfg.gearbox.final_drive;
if car_cfg.gearbox.ratios.len() == 1 && (cfg.reduction() - mech).abs() / mech > 0.02 {
    self.status = format!(
        "{} · WARNING: voice reduction {:.2} ≠ gearbox {:.2}",
        self.status, cfg.reduction(), mech
    );
}
```

- `LoadedConfig::Motor(cfg)` (bare motor file → dyno rig): `Powertrain::dyno(Motor::from_config(&cfg)?)` at startup, `Command::LoadSource(SourceCfg::Motor(cfg), Box::new(Chain::Motor(chain)))` on reload.

Watch the motors dir: `let motors = config_dir("motors");` and `hotreload::watch(&[engines.as_path(), cars.as_path(), motors.as_path()])`.

In `handle_input`, send the motor levels when changed (Controls gains `motor_audio: MotorLevels` + `motor_audio_changed: bool` in Task 8; wire the send here):

```rust
if self.controls.motor_audio_changed {
    let _ = self.tx.send(Command::MotorAudio(self.controls.motor_audio));
    self.controls.motor_audio_changed = false;
}
```

In `App::ui`, drive the rotor display spin (reuse the turbo pattern; rotor at 10 krpm is a strobing blur, gear it down 20:1 for display):

```rust
if let Some(m) = &snap.motor {
    let disp_rpm = m.rpm / 20.0;
    self.turbo_spin = catback_sim::wrap(
        self.turbo_spin + disp_rpm / 60.0 * std::f64::consts::TAU * dt,
        std::f64::consts::TAU,
    );
}
```

(The field serves as the generic aux spin; rename `turbo_spin` → `aux_spin` in App and through `cockpit::draw` for honesty.)

- [ ] **Step 4: Compile-drive it**

Run: `cargo check --workspace`, then `cargo test --workspace`.
Expected: clean; all tests pass. (Controls fields referenced here land in Task 8 — if you work strictly in order, stub `motor_audio`/`motor_audio_changed` into `Controls` now with defaults; Task 8 wires the knobs.)
Run: `cargo run --release -p catback-app -- cars/ev_sedan.ron`
Expected: app launches, EV drives on W (one-pedal), audio whines up and down. Gauges still show the engine layout (Task 8 fixes the cluster).
Run: `cargo run --release -p catback-app` (default thumper engine)
Expected: ICE behavior identical to before.

- [ ] **Step 5: Commit**

```powershell
git add crates/catback-app
git commit -m "feat: EV app integration — Chain/SourceCfg enums, motor hot reload, one-pedal driver"
```

---

### Task 8: Cockpit — EV cluster, motor placeholder view, voice knobs

**Files:**
- Create: `crates/catback-app/src/cockpit/motor2d.rs`
- Modify: `crates/catback-app/src/cockpit/mod.rs` (Controls 23-52, draw 74-137, gauge_column 140-210, hero 214-233)
- Modify: `crates/catback-app/src/cockpit/panels.rs` (controls_column 29-86, audio_panel area)

**Interfaces:**
- Consumes: `UiSnapshot.motor: Option<MotorState>`, `MotorLevels`, gauges::{gauge, bar, led, knob}, cockpit color constants.
- Produces: `Controls.motor_audio: MotorLevels`, `Controls.motor_audio_changed: bool`; `motor2d::motor_view(ui, size, m: &MotorState, spin: f64)`; EV branches in `draw`/`gauge_column`/`hero`/`controls_column`; `panels::motor_audio_panel(ui, controls)`.

- [ ] **Step 1: Controls fields** (mod.rs)

```rust
use catback_audio::MotorLevels;

pub struct Controls {
    // ...existing fields...
    pub motor_audio: MotorLevels,
    pub motor_audio_changed: bool,
}
// In Default: motor_audio: MotorLevels { volume: 1.0, convolution: 0.4, gear: 1.0, magnetic: 0.6, inverter: 0.4 }, motor_audio_changed: false,
```

- [ ] **Step 2: EV gauge column + hero branch** (mod.rs)

In `draw`, branch the left column and the bottom row:

```rust
ui.vertical(|ui| {
    ui.set_width(left_w);
    match &snap.motor {
        Some(m) => gauge_column_motor(ui, snap, m, left_w, main_h),
        None => gauge_column(ui, snap, left_w, main_h, rpm_max, rev_limit, torque_scale),
    }
});
```

Hero: at the top of `hero`, before the 3D attempt:

```rust
if let Some(m) = &snap.motor {
    motor2d::motor_view(ui, size, m, aux_spin);
    return;
}
```

Bottom row: for motors skip `combustion_panel` (gas-network concept) and show the motor audio panel; the dyno panel works off the synthesized gauges:

```rust
if snap.motor.is_some() {
    let (dyno_w, audio_w) = (300.0, 220.0);
    let scope_w = (ui.available_width() - dyno_w - audio_w - 2.0 * gap).max(240.0);
    plots::scope(ui, &snap.scope, scope_w, bottom_h - 14.0);
    plots::dyno_panel(ui, &mut state.dyno, rev_limit, dyno_w, bottom_h - 54.0);
    panels::motor_audio_panel(ui, controls);
} else {
    // ...existing four-panel row...
}
```

New column fn:

```rust
/// EV cluster: power is the hero gauge (regen swings negative), battery
/// bar, motor speed small. The tach yields; there is no redline drama in
/// an EV — the power meter carries the story.
fn gauge_column_motor(ui: &mut Ui, snap: &UiSnapshot, m: &catback_sim::MotorState, w: f32, h: f32) {
    let driving = snap.drive.is_some();
    let big = if driving { (w * 0.72).min(h * 0.34) } else { (w * 0.96).min(h * 0.46) };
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
    gauges::bar(ui, &format!("BATTERY {:>3.0}%", m.soc * 100.0), m.soc as f32, CYAN);
}
```

Add `mod motor2d;` to the module list.

- [ ] **Step 3: The placeholder motor view** (motor2d.rs — complete file)

```rust
//! Minimal motor cross-section: stator ring, spinning rotor, reduction
//! gear pair. Deliberately plain — the beauty pass is a later phase (spec).
//! Torque tints the air gap: ACCENT for drive, CYAN for regen.

use super::{mono, ACCENT, CYAN, DIM, PANEL, TEXT};
use catback_sim::MotorState;
use egui::{pos2, vec2, Align2, Color32, CornerRadius, FontId, Sense, Stroke, Ui, Vec2};

pub(crate) fn motor_view(ui: &mut Ui, size: Vec2, m: &MotorState, spin: f64) {
    let (resp, p) = ui.allocate_painter(size, Sense::hover());
    let rect = resp.rect;
    p.rect_filled(rect, CornerRadius::same(8), PANEL);

    let load = (m.torque_nm / m.torque_max_nm).clamp(-1.0, 1.0) as f32;
    let glow = if load >= 0.0 { ACCENT } else { CYAN };
    let glow = Color32::from_rgba_unmultiplied(glow.r(), glow.g(), glow.b(), (40.0 + 180.0 * load.abs()) as u8);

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
    let label = if load < -0.02 { "REGEN" } else if load > 0.02 { "DRIVE" } else { "READY" };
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
```

- [ ] **Step 4: Controls column + voice knobs** (panels.rs)

In `controls_column`, branch on the motor (parameter: pass `snap` already has it). Replace the two LEDs at the top:

```rust
pub(crate) fn controls_column(ui: &mut Ui, snap: &UiSnapshot, controls: &mut Controls) {
    let ev = snap.motor.is_some();
    if ev {
        led(ui, snap.gauges.ignition, "READY");
    } else {
        led(ui, snap.gauges.ignition, "IGNITION");
        led(ui, snap.gauges.starter, "STARTER");
    }
    ui.add_space(10.0);
    bar(ui, if ev { "PEDAL" } else { "THROTTLE" }, snap.gauges.throttle as f32, CYAN);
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
        Some(d) => { /* existing engine-car body: clutch bar, gear panel, assists, hints */ }
        None if ev => {
            // Dyno rig around a motor: same dyno controls, EV hints.
            /* existing dyno slider/hold block, then: */
            for hint in ["[W]  PEDAL", "[V]  VIEW"] {
                ui.label(mono(hint, 12.0, DIM));
            }
            if snap.can_toggle_rig {
                ui.label(mono("[G]  RIG: TO CAR", 12.0, DIM));
            }
        }
        None => { /* existing dyno body */ }
    }
}
```

(Restructure the existing match arms minimally — keep the engine bodies verbatim.)

New panel:

```rust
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
        });
        controls.motor_audio_changed |= changed;
    });
}
```

- [ ] **Step 5: Verify by eye and ear**

Run: `cargo test --workspace` → all pass.
Run: `cargo run --release -p catback-app -- cars/ev_sedan.ron`
Check: power needle swings into the negative zone on lift; battery bar present; rotor spins; REGEN/DRIVE label tracks pedal; knobs audibly change the voice live; `[G]` to dyno works (hold rpm, read torque); no gear/clutch/mic UI anywhere.
Run: `cargo run --release -p catback-app` → ICE cockpit unchanged.
Screenshot for Allen per the UI-verification memory (SetProcessDPIAware / PrintWindow; never send keystrokes).

- [ ] **Step 6: Commit**

```powershell
git add crates/catback-app
git commit -m "feat: EV cockpit — power-meter cluster, battery bar, placeholder motor view, voice knobs"
```

---

### Task 9: Reference recording, ear-tune, final verification

**Files:**
- Modify: `docs/reference-recordings.md`
- Possibly modify: `crates/catback-audio/src/lib.rs` (taste constants), `motors/ev_sedan.ron` (levels)

- [ ] **Step 1: Add the reference section**

Append to `docs/reference-recordings.md`:

```markdown
## Showcase EV: EV Sedan (Model-3-class, single motor RWD) — candidates

Listen for: near-silence at rest, a clean whine rising smoothly with speed
and getting louder under hard acceleration, the same whine falling back down
on lift (one-pedal regen), a faint high steady hiss at parking-lot speeds
(the inverter), no exhaust character of any kind. Badge-free listening —
judge the KIND of sound (search-query candidates; Allen listens and pins
links):

- "tesla model 3 acceleration interior sound" — the full pull whine arc
- "tesla model 3 regen braking sound" — the descending regen voice
- "ev motor whine slow speed parking" — the inverter layer in isolation
```

- [ ] **Step 2: The taste loop (Allen checkpoint — this step is interactive)**

Generate: `cargo run --release -p catback-sim --example pull -- cars/ev_sedan.ron` → `pull_ev.wav`.
Allen listens against a candidate clip. Adjust, in order of likely need: `gear_level` / `magnetic_level` / `inverter_level` in `motors/ev_sedan.ron` (hot-reloadable in the app with the knobs — read the final knob values back into the config), then the `EV_*_GAIN` constants in catback-audio only if a layer can't reach a good level inside its 0–2 knob range. Iterate until Allen pins a clip and accepts the character. Keep iterations in one commit.

- [ ] **Step 3: Full verification sweep**

- `cargo test --workspace` → all green.
- `cargo run --release -p catback-sim --example pull` → E46 matches the Task 3 baseline.
- `cargo run --release -p catback-sim --example pull -- cars/commuter.ron` → passes its bands.
- `cargo run --release -p catback-sim --example pull -- cars/ev_sedan.ron` → passes pinned bands; RT/DT printed well under 1.0 (a motor adds ~nothing; expect ≪ the V8's ~0.4 watermark).
- `cargo run --release -p catback-sim --example spool` → turbo harness unaffected.
- App smoke: thumper (engine dyno), e46_m3 (engine car), ev_sedan (motor car), hot-reload one field in `motors/ev_sedan.ron` while driving → SOC and speed carry over.

- [ ] **Step 4: Commit + wrap**

```powershell
git add docs/reference-recordings.md motors/ev_sedan.ron crates/catback-audio/src/lib.rs
git commit -m "feat: EV reference recordings + ear-tuned voice levels"
```

Then use superpowers:finishing-a-development-branch.
