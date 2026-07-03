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
        // Taper on the true ω (not the divide-guard floor) so standstill
        // is exactly zero — the car must settle, not micro-creep.
        let taper = (w / REGEN_TAPER_W).clamp(0.0, 1.0);
        let w = w.max(1e-6);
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

    /// Settle the command lag at a fixed operating point (8000 steps =
    /// 167 ms ≈ 21 lag constants; the exponential residual is ~1e-9).
    fn settled_torque(m: &mut Motor, pedal: f64, omega: f64) -> f64 {
        m.inputs.pedal = pedal;
        m.set_crank(0.0, omega);
        let mut t = 0.0;
        for _ in 0..8000 {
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
