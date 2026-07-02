use crate::config::{FuelConfig, IgnitionConfig};
use crate::gas::Volume;
use crate::mechanism::CYCLE;
use crate::wrap;
use std::f64::consts::TAU;

const WIEBE_A: f64 = 5.0;
const WIEBE_M: f64 = 2.0;

/// Turbulence knee: flame speed scales with piston speed, so the burn's
/// crank-angle span rises from short (laminar-ish) at low rpm toward the
/// configured asymptote. Shared constant, tuned at the harness/ear gate.
const OMEGA_KNEE: f64 = 1000.0 * TAU / 60.0;
/// Floor on the rpm term so an idling engine still burns over a real window.
const RPM_TERM_FLOOR: f64 = 0.05;
/// Metghalchi–Keck-flavored load exponent: denser charge burns faster.
const LOAD_EXP: f64 = -0.2;

/// Spark-ignition heat release: a Wiebe burn started when a chamber crosses
/// its spark angle, converting the fresh charge to heat over `burn_dur`.
pub struct Combustion {
    /// Fallback advance (deg BTDC) when no curve is configured.
    timing_deg: f64,
    /// Optional (rpm, deg BTDC) advance curve, sorted by rpm.
    curve: Option<Vec<(f64, f64)>>,
    burn_dur: f64,
    /// Heat released per kg of *fuel*, J/kg (already includes efficiency).
    q_fuel: f64,
    /// Config air:fuel mass ratio and its stoichiometric O2 demand.
    afr: f64,
    ofr: f64,
    rev_limit: f64,
    /// Spark-cut dwell after touching the limiter, and its countdown.
    limiter_hold: f64,
    limit_timer: f64,
    burns: Vec<Option<Burn>>,
    /// Equivalence ratio at chamber 0's most recent spark (telemetry).
    last_phi: f64,
    /// xorshift64* state; fixed seed keeps runs reproducible.
    rng: u64,
}

struct Burn {
    fuel_at_spark: f64,
    x_prev: f64,
    /// Per-burn energy multiplier (cycle-to-cycle variability).
    q_mult: f64,
    /// Per-burn duration (dilute charges burn slower).
    dur: f64,
}

/// Charge dilution (residual gas displacing fresh charge) is what drives
/// cycle-to-cycle variability: stable roar at load, lopey idle, and misfires
/// on decel — whose unburned charge then pops in the hot exhaust.
const DILUTION_KNEE: f64 = 0.8;
const SIGMA_BASE: f64 = 0.03;
const SIGMA_DILUTION: f64 = 0.4;
const MISFIRE_FRESH_FRAC: f64 = 0.18;
const MISFIRE_CHANCE: f64 = 0.4;
/// Ange's ignition window: equivalence ratios outside this refuse to light.
const PHI_MIN: f64 = 0.5;
const PHI_MAX: f64 = 1.9;

impl Combustion {
    pub fn new(ign: &IgnitionConfig, fuel: &FuelConfig, chambers: usize) -> Self {
        let curve = ign.timing_curve.clone().map(|mut c| {
            c.sort_by(|a, b| a.0.total_cmp(&b.0));
            c
        });
        Self {
            timing_deg: ign.timing_deg_btdc,
            curve,
            burn_dur: ign.burn_duration_deg.to_radians(),
            q_fuel: fuel.lhv_mj_per_kg * 1e6 * fuel.combustion_efficiency,
            afr: fuel.afr,
            ofr: crate::gas::ofr_stoich(fuel.afr),
            rev_limit: ign.rev_limit_rpm * TAU / 60.0,
            limiter_hold: ign.limiter_hold_s,
            limit_timer: 0.0,
            burns: (0..chambers).map(|_| None).collect(),
            last_phi: 1.0,
            rng: 0x9E37_79B9_7F4A_7C15,
        }
    }

    /// Equivalence ratio at chamber 0's most recent spark.
    pub fn last_phi(&self) -> f64 {
        self.last_phi
    }

    /// Cycle angle of the spark at engine speed `omega` (rad);
    /// 0 = firing TDC, so this is `CYCLE - advance`.
    pub fn spark_angle(&self, omega: f64) -> f64 {
        let advance = match &self.curve {
            Some(c) => interp_clamped(c, omega * 60.0 / TAU),
            None => self.timing_deg,
        };
        wrap(CYCLE - advance.to_radians(), CYCLE)
    }

    /// Burn duration (cycle rad) at engine state. The config
    /// `burn_duration_deg` is the high-rpm, atmospheric-MAP asymptote.
    pub fn burn_angle(&self, omega: f64, map_pa: f64, dilution: f64) -> f64 {
        self.burn_dur
            * (omega / (omega + OMEGA_KNEE)).max(RPM_TERM_FLOOR)
            * (map_pa / crate::gas::P_ATM).clamp(0.2, 3.0).powf(LOAD_EXP)
            * (1.0 + 1.2 * dilution)
    }

    pub fn burn_dur_config(&self) -> f64 {
        self.burn_dur
    }

    fn rand_unit(&mut self) -> f64 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 7;
        self.rng ^= self.rng << 17;
        (self.rng >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Approximately standard-normal (Irwin–Hall of 4 uniforms).
    fn gauss(&mut self) -> f64 {
        let s = self.rand_unit() + self.rand_unit() + self.rand_unit() + self.rand_unit();
        (s - 2.0) * 1.732
    }

    /// Advance chamber `i` from cycle angle `phi_prev` to `phi` (both rad).
    pub fn step(
        &mut self,
        i: usize,
        phi_prev: f64,
        phi: f64,
        chamber: &mut Volume,
        ignition_on: bool,
        omega: f64,
        map_pa: f64,
        dt: f64,
    ) {
        // Timed limiter: touching the rev limit arms a spark-cut dwell that
        // outlasts the overspeed — the bounce-bark texture. (Called once per
        // chamber per step; only decrement on chamber 0.)
        if omega >= self.rev_limit {
            self.limit_timer = self.limiter_hold;
        } else if i == 0 {
            self.limit_timer = (self.limit_timer - dt).max(0.0);
        }
        let dphi = phi - phi_prev;
        let spark = self.spark_angle(omega);
        if self.burns[i].is_none() && ignition_on && omega > 0.0 && self.limit_timer <= 0.0 {
            // Fire if the spark angle was crossed during this step.
            let to_spark = wrap(spark - phi_prev, CYCLE);
            if to_spark <= dphi {
                // Combustible fraction: numerically what fresh/mass was under
                // the single-scalar model, so the tuned constants carry over.
                let charge_frac =
                    (chamber.fuel * (1.0 + self.afr) / chamber.mass).clamp(0.0, 1.0);
                let dilution = (DILUTION_KNEE - charge_frac).max(0.0);
                let phi_eq = (chamber.fuel / chamber.o2.max(1e-15)) * self.ofr;
                if i == 0 {
                    self.last_phi = phi_eq;
                }
                let in_window = (PHI_MIN..=PHI_MAX).contains(&phi_eq);
                if !in_window
                    || (charge_frac < MISFIRE_FRESH_FRAC && self.rand_unit() < MISFIRE_CHANCE)
                {
                    // Refuses to light (out of window) or misfires: the charge
                    // passes to the exhaust unburned.
                } else {
                    let sigma = SIGMA_BASE + SIGMA_DILUTION * dilution;
                    let q_mult = (1.0 + sigma * self.gauss()).clamp(0.15, 1.2);
                    self.burns[i] = Some(Burn {
                        fuel_at_spark: chamber.fuel,
                        x_prev: 0.0,
                        q_mult,
                        dur: self.burn_angle(omega, map_pa, dilution),
                    });
                }
            }
        }
        if let Some(burn) = &mut self.burns[i] {
            let since = wrap(phi - spark, CYCLE);
            if since > burn.dur || dphi <= 0.0 {
                self.burns[i] = None;
                return;
            }
            let x = wiebe(since / burn.dur);
            // q_mult trims the fuel actually consumed (not the heat per kg):
            // the same heat distribution as the old model, but a weak cycle's
            // remainder survives to feed exhaust burble (ADR-0013).
            let dm = (burn.fuel_at_spark * (x - burn.x_prev)).max(0.0);
            chamber.react(dm * burn.q_mult, self.ofr, self.q_fuel);
            burn.x_prev = x;
        }
    }
}

fn wiebe(x: f64) -> f64 {
    1.0 - (-WIEBE_A * x.powf(WIEBE_M + 1.0)).exp()
}

/// Clamped-ends linear interpolation over sorted (x, y) points.
fn interp_clamped(pts: &[(f64, f64)], x: f64) -> f64 {
    match pts.iter().position(|&(px, _)| px >= x) {
        Some(0) => pts[0].1,
        None => pts[pts.len() - 1].1,
        Some(i) => {
            let (x0, y0) = pts[i - 1];
            let (x1, y1) = pts[i];
            y0 + (y1 - y0) * (x - x0) / (x1 - x0).max(1e-12)
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::config::{FuelConfig, IgnitionConfig};
    use crate::gas::{Volume, P_ATM};

    #[test]
    fn wiebe_is_a_smooth_ramp() {
        assert!(super::wiebe(0.0) < 1e-9);
        assert!(super::wiebe(1.0) > 0.99);
        assert!(super::wiebe(0.5) > 0.2 && super::wiebe(0.5) < 0.8);
    }

    fn combustion() -> super::Combustion {
        super::Combustion::new(
            &IgnitionConfig {
                timing_deg_btdc: 20.0,
                burn_duration_deg: 60.0,
                rev_limit_rpm: 8000.0,
                limiter_hold_s: 0.1,
                timing_curve: None,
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
            c.step(0, phi_prev, phi, ch, true, omega, P_ATM, dt);
            ch.apply();
            // The spark sits near the end of the cycle (CYCLE − advance), so
            // run half a cycle beyond it to let the whole burn window play out.
            if phi > 1.5 * crate::mechanism::CYCLE {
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

    fn adv_of(c: &super::Combustion, rpm: f64) -> f64 {
        let omega = rpm * std::f64::consts::TAU / 60.0;
        crate::wrap(
            crate::mechanism::CYCLE - c.spark_angle(omega),
            crate::mechanism::CYCLE,
        )
        .to_degrees()
    }

    #[test]
    fn advance_curve_interpolates_and_clamps() {
        let mut ign = IgnitionConfig {
            timing_deg_btdc: 24.0,
            burn_duration_deg: 60.0,
            rev_limit_rpm: 8000.0,
            limiter_hold_s: 0.1,
            timing_curve: Some(vec![(800.0, 10.0), (3000.0, 25.0), (6000.0, 34.0)]),
        };
        let fuel = FuelConfig {
            afr: 14.7,
            lhv_mj_per_kg: 44.0,
            combustion_efficiency: 0.85,
        };
        let c = super::Combustion::new(&ign, &fuel, 1);
        assert!((adv_of(&c, 800.0) - 10.0).abs() < 0.1);
        assert!((adv_of(&c, 1900.0) - 17.5).abs() < 0.2, "midpoint interpolates");
        assert!((adv_of(&c, 400.0) - 10.0).abs() < 0.1, "clamps below");
        assert!((adv_of(&c, 9000.0) - 34.0).abs() < 0.1, "clamps above");
        // No curve → the scalar.
        ign.timing_curve = None;
        let c = super::Combustion::new(&ign, &fuel, 1);
        assert!((adv_of(&c, 3000.0) - 24.0).abs() < 0.1);
    }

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
        // Now well below the limit but inside the hold: sweeping across the
        // spark angle must NOT light.
        let e0 = ch.energy;
        let omega = 400.0;
        let mut phi = 900.0 * dt;
        for _ in 0..((0.05 / dt) as usize) {
            let p = phi;
            phi += omega * dt;
            c.step(0, p, phi, &mut ch, true, omega, P_ATM, dt);
            ch.apply();
        }
        assert!(ch.energy < e0 * 1.02, "hold window suppresses the spark");
        // After the hold expires, the same sweep lights.
        for _ in 0..((0.3 / dt) as usize) {
            let p = phi;
            phi += omega * dt;
            c.step(0, p, phi, &mut ch, true, omega, P_ATM, dt);
            ch.apply();
        }
        assert!(ch.energy > e0 * 1.2, "sparks resume after the hold");
    }

    #[test]
    fn burn_angle_grows_with_rpm_and_shrinks_with_boost() {
        let c = combustion();
        let low = c.burn_angle(100.0, P_ATM, 0.0); // ~955 rpm
        let high = c.burn_angle(800.0, P_ATM, 0.0); // ~7640 rpm
        assert!(low < high, "turbulence stand-in: angle rises toward asymptote");
        assert!(
            high < c.burn_dur_config() * 1.01,
            "asymptote is the config value"
        );
        let boosted = c.burn_angle(400.0, 1.8 * P_ATM, 0.0);
        let na = c.burn_angle(400.0, P_ATM, 0.0);
        assert!(boosted < na, "boost tightens the burn");
        let dilute = c.burn_angle(400.0, P_ATM, 0.5);
        assert!(dilute > na, "dilution stretch survives");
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
}
