use crate::config::{FuelConfig, IgnitionConfig};
use crate::gas::Volume;
use crate::mechanism::CYCLE;
use crate::wrap;
use std::f64::consts::TAU;

const WIEBE_A: f64 = 5.0;
const WIEBE_M: f64 = 2.0;

/// Spark-ignition heat release: a Wiebe burn started when a chamber crosses
/// its spark angle, converting the fresh charge to heat over `burn_dur`.
pub struct Combustion {
    /// Cycle angle of the spark (rad); 0 = firing TDC, so this is `CYCLE - advance`.
    spark: f64,
    burn_dur: f64,
    /// Heat released per kg of *fuel*, J/kg (already includes efficiency).
    q_fuel: f64,
    /// Config air:fuel mass ratio and its stoichiometric O2 demand.
    afr: f64,
    ofr: f64,
    rev_limit: f64,
    burns: Vec<Option<Burn>>,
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

impl Combustion {
    pub fn new(ign: &IgnitionConfig, fuel: &FuelConfig, chambers: usize) -> Self {
        Self {
            spark: wrap(CYCLE - ign.timing_deg_btdc.to_radians(), CYCLE),
            burn_dur: ign.burn_duration_deg.to_radians(),
            q_fuel: fuel.lhv_mj_per_kg * 1e6 * fuel.combustion_efficiency,
            afr: fuel.afr,
            ofr: crate::gas::ofr_stoich(fuel.afr),
            rev_limit: ign.rev_limit_rpm * TAU / 60.0,
            burns: (0..chambers).map(|_| None).collect(),
            rng: 0x9E37_79B9_7F4A_7C15,
        }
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
    ) {
        let dphi = phi - phi_prev;
        if self.burns[i].is_none() && ignition_on && omega > 0.0 && omega < self.rev_limit {
            // Fire if the spark angle was crossed during this step.
            let to_spark = wrap(self.spark - phi_prev, CYCLE);
            if to_spark <= dphi {
                // Combustible fraction: numerically what fresh/mass was under
                // the single-scalar model, so the tuned constants carry over.
                let charge_frac =
                    (chamber.fuel * (1.0 + self.afr) / chamber.mass).clamp(0.0, 1.0);
                let dilution = (DILUTION_KNEE - charge_frac).max(0.0);
                if charge_frac < MISFIRE_FRESH_FRAC && self.rand_unit() < MISFIRE_CHANCE {
                    // Too dilute to light: the charge passes to the exhaust unburned.
                } else {
                    let sigma = SIGMA_BASE + SIGMA_DILUTION * dilution;
                    let q_mult = (1.0 + sigma * self.gauss()).clamp(0.15, 1.2);
                    self.burns[i] = Some(Burn {
                        fuel_at_spark: chamber.fuel,
                        x_prev: 0.0,
                        q_mult,
                        dur: self.burn_dur * (1.0 + 1.2 * dilution),
                    });
                }
            }
        }
        if let Some(burn) = &mut self.burns[i] {
            let since = wrap(phi - self.spark, CYCLE);
            if since > burn.dur || dphi <= 0.0 {
                self.burns[i] = None;
                return;
            }
            let x = wiebe(since / burn.dur);
            let dm = (burn.fuel_at_spark * (x - burn.x_prev)).max(0.0);
            chamber.react(dm, self.ofr, self.q_fuel * burn.q_mult);
            burn.x_prev = x;
        }
    }
}

fn wiebe(x: f64) -> f64 {
    1.0 - (-WIEBE_A * x.powf(WIEBE_M + 1.0)).exp()
}

#[cfg(test)]
mod tests {
    #[test]
    fn wiebe_is_a_smooth_ramp() {
        assert!(super::wiebe(0.0) < 1e-9);
        assert!(super::wiebe(1.0) > 0.99);
        assert!(super::wiebe(0.5) > 0.2 && super::wiebe(0.5) < 0.8);
    }
}
