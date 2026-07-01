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
    /// Heat released per kg of fresh charge, J/kg (already includes efficiency).
    q_per_kg: f64,
    rev_limit: f64,
    burns: Vec<Option<Burn>>,
}

struct Burn {
    fresh_at_spark: f64,
    x_prev: f64,
}

impl Combustion {
    pub fn new(ign: &IgnitionConfig, fuel: &FuelConfig, chambers: usize) -> Self {
        Self {
            spark: wrap(CYCLE - ign.timing_deg_btdc.to_radians(), CYCLE),
            burn_dur: ign.burn_duration_deg.to_radians(),
            q_per_kg: fuel.lhv_mj_per_kg * 1e6 / (1.0 + fuel.afr) * fuel.combustion_efficiency,
            rev_limit: ign.rev_limit_rpm * TAU / 60.0,
            burns: (0..chambers).map(|_| None).collect(),
        }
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
                self.burns[i] = Some(Burn {
                    fresh_at_spark: chamber.fresh,
                    x_prev: 0.0,
                });
            }
        }
        if let Some(burn) = &mut self.burns[i] {
            let since = wrap(phi - self.spark, CYCLE);
            if since > self.burn_dur || dphi <= 0.0 {
                self.burns[i] = None;
                return;
            }
            let x = wiebe(since / self.burn_dur);
            let dm = (burn.fresh_at_spark * (x - burn.x_prev)).clamp(0.0, chamber.fresh);
            chamber.burn_fresh(dm, self.q_per_kg);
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
