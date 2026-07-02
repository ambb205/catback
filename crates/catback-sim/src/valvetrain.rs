use crate::config::ValveConfig;
use crate::gas::{orifice_mass_flow, P_ATM};
use crate::mechanism::CYCLE;
use crate::wrap;
use std::f64::consts::{PI, TAU};

/// 28 inH2O in Pa, the flow-bench standard depression.
const BENCH_DROP_PA: f64 = 6_985.0;
/// Bench air density at 293 K, kg/m³, and CFM → m³/s.
const RHO_STD: f64 = 1.204;
const CFM_TO_M3S: f64 = 4.719474e-4;

/// Effective area (m², cd folded in) that flows `cfm` at the bench condition.
fn bench_area(cfm: f64) -> f64 {
    let mdot = cfm * CFM_TO_M3S * RHO_STD;
    // Flow per unit cd·area at the bench pressure ratio:
    let per_area = orifice_mass_flow(P_ATM, 293.0, P_ATM - BENCH_DROP_PA, 1.0, 1.0);
    mdot / per_area
}

/// Clamped-ends linear interpolation over sorted (x, y) points.
fn interp(pts: &[(f64, f64)], x: f64) -> f64 {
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

/// A cam-driven valve: effective flow area as a function of cycle angle.
/// Lift is a raised-cosine bump between `open` and `close`; effective area is
/// the valve curtain (π·d·lift) capped at the seat throat area — or, when a
/// flow-bench table is present, the bench-derived effective area vs lift.
pub struct Valve {
    open: f64,
    duration: f64,
    max_lift: f64,
    curtain_per_lift: f64,
    seat_area: f64,
    /// (lift m → effective area m², cd folded in), from the bench table.
    area_of_lift: Option<Vec<(f64, f64)>>,
    pub cd: f64,
}

impl Valve {
    pub fn from_config(cfg: &ValveConfig) -> Result<Self, String> {
        let d = cfg.diameter_mm / 1000.0;
        let open = wrap(cfg.open_deg.to_radians(), CYCLE);
        let duration = wrap((cfg.close_deg - cfg.open_deg).to_radians(), CYCLE);
        if duration <= 0.0 || cfg.max_lift_mm <= 0.0 || d <= 0.0 {
            return Err("valve needs positive duration, lift and diameter".into());
        }
        let area_of_lift = cfg
            .flow_table
            .as_ref()
            .map(|table| {
                if table.len() < 2 {
                    return Err("flow_table needs at least 2 points".to_string());
                }
                for w in table.windows(2) {
                    if w[1].0 <= w[0].0 {
                        return Err("flow_table lifts must be strictly increasing".to_string());
                    }
                }
                if table.iter().any(|&(_, cfm)| cfm < 0.0) {
                    return Err("flow_table CFM must be non-negative".to_string());
                }
                Ok(table
                    .iter()
                    .map(|&(lift_mm, cfm)| (lift_mm / 1000.0, bench_area(cfm)))
                    .collect::<Vec<_>>())
            })
            .transpose()?;
        Ok(Self {
            open,
            duration,
            max_lift: cfg.max_lift_mm / 1000.0,
            curtain_per_lift: PI * d,
            seat_area: PI / 4.0 * d * d,
            // The bench table is measured through the real port: it subsumes
            // the discharge coefficient.
            cd: if area_of_lift.is_some() { 1.0 } else { cfg.cd },
            area_of_lift,
        })
    }

    /// (open angle, duration) in cycle radians, for the view's lift animation.
    pub fn window(&self) -> (f64, f64) {
        (self.open, self.duration)
    }

    /// Effective flow area (m²) at cycle angle `phi` (rad in `[0, CYCLE)`).
    pub fn area(&self, phi: f64) -> f64 {
        let pos = wrap(phi - self.open, CYCLE);
        if pos >= self.duration {
            return 0.0;
        }
        let lift = self.max_lift * 0.5 * (1.0 - (TAU * pos / self.duration).cos());
        if let Some(table) = &self.area_of_lift {
            return interp(table, lift);
        }
        (self.curtain_per_lift * lift).min(self.seat_area)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
        let expected =
            (PI * 0.040 * lift).min(PI / 4.0 * 0.040 * 0.040);
        assert!((v.area(470.0f64.to_radians()) - expected).abs() < 1e-9);
    }

    #[test]
    fn closed_outside_window_peak_at_center() {
        let v = Valve::from_config(&ValveConfig {
            diameter_mm: 40.0,
            max_lift_mm: 9.0,
            open_deg: 340.0,
            close_deg: 600.0,
            cd: 0.65,
            flow_table: None,
        })
        .unwrap();
        assert_eq!(v.area(300.0f64.to_radians()), 0.0);
        assert_eq!(v.area(650.0f64.to_radians()), 0.0);
        let mid = v.area(470.0f64.to_radians());
        assert!(mid > v.area(360.0f64.to_radians()));
        assert!(
            mid > 0.5e-3,
            "mid-window area should be near full lift: {mid}"
        );
    }
}
