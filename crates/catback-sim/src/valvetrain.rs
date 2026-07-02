use crate::config::ValveConfig;
use crate::mechanism::CYCLE;
use crate::wrap;
use std::f64::consts::{PI, TAU};

/// A cam-driven valve: effective flow area as a function of cycle angle.
/// Lift is a raised-cosine bump between `open` and `close`; effective area is
/// the valve curtain (π·d·lift) capped at the seat throat area.
pub struct Valve {
    open: f64,
    duration: f64,
    max_lift: f64,
    curtain_per_lift: f64,
    seat_area: f64,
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
        Ok(Self {
            open,
            duration,
            max_lift: cfg.max_lift_mm / 1000.0,
            curtain_per_lift: PI * d,
            seat_area: PI / 4.0 * d * d,
            cd: cfg.cd,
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
        (self.curtain_per_lift * lift).min(self.seat_area)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closed_outside_window_peak_at_center() {
        let v = Valve::from_config(&ValveConfig {
            diameter_mm: 40.0,
            max_lift_mm: 9.0,
            open_deg: 340.0,
            close_deg: 600.0,
            cd: 0.65,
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
