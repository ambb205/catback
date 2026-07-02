use crate::config::{CrankSliderConfig, MechanismConfig};
use crate::wrap;
use std::f64::consts::TAU;

/// One four-stroke cycle in crank radians (720°).
pub const CYCLE: f64 = 2.0 * TAU;

/// The single-DOF geometric model of the engine's moving parts (ADR-0002).
/// Gas torque is obtained by virtual work: `torque = Σ pressure · dV/dθ`,
/// so chamber volume as a function of crank angle is all the simulation needs.
pub trait Mechanism: Send {
    fn chamber_count(&self) -> usize;
    /// Total displacement, m³.
    fn displacement(&self) -> f64;
    /// Chamber gas volume (m³) at crank angle `theta` (rad).
    fn volume(&self, chamber: usize, theta: f64) -> f64;
    /// dV/dθ (m³/rad) at crank angle `theta`.
    fn dv_dtheta(&self, chamber: usize, theta: f64) -> f64;
    /// Crank angle in `[0, CYCLE)` at which this chamber is at firing TDC.
    fn fire_angle(&self, chamber: usize) -> f64;
    /// Geometry for the cross-section view.
    fn draw_info(&self) -> DrawInfo;
}

/// Renderer-agnostic mechanism geometry (meters/radians). A future 3D view
/// consumes this same data; only the painter changes.
#[derive(Clone, Debug, Default)]
pub struct DrawInfo {
    pub crank_r: f64,
    pub rod: f64,
    pub bore: f64,
    /// Per chamber: (bank tilt from vertical, firing-TDC crank angle), rad.
    pub cylinders: Vec<(f64, f64)>,
}

pub fn build(cfg: &MechanismConfig) -> Result<Box<dyn Mechanism>, String> {
    match cfg {
        MechanismConfig::CrankSlider(c) => Ok(Box::new(CrankSlider::new(c)?)),
    }
}

/// Conventional piston engine: any cylinder count, phases from config.
pub struct CrankSlider {
    crank_r: f64,
    rod: f64,
    bore: f64,
    piston_area: f64,
    clearance: f64,
    swept: f64,
    fire: Vec<f64>,
    bank: Vec<f64>,
}

impl CrankSlider {
    pub fn new(cfg: &CrankSliderConfig) -> Result<Self, String> {
        if cfg.cylinders.is_empty() {
            return Err("engine needs at least one cylinder".into());
        }
        if cfg.bore_mm <= 0.0 || cfg.stroke_mm <= 0.0 || cfg.compression_ratio <= 1.0 {
            return Err("bore, stroke and compression ratio must be positive (CR > 1)".into());
        }
        let crank_r = cfg.stroke_mm / 2000.0;
        let rod = cfg.rod_mm / 1000.0;
        if rod <= crank_r {
            return Err("rod must be longer than the crank radius".into());
        }
        let bore = cfg.bore_mm / 1000.0;
        let piston_area = std::f64::consts::PI / 4.0 * bore * bore;
        let swept = piston_area * cfg.stroke_mm / 1000.0;
        Ok(Self {
            crank_r,
            rod,
            bore,
            piston_area,
            clearance: swept / (cfg.compression_ratio - 1.0),
            swept,
            fire: cfg
                .cylinders
                .iter()
                .map(|c| wrap(c.fire_deg.to_radians(), CYCLE))
                .collect(),
            bank: cfg
                .cylinders
                .iter()
                .map(|c| c.bank_deg.to_radians())
                .collect(),
        })
    }

    /// Piston distance from TDC at crank angle `alpha` relative to this cylinder's TDC.
    fn travel(&self, alpha: f64) -> f64 {
        let (r, l) = (self.crank_r, self.rod);
        let s = r * alpha.sin();
        r * (1.0 - alpha.cos()) + l - (l * l - s * s).sqrt()
    }

    fn dtravel(&self, alpha: f64) -> f64 {
        let (r, l) = (self.crank_r, self.rod);
        let (sin, cos) = alpha.sin_cos();
        let s = r * sin;
        r * sin + r * r * sin * cos / (l * l - s * s).sqrt()
    }
}

impl Mechanism for CrankSlider {
    fn chamber_count(&self) -> usize {
        self.fire.len()
    }

    fn displacement(&self) -> f64 {
        self.swept * self.fire.len() as f64
    }

    fn volume(&self, chamber: usize, theta: f64) -> f64 {
        self.clearance + self.piston_area * self.travel(theta - self.fire[chamber])
    }

    fn dv_dtheta(&self, chamber: usize, theta: f64) -> f64 {
        self.piston_area * self.dtravel(theta - self.fire[chamber])
    }

    fn fire_angle(&self, chamber: usize) -> f64 {
        self.fire[chamber]
    }

    fn draw_info(&self) -> DrawInfo {
        DrawInfo {
            crank_r: self.crank_r,
            rod: self.rod,
            bore: self.bore,
            cylinders: self
                .bank
                .iter()
                .zip(&self.fire)
                .map(|(&b, &f)| (b, f))
                .collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::CylinderConfig;

    fn thumper() -> CrankSlider {
        CrankSlider::new(&CrankSliderConfig {
            bore_mm: 94.0,
            stroke_mm: 72.0,
            rod_mm: 130.0,
            compression_ratio: 10.0,
            cylinders: vec![CylinderConfig {
                fire_deg: 0.0,
                bank_deg: 0.0,
            }],
        })
        .unwrap()
    }

    #[test]
    fn volume_extremes_match_geometry() {
        let m = thumper();
        let vc = m.volume(0, 0.0);
        let vbdc = m.volume(0, std::f64::consts::PI);
        let swept = vbdc - vc;
        assert!((swept - 0.0004997).abs() < 1e-5, "swept = {swept}");
        assert!((vbdc / vc - 10.0).abs() < 1e-6);
    }

    #[test]
    fn dv_matches_finite_difference() {
        let m = thumper();
        let h = 1e-6;
        for i in 0..1000 {
            let th = i as f64 * 0.0063;
            let fd = (m.volume(0, th + h) - m.volume(0, th - h)) / (2.0 * h);
            assert!((m.dv_dtheta(0, th) - fd).abs() < 1e-9);
        }
    }
}
