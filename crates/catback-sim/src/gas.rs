//! Lumped-parameter (0D) gas volumes and compressible orifice flow (ADR-0003).
//!
//! Working fluid is treated as air with constant properties. Composition is
//! tracked as one scalar: the mass of unburned "fresh" charge in each volume.

pub const R_AIR: f64 = 287.0;
pub const GAMMA: f64 = 1.4;
pub const CV: f64 = R_AIR / (GAMMA - 1.0);
pub const CP: f64 = GAMMA * CV;
pub const P_ATM: f64 = 101_325.0;
pub const T_ATM: f64 = 293.0;

const T_MIN: f64 = 150.0;
const T_MAX: f64 = 3600.0;

#[derive(Clone, Debug)]
pub struct Volume {
    /// Geometric volume, m³. Chambers update this every step; plena are fixed.
    pub geom: f64,
    /// Gas mass, kg.
    pub mass: f64,
    /// Internal energy, J.
    pub energy: f64,
    /// Mass of unburned charge within `mass`, kg.
    pub fresh: f64,
    // Per-step accumulators, applied together so flow order within a step doesn't matter.
    dm: f64,
    de: f64,
    dfresh: f64,
}

impl Volume {
    pub fn new_ambient(geom: f64) -> Self {
        Self::new(geom, P_ATM, T_ATM)
    }

    pub fn new(geom: f64, p: f64, t: f64) -> Self {
        let mass = p * geom / (R_AIR * t);
        Self {
            geom,
            mass,
            energy: mass * CV * t,
            fresh: 0.0,
            dm: 0.0,
            de: 0.0,
            dfresh: 0.0,
        }
    }

    pub fn pressure(&self) -> f64 {
        (GAMMA - 1.0) * self.energy / self.geom
    }

    pub fn temperature(&self) -> f64 {
        self.energy / (self.mass * CV).max(1e-12)
    }

    pub fn add_heat(&mut self, joules: f64) {
        self.de += joules;
    }

    pub fn burn_fresh(&mut self, kg: f64, q_per_kg: f64) {
        self.dfresh -= kg;
        self.de += kg * q_per_kg;
    }

    /// Apply accumulated flow/heat deltas, with floors that keep the state physical
    /// even if a step overdraws (explicit integration safety net).
    pub fn apply(&mut self) {
        self.mass = (self.mass + self.dm).max(1e-9);
        self.energy += self.de;
        let t = self.temperature();
        if t < T_MIN {
            self.energy = self.mass * CV * T_MIN;
        } else if t > T_MAX {
            self.energy = self.mass * CV * T_MAX;
        }
        self.fresh = (self.fresh + self.dfresh).clamp(0.0, self.mass);
        self.dm = 0.0;
        self.de = 0.0;
        self.dfresh = 0.0;
    }
}

/// Isentropic compressible flow through an effective area, kg/s. `p_up >= p_down`.
pub fn orifice_mass_flow(p_up: f64, t_up: f64, p_down: f64, area: f64, cd: f64) -> f64 {
    if area <= 0.0 || p_up <= 0.0 {
        return 0.0;
    }
    let crit = (2.0 / (GAMMA + 1.0)).powf(GAMMA / (GAMMA - 1.0));
    let pr = (p_down / p_up).clamp(0.0, 1.0);
    let flux = if pr > crit {
        let term = pr.powf(2.0 / GAMMA) - pr.powf((GAMMA + 1.0) / GAMMA);
        (2.0 * GAMMA / ((GAMMA - 1.0) * R_AIR * t_up) * term.max(0.0)).sqrt()
    } else {
        (GAMMA / (R_AIR * t_up)).sqrt()
            * (2.0 / (GAMMA + 1.0)).powf((GAMMA + 1.0) / (2.0 * (GAMMA - 1.0)))
    };
    cd * area * p_up * flux
}

/// Exchange gas between two volumes through an orifice for one step.
/// Returns the signed mass flow rate `a → b` in kg/s.
pub fn exchange(a: &mut Volume, b: &mut Volume, area: f64, cd: f64, dt: f64) -> f64 {
    let (pa, pb) = (a.pressure(), b.pressure());
    if pa >= pb {
        let mdot = orifice_mass_flow(pa, a.temperature(), pb, area, cd);
        transfer(a, b, mdot * dt);
        mdot
    } else {
        let mdot = orifice_mass_flow(pb, b.temperature(), pa, area, cd);
        transfer(b, a, mdot * dt);
        -mdot
    }
}

fn transfer(from: &mut Volume, to: &mut Volume, dm: f64) {
    // Never move more than a fraction of the source in one step (stability guard).
    let dm = dm.min(0.25 * from.mass);
    if dm <= 0.0 {
        return;
    }
    let h = CP * from.temperature();
    let fresh_frac = (from.fresh / from.mass).clamp(0.0, 1.0);
    from.dm -= dm;
    from.de -= dm * h;
    from.dfresh -= dm * fresh_frac;
    to.dm += dm;
    to.de += dm * h;
    to.dfresh += dm * fresh_frac;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_flow_at_equal_pressure() {
        assert_eq!(orifice_mass_flow(P_ATM, T_ATM, P_ATM, 1e-3, 0.7), 0.0);
    }

    #[test]
    fn flow_increases_with_pressure_ratio_until_choked() {
        let a = 1e-3;
        let sub = orifice_mass_flow(P_ATM, T_ATM, 0.9 * P_ATM, a, 0.7);
        let more = orifice_mass_flow(P_ATM, T_ATM, 0.6 * P_ATM, a, 0.7);
        let choked = orifice_mass_flow(P_ATM, T_ATM, 0.5 * P_ATM, a, 0.7);
        let deep = orifice_mass_flow(P_ATM, T_ATM, 0.1 * P_ATM, a, 0.7);
        assert!(sub < more && more < choked);
        assert!((choked - deep).abs() / choked < 1e-6, "choked flow is flat");
    }

    #[test]
    fn exchange_conserves_mass_and_energy() {
        let mut a = Volume::new(1e-3, 2.0 * P_ATM, 800.0);
        let mut b = Volume::new(1e-3, P_ATM, T_ATM);
        let (m0, e0) = (a.mass + b.mass, a.energy + b.energy);
        for _ in 0..1000 {
            exchange(&mut a, &mut b, 1e-4, 0.7, 1.0 / 48000.0);
            a.apply();
            b.apply();
        }
        assert!((a.mass + b.mass - m0).abs() < 1e-12);
        assert!((a.energy + b.energy - e0).abs() < 1e-6);
        assert!((a.pressure() - b.pressure()).abs() < 2000.0, "pressures equalize");
    }
}
