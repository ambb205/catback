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

    /// Queue removal of up to `dm` kg (capped at a quarter of current mass —
    /// the same stability guard as `transfer`). Returns (actual kg, enthalpy
    /// J/kg, fresh fraction) so a machine can deposit it elsewhere with work
    /// added or extracted en route (compressor, turbine).
    pub fn withdraw(&mut self, dm: f64) -> (f64, f64, f64) {
        let dm = dm.clamp(0.0, 0.25 * self.mass);
        let h = CP * self.temperature();
        let fresh = (self.fresh / self.mass).clamp(0.0, 1.0);
        self.dm -= dm;
        self.de -= dm * h;
        self.dfresh -= dm * fresh;
        (dm, h, fresh)
    }

    /// Queue arrival of `dm` kg carrying `h_per_kg` enthalpy.
    pub fn deposit(&mut self, dm: f64, h_per_kg: f64, fresh_frac: f64) {
        self.dm += dm;
        self.de += dm * h_per_kg;
        self.dfresh += dm * fresh_frac.clamp(0.0, 1.0);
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

/// A 1D duct discretized as a chain of cells (compliance) joined by faces that
/// carry a mass-flow state (gas inertance). This staggered ladder propagates
/// pressure waves at the physical sound speed and reflects them at the ends —
/// pipe acoustics (resonance, drone, rasp) emerge from it (ADR-0005).
pub struct Pipe {
    cells: Vec<Volume>,
    /// Face mass flows, kg/s, positive toward the outlet. `flows[0]` is the
    /// inlet face, `flows[cells.len()]` the outlet face.
    flows: Vec<f64>,
    /// Start-of-substep copy of `flows` for the hyperviscosity stencil.
    flow_scratch: Vec<f64>,
    area: f64,
    dx: f64,
    diameter: f64,
    /// Heat released per kg of fresh charge that autoignites in a hot cell
    /// (decel pops and burble). Zero disables afterburn.
    q_afterburn: f64,
    /// Scales linear wall/friction losses for pipes that intentionally need
    /// more flow resistance.
    friction_mult: f64,
}

/// Fresh charge sitting in gas hotter than this lights off.
const AFTERBURN_TEMP: f64 = 850.0;
/// Fraction of a cell's fresh charge consumed per second once burning.
const AFTERBURN_RATE: f64 = 80.0;
/// Afterburn stops feeding a cell past this — an open flame front can't hold
/// a small pipe cell at combustion-chamber temperatures.
const AFTERBURN_T_CAP: f64 = 2300.0;

/// Autoignition of unburned charge in a hot volume (exhaust afterfire).
pub fn afterburn(v: &mut Volume, q_per_kg: f64, dt: f64) {
    if q_per_kg > 0.0 && v.fresh > 1e-9 {
        let t = v.temperature();
        if t > AFTERBURN_TEMP && t < AFTERBURN_T_CAP {
            let dm = v.fresh * (AFTERBURN_RATE * dt).min(1.0);
            let dm_cap = v.mass * CV * (AFTERBURN_T_CAP - t) / q_per_kg;
            v.burn_fresh(dm.min(dm_cap.max(0.0)), q_per_kg);
        }
    }
}

/// Target cell length. CFL: must stay above c_max·dt ≈ 25 mm for hot exhaust
/// gas at the 48 kHz step rate; 30 mm resolves acoustics up to ~9 kHz.
const PIPE_DX: f64 = 0.030;
/// Linear damping on face flows (wall friction + radiation losses), 1/s.
const PIPE_FRICTION: f64 = 30.0;
/// Turbulent friction: damping grows as f_D/2 · |u|/D, which is what keeps
/// resonances from building to unphysical amplitudes while leaving
/// small-signal acoustics almost untouched (Darcy f_D ≈ 0.04).
const PIPE_TURB_FRICTION: f64 = 0.02;
/// 4th-order hyperviscosity on face flows. The discrete ladder disperses
/// waves near its ~5–6 kHz cutoff, and sharp blowdown edges at high rpm ring
/// there inharmonically (audible screech). Cutoff modes barely propagate
/// (group velocity → 0), so killing them is about per-step decay; audible
/// waves cross a 2.4 m pipe in ~240 steps, so per-step damping there must be
/// tiny. A Laplacian (∝ sin²(kΔx/2)) can't separate the two — at 0.18 it
/// silenced the cutoff ring but also everything above ~500 Hz over a long
/// pipe (−74 dB at 1 kHz: the entire rasp band). The biharmonic stencil
/// damps ∝ sin⁴(kΔx/2): at 0.002 the cutoff mode dies in ~0.7 ms while
/// 2 kHz loses ~1 dB over the full pipe. Stability: 16ν < 1.
const PIPE_HYPERVISC: f64 = 0.002;
/// Exhaust pipes run hot; cells cool gently toward this, not ambient.
const PIPE_WALL_TEMP: f64 = 500.0;
const PIPE_COOL_RATE: f64 = 2.0;

impl Pipe {
    pub fn new(length: f64, diameter: f64, q_afterburn: f64) -> Result<Self, String> {
        if length <= 0.0 || diameter <= 0.0 {
            return Err("pipe needs positive length and diameter".into());
        }
        let cells_n = ((length / PIPE_DX).round() as usize).max(2);
        let dx = length / cells_n as f64;
        let area = std::f64::consts::PI / 4.0 * diameter * diameter;
        Ok(Self {
            cells: (0..cells_n)
                .map(|_| Volume::new_ambient(area * dx))
                .collect(),
            flows: vec![0.0; cells_n + 1],
            flow_scratch: vec![0.0; cells_n + 1],
            area,
            dx,
            diameter,
            q_afterburn,
            friction_mult: 1.0,
        })
    }

    pub fn with_friction_mult(mut self, mult: f64) -> Self {
        self.friction_mult = mult.max(0.1);
        self
    }

    /// First cell — connect valves or orifices here when the inlet end is
    /// otherwise closed (e.g. an exhaust primary at the valve).
    pub fn inlet_mut(&mut self) -> &mut Volume {
        &mut self.cells[0]
    }

    /// Last cell — ditto for the outlet end (e.g. an intake runner at the valve).
    pub fn outlet_mut(&mut self) -> &mut Volume {
        let n = self.cells.len();
        &mut self.cells[n - 1]
    }

    /// Momentum update for one face, with amplitude-dependent damping and a
    /// sonic bound (the linearized equation has no limit of its own).
    fn face_flow(&self, flow: f64, p_left: f64, p_right: f64, donor: &Volume, dt: f64) -> f64 {
        let rho = (donor.mass / donor.geom).max(1e-6);
        let u = flow / (rho * self.area);
        let friction =
            PIPE_FRICTION * self.friction_mult + PIPE_TURB_FRICTION * u.abs() / self.diameter;
        let damp = 1.0 - (friction * dt).min(1.0);
        let f = (flow + self.area / self.dx * dt * (p_left - p_right)) * damp;
        let sonic = rho * self.area * (GAMMA * R_AIR * donor.temperature()).sqrt();
        f.clamp(-sonic, sonic)
    }

    /// Advance one step. `from` feeds the inlet, `to` receives the outlet;
    /// `None` is a closed (reflective) end — physically right at a valve, and
    /// what makes primaries and runners quarter-wave resonators. Ends receive
    /// accumulator deltas only (callers apply them); cells are applied here.
    /// Returns the outlet mass flow, kg/s, positive out.
    pub fn step(
        &mut self,
        mut from: Option<&mut Volume>,
        mut to: Option<&mut Volume>,
        dt: f64,
    ) -> f64 {
        let n = self.cells.len();
        // Momentum first, from start-of-step pressures: dṁ/dt = A(p_L−p_R)/dx − f·ṁ.
        self.flows[0] = match &from {
            Some(v) => self.face_flow(
                self.flows[0],
                v.pressure(),
                self.cells[0].pressure(),
                &self.cells[0],
                dt,
            ),
            None => 0.0,
        };
        for i in 1..n {
            self.flows[i] = self.face_flow(
                self.flows[i],
                self.cells[i - 1].pressure(),
                self.cells[i].pressure(),
                &self.cells[i - 1],
                dt,
            );
        }
        self.flows[n] = match &to {
            Some(v) => self.face_flow(
                self.flows[n],
                self.cells[n - 1].pressure(),
                v.pressure(),
                &self.cells[n - 1],
                dt,
            ),
            None => 0.0,
        };

        // Damp grid-scale ripple out of the interior faces (see PIPE_HYPERVISC).
        // Biharmonic stencil (1,−4,6,−4,1) on the start-of-substep flows;
        // out-of-range neighbors clamp to the boundary face (zero-gradient).
        if n >= 2 {
            self.flow_scratch.copy_from_slice(&self.flows);
            let old = &self.flow_scratch;
            let at = |i: isize| old[i.clamp(0, n as isize) as usize];
            for i in 1..n {
                let i_ = i as isize;
                let lap4 =
                    at(i_ - 2) - 4.0 * at(i_ - 1) + 6.0 * at(i_) - 4.0 * at(i_ + 1) + at(i_ + 2);
                self.flows[i] -= PIPE_HYPERVISC * lap4;
            }
        }

        // Then advect mass/energy/composition upwind along the face flows.
        if let Some(from) = from.as_deref_mut() {
            let dm = self.flows[0] * dt;
            if dm >= 0.0 {
                transfer(from, &mut self.cells[0], dm);
            } else {
                transfer(&mut self.cells[0], from, -dm);
            }
        }
        for i in 1..n {
            let dm = self.flows[i] * dt;
            let (a, b) = self.cells.split_at_mut(i);
            if dm >= 0.0 {
                transfer(&mut a[i - 1], &mut b[0], dm);
            } else {
                transfer(&mut b[0], &mut a[i - 1], -dm);
            }
        }
        if let Some(to) = to.as_deref_mut() {
            let dm = self.flows[n] * dt;
            if dm >= 0.0 {
                transfer(&mut self.cells[n - 1], to, dm);
            } else {
                transfer(to, &mut self.cells[n - 1], -dm);
            }
        }

        for cell in &mut self.cells {
            let t = cell.temperature();
            if t > PIPE_WALL_TEMP {
                cell.add_heat(-PIPE_COOL_RATE * cell.mass * CV * (t - PIPE_WALL_TEMP) * dt);
            }
            afterburn(cell, self.q_afterburn, dt);
            cell.apply();
        }
        self.flows[n]
    }

    pub fn total_mass(&self) -> f64 {
        self.cells.iter().map(|c| c.mass).sum()
    }

    /// Pressure (Pa) at a fractional position along the pipe: 0 = inlet cell,
    /// 1 = outlet cell. Snaps to the nearest cell.
    pub fn pressure_at(&self, frac: f64) -> f64 {
        let n = self.cells.len();
        let i = ((frac.clamp(0.0, 1.0) * (n - 1) as f64).round() as usize).min(n - 1);
        self.cells[i].pressure()
    }

    /// Per-cell (temperature K, pressure Pa) for the heat view.
    pub fn sample_cells(&self, out: &mut Vec<(f32, f32)>) {
        out.clear();
        out.extend(
            self.cells
                .iter()
                .map(|c| (c.temperature() as f32, c.pressure() as f32)),
        );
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
    fn withdraw_deposit_round_trip_conserves() {
        let mut a = Volume::new(1e-3, 2.0 * P_ATM, 600.0);
        let mut b = Volume::new_ambient(1e-3);
        let (m0, e0) = (a.mass + b.mass, a.energy + b.energy);
        let (dm, h, fresh) = a.withdraw(1e-4);
        b.deposit(dm, h, fresh);
        a.apply();
        b.apply();
        assert!((a.mass + b.mass - m0).abs() < 1e-15);
        assert!((a.energy + b.energy - e0).abs() < 1e-9);
    }

    #[test]
    fn deposit_with_extra_enthalpy_adds_energy() {
        // A compressor deposits hotter gas than it withdrew: the difference
        // is shaft work appearing as gas energy.
        let mut a = Volume::new_ambient(1e-3);
        let mut b = Volume::new_ambient(1e-3);
        let e0 = a.energy + b.energy;
        let (dm, h, fresh) = a.withdraw(1e-5);
        let work_per_kg = 50_000.0;
        b.deposit(dm, h + work_per_kg, fresh);
        a.apply();
        b.apply();
        assert!((a.energy + b.energy - e0 - dm * work_per_kg).abs() < 1e-9);
    }

    #[test]
    fn withdraw_respects_stability_cap() {
        let mut a = Volume::new_ambient(1e-6);
        let (dm, _, _) = a.withdraw(1.0);
        assert!(
            dm <= 0.25 * a.mass + 1e-18,
            "capped at a quarter of the source"
        );
    }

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
    fn closed_pipe_conserves_mass_exactly() {
        let mut pipe = Pipe::new(0.5, 0.04, 0.0).unwrap();
        pipe.cells[0].energy *= 1.3;
        let m0 = pipe.total_mass();
        for _ in 0..2000 {
            pipe.step(None, None, 1.0 / 48_000.0);
        }
        assert!((pipe.total_mass() - m0).abs() / m0 < 1e-12);
        assert!(pipe.cells.iter().all(|c| c.pressure().is_finite()));
    }

    #[test]
    fn pipe_propagates_waves_at_sound_speed() {
        let length = 1.0;
        let mut pipe = Pipe::new(length, 0.05, 0.0).unwrap();
        let mut inlet = Volume::new_ambient(1.0);
        let mut outlet = Volume::new_ambient(1.0);
        // Pop the inlet cell +20 kPa and time the pulse's arrival at the far end.
        let bump = 20_000.0 * pipe.cells[0].geom / (GAMMA - 1.0);
        pipe.cells[0].energy += bump;

        let dt = 1.0 / 48_000.0;
        let mut peak_at = 0.0;
        let mut peak_p = 0.0;
        let last = pipe.cells.len() - 1;
        let m0 = pipe.total_mass() + inlet.mass + outlet.mass;
        for step in 0..400 {
            pipe.step(Some(&mut inlet), Some(&mut outlet), dt);
            inlet.apply();
            outlet.apply();
            let p = pipe.cells[last].pressure();
            if p > peak_p {
                peak_p = p;
                peak_at = step as f64 * dt;
            }
        }
        let mass = pipe.total_mass() + inlet.mass + outlet.mass;
        assert!((mass - m0).abs() / m0 < 1e-9, "mass conserved");

        let c = (GAMMA * R_AIR * T_ATM).sqrt(); // ≈ 343 m/s
        let expected = length / c;
        assert!(
            (peak_at - expected).abs() < 0.4 * expected,
            "pulse arrived at {peak_at:.4}s, expected ≈{expected:.4}s"
        );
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
        assert!(
            (a.pressure() - b.pressure()).abs() < 2000.0,
            "pressures equalize"
        );
    }
}
