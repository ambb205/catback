//! Lumped-parameter (0D) gas volumes and compressible orifice flow (ADR-0003).
//!
//! Working fluid is treated as air with constant properties (composition
//! drives chemistry only, never the equation of state — ADR-0013).
//! Composition is two species masses per volume: unburned fuel and O₂;
//! inert (N₂ + combustion products) is the remainder, so species sum to
//! total mass by construction.

pub const R_AIR: f64 = 287.0;
pub const GAMMA: f64 = 1.4;
pub const CV: f64 = R_AIR / (GAMMA - 1.0);
pub const CP: f64 = GAMMA * CV;
pub const P_ATM: f64 = 101_325.0;
pub const T_ATM: f64 = 293.0;

const T_MIN: f64 = 150.0;
const T_MAX: f64 = 3600.0;

/// Mass fraction of O2 in dry air.
pub const O2_MASS_FRAC_AIR: f64 = 0.232;

/// Stoichiometric oxygen demand, kg O2 per kg fuel, for an air:fuel mass
/// ratio `afr`: the O2 carried by a stoichiometric charge's air.
pub fn ofr_stoich(afr: f64) -> f64 {
    O2_MASS_FRAC_AIR * afr
}

/// Species fractions of a withdrawn parcel (fractions of its mass).
#[derive(Clone, Copy, Debug, Default)]
pub struct MixFrac {
    pub fuel: f64,
    pub o2: f64,
}

#[derive(Clone, Debug)]
pub struct Volume {
    /// Geometric volume, m³. Chambers update this every step; plena are fixed.
    pub geom: f64,
    /// Gas mass, kg.
    pub mass: f64,
    /// Internal energy, J.
    pub energy: f64,
    /// Unburned fuel vapor within `mass`, kg.
    pub fuel: f64,
    /// Oxygen within `mass`, kg. Inert (N₂ + products) is `mass − fuel − o2`.
    pub o2: f64,
    // Per-step accumulators, applied together so flow order within a step doesn't matter.
    dm: f64,
    de: f64,
    dfuel: f64,
    do2: f64,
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
            fuel: 0.0,
            o2: O2_MASS_FRAC_AIR * mass,
            dm: 0.0,
            de: 0.0,
            dfuel: 0.0,
            do2: 0.0,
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

    /// Burn up to `dm_fuel` kg of fuel against available O2 (`ofr` kg-O2 per
    /// kg-fuel), releasing `q_per_kg_fuel` J per kg burned. Products join the
    /// implicit inert pool. Returns the fuel actually burned.
    pub fn react(&mut self, dm_fuel: f64, ofr: f64, q_per_kg_fuel: f64) -> f64 {
        let burned = dm_fuel.min(self.fuel).min(self.o2 / ofr).max(0.0);
        self.dfuel -= burned;
        self.do2 -= burned * ofr;
        self.de += burned * q_per_kg_fuel;
        burned
    }

    /// Queue removal of up to `dm` kg (capped at a quarter of current mass —
    /// the same stability guard as `transfer`). Returns (actual kg, enthalpy
    /// J/kg, species fractions) so a machine can deposit it elsewhere with
    /// work added or extracted en route (compressor, turbine).
    pub fn withdraw(&mut self, dm: f64) -> (f64, f64, MixFrac) {
        let dm = dm.clamp(0.0, 0.25 * self.mass);
        let h = CP * self.temperature();
        let mix = MixFrac {
            fuel: (self.fuel / self.mass).clamp(0.0, 1.0),
            o2: (self.o2 / self.mass).clamp(0.0, 1.0),
        };
        self.dm -= dm;
        self.de -= dm * h;
        self.dfuel -= dm * mix.fuel;
        self.do2 -= dm * mix.o2;
        (dm, h, mix)
    }

    /// Queue arrival of `dm` kg carrying `h_per_kg` enthalpy.
    pub fn deposit(&mut self, dm: f64, h_per_kg: f64, mix: MixFrac) {
        self.dm += dm;
        self.de += dm * h_per_kg;
        self.dfuel += dm * mix.fuel.clamp(0.0, 1.0);
        self.do2 += dm * mix.o2.clamp(0.0, 1.0);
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
        self.fuel = (self.fuel + self.dfuel).clamp(0.0, self.mass);
        self.o2 = (self.o2 + self.do2).clamp(0.0, (self.mass - self.fuel).max(0.0));
        self.dm = 0.0;
        self.de = 0.0;
        self.dfuel = 0.0;
        self.do2 = 0.0;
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

/// Per-step mass that exactly equalizes two volumes' pressures when moved
/// from `from` to `to` carrying enthalpy cp·T_from (the analog of the
/// reference's pressureEquilibriumMaxFlow): moving dm changes the pressures
/// to (γ−1)(E_f − dm·cp·T_f)/V_f and (γ−1)(E_t + dm·cp·T_f)/V_t.
fn equalizing_mass(from: &Volume, to: &Volume) -> f64 {
    (from.energy * to.geom - to.energy * from.geom)
        / (CP * from.temperature() * (from.geom + to.geom))
}

/// Exchange gas between two volumes through an orifice for one step, never
/// moving past pressure equality within the step (explicit-integration guard
/// for big valve areas into near-TDC chamber volumes).
/// Returns the signed mass flow rate `a → b` in kg/s.
pub fn exchange(a: &mut Volume, b: &mut Volume, area: f64, cd: f64, dt: f64) -> f64 {
    let (pa, pb) = (a.pressure(), b.pressure());
    if pa >= pb {
        let mdot = orifice_mass_flow(pa, a.temperature(), pb, area, cd);
        let dm = (mdot * dt).min(equalizing_mass(a, b).max(0.0));
        transfer(a, b, dm);
        dm / dt
    } else {
        let mdot = orifice_mass_flow(pb, b.temperature(), pa, area, cd);
        let dm = (mdot * dt).min(equalizing_mass(b, a).max(0.0));
        transfer(b, a, dm);
        -dm / dt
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
    /// Heat released per kg of *fuel* that autoignites in a hot cell (decel
    /// pops and burble). Zero disables afterburn.
    q_afterburn: f64,
    /// Stoichiometric O2:fuel mass ratio for afterburn (see `ofr_stoich`).
    ofr: f64,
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

/// Autoignition of unburned fuel in a hot volume (exhaust afterfire).
/// `AFTERBURN_RATE` consumes a fraction of the cell's *fuel* per second and
/// `q_per_kg_fuel` is per kg fuel — the heat rate matches the old per-charge
/// accounting (the fuel pool is 1/(1+afr) of the charge, q is (1+afr)×).
/// O2-limited via `react`: a rich slug cannot burn to completion.
pub fn afterburn(v: &mut Volume, ofr: f64, q_per_kg_fuel: f64, dt: f64) {
    if q_per_kg_fuel > 0.0 && v.fuel > 1e-12 {
        let t = v.temperature();
        if t > AFTERBURN_TEMP && t < AFTERBURN_T_CAP {
            let dm = v.fuel * (AFTERBURN_RATE * dt).min(1.0);
            let dm_cap = v.mass * CV * (AFTERBURN_T_CAP - t) / q_per_kg_fuel;
            v.react(dm.min(dm_cap.max(0.0)), ofr, q_per_kg_fuel);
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
    pub fn new(length: f64, diameter: f64, q_afterburn: f64, ofr: f64) -> Result<Self, String> {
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
            ofr,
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
            afterburn(cell, self.ofr, self.q_afterburn, dt);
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
    let fuel_frac = (from.fuel / from.mass).clamp(0.0, 1.0);
    let o2_frac = (from.o2 / from.mass).clamp(0.0, 1.0);
    from.dm -= dm;
    from.de -= dm * h;
    from.dfuel -= dm * fuel_frac;
    from.do2 -= dm * o2_frac;
    to.dm += dm;
    to.de += dm * h;
    to.dfuel += dm * fuel_frac;
    to.do2 += dm * o2_frac;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn withdraw_deposit_round_trip_conserves() {
        let mut a = Volume::new(1e-3, 2.0 * P_ATM, 600.0);
        let mut b = Volume::new_ambient(1e-3);
        let (m0, e0) = (a.mass + b.mass, a.energy + b.energy);
        let (dm, h, mix) = a.withdraw(1e-4);
        b.deposit(dm, h, mix);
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
        let (dm, h, mix) = a.withdraw(1e-5);
        let work_per_kg = 50_000.0;
        b.deposit(dm, h + work_per_kg, mix);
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
        let mut pipe = Pipe::new(0.5, 0.04, 0.0, ofr_stoich(14.7)).unwrap();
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
        let mut pipe = Pipe::new(length, 0.05, 0.0, ofr_stoich(14.7)).unwrap();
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
    fn react_is_fuel_and_o2_limited() {
        let ofr = ofr_stoich(14.7); // ≈ 3.41 kg O2 per kg fuel
        // Fuel-limited: plenty of O2.
        let mut v = Volume::new_ambient(1e-3);
        v.fuel = 1e-6;
        let burned = v.react(1.0, ofr, 44e6);
        v.apply();
        assert!((burned - 1e-6).abs() < 1e-18);
        assert!(v.fuel < 1e-15, "all fuel consumed");
        // O2-limited: rich charge cannot burn out.
        let mut v = Volume::new_ambient(1e-3);
        let o2_0 = v.o2;
        v.fuel = v.o2; // far richer than stoich
        let burned = v.react(v.fuel, ofr, 44e6);
        v.apply();
        assert!((burned - o2_0 / ofr).abs() < 1e-15, "O2 caps the burn");
        assert!(v.fuel > 1e-9, "unburned fuel remains");
        assert!(v.o2 < 1e-12, "O2 exhausted");
    }

    #[test]
    fn transfer_carries_species_conservatively() {
        let mut a = Volume::new(1e-3, 2.0 * P_ATM, 600.0);
        a.fuel = 0.1 * a.mass;
        a.o2 = 0.2 * a.mass;
        let mut b = Volume::new_ambient(1e-3);
        let (f0, o0) = (a.fuel + b.fuel, a.o2 + b.o2);
        for _ in 0..200 {
            exchange(&mut a, &mut b, 1e-4, 0.7, 1.0 / 48_000.0);
            a.apply();
            b.apply();
        }
        assert!((a.fuel + b.fuel - f0).abs() < 1e-12);
        assert!((a.o2 + b.o2 - o0).abs() < 1e-12);
        assert!(b.fuel > 0.0, "species advected");
    }

    #[test]
    fn ambient_is_air() {
        let v = Volume::new_ambient(1.0);
        assert_eq!(v.fuel, 0.0);
        assert!((v.o2 / v.mass - O2_MASS_FRAC_AIR).abs() < 1e-12);
    }

    #[test]
    fn adiabatic_compression_work_matches_energy() {
        // Compress a sealed volume to half size in many small steps, doing
        // piston work bookkeeping exactly as Engine::set_crank does.
        let mut v = Volume::new(1e-3, P_ATM, T_ATM);
        let (mut work, e0) = (0.0, v.energy);
        let steps = 20_000;
        for i in 0..steps {
            let g_new = 1e-3 * (1.0 - 0.5 * (i + 1) as f64 / steps as f64);
            let p = v.pressure();
            let dv = g_new - v.geom;
            v.energy -= p * dv;
            work -= p * dv;
            v.geom = g_new;
        }
        // Bookkeeping identity is exact by construction:
        assert!((v.energy - e0 - work).abs() < 1e-9);
        // And the end state matches the analytic adiabat p·V^γ = const:
        let p_expect = P_ATM * (1e-3 / v.geom).powf(GAMMA);
        assert!(
            (v.pressure() - p_expect).abs() / p_expect < 1e-3,
            "adiabat: {} vs {}",
            v.pressure(),
            p_expect
        );
    }

    #[test]
    fn ideal_gas_identity_holds() {
        for &(p, t) in &[(P_ATM, T_ATM), (3.0 * P_ATM, 900.0), (0.4 * P_ATM, 320.0)] {
            let v = Volume::new(2e-3, p, t);
            assert!(
                (v.pressure() * v.geom - v.mass * R_AIR * v.temperature()).abs() / (p * 2e-3)
                    < 1e-12
            );
            assert!((v.pressure() - p).abs() / p < 1e-12);
            assert!((v.temperature() - t).abs() / t < 1e-12);
        }
    }

    #[test]
    fn exchange_run_to_equalization_conserves_everything() {
        let mut a = Volume::new(5e-4, 4.0 * P_ATM, 1200.0);
        a.fuel = 0.05 * a.mass;
        a.o2 = 0.15 * a.mass;
        let mut b = Volume::new(2e-3, P_ATM, T_ATM);
        let (m0, e0) = (a.mass + b.mass, a.energy + b.energy);
        let (f0, o0) = (a.fuel + b.fuel, a.o2 + b.o2);
        for _ in 0..200_000 {
            exchange(&mut a, &mut b, 5e-5, 0.7, 1.0 / 48_000.0);
            a.apply();
            b.apply();
        }
        assert!((a.mass + b.mass - m0).abs() / m0 < 1e-12);
        assert!((a.energy + b.energy - e0).abs() / e0 < 1e-9);
        assert!((a.fuel + b.fuel - f0).abs() < 1e-12);
        assert!((a.o2 + b.o2 - o0).abs() < 1e-12);
        assert!((a.pressure() - b.pressure()).abs() < 500.0, "fully equalized");
    }

    #[test]
    fn one_giant_step_cannot_overshoot_equalization() {
        // Enormous orifice into a tiny receiver (a near-TDC chamber), long
        // dt: even the 0.25·mass transfer cap lets hot donor gas slam the
        // receiver far past pressure equality in a single step.
        let mut a = Volume::new(1e-4, 6.0 * P_ATM, 1500.0);
        let mut b = Volume::new(1e-6, P_ATM, T_ATM);
        exchange(&mut a, &mut b, 1e-2, 1.0, 1e-3);
        a.apply();
        b.apply();
        assert!(
            a.pressure() >= b.pressure() - 1.0,
            "donor may reach but never undershoot the receiver: {} vs {}",
            a.pressure(),
            b.pressure()
        );
    }

    #[test]
    fn react_conserves_mass_and_element_ratio() {
        let ofr = ofr_stoich(14.7);
        let mut v = Volume::new(1e-3, 5.0 * P_ATM, 800.0);
        v.fuel = 0.04 * v.mass;
        v.o2 = 0.2 * v.mass;
        let (m0, f0, o0) = (v.mass, v.fuel, v.o2);
        let burned = v.react(0.5 * f0, ofr, 44e6);
        v.apply();
        assert!((v.mass - m0).abs() < 1e-15, "react moves no mass");
        assert!((f0 - v.fuel - burned).abs() < 1e-15);
        assert!(
            (o0 - v.o2 - burned * ofr).abs() < 1e-15,
            "O2 consumed at stoich ratio"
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
