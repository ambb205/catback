use crate::combustion::Combustion;
use crate::config::EngineConfig;
use crate::gas::{self, Volume, P_ATM, T_ATM};
use crate::mechanism::{self, Mechanism, CYCLE};
use crate::valvetrain::Valve;
use crate::wrap;
use std::f64::consts::{PI, TAU};

// Crude wall heat loss, per second: dU = -rate · m · cv · (T - T_wall).
// Placeholder for a proper Woschni-style model; tuned for plausible thermal efficiency.
const WALL_TEMP: f64 = 450.0;
const CHAMBER_COOL_RATE: f64 = 18.0;
const PLENUM_COOL_RATE: f64 = 4.0;
const THROTTLE_CD: f64 = 0.75;
const THROTTLE_SLEW: f64 = 8.0; // fraction per second, smooths input zipper
/// Blowdown jet turbulence: relative modulation of the effective exhaust
/// valve area. A valve jet is strongly turbulent (intensity ~20-40% near the
/// vena contracta); without it every regime where combustion pulses are weak
/// collapses to a pure pumping tone — a synthesizer, not an engine. Injecting
/// the noise at the valve, per cylinder, lets the header/collector/muffler
/// filter it like any other wave, so it stays consistent across engine builds.
const JET_TURBULENCE: f64 = 0.3;
/// IAC valve: max extra area as a fraction of the throttle bore, and its slew rate.
const IAC_MAX_FRAC: f64 = 0.06;
const IAC_SLEW: f64 = 2.5;

#[derive(Clone, Copy, Debug, Default)]
pub struct Inputs {
    pub throttle: f64,
    pub ignition: bool,
    pub starter: bool,
}

#[derive(Clone, Debug, Default)]
pub struct Gauges {
    pub rpm: f64,
    pub map_kpa: f64,
    pub torque_nm: f64,
    pub throttle: f64,
    pub ignition: bool,
    pub starter: bool,
    pub rev_limit_rpm: f64,
}

/// Per-frame snapshot for the engine view (see `Engine::view`).
#[derive(Clone, Debug, Default)]
pub struct ViewState {
    pub theta: f64,
    pub omega: f64,
    pub mech: crate::mechanism::DrawInfo,
    /// (open, duration) in cycle radians.
    pub intake_window: (f64, f64),
    pub exhaust_window: (f64, f64),
    /// Per chamber: (temperature K, pressure Pa).
    pub chambers: Vec<(f32, f32)>,
    pub banks: Vec<BankView>,
}

#[derive(Clone, Debug, Default)]
pub struct BankView {
    pub collector_t: f32,
    /// Per pipe cell: (temperature K, pressure Pa).
    pub pipe_cells: Vec<(f32, f32)>,
    pub muffler_t: Option<f32>,
}

struct ExhaustBank {
    /// One header tube per cylinder in this bank: (chamber index, pipe).
    primaries: Vec<(usize, gas::Pipe)>,
    collector: Volume,
    pipe: gas::Pipe,
    /// Expansion chamber + exit tailpipe; `None` = straight pipe to ambient.
    muffler: Option<(Volume, gas::Pipe)>,
}

/// A running engine: mechanism + fixed-wiring gas network + combustion.
///
/// The gas wiring (ambient → throttle → plenum → intake valves → chambers →
/// exhaust valves → collector → tailpipe → ambient) is hardcoded for v1; when
/// forced induction lands this becomes a configurable graph (ADR-0003).
pub struct Engine {
    pub name: String,
    mech: Box<dyn Mechanism>,
    theta: f64,
    omega: f64,

    ambient: Volume,
    plenum: Volume,
    /// One intake runner per chamber (plenum → valve end).
    runners: Vec<gas::Pipe>,
    banks: Vec<ExhaustBank>,
    chambers: Vec<Volume>,
    intake_valve: Valve,
    exhaust_valve: Valve,
    throttle_area: f64,
    idle_bleed: f64,
    idle_rpm_target: f64,
    /// Idle air control valve opening, 0..1 (proportional on rpm sag, slewed).
    iac: f64,
    combustion: Combustion,

    inertia: f64,
    fric_const: f64,
    fric_visc: f64,
    starter_torque: f64,
    starter_max: f64,
    rev_limit_rpm: f64,

    pub inputs: Inputs,
    throttle_actual: f64,
    /// Deceleration fuel cutoff (DFCO): closed throttle at speed = no fuel,
    /// like any EFI car. Without it every overrun cycle pumps combustible
    /// mixture into the hot exhaust and decel becomes a continuous explosion.
    fuel_cut: bool,
    /// Seconds until the next overrun re-light window opens (see `step`).
    relight_timer: f64,
    /// Seconds of fueling left in the current re-light window.
    relight_window: f64,
    /// xorshift64* state for re-light scheduling and blowdown turbulence;
    /// fixed seed keeps runs reproducible.
    rng: u64,
    /// Per-chamber white noise draw for this step's blowdown jets.
    jet_w: Vec<f64>,
    torque_ema: f64,
}

fn xorshift_unit(rng: &mut u64) -> f64 {
    *rng ^= *rng << 13;
    *rng ^= *rng >> 7;
    *rng ^= *rng << 17;
    (*rng >> 11) as f64 / (1u64 << 53) as f64
}

impl Engine {
    pub fn from_config(cfg: &EngineConfig) -> Result<Self, String> {
        let mech = mechanism::build(&cfg.mechanism)?;
        let n = mech.chamber_count();
        if cfg.intake.plenum_volume_l <= 0.0 {
            return Err("plenum volume must be positive".into());
        }
        let mut assigned = vec![false; n];
        for bank in &cfg.exhaust.banks {
            if bank.collector_volume_l <= 0.0 {
                return Err("collector volume must be positive".into());
            }
            for &ci in &bank.cylinders {
                if ci >= n {
                    return Err(format!(
                        "exhaust bank references cylinder {ci}, engine has {n}"
                    ));
                }
                if std::mem::replace(&mut assigned[ci], true) {
                    return Err(format!(
                        "cylinder {ci} appears in more than one exhaust bank"
                    ));
                }
            }
        }
        if let Some(missing) = assigned.iter().position(|a| !a) {
            return Err(format!("cylinder {missing} is not in any exhaust bank"));
        }
        // Same per-kg heat release as in-cylinder combustion, reused for afterburn.
        let q_charge =
            cfg.fuel.lhv_mj_per_kg * 1e6 / (1.0 + cfg.fuel.afr) * cfg.fuel.combustion_efficiency;
        let banks = cfg
            .exhaust
            .banks
            .iter()
            .map(|b| {
                Ok(ExhaustBank {
                    primaries: b
                        .cylinders
                        .iter()
                        .map(|&ci| {
                            Ok((
                                ci,
                                gas::Pipe::new(
                                    b.primary.length_m,
                                    b.primary.diameter_mm / 1000.0,
                                    q_charge,
                                )?,
                            ))
                        })
                        .collect::<Result<Vec<_>, String>>()?,
                    collector: Volume::new_ambient(b.collector_volume_l / 1000.0),
                    pipe: gas::Pipe::new(b.pipe.length_m, b.pipe.diameter_mm / 1000.0, q_charge)?,
                    muffler: b
                        .muffler
                        .as_ref()
                        .map(|m| {
                            if m.volume_l <= 0.0 {
                                return Err("muffler volume must be positive".to_string());
                            }
                            Ok((
                                Volume::new_ambient(m.volume_l / 1000.0),
                                gas::Pipe::new(
                                    m.tailpipe.length_m,
                                    m.tailpipe.diameter_mm / 1000.0,
                                    q_charge,
                                )?,
                            ))
                        })
                        .transpose()?,
                })
            })
            .collect::<Result<Vec<_>, String>>()?;
        // No afterburn on the intake side: overlap reversion would otherwise
        // light a continuous fire in the runner and starve the engine.
        let runners = (0..n)
            .map(|_| {
                gas::Pipe::new(
                    cfg.intake.runner.length_m,
                    cfg.intake.runner.diameter_mm / 1000.0,
                    0.0,
                )
            })
            .collect::<Result<Vec<_>, String>>()?;
        let throttle_d = cfg.intake.throttle_diameter_mm / 1000.0;
        let chambers = (0..n)
            .map(|i| {
                let mut v = Volume::new_ambient(mech.volume(i, 0.0));
                v.geom = mech.volume(i, 0.0);
                v
            })
            .collect();
        Ok(Self {
            name: cfg.name.clone(),
            theta: 0.0,
            omega: 0.0,
            ambient: Volume::new_ambient(1000.0),
            plenum: Volume::new_ambient(cfg.intake.plenum_volume_l / 1000.0),
            runners,
            banks,
            chambers,
            intake_valve: Valve::from_config(&cfg.valvetrain.intake)?,
            exhaust_valve: Valve::from_config(&cfg.valvetrain.exhaust)?,
            throttle_area: PI / 4.0 * throttle_d * throttle_d,
            idle_bleed: cfg.intake.idle_bleed,
            idle_rpm_target: cfg.intake.idle_rpm_target,
            iac: 0.0,
            combustion: Combustion::new(&cfg.ignition, &cfg.fuel, n),
            inertia: cfg.crank.inertia_kgm2,
            fric_const: cfg.crank.friction_constant_nm,
            fric_visc: cfg.crank.friction_viscous_nms,
            starter_torque: cfg.starter.torque_nm,
            starter_max: cfg.starter.max_rpm * TAU / 60.0,
            rev_limit_rpm: cfg.ignition.rev_limit_rpm,
            inputs: Inputs::default(),
            throttle_actual: 0.0,
            fuel_cut: false,
            relight_timer: 0.0,
            relight_window: 0.0,
            rng: 0xA076_1D64_78BD_642F,
            jet_w: vec![0.0; n],
            torque_ema: 0.0,
            mech,
        })
    }

    /// Preserve rotation and driver inputs across a hot reload; gas state restarts ambient.
    pub fn carry_from(&mut self, old: &Engine) {
        self.theta = old.theta;
        self.omega = old.omega;
        self.inputs = old.inputs;
        self.throttle_actual = old.throttle_actual;
    }

    pub fn rpm(&self) -> f64 {
        self.omega * 60.0 / TAU
    }

    fn rand_unit(&mut self) -> f64 {
        xorshift_unit(&mut self.rng)
    }

    /// Crank state `(θ, ω)`. The engine never integrates these itself — the
    /// Powertrain solver owns every rotational DOF (ADR-0007).
    pub fn crank(&self) -> (f64, f64) {
        (self.theta, self.omega)
    }

    pub fn inertia(&self) -> f64 {
        self.inertia
    }

    /// Move the crank to its post-integration state and apply piston work on
    /// the gas (chamber volumes follow the new angle). The Powertrain solver
    /// calls this exactly once after each `step_gas`.
    pub fn set_crank(&mut self, theta: f64, omega: f64) {
        self.theta = theta;
        self.omega = omega;
        for i in 0..self.chambers.len() {
            let ch = &mut self.chambers[i];
            let v_new = self.mech.volume(i, self.theta);
            ch.energy -= ch.pressure() * (v_new - ch.geom);
            ch.geom = v_new;
        }
    }

    /// Advance the gas network and combustion one step of `dt` seconds at the
    /// current crank state, without moving the crank. Returns (net shaft
    /// torque Nm = gas − friction + starter, tailpipe mass flow kg/s — the
    /// raw audio source signal, ADR-0001).
    pub fn step_gas(&mut self, dt: f64) -> (f64, f64) {
        let slew = THROTTLE_SLEW * dt;
        self.throttle_actual +=
            (self.inputs.throttle.clamp(0.0, 1.0) - self.throttle_actual).clamp(-slew, slew);

        // DFCO with hysteresis, keyed to the *commanded* throttle. Keying it
        // to the slewed opening left ~120 ms of fueling into a closing
        // throttle at speed — those increasingly dilute charges misfired and
        // dumped into the hot exhaust, so every lift began with an explosion
        // louder than WOT. The pedal is the ECU's signal; cut with it.
        let rpm = self.rpm();
        let pedal = self.inputs.throttle.clamp(0.0, 1.0);
        if self.fuel_cut {
            if pedal > 0.05 || rpm < 1500.0 {
                self.fuel_cut = false;
                self.relight_window = 0.0;
            }
        } else if pedal < 0.02 && rpm > 2200.0 {
            self.fuel_cut = true;
            self.relight_timer = 0.25; // settle before the first crackle
        }

        // Overrun re-light: a fully motored engine collapses to a bare pumping
        // tone at 6x the cycle frequency — a trumpet note, not a car. Real
        // overrun crackles: fuel reinstatement blips and residuals re-light
        // sporadically, and at overrun dilution those charges misfire into
        // the hot exhaust as burble. Admit a couple of cycles' worth of
        // charge at random intervals — rate-limited, unlike the continuous
        // overrun fueling that made decel one long explosion.
        if self.fuel_cut && self.omega > 1.0 {
            self.relight_timer -= dt;
            if self.relight_timer <= 0.0 {
                self.relight_window = 2.0 * CYCLE / self.omega;
                self.relight_timer = 0.15 + 0.45 * self.rand_unit();
            }
        }
        let fueling = if self.fuel_cut {
            self.relight_window > 0.0
        } else {
            true
        };
        self.relight_window = (self.relight_window - dt).max(0.0);

        // Ambient is an infinite reservoir; inflow is combustible premixed
        // charge only when fueling (premixed-charge assumption + DFCO).
        self.ambient = Volume::new_ambient(1000.0);
        self.ambient.fresh = if fueling { self.ambient.mass } else { 0.0 };

        let theta_prev = self.theta;

        // Idle air control: proportional on rpm sag below target, slew-limited.
        let sag = (self.idle_rpm_target - self.rpm()) / self.idle_rpm_target.max(1.0);
        let iac_target = (sag * 4.0).clamp(0.0, 1.0);
        let iac_slew = IAC_SLEW * dt;
        self.iac += (iac_target - self.iac).clamp(-iac_slew, iac_slew);

        // Gas exchange.
        let thr_area = self.throttle_area
            * (self.idle_bleed + (1.0 - self.idle_bleed) * self.throttle_actual)
            + self.throttle_area * IAC_MAX_FRAC * self.iac;
        gas::exchange(
            &mut self.ambient,
            &mut self.plenum,
            thr_area,
            THROTTLE_CD,
            dt,
        );
        // Intake: plenum → runner (inertial inlet) … runner outlet → valve → chamber.
        for i in 0..self.chambers.len() {
            let phi = wrap(self.theta - self.mech.fire_angle(i), CYCLE);
            let a_in = self.intake_valve.area(phi);
            if a_in > 0.0 {
                gas::exchange(
                    self.runners[i].outlet_mut(),
                    &mut self.chambers[i],
                    a_in,
                    self.intake_valve.cd,
                    dt,
                );
            }
            self.runners[i].step(Some(&mut self.plenum), None, dt);
        }
        // Exhaust: chamber → valve → primary (closed at valve end) → collector → pipe → out.
        // Fresh white noise per cylinder per step for the blowdown jets;
        // drawn before the bank loop so the borrows stay disjoint.
        for w in &mut self.jet_w {
            *w = 2.0 * xorshift_unit(&mut self.rng) - 1.0;
        }
        let mut tail_flow = 0.0;
        for bank in &mut self.banks {
            for (i, primary) in &mut bank.primaries {
                let phi = wrap(self.theta - self.mech.fire_angle(*i), CYCLE);
                let a_ex = self.exhaust_valve.area(phi);
                if a_ex > 0.0 {
                    let a_turb = a_ex * (1.0 + JET_TURBULENCE * self.jet_w[*i]);
                    gas::exchange(
                        &mut self.chambers[*i],
                        primary.inlet_mut(),
                        a_turb,
                        self.exhaust_valve.cd,
                        dt,
                    );
                }
                primary.step(None, Some(&mut bank.collector), dt);
            }
            gas::afterburn(&mut bank.collector, self.combustion.q_per_kg(), dt);
            match &mut bank.muffler {
                Some((chamber, tailpipe)) => {
                    bank.pipe.step(Some(&mut bank.collector), Some(chamber), dt);
                    gas::afterburn(chamber, self.combustion.q_per_kg(), dt);
                    tail_flow += tailpipe.step(Some(chamber), Some(&mut self.ambient), dt);
                }
                None => {
                    tail_flow +=
                        bank.pipe
                            .step(Some(&mut bank.collector), Some(&mut self.ambient), dt);
                }
            }
        }

        // Combustion and wall heat loss.
        for i in 0..self.chambers.len() {
            let fire = self.mech.fire_angle(i);
            let phi_prev = wrap(theta_prev - fire, CYCLE);
            let phi = phi_prev + self.omega * dt;
            self.combustion.step(
                i,
                phi_prev,
                phi,
                &mut self.chambers[i],
                self.inputs.ignition,
                self.omega,
            );
            let ch = &mut self.chambers[i];
            let t = ch.temperature();
            if t > WALL_TEMP {
                ch.add_heat(-CHAMBER_COOL_RATE * ch.mass * gas::CV * (t - WALL_TEMP) * dt);
            }
        }
        let plena = std::iter::once(&mut self.plenum).chain(self.banks.iter_mut().flat_map(|b| {
            std::iter::once(&mut b.collector).chain(b.muffler.as_mut().map(|(v, _)| v))
        }));
        for plenum in plena {
            let t = plenum.temperature();
            plenum.add_heat(-PLENUM_COOL_RATE * plenum.mass * gas::CV * (t - T_ATM) * dt);
            plenum.apply();
        }
        for ch in &mut self.chambers {
            ch.apply();
        }

        // Torque by virtual work (ADR-0002). The crank DOF itself is
        // integrated by the Powertrain solver, not here (ADR-0007).
        let mut t_gas = 0.0;
        for i in 0..self.chambers.len() {
            t_gas += (self.chambers[i].pressure() - P_ATM) * self.mech.dv_dtheta(i, self.theta);
        }
        // tanh gives friction a smooth sign so the crank can settle at rest.
        let smooth_sign = (self.omega * 2.0).tanh();
        let t_friction = self.fric_const * smooth_sign + self.fric_visc * self.omega;
        let t_starter = if self.inputs.starter && self.omega < self.starter_max {
            self.starter_torque
        } else {
            0.0
        };

        let ema = (dt / 0.3).min(1.0);
        self.torque_ema += ((t_gas - t_friction) - self.torque_ema) * ema;

        (t_gas - t_friction + t_starter, tail_flow)
    }

    /// Everything the engine view needs for one frame, renderer-agnostic.
    pub fn view(&self) -> ViewState {
        ViewState {
            theta: self.theta,
            omega: self.omega,
            mech: self.mech.draw_info(),
            intake_window: self.intake_valve.window(),
            exhaust_window: self.exhaust_valve.window(),
            chambers: self
                .chambers
                .iter()
                .map(|c| (c.temperature() as f32, c.pressure() as f32))
                .collect(),
            banks: self
                .banks
                .iter()
                .map(|b| {
                    let mut pipe_cells = Vec::new();
                    b.pipe.sample_cells(&mut pipe_cells);
                    BankView {
                        collector_t: b.collector.temperature() as f32,
                        pipe_cells,
                        muffler_t: b.muffler.as_ref().map(|(v, _)| v.temperature() as f32),
                    }
                })
                .collect(),
        }
    }

    pub fn gauges(&self) -> Gauges {
        Gauges {
            rpm: self.rpm(),
            map_kpa: self.plenum.pressure() / 1000.0,
            torque_nm: self.torque_ema,
            throttle: self.throttle_actual,
            ignition: self.inputs.ignition,
            starter: self.inputs.starter,
            rev_limit_rpm: self.rev_limit_rpm,
        }
    }
}
