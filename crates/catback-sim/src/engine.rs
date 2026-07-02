use crate::combustion::Combustion;
use crate::config::EngineConfig;
use crate::gas::{self, Volume, P_ATM, T_ATM};
use crate::mechanism::{self, Mechanism, CYCLE};
use crate::turbo::Turbo;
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
/// Per-event exhaust blowdown variability: each valve opening draws one gain
/// for its whole puff. Per-step jet noise averages out within a puff, so a
/// motored (DFCO) engine still collapsed to a laser-pure pumping tone; real
/// engines vary cycle-to-cycle (residuals, seating), which smears that comb
/// line into sidebands. Fired blowdowns are dominated by combustion
/// variability, so this mostly shapes overrun.
const EVENT_JITTER: f64 = 0.15;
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
    /// Commanded air:fuel ratio and equivalence ratio at chamber 0's last spark.
    pub afr: f64,
    pub phi: f64,
    /// Injector flow (g/s) and trip total (g).
    pub fuel_gs: f64,
    pub fuel_total_g: f64,
    /// `Some` when the engine has a Turbo.
    pub turbo: Option<TurboState>,
}

/// Aggregated turbo telemetry for gauges, harnesses, and the audio keys.
#[derive(Clone, Debug, Default)]
pub struct TurboState {
    pub shaft_rpm: f64,
    pub shaft_rpm_max: f64,
    /// Charge Volume gauge pressure, kPa (the plenum is the driver's gauge).
    pub boost_kpa: f64,
    pub boost_target_kpa: f64,
    /// Whine key, 0..1 (max across turbos).
    pub load: f64,
    pub vent_kgs: f64,
    /// Surge backflow magnitude, kg/s (summed): the flutter key.
    pub surge_kgs: f64,
    pub outlet_t: f64,
    pub wastegate: f64,
    /// True when every BOV present recirculates (chain quiets the vent voice).
    pub recirc: bool,
}

/// A virtual microphone position in the Gas Network, for isolating where a
/// sound is born vs where it is amplified. `TailFlow` is the normal audio
/// source — summed tailpipe exit mass flow, what radiates to the far field
/// (ADR-0001). Every other tap listens to the gauge pressure *inside* one
/// node, scaled to the chain's nominal input range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MicTap {
    /// Default audio source: summed collector pressure (see `audio_signal`).
    HeaderSum,
    /// Summed tailpipe exit mass flow (the pre-ADR-0010 far-field source).
    TailFlow,
    Plenum,
    /// Charge Volume (between compressor and throttle) — Boost lives here.
    Charge,
    /// Intake runner of cylinder 1, valve (closed) end — the quarter-wave antinode.
    Runner,
    /// Inside chamber 1. Compression dominates; scaled far down.
    Chamber,
    /// The bank's first primary, valve end.
    Primary(usize),
    Collector(usize),
    /// Turbine outlet of a bank: the turbo bank's audio node (ADR-0012).
    TurbineOut(usize),
    /// Main exhaust pipe at a percentage of its length.
    Pipe(usize, u8),
    /// Muffler expansion chamber.
    Muffler(usize),
    /// Last cell before ambient: tailpipe exit if muffled, else pipe outlet.
    TailExit(usize),
}

/// Pressure-tap scaling: 10 kPa of AC ≈ 0.1 signal, comparable to tailpipe
/// flow amplitudes, so the chain and knobs behave the same on every tap.
const MIC_P_SCALE: f64 = 1e-5;
/// Chamber compression swings tens of bar; scale so peaks land near ±1.
const MIC_CHAMBER_SCALE: f64 = 2e-7;

/// 512-bin cycle-angle traces (running averages, engine-sim's dyno-cluster
/// pattern): chamber 0's pressure/volume plus total shaft torque. Bin 0 is
/// chamber 0's firing TDC.
#[derive(Clone, Debug, Default)]
pub struct CycleTrace {
    pub p: Vec<f32>,
    pub v: Vec<f32>,
    pub torque: Vec<f32>,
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
    pub turbo: Option<TurboBankView>,
}

/// Per-bank turbo snapshot for the engine view.
#[derive(Clone, Debug, Default)]
pub struct TurboBankView {
    pub shaft_rpm: f32,
    /// Turbine-outlet temperature — the housing glow.
    pub outlet_t: f32,
    /// BOV + surge flow, kg/s — the puff.
    pub vent: f32,
}

struct ExhaustBank {
    /// One header tube per cylinder in this bank: (chamber index, pipe).
    primaries: Vec<(usize, gas::Pipe)>,
    collector: Volume,
    pipe: gas::Pipe,
    /// Expansion chamber + exit tailpipe; `None` = straight pipe to ambient.
    muffler: Option<(Volume, gas::Pipe)>,
    /// Turbine + shaft + this bank's compressor (ADR-0011); the compressor
    /// feeds the engine's shared `charge` volume.
    turbo: Option<Turbo>,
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
    /// Shared Charge Volume when any bank has a Turbo (intercooler + piping);
    /// the throttle draws from it instead of ambient. `None` = NA: today's
    /// exact wiring, zero new elements.
    charge: Option<Volume>,
    /// Intercooler strength: charge cools toward ambient at this rate (1/s).
    charge_cool_rate: f64,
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
    /// Air:fuel mass ratio the injection targets (live input — boost
    /// enrichment or lean cruise logic moves it later).
    pub afr: f64,
    /// Stoichiometric O2:fuel ratio and per-kg-fuel heat, for afterburn.
    ofr: f64,
    q_fuel: f64,
    /// Injector flow EMA (kg/s) and trip total (kg).
    fuel_flow: f64,
    fuel_total: f64,

    inertia: f64,
    fric_const: f64,
    fric_visc: f64,
    /// Chen–Flynn load friction (Nm/bar of peak cylinder pressure).
    fric_load: f64,
    /// Per-chamber running peak gauge pressure over the current cycle (Pa).
    peak_cur: Vec<f64>,
    /// Mean per-chamber cycle-peak pressure, EMA ≈ 2 cycles (bar gauge).
    p_peak_ema_bar: f64,
    starter_torque: f64,
    starter_max: f64,
    rev_limit_rpm: f64,

    pub inputs: Inputs,
    throttle_actual: f64,
    /// xorshift64* state for blowdown turbulence and event jitter;
    /// fixed seed keeps runs reproducible.
    rng: u64,
    /// Per-chamber white noise draw for this step's blowdown jets.
    jet_w: Vec<f64>,
    /// Per-chamber blowdown-event gain, drawn once per valve opening.
    evt_gain: Vec<f64>,
    /// Whether each exhaust valve was open last step (event-edge detect).
    evt_open: Vec<bool>,
    torque_ema: f64,
    /// Cycle sampler bins (chamber-0 P/V, total torque) + first-visit flags.
    trace_p: Vec<f64>,
    trace_v: Vec<f64>,
    trace_tq: Vec<f64>,
    trace_seen: Vec<bool>,
}

/// Cycle sampler resolution (bins over the 720° cycle).
const TRACE_BINS: usize = 512;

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
        // Same per-kg-of-fuel heat release as in-cylinder combustion, reused
        // for exhaust afterburn (ADR-0013).
        let afr = cfg.fuel.afr;
        let ofr = gas::ofr_stoich(afr);
        let q_fuel = cfg.fuel.lhv_mj_per_kg * 1e6 * cfg.fuel.combustion_efficiency;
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
                                    q_fuel,
                                    ofr,
                                )?,
                            ))
                        })
                        .collect::<Result<Vec<_>, String>>()?,
                    collector: Volume::new_ambient(b.collector_volume_l / 1000.0),
                    pipe: gas::Pipe::new(
                        b.pipe.length_m,
                        b.pipe.diameter_mm / 1000.0,
                        q_fuel,
                        ofr,
                    )?,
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
                                    q_fuel,
                                    ofr,
                                )?,
                            ))
                        })
                        .transpose()?,
                    turbo: b.turbo.as_ref().map(Turbo::from_config).transpose()?,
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
                    ofr,
                )
            })
            .collect::<Result<Vec<_>, String>>()?;
        let throttle_d = cfg.intake.throttle_diameter_mm / 1000.0;
        // One shared Charge Volume for however many turbos exist (twins on a
        // V8 both feed it); sized by the first turbo config found.
        let turbo_cfgs: Vec<_> = cfg
            .exhaust
            .banks
            .iter()
            .filter_map(|b| b.turbo.as_ref())
            .collect();
        let (charge, charge_cool_rate) = match turbo_cfgs.first() {
            Some(tc) => {
                if tc.charge_volume_l <= 0.0 {
                    return Err("turbo charge_volume_l must be positive".into());
                }
                (
                    Some(Volume::new_ambient(tc.charge_volume_l / 1000.0)),
                    12.0 * tc.intercooler_effectiveness.clamp(0.0, 1.0),
                )
            }
            None => (None, 0.0),
        };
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
            charge,
            charge_cool_rate,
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
            afr,
            ofr,
            q_fuel,
            fuel_flow: 0.0,
            fuel_total: 0.0,
            inertia: cfg.crank.inertia_kgm2,
            fric_const: cfg.crank.friction_constant_nm,
            fric_visc: cfg.crank.friction_viscous_nms,
            fric_load: cfg.crank.friction_load_nm_per_bar,
            peak_cur: vec![0.0; n],
            p_peak_ema_bar: 0.0,
            starter_torque: cfg.starter.torque_nm,
            starter_max: cfg.starter.max_rpm * TAU / 60.0,
            rev_limit_rpm: cfg.ignition.rev_limit_rpm,
            inputs: Inputs::default(),
            throttle_actual: 0.0,
            rng: 0xA076_1D64_78BD_642F,
            jet_w: vec![0.0; n],
            evt_gain: vec![1.0; n],
            evt_open: vec![false; n],
            torque_ema: 0.0,
            trace_p: vec![0.0; TRACE_BINS],
            trace_v: vec![0.0; TRACE_BINS],
            trace_tq: vec![0.0; TRACE_BINS],
            trace_seen: vec![false; TRACE_BINS],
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

    /// Crank state `(θ, ω)`. The engine never integrates these itself — the
    /// Powertrain solver owns every rotational DOF (ADR-0007).
    pub fn crank(&self) -> (f64, f64) {
        (self.theta, self.omega)
    }

    pub fn inertia(&self) -> f64 {
        self.inertia
    }

    /// Injector flow, g/s (EMA ~0.25 s).
    pub fn fuel_flow_gs(&self) -> f64 {
        self.fuel_flow * 1000.0
    }

    /// Fuel used since engine build, g.
    pub fn fuel_total_g(&self) -> f64 {
        self.fuel_total * 1000.0
    }

    /// (fuel kg, air kg = mass − fuel) in the plenum, for tests/telemetry.
    pub fn plenum_mix(&self) -> (f64, f64) {
        (self.plenum.fuel, self.plenum.mass - self.plenum.fuel)
    }

    /// Current Chen–Flynn load-friction torque, Nm (tests/telemetry).
    pub fn friction_load_nm(&self) -> f64 {
        self.fric_load * self.p_peak_ema_bar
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

        // No deceleration fuel cut, engine-sim-style: the idle circuit never
        // stops delivering a combustible (tiny, closed-throttle) charge, so
        // the engine never becomes a pure periodic pump. In-cylinder the
        // dilute overrun charges burn weakly or misfire (MISFIRE_CHANCE at
        // high dilution), and misfired charge pops in the hot exhaust —
        // decel burble at the source. A hard cut (fresh = 0) made a motored
        // piston pump whose collector-tap tone no downstream stage could
        // hide, and in-cylinder burn variability cannot help either: at
        // closed throttle the pump wave is piston displacement, measured
        // insensitive to weak burns. The decel-explosion failure that once
        // motivated DFCO is bounded now by the afterburn rate/temperature
        // caps and the misfire model.
        self.ambient = Volume::new_ambient(1000.0);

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
        // Turbo intake phase: compressors pump ambient into the shared
        // charge volume; the BOV protects it; shafts integrate (ADR-0011).
        let plenum_p = self.plenum.pressure();
        if let Some(charge) = &mut self.charge {
            for bank in &mut self.banks {
                if let Some(t) = &mut bank.turbo {
                    t.step_intake(&mut self.ambient, charge, plenum_p, dt);
                }
            }
        }
        let intake_src: &mut Volume = match &mut self.charge {
            Some(c) => c,
            None => &mut self.ambient,
        };
        let mdot_throttle = gas::exchange(intake_src, &mut self.plenum, thr_area, THROTTLE_CD, dt);
        // Port injection (ADR-0013): fuel rides the air entering the plenum,
        // targeting the live `afr`. Unconditional (no DFCO): the idle bleed +
        // IAC air always carries fuel, so the engine never becomes a pure
        // periodic pump (ADR-0010). Fuel enters at plenum temperature — no
        // vaporization cooling modeled.
        if mdot_throttle > 0.0 {
            let dm_fuel = mdot_throttle * dt / self.afr;
            let h = gas::CP * self.plenum.temperature();
            self.plenum
                .deposit(dm_fuel, h, gas::MixFrac { fuel: 1.0, o2: 0.0 });
            self.fuel_total += dm_fuel;
            self.fuel_flow += (dm_fuel / dt - self.fuel_flow) * (dt / 0.25).min(1.0);
        } else {
            self.fuel_flow += (0.0 - self.fuel_flow) * (dt / 0.25).min(1.0);
        }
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
        let boost_gauge = self.charge.as_ref().map_or(0.0, |c| c.pressure() - P_ATM);
        for bank in &mut self.banks {
            for (i, primary) in &mut bank.primaries {
                let phi = wrap(self.theta - self.mech.fire_angle(*i), CYCLE);
                let a_ex = self.exhaust_valve.area(phi);
                if a_ex > 0.0 {
                    if !self.evt_open[*i] {
                        // New opening: one gain for this whole puff (jet_w is
                        // fresh white this step, reused to keep borrows simple).
                        self.evt_open[*i] = true;
                        self.evt_gain[*i] = 1.0 + EVENT_JITTER * self.jet_w[*i];
                    }
                    let a_turb = a_ex * self.evt_gain[*i] * (1.0 + JET_TURBULENCE * self.jet_w[*i]);
                    gas::exchange(
                        &mut self.chambers[*i],
                        primary.inlet_mut(),
                        a_turb,
                        self.exhaust_valve.cd,
                        dt,
                    );
                } else {
                    self.evt_open[*i] = false;
                }
                primary.step(None, Some(&mut bank.collector), dt);
            }
            gas::afterburn(&mut bank.collector, self.ofr, self.q_fuel, dt);
            // Turbine + wastegate between collector and pipe (ADR-0011); the
            // pipe then draws from the turbine outlet instead of the
            // collector — the pulse-energy extraction IS the muffled note.
            if let Some(t) = &mut bank.turbo {
                t.step_exhaust(&mut bank.collector, boost_gauge, dt);
            }
            let pipe_src: &mut Volume = match &mut bank.turbo {
                Some(t) => &mut t.outlet,
                None => &mut bank.collector,
            };
            match &mut bank.muffler {
                Some((chamber, tailpipe)) => {
                    bank.pipe.step(Some(pipe_src), Some(chamber), dt);
                    gas::afterburn(chamber, self.ofr, self.q_fuel, dt);
                    tail_flow += tailpipe.step(Some(chamber), Some(&mut self.ambient), dt);
                }
                None => {
                    tail_flow += bank.pipe.step(Some(pipe_src), Some(&mut self.ambient), dt);
                }
            }
        }

        // Combustion and wall heat loss.
        let map_pa = self.plenum.pressure();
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
                map_pa,
                dt,
            );
            let ch = &mut self.chambers[i];
            let t = ch.temperature();
            if t > WALL_TEMP {
                ch.add_heat(-CHAMBER_COOL_RATE * ch.mass * gas::CV * (t - WALL_TEMP) * dt);
            }
            // Track this cycle's peak pressure; fold into the EMA at cycle end
            // (phi_prev is wrapped, so crossing CYCLE marks a completed cycle).
            self.peak_cur[i] = self.peak_cur[i].max(ch.pressure() - P_ATM);
            if phi >= CYCLE {
                let peak_bar = self.peak_cur[i] / 1e5;
                self.p_peak_ema_bar += (peak_bar - self.p_peak_ema_bar) * 0.4;
                self.peak_cur[i] = 0.0;
            }
        }
        // Intercooler: the charge cools toward ambient at the configured
        // effectiveness, then applies with the other plena.
        if let Some(charge) = &mut self.charge {
            let t = charge.temperature();
            charge.add_heat(-self.charge_cool_rate * charge.mass * gas::CV * (t - T_ATM) * dt);
            charge.apply();
        }
        let plena = std::iter::once(&mut self.plenum).chain(self.banks.iter_mut().flat_map(|b| {
            std::iter::once(&mut b.collector)
                .chain(b.muffler.as_mut().map(|(v, _)| v))
                .chain(b.turbo.as_mut().map(|t| &mut t.outlet))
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
        let t_friction = self.fric_const * smooth_sign
            + self.fric_visc * self.omega
            + self.fric_load * self.p_peak_ema_bar * smooth_sign;
        let t_starter = if self.inputs.starter && self.omega < self.starter_max {
            self.starter_torque
        } else {
            0.0
        };

        let ema = (dt / 0.3).min(1.0);
        self.torque_ema += ((t_gas - t_friction) - self.torque_ema) * ema;

        // Cycle sampler: chamber 0's P/V and total torque into cycle-angle bins.
        let phi0 = wrap(self.theta - self.mech.fire_angle(0), CYCLE);
        let bin = ((phi0 / CYCLE * TRACE_BINS as f64) as usize).min(TRACE_BINS - 1);
        let w = if self.trace_seen[bin] { 0.1 } else { 1.0 };
        self.trace_seen[bin] = true;
        self.trace_p[bin] += (self.chambers[0].pressure() - self.trace_p[bin]) * w;
        self.trace_v[bin] += (self.chambers[0].geom - self.trace_v[bin]) * w;
        self.trace_tq[bin] += ((t_gas - t_friction) - self.trace_tq[bin]) * w;

        (t_gas - t_friction + t_starter, tail_flow)
    }

    /// Snapshot of the cycle sampler for scopes (PV diagram, torque trace).
    pub fn cycle_trace(&self) -> CycleTrace {
        CycleTrace {
            p: self.trace_p.iter().map(|&x| x as f32).collect(),
            v: self.trace_v.iter().map(|&x| x as f32).collect(),
            torque: self.trace_tq.iter().map(|&x| x as f32).collect(),
        }
    }

    /// The default audio source: each bank's audio node, summed — the
    /// collector for NA banks (Ange's tap point, pre-muffler, where the
    /// harmonic ladder still exists for the exhaust IR to shape; ADR-0010),
    /// the turbine outlet for turbo banks (the turbine's pulse-energy
    /// extraction IS the muffled turbo note, and a mic upstream of it
    /// cannot hear that; ADR-0012).
    pub fn audio_signal(&self) -> f64 {
        self.banks
            .iter()
            .map(|b| {
                let node = match &b.turbo {
                    Some(t) => t.outlet.pressure(),
                    None => b.collector.pressure(),
                };
                (node - P_ATM) * MIC_P_SCALE
            })
            .sum()
    }

    /// Every valid mic position for this engine, with display labels, in
    /// gas-path order. Index 0 is always the default audio source.
    pub fn mic_taps(&self) -> Vec<(MicTap, String)> {
        let mut v: Vec<(MicTap, String)> = vec![
            (MicTap::HeaderSum, "HEADER SUM (DEFAULT)".into()),
            (MicTap::TailFlow, "TAILPIPE FLOW (FAR FIELD)".into()),
            (MicTap::Plenum, "INTAKE PLENUM".into()),
            (MicTap::Runner, "INTAKE RUNNER @ VALVE".into()),
            (MicTap::Chamber, "CHAMBER 1".into()),
        ];
        if self.charge.is_some() {
            // Gas-path order: after the plenum's feed side.
            v.insert(3, (MicTap::Charge, "CHARGE VOLUME (BOOST)".into()));
        }
        let many = self.banks.len() > 1;
        for (bi, bank) in self.banks.iter().enumerate() {
            let b = |s: String| {
                if many {
                    format!("{s} · BANK {}", bi + 1)
                } else {
                    s
                }
            };
            v.push((MicTap::Primary(bi), b("EXH PRIMARY @ VALVE".into())));
            v.push((MicTap::Collector(bi), b("COLLECTOR".into())));
            if bank.turbo.is_some() {
                v.push((MicTap::TurbineOut(bi), b("TURBINE OUT".into())));
            }
            for pct in [25u8, 50, 75] {
                v.push((MicTap::Pipe(bi, pct), b(format!("PIPE @ {pct}%"))));
            }
            if bank.muffler.is_some() {
                v.push((MicTap::Muffler(bi), b("MUFFLER CHAMBER".into())));
            }
            v.push((MicTap::TailExit(bi), b("TAIL EXIT".into())));
        }
        v
    }

    /// Sample the selected mic. The engine does not retain the step's tailpipe
    /// flow, so the caller passes back the value `step_gas` returned; pressure
    /// taps read the network directly. Invalid bank indices sample silence.
    pub fn mic_sample(&self, tap: MicTap, tail_flow: f64) -> f64 {
        let p = |pa: f64| (pa - P_ATM) * MIC_P_SCALE;
        match tap {
            MicTap::HeaderSum => self.audio_signal(),
            MicTap::TailFlow => tail_flow,
            MicTap::Plenum => p(self.plenum.pressure()),
            MicTap::Charge => self.charge.as_ref().map_or(0.0, |c| p(c.pressure())),
            MicTap::Runner => p(self.runners[0].pressure_at(1.0)),
            MicTap::Chamber => (self.chambers[0].pressure() - P_ATM) * MIC_CHAMBER_SCALE,
            MicTap::Primary(b) => self
                .banks
                .get(b)
                .and_then(|bk| bk.primaries.first())
                .map_or(0.0, |(_, pipe)| p(pipe.pressure_at(0.0))),
            MicTap::Collector(b) => self
                .banks
                .get(b)
                .map_or(0.0, |bk| p(bk.collector.pressure())),
            MicTap::TurbineOut(b) => self
                .banks
                .get(b)
                .and_then(|bk| bk.turbo.as_ref())
                .map_or(0.0, |t| p(t.outlet.pressure())),
            MicTap::Pipe(b, pct) => self
                .banks
                .get(b)
                .map_or(0.0, |bk| p(bk.pipe.pressure_at(pct as f64 / 100.0))),
            MicTap::Muffler(b) => self
                .banks
                .get(b)
                .and_then(|bk| bk.muffler.as_ref())
                .map_or(0.0, |(v, _)| p(v.pressure())),
            MicTap::TailExit(b) => self.banks.get(b).map_or(0.0, |bk| match &bk.muffler {
                Some((_, tailpipe)) => p(tailpipe.pressure_at(1.0)),
                None => p(bk.pipe.pressure_at(1.0)),
            }),
        }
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
                        turbo: b.turbo.as_ref().map(|t| TurboBankView {
                            shaft_rpm: t.shaft_rpm() as f32,
                            outlet_t: t.outlet.temperature() as f32,
                            vent: (t.vent_flow + (-t.compressor_flow).max(0.0)) as f32,
                        }),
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
            afr: self.afr,
            phi: self.combustion.last_phi(),
            fuel_gs: self.fuel_flow_gs(),
            fuel_total_g: self.fuel_total_g(),
            turbo: self.turbo_state(),
        }
    }

    /// Aggregated turbo telemetry; `None` for NA engines.
    pub fn turbo_state(&self) -> Option<TurboState> {
        let charge = self.charge.as_ref()?;
        let mut s = TurboState {
            boost_kpa: (charge.pressure() - P_ATM) / 1000.0,
            recirc: true,
            ..Default::default()
        };
        for b in &self.banks {
            if let Some(t) = &b.turbo {
                s.shaft_rpm = s.shaft_rpm.max(t.shaft_rpm());
                s.shaft_rpm_max = s.shaft_rpm_max.max(t.rpm_max());
                s.boost_target_kpa = s.boost_target_kpa.max(t.boost_target_kpa());
                s.load = s.load.max(t.load());
                s.vent_kgs += t.vent_flow;
                s.surge_kgs += (-t.compressor_flow).max(0.0);
                s.outlet_t = s.outlet_t.max(t.outlet.temperature());
                s.wastegate = s.wastegate.max(t.wg_open());
                s.recirc &= t.bov_is_recirc();
            }
        }
        Some(s)
    }
}
