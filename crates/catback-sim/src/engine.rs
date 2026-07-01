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
const TAILPIPE_CD: f64 = 0.72;
const THROTTLE_SLEW: f64 = 8.0; // fraction per second, smooths input zipper

#[derive(Clone, Copy, Debug, Default)]
pub struct Inputs {
    pub throttle: f64,
    pub ignition: bool,
    pub starter: bool,
    pub dyno_nm: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Gauges {
    pub rpm: f64,
    pub map_kpa: f64,
    pub torque_nm: f64,
    pub throttle: f64,
    pub ignition: bool,
    pub starter: bool,
    pub dyno_nm: f64,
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
    collector: Volume,
    chambers: Vec<Volume>,
    intake_valve: Valve,
    exhaust_valve: Valve,
    throttle_area: f64,
    idle_bleed: f64,
    tailpipe_area: f64,
    combustion: Combustion,

    inertia: f64,
    fric_const: f64,
    fric_visc: f64,
    starter_torque: f64,
    starter_max: f64,

    pub inputs: Inputs,
    throttle_actual: f64,
    torque_ema: f64,
}

impl Engine {
    pub fn from_config(cfg: &EngineConfig) -> Result<Self, String> {
        let mech = mechanism::build(&cfg.mechanism)?;
        let n = mech.chamber_count();
        if cfg.intake.plenum_volume_l <= 0.0 || cfg.exhaust.runner_volume_l <= 0.0 {
            return Err("plenum and runner volumes must be positive".into());
        }
        let throttle_d = cfg.intake.throttle_diameter_mm / 1000.0;
        let tail_d = cfg.exhaust.tailpipe_diameter_mm / 1000.0;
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
            collector: Volume::new_ambient(cfg.exhaust.runner_volume_l / 1000.0),
            chambers,
            intake_valve: Valve::from_config(&cfg.valvetrain.intake)?,
            exhaust_valve: Valve::from_config(&cfg.valvetrain.exhaust)?,
            throttle_area: PI / 4.0 * throttle_d * throttle_d,
            idle_bleed: cfg.intake.idle_bleed,
            tailpipe_area: PI / 4.0 * tail_d * tail_d,
            combustion: Combustion::new(&cfg.ignition, &cfg.fuel, n),
            inertia: cfg.crank.inertia_kgm2,
            fric_const: cfg.crank.friction_constant_nm,
            fric_visc: cfg.crank.friction_viscous_nms,
            starter_torque: cfg.starter.torque_nm,
            starter_max: cfg.starter.max_rpm * TAU / 60.0,
            inputs: Inputs::default(),
            throttle_actual: 0.0,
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

    /// Advance one step of `dt` seconds. Returns tailpipe mass flow (kg/s,
    /// positive out of the pipe) — the raw audio source signal (ADR-0001).
    pub fn step(&mut self, dt: f64) -> f64 {
        let slew = THROTTLE_SLEW * dt;
        self.throttle_actual +=
            (self.inputs.throttle.clamp(0.0, 1.0) - self.throttle_actual).clamp(-slew, slew);

        // Ambient is an infinite reservoir of fresh charge (premixed-charge assumption).
        self.ambient = Volume::new_ambient(1000.0);
        self.ambient.fresh = self.ambient.mass;

        let theta_prev = self.theta;

        // Gas exchange.
        let thr_area =
            self.throttle_area * (self.idle_bleed + (1.0 - self.idle_bleed) * self.throttle_actual);
        gas::exchange(&mut self.ambient, &mut self.plenum, thr_area, THROTTLE_CD, dt);
        for i in 0..self.chambers.len() {
            let phi = wrap(self.theta - self.mech.fire_angle(i), CYCLE);
            let a_in = self.intake_valve.area(phi);
            if a_in > 0.0 {
                gas::exchange(
                    &mut self.plenum,
                    &mut self.chambers[i],
                    a_in,
                    self.intake_valve.cd,
                    dt,
                );
            }
            let a_ex = self.exhaust_valve.area(phi);
            if a_ex > 0.0 {
                gas::exchange(
                    &mut self.chambers[i],
                    &mut self.collector,
                    a_ex,
                    self.exhaust_valve.cd,
                    dt,
                );
            }
        }
        let tail_flow = gas::exchange(
            &mut self.collector,
            &mut self.ambient,
            self.tailpipe_area,
            TAILPIPE_CD,
            dt,
        );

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
        for plenum in [&mut self.plenum, &mut self.collector] {
            let t = plenum.temperature();
            plenum.add_heat(-PLENUM_COOL_RATE * plenum.mass * gas::CV * (t - T_ATM) * dt);
        }

        self.plenum.apply();
        self.collector.apply();
        for ch in &mut self.chambers {
            ch.apply();
        }

        // Torque by virtual work (ADR-0002), then integrate the single DOF.
        let mut t_gas = 0.0;
        for i in 0..self.chambers.len() {
            t_gas +=
                (self.chambers[i].pressure() - P_ATM) * self.mech.dv_dtheta(i, self.theta);
        }
        // tanh gives friction/brake a smooth sign so the crank can settle at rest.
        let smooth_sign = (self.omega * 2.0).tanh();
        let t_friction = self.fric_const * smooth_sign + self.fric_visc * self.omega;
        let t_starter = if self.inputs.starter && self.omega < self.starter_max {
            self.starter_torque
        } else {
            0.0
        };
        let t_dyno = self.inputs.dyno_nm.max(0.0) * smooth_sign;
        let t_net = t_gas - t_friction - t_dyno + t_starter;

        self.omega += t_net / self.inertia * dt;
        self.theta = wrap(self.theta + self.omega * dt, CYCLE);

        // Piston work on the gas: update chamber volumes to the new angle.
        for i in 0..self.chambers.len() {
            let ch = &mut self.chambers[i];
            let v_new = self.mech.volume(i, self.theta);
            ch.energy -= ch.pressure() * (v_new - ch.geom);
            ch.geom = v_new;
        }

        let ema = (dt / 0.3).min(1.0);
        self.torque_ema += ((t_gas - t_friction) - self.torque_ema) * ema;

        tail_flow
    }

    pub fn gauges(&self) -> Gauges {
        Gauges {
            rpm: self.rpm(),
            map_kpa: self.plenum.pressure() / 1000.0,
            torque_nm: self.torque_ema,
            throttle: self.throttle_actual,
            ignition: self.inputs.ignition,
            starter: self.inputs.starter,
            dyno_nm: self.inputs.dyno_nm,
        }
    }
}
