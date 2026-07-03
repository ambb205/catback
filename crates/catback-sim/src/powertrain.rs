//! The Powertrain: the engine plus everything it spins, integrated as one
//! rotational system. This solver owns every rotational DOF — including the
//! crank; the engine only evaluates its shaft torque (ADR-0007). The engine
//! mounts in exactly one Rig at a time: the Dyno Brake, or a Car with a
//! stick-slip clutch and a compliant driveline (ADR-0008).
//!
//! The clutch/gearbox/driveline-spring machinery lives in `Driveline`,
//! decoupled from what the wheels are bolted to: `Car` drives it against
//! its rigid-tire point mass; external vehicle models (catback_the_drive's
//! drive-sim) drive it against wheels they own.

use crate::config::CarConfig;
use crate::engine::Engine;
use crate::mechanism::CYCLE;
use crate::motor::{Motor, MotorState};
use crate::wrap;
use std::f64::consts::TAU;

const AIR_DENSITY: f64 = 1.225;
const G: f64 = 9.81;
/// Slip speed (rad/s) below which a torque-feasible clutch relocks.
const LOCK_SLIP: f64 = 0.5;
/// How long a gear request waits at the clutch gate before expiring (s).
/// Forgiving on a keyboard: tap the gear, then get the clutch down.
const SHIFT_PENDING_S: f64 = 0.3;
/// Driveline wind-up relaxation time constant in neutral (s).
const NEUTRAL_RELAX: f64 = 0.02;

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum GearRequest {
    Up,
    Down,
    /// 1-based gear number.
    Select(u8),
    Neutral,
}

/// Driver controls owned by the Car rig. These are *positions*, not keys —
/// slewing binary keys into pedal travel (and any Assist) happens upstream;
/// the physics never knows how the pedals moved (virtual-foot rule).
#[derive(Clone, Copy, Debug, Default)]
pub struct DriveInputs {
    /// Clutch engagement 0..1 (0 = pedal down / open, 1 = fully engaged).
    pub clutch: f64,
    /// Brake pedal 0..1.
    pub brake: f64,
}

/// Per-frame drive readout for gauges and harnesses.
#[derive(Clone, Debug, Default)]
pub struct DriveView {
    pub speed_kmh: f64,
    /// 1-based gear; `None` = neutral.
    pub gear: Option<u8>,
    pub clutch: f64,
    pub brake: f64,
    pub clutch_slipping: bool,
    pub distance_m: f64,
    /// Gearbox input shaft speed — what the synchro matched, what the clutch grabs.
    pub shaft_rpm: f64,
}

/// One tick's output at the axle: what the Driveline hands whatever the
/// wheels are bolted to.
pub struct AxleStep {
    /// Torque delivered at the wheel side of the final drive, Nm.
    pub axle_nm: f64,
    /// Tailpipe mass flow (kg/s) — the raw audio source signal (ADR-0001).
    pub flow: f64,
}

/// Clutch + gearbox + driveline spring, decoupled from what the wheels are
/// bolted to (ADR-0007 amendment). `Car` drives it against its rigid-tire
/// point mass; drive-sim drives it against externally-owned wheels.
pub struct Driveline {
    ratios: Vec<f64>,
    final_drive: f64,
    input_inertia: f64,
    clutch_capacity: f64,
    engage_gate: f64,
    k_drive: f64,
    c_drive: f64,
    /// Clutch engagement 0..1 (0 = pedal down / open, 1 = fully engaged).
    pub clutch: f64,
    /// Index into `ratios`; `None` = neutral.
    gear: Option<usize>,
    /// Gearbox input shaft speed, rad/s.
    omega_shaft: f64,
    /// Driveline spring wind-up at the wheel, rad.
    twist: f64,
    locked: bool,
    pending: Option<(GearRequest, f64)>,
    slipping_vis: bool,
}

impl Driveline {
    pub fn from_config(cfg: &CarConfig) -> Result<Self, String> {
        if cfg.motor.is_some() {
            return Self::locked_single(cfg);
        }
        if cfg.gearbox.ratios.is_empty() {
            return Err("gearbox needs at least one ratio".into());
        }
        for (i, &r) in cfg.gearbox.ratios.iter().enumerate() {
            if r <= 0.0 {
                return Err(format!("gear {} ratio must be positive", i + 1));
            }
        }
        let clutch = cfg
            .clutch
            .as_ref()
            .ok_or_else(|| format!("{}: engine car needs a clutch section", cfg.name))?;
        for (what, v) in [
            ("final_drive", cfg.gearbox.final_drive),
            ("input_inertia_kgm2", cfg.gearbox.input_inertia_kgm2),
            ("clutch capacity_nm", clutch.capacity_nm),
            ("driveline stiffness", cfg.driveline.stiffness_nm_per_rad),
        ] {
            if v <= 0.0 {
                return Err(format!("{what} must be positive"));
            }
        }
        Ok(Self {
            ratios: cfg.gearbox.ratios.clone(),
            final_drive: cfg.gearbox.final_drive,
            input_inertia: cfg.gearbox.input_inertia_kgm2,
            clutch_capacity: clutch.capacity_nm,
            engage_gate: clutch.engage_gate,
            k_drive: cfg.driveline.stiffness_nm_per_rad,
            c_drive: cfg.driveline.damping_nms_per_rad,
            clutch: 0.0,
            gear: None,
            omega_shaft: 0.0,
            twist: 0.0,
            locked: false,
            pending: None,
            slipping_vis: false,
        })
    }

    /// EV driveline: one fixed reduction, clutch permanently locked
    /// (ADR-0014). Compliance (ADR-0008) still applies — the launch
    /// shudder is real.
    fn locked_single(cfg: &CarConfig) -> Result<Self, String> {
        if cfg.gearbox.ratios.len() != 1 {
            return Err(format!(
                "{}: motor cars need exactly one gearbox ratio (got {})",
                cfg.name,
                cfg.gearbox.ratios.len()
            ));
        }
        for (what, v) in [
            ("gear ratio", cfg.gearbox.ratios[0]),
            ("final_drive", cfg.gearbox.final_drive),
            ("input_inertia_kgm2", cfg.gearbox.input_inertia_kgm2),
            ("driveline stiffness", cfg.driveline.stiffness_nm_per_rad),
        ] {
            if v <= 0.0 {
                return Err(format!("{}: {what} must be positive", cfg.name));
            }
        }
        Ok(Self {
            ratios: cfg.gearbox.ratios.clone(),
            final_drive: cfg.gearbox.final_drive,
            input_inertia: cfg.gearbox.input_inertia_kgm2,
            // Locked forever: capacity no real torque reaches, pedal at 1.
            clutch_capacity: 1e9,
            engage_gate: 0.25,
            k_drive: cfg.driveline.stiffness_nm_per_rad,
            c_drive: cfg.driveline.damping_nms_per_rad,
            clutch: 1.0,
            gear: Some(0),
            omega_shaft: 0.0,
            twist: 0.0,
            locked: true,
            pending: None,
            slipping_vis: false,
        })
    }

    pub fn request_gear(&mut self, req: GearRequest) {
        self.pending = Some((req, SHIFT_PENDING_S));
    }

    /// 1-based gear; `None` = neutral.
    pub fn gear(&self) -> Option<u8> {
        self.gear.map(|g| (g + 1) as u8)
    }

    pub fn shaft_rpm(&self) -> f64 {
        self.omega_shaft * 60.0 / TAU
    }

    pub fn clutch_slipping(&self) -> bool {
        self.slipping_vis
    }

    /// Overall ratio crank:axle for the engaged gear.
    pub fn ratio(&self) -> Option<f64> {
        self.gear.map(|g| self.ratios[g] * self.final_drive)
    }

    pub fn reset(&mut self) {
        self.clutch = 0.0;
        self.gear = None;
        self.omega_shaft = 0.0;
        self.twist = 0.0;
        self.locked = false;
        self.pending = None;
        self.slipping_vis = false;
    }

    /// Preserve state across a hot reload of the config.
    pub fn carry_from(&mut self, old: &Driveline) {
        self.clutch = old.clutch;
        self.gear = old.gear.map(|g| g.min(self.ratios.len() - 1));
        self.omega_shaft = old.omega_shaft;
        self.twist = old.twist;
        self.locked = old.locked;
    }

    /// Clutch-gated engagement (no synchro model): the input shaft snaps to
    /// axle speed through the new ratio — including a money-shift mismatch;
    /// what that does to the crank is the clutch's problem on release.
    fn engage(&mut self, req: GearRequest, omega_axle: f64) {
        let top = self.ratios.len();
        let new = match req {
            GearRequest::Neutral => None,
            GearRequest::Up => Some(self.gear.map_or(0, |g| (g + 1).min(top - 1))),
            GearRequest::Down => Some(self.gear.map_or(0, |g| g.saturating_sub(1))),
            GearRequest::Select(n) => {
                if (1..=top as u8).contains(&n) {
                    Some(n as usize - 1)
                } else {
                    return;
                }
            }
        };
        if new == self.gear {
            return;
        }
        self.gear = new;
        self.twist = 0.0;
        self.locked = false;
        if let Some(g) = new {
            self.omega_shaft = self.ratios[g] * self.final_drive * omega_axle;
        }
    }

    /// One tick: source torque -> clutch stick-slip -> driveline spring
    /// against `omega_axle` (the caller-owned wheel-side speed, rad/s post
    /// final drive). Returns torque at the axle + tailpipe flow.
    pub fn step(&mut self, source: &mut PowerSource, omega_axle: f64, dt: f64) -> AxleStep {
        let (t_shaft, flow) = source.step_shaft(dt);
        let (theta, omega_e) = source.crank();
        self.clutch = self.clutch.clamp(0.0, 1.0);

        if let Some((req, ttl)) = self.pending {
            if self.clutch < self.engage_gate {
                self.engage(req, omega_axle);
                self.pending = None;
            } else {
                let ttl = ttl - dt;
                self.pending = (ttl > 0.0).then_some((req, ttl));
            }
        }

        let ratio = self.ratio();

        // Driveline spring-damper (ADR-0008), torque at the wheel plus its
        // reaction on the gearbox input shaft.
        let (t_spring, t_reaction) = match ratio {
            Some(r) => {
                let ts =
                    self.k_drive * self.twist + self.c_drive * (self.omega_shaft / r - omega_axle);
                (ts, ts / r)
            }
            None => (0.0, 0.0),
        };

        // Stick-slip clutch. Locked, crank and input shaft are one body and
        // we check the torque the interface must carry; slipping, kinetic
        // friction at capacity drags the two sides together.
        let cap = self.clutch_capacity * self.clutch;
        let ie = source.inertia();
        let ig = self.input_inertia;
        let a_locked = (t_shaft - t_reaction) / (ie + ig);
        let t_required = ig * a_locked + t_reaction;
        let mut omega_e_new;
        let mut omega_g_new;
        if self.locked && t_required.abs() <= cap {
            omega_e_new = omega_e + a_locked * dt;
            omega_g_new = omega_e_new;
            self.slipping_vis = false;
        } else {
            self.locked = false;
            let slip = omega_e - self.omega_shaft;
            // tanh softens the kinetic-friction sign near zero slip; at
            // breakaway (slip exactly 0) the direction is the static demand's.
            let dir = if slip.abs() < 1e-3 {
                t_required.signum()
            } else {
                (slip * 4.0).tanh()
            };
            let t_clutch = cap * dir;
            omega_e_new = omega_e + (t_shaft - t_clutch) / ie * dt;
            omega_g_new = self.omega_shaft + (t_clutch - t_reaction) / ig * dt;
            self.slipping_vis = cap > 0.0;
            let slip_new = omega_e_new - omega_g_new;
            if cap > 0.0
                && (slip_new * slip <= 0.0 || slip_new.abs() < LOCK_SLIP)
                && t_required.abs() <= cap
            {
                // Momentum-conserving merge; the residual slip is tiny.
                let w = (ie * omega_e_new + ig * omega_g_new) / (ie + ig);
                omega_e_new = w;
                omega_g_new = w;
                self.locked = true;
                self.slipping_vis = false;
            }
        }
        self.omega_shaft = omega_g_new;
        source.set_crank(wrap(theta + omega_e_new * dt, CYCLE), omega_e_new);

        // Spring wind-up integrates against the caller's axle speed.
        match ratio {
            Some(r) => self.twist += (self.omega_shaft / r - omega_axle) * dt,
            None => self.twist *= (-dt / NEUTRAL_RELAX).exp(),
        }

        AxleStep {
            axle_nm: if ratio.is_some() { t_spring } else { 0.0 },
            flow,
        }
    }
}

/// A vehicle around the engine: a Driveline into rigid tires and a point
/// mass (wheel speed = road speed / radius — no wheelspin in this rig).
pub struct Car {
    pub name: String,
    mass: f64,
    wheel_r: f64,
    cda: f64,
    crr: f64,
    brake_force: f64,
    driveline: Driveline,
    /// Motor car: single locked reduction, gear/clutch inputs inert.
    fixed_gear: bool,
    pub inputs: DriveInputs,
    /// Road speed, m/s.
    v: f64,
    distance: f64,
}

impl Car {
    pub fn from_config(cfg: &CarConfig) -> Result<Self, String> {
        for (what, v) in [("mass_kg", cfg.mass_kg), ("wheel_radius_m", cfg.wheel_radius_m)] {
            if v <= 0.0 {
                return Err(format!("{what} must be positive"));
            }
        }
        Ok(Self {
            name: cfg.name.clone(),
            mass: cfg.mass_kg,
            wheel_r: cfg.wheel_radius_m,
            cda: cfg.drag_cda_m2,
            crr: cfg.rolling_coeff,
            brake_force: cfg.brake_force_n,
            driveline: Driveline::from_config(cfg)?,
            fixed_gear: cfg.motor.is_some(),
            inputs: DriveInputs::default(),
            v: 0.0,
            distance: 0.0,
        })
    }

    /// Preserve motion and driver inputs across a hot reload of the car config.
    pub fn carry_from(&mut self, old: &Car) {
        self.inputs = old.inputs;
        self.driveline.carry_from(&old.driveline);
        self.v = old.v;
        self.distance = old.distance;
    }

    pub fn request_gear(&mut self, req: GearRequest) {
        if self.fixed_gear {
            return; // an EV has no shifter (ADR-0014)
        }
        self.driveline.request_gear(req);
    }

    /// Car back to rest at the start line; the engine is untouched.
    pub fn reset(&mut self) {
        self.v = 0.0;
        self.distance = 0.0;
        self.driveline.reset();
        if self.fixed_gear {
            self.driveline.clutch = 1.0;
            self.driveline.gear = Some(0);
            self.driveline.locked = true;
        }
    }

    pub fn view(&self) -> DriveView {
        DriveView {
            speed_kmh: self.v * 3.6,
            gear: self.driveline.gear(),
            clutch: self.inputs.clutch,
            brake: self.inputs.brake,
            clutch_slipping: self.driveline.clutch_slipping(),
            distance_m: self.distance,
            shaft_rpm: self.driveline.shaft_rpm(),
        }
    }

    fn step(&mut self, source: &mut PowerSource, dt: f64) -> f64 {
        self.inputs.brake = self.inputs.brake.clamp(0.0, 1.0);
        if !self.fixed_gear {
            self.driveline.clutch = self.inputs.clutch.clamp(0.0, 1.0);
        }
        let out = self.driveline.step(source, self.v / self.wheel_r, dt);
        self.inputs.clutch = self.driveline.clutch;

        // Rigid tires: axle torque over radius, straight into the car's
        // mass. tanh signs let the car settle at rest.
        let sgn_v = (self.v * 2.0).tanh();
        let f_drag = 0.5 * AIR_DENSITY * self.cda * self.v * self.v.abs();
        let f_roll = self.crr * self.mass * G * sgn_v;
        let f_brake = self.brake_force * self.inputs.brake * sgn_v;
        let f_traction = out.axle_nm / self.wheel_r;
        self.v += (f_traction - f_drag - f_roll - f_brake) / self.mass * dt;
        self.distance += self.v * dt;
        out.flow
    }
}

/// Speed-hold setpoint: PI-servoed brake, absorb-only (no motoring).
#[derive(Clone, Copy, Debug)]
pub struct DynoHold {
    pub rpm: f64,
    pub max_nm: f64,
}

/// The Dyno Brake: a manual torque setpoint, or a PI speed hold that servos
/// the brake to pin a target rpm (set rpm, read torque — a real
/// absorption-dyno sweep).
#[derive(Default)]
pub struct Dyno {
    pub brake_nm: f64,
    pub hold: Option<DynoHold>,
    i_acc: f64,
}

/// The torque-producing unit a Rig loads (ADR-0014). Exactly one per
/// session; the solver drives either through the same seam.
pub enum PowerSource {
    Engine(Engine),
    Motor(Motor),
}

impl From<Engine> for PowerSource {
    fn from(e: Engine) -> Self {
        PowerSource::Engine(e)
    }
}

impl From<Motor> for PowerSource {
    fn from(m: Motor) -> Self {
        PowerSource::Motor(m)
    }
}

impl PowerSource {
    /// Advance internal state (gas network / inverter lag) and return
    /// (shaft torque, tailpipe mass flow). Motors have no tailpipe: flow 0.
    pub fn step_shaft(&mut self, dt: f64) -> (f64, f64) {
        match self {
            PowerSource::Engine(e) => e.step_gas(dt),
            PowerSource::Motor(m) => (m.step_shaft(dt), 0.0),
        }
    }

    pub fn crank(&self) -> (f64, f64) {
        match self {
            PowerSource::Engine(e) => e.crank(),
            PowerSource::Motor(m) => m.crank(),
        }
    }

    pub fn set_crank(&mut self, theta: f64, omega: f64) {
        match self {
            PowerSource::Engine(e) => e.set_crank(theta, omega),
            PowerSource::Motor(m) => m.set_crank(theta, omega),
        }
    }

    pub fn inertia(&self) -> f64 {
        match self {
            PowerSource::Engine(e) => e.inertia(),
            PowerSource::Motor(m) => m.inertia(),
        }
    }

    pub fn rpm(&self) -> f64 {
        match self {
            PowerSource::Engine(e) => e.rpm(),
            PowerSource::Motor(m) => m.rpm(),
        }
    }

    /// The accelerator, whatever it commands: engine throttle / motor pedal.
    pub fn set_pedal(&mut self, v: f64) {
        match self {
            PowerSource::Engine(e) => e.inputs.throttle = v,
            PowerSource::Motor(m) => m.inputs.pedal = v,
        }
    }

    pub fn name(&self) -> &str {
        match self {
            PowerSource::Engine(e) => &e.name,
            PowerSource::Motor(m) => &m.name,
        }
    }

    pub fn as_engine(&self) -> Option<&Engine> {
        match self {
            PowerSource::Engine(e) => Some(e),
            _ => None,
        }
    }

    pub fn as_engine_mut(&mut self) -> Option<&mut Engine> {
        match self {
            PowerSource::Engine(e) => Some(e),
            _ => None,
        }
    }

    pub fn as_motor(&self) -> Option<&Motor> {
        match self {
            PowerSource::Motor(m) => Some(m),
            _ => None,
        }
    }

    pub fn as_motor_mut(&mut self) -> Option<&mut Motor> {
        match self {
            PowerSource::Motor(m) => Some(m),
            _ => None,
        }
    }

    pub fn motor_state(&self) -> Option<MotorState> {
        self.as_motor().map(|m| m.state())
    }
}

/// What the crank is loaded by: the Dyno Brake, or a Car.
pub enum Rig {
    Dyno(Dyno),
    Car(Car),
}

/// Power Source + Rig, stepped by the one rotational integrator (ADR-0007).
pub struct Powertrain {
    pub source: PowerSource,
    pub rig: Rig,
}

impl Powertrain {
    pub fn dyno(source: impl Into<PowerSource>) -> Self {
        Self {
            source: source.into(),
            rig: Rig::Dyno(Dyno::default()),
        }
    }

    pub fn with_car(source: impl Into<PowerSource>, cfg: &CarConfig) -> Result<Self, String> {
        Ok(Self {
            source: source.into(),
            rig: Rig::Car(Car::from_config(cfg)?),
        })
    }

    /// The mounted Engine, for engine-only harnesses and examples.
    /// Panics on a Motor source — app code uses `source.as_engine` instead.
    pub fn engine(&self) -> &Engine {
        self.source
            .as_engine()
            .expect("power source is not an Engine")
    }

    pub fn engine_mut(&mut self) -> &mut Engine {
        self.source
            .as_engine_mut()
            .expect("power source is not an Engine")
    }

    pub fn motor_state(&self) -> Option<MotorState> {
        self.source.motor_state()
    }

    /// Advance one step of `dt` seconds: source torque → integrate every
    /// rotational DOF. Returns tailpipe mass flow (kg/s), the raw audio
    /// source signal for engines (ADR-0001); motors return 0 and speak
    /// through the EV Voice keys instead (ADR-0015).
    pub fn step(&mut self, dt: f64) -> f64 {
        match &mut self.rig {
            Rig::Dyno(dyno) => {
                let (t_shaft, flow) = self.source.step_shaft(dt);
                let (theta, omega) = self.source.crank();
                if let Some(h) = dyno.hold {
                    // PI on the brake (promoted from examples/steady.rs):
                    // positive error (rpm high) -> more brake. Absorb-only.
                    let err = self.source.rpm() - h.rpm;
                    dyno.i_acc = (dyno.i_acc + err * dt).clamp(-4000.0, 4000.0);
                    dyno.brake_nm = (0.35 * err + 0.9 * dyno.i_acc).clamp(0.0, h.max_nm);
                }
                // tanh gives the brake a smooth sign so the crank can settle at rest.
                let t_net = t_shaft - dyno.brake_nm.max(0.0) * (omega * 2.0).tanh();
                let omega = omega + t_net / self.source.inertia() * dt;
                let theta = wrap(theta + omega * dt, CYCLE);
                self.source.set_crank(theta, omega);
                flow
            }
            Rig::Car(car) => car.step(&mut self.source, dt),
        }
    }

    /// Dyno brake setpoint; clears any speed hold. Ignored in a Car rig.
    pub fn set_dyno(&mut self, nm: f64) {
        if let Rig::Dyno(dyno) = &mut self.rig {
            dyno.brake_nm = nm;
            dyno.hold = None;
        }
    }

    /// Engage the PI speed hold: pin `rpm`, absorbing up to `max_nm`.
    /// Re-sending an unchanged setpoint keeps the integrator (the app sends
    /// its controls every frame).
    pub fn set_dyno_hold(&mut self, rpm: f64, max_nm: f64) {
        if let Rig::Dyno(dyno) = &mut self.rig {
            let same = dyno
                .hold
                .is_some_and(|h| (h.rpm - rpm).abs() < 1e-9 && (h.max_nm - max_nm).abs() < 1e-9);
            dyno.hold = Some(DynoHold { rpm, max_nm });
            if !same {
                dyno.i_acc = 0.0;
            }
        }
    }

    pub fn clear_dyno_hold(&mut self) {
        if let Rig::Dyno(dyno) = &mut self.rig {
            dyno.hold = None;
        }
    }

    pub fn dyno_nm(&self) -> f64 {
        match &self.rig {
            Rig::Dyno(dyno) => dyno.brake_nm,
            Rig::Car(_) => 0.0,
        }
    }

    pub fn car(&self) -> Option<&Car> {
        match &self.rig {
            Rig::Car(c) => Some(c),
            Rig::Dyno { .. } => None,
        }
    }

    pub fn car_mut(&mut self) -> Option<&mut Car> {
        match &mut self.rig {
            Rig::Car(c) => Some(c),
            Rig::Dyno { .. } => None,
        }
    }
}
