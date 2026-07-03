//! The real-time simulation thread. Paced by the audio ring buffer: whenever
//! there's room for a chunk, simulate exactly the sim-time that chunk covers.
//! UI communication is a command channel in and a mutex'd snapshot out —
//! nothing on the audio callback path ever locks.

use crate::driver::{AssistToggles, Driver};
use catback_audio::{AudioParams, ExhaustChain, MotorChain, MotorKeys, MotorLevels, Resampler};
use catback_sim::powertrain::Rig;
use catback_sim::{
    Car, CarConfig, CycleTrace, DriveView, Engine, EngineConfig, Gauges, GearRequest, MicTap,
    Motor, MotorConfig, MotorState, PowerSource, Powertrain, ViewState, DT, SIM_RATE,
};
use std::collections::VecDeque;
use std::sync::mpsc::Receiver;
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// The presentation chain for whichever Power Source is mounted.
pub enum Chain {
    Exhaust(ExhaustChain),
    Motor(MotorChain),
}

/// A Power Source config on its way to the sim thread (ADR-0014).
pub enum SourceCfg {
    Engine(Box<EngineConfig>),
    Motor(Box<MotorConfig>),
}

pub enum Command {
    Throttle(f64),
    Ignition(bool),
    Starter(bool),
    Dyno(f64),
    /// `Some(rpm)`: engage the PI speed hold (absorb up to 2000 Nm);
    /// `None`: release it.
    DynoHold(Option<f64>),
    /// Clutch pedal key state (held = pedal down).
    ClutchKey(bool),
    /// Brake pedal key state.
    BrakeKey(bool),
    Shift(GearRequest),
    ResetCar,
    /// Swap between the Car rig and the Dyno (the car is parked, not lost).
    ToggleRig,
    Assists(AssistToggles),
    /// Live audio-chain knob change from the cockpit (engine chains).
    Audio(AudioParams),
    /// Live EV Voice level change (motor chains).
    MotorAudio(MotorLevels),
    /// Step the virtual mic through the engine's tap list (±1).
    MicCycle(i32),
    /// New power source plus its ready-built presentation chain (the app
    /// resolves and loads the impulse response so this thread never touches
    /// disk). The current Rig is kept — source swaps drop into the same car.
    LoadSource(SourceCfg, Box<Chain>),
    /// New car (with its power source and chain); drive state carries over.
    LoadCar(Box<CarConfig>, SourceCfg, Box<Chain>),
}

#[derive(Clone, Default)]
pub struct UiSnapshot {
    pub gauges: Gauges,
    pub view: ViewState,
    /// `Some` when a Motor is mounted — the EV cluster's data (ADR-0014).
    pub motor: Option<MotorState>,
    pub engine_name: String,
    /// `Some` when the engine is mounted in a Car rig.
    pub drive: Option<DriveView>,
    pub car_name: String,
    pub assists: Option<AssistToggles>,
    /// A car is loaded (mounted or parked), so `[G]` can swap rigs.
    pub can_toggle_rig: bool,
    /// Where the virtual mic listens (see `Engine::mic_taps`); empty for a
    /// Motor (the mic walks the gas network, which a Motor doesn't have).
    pub mic_label: String,
    /// Compute time / simulated time; must stay below 1.0 for real-time audio.
    pub rt_factor: f32,
    pub scope: Vec<f32>,
    /// Cycle-angle traces for the combustion panel (P, V, torque).
    pub trace: CycleTrace,
    pub status: String,
}

const OUT_CHUNK: usize = 256;
const SCOPE_LEN: usize = 1024;

/// Build a fresh source from config, carrying state from a same-kind old
/// source (engine→engine keeps crank + heat; motor→motor keeps ω + SOC;
/// a kind swap starts fresh).
fn build_source(src: SourceCfg, old: &PowerSource) -> Result<PowerSource, String> {
    match src {
        SourceCfg::Engine(cfg) => {
            let mut fresh = Engine::from_config(&cfg)?;
            if let Some(e) = old.as_engine() {
                fresh.carry_from(e);
            }
            Ok(PowerSource::Engine(fresh))
        }
        SourceCfg::Motor(cfg) => {
            let mut fresh = Motor::from_config(&cfg)?;
            if let Some(m) = old.as_motor() {
                fresh.carry_from(m);
            }
            Ok(PowerSource::Motor(fresh))
        }
    }
}

fn refresh_mics(pt: &Powertrain, mic_taps: &mut Vec<(MicTap, String)>, mic_idx: &mut usize) {
    *mic_taps = pt
        .source
        .as_engine()
        .map(|e| e.mic_taps())
        .unwrap_or_default();
    *mic_idx = (*mic_idx).min(mic_taps.len().saturating_sub(1));
}

pub fn spawn(
    mut pt: Powertrain,
    mut chain: Chain,
    mut producer: rtrb::Producer<f32>,
    out_rate: u32,
    rx: Receiver<Command>,
    shared: Arc<Mutex<UiSnapshot>>,
) -> JoinHandle<()> {
    thread::Builder::new()
        .name("catback-sim".into())
        .spawn(move || {
            let mut driver = Driver::default();
            let mut parked_car: Option<Car> = None;
            let mut mic_taps = pt
                .source
                .as_engine()
                .map(|e| e.mic_taps())
                .unwrap_or_default();
            let mut mic_idx = 0usize;
            let mut rs = Resampler::new(SIM_RATE, out_rate);
            let mut in_buf: Vec<f32> = Vec::new();
            let mut out_buf: Vec<f32> = Vec::new();
            let mut scope: VecDeque<f32> = VecDeque::with_capacity(SCOPE_LEN);
            let mut rt_ema = 0.0f32;
            let mut chunks = 0u64;
            let mut status = String::from("running");

            loop {
                while let Ok(cmd) = rx.try_recv() {
                    match cmd {
                        Command::Throttle(v) => driver.intent.throttle = v,
                        Command::Ignition(b) => {
                            if let Some(e) = pt.source.as_engine_mut() {
                                e.inputs.ignition = b;
                            }
                        }
                        Command::Starter(b) => {
                            if let Some(e) = pt.source.as_engine_mut() {
                                e.inputs.starter = b;
                            }
                        }
                        Command::Dyno(v) => pt.set_dyno(v),
                        Command::DynoHold(Some(rpm)) => pt.set_dyno_hold(rpm, 2000.0),
                        Command::DynoHold(None) => pt.clear_dyno_hold(),
                        Command::ClutchKey(b) => driver.intent.clutch_key = b,
                        Command::BrakeKey(b) => driver.intent.brake_key = b,
                        Command::Shift(req) => driver.request_gear(&mut pt, req),
                        Command::ResetCar => {
                            if let Some(car) = pt.car_mut() {
                                car.reset();
                            }
                        }
                        Command::ToggleRig => {
                            match std::mem::replace(
                                &mut pt.rig,
                                Rig::Dyno(catback_sim::Dyno::default()),
                            ) {
                                Rig::Car(c) => {
                                    parked_car = Some(c);
                                    status = "rig: dyno (car parked)".into();
                                }
                                dyno => match parked_car.take() {
                                    Some(c) => {
                                        pt.rig = Rig::Car(c);
                                        status = "rig: car".into();
                                    }
                                    None => {
                                        pt.rig = dyno;
                                        status = "no car loaded".into();
                                    }
                                },
                            }
                        }
                        Command::Assists(a) => driver.assists = a,
                        Command::Audio(p) => {
                            if let Chain::Exhaust(ch) = &mut chain {
                                ch.set_params(p);
                            }
                        }
                        Command::MotorAudio(lv) => {
                            if let Chain::Motor(ch) = &mut chain {
                                ch.set_levels(lv);
                            }
                        }
                        Command::MicCycle(delta) => {
                            if !mic_taps.is_empty() {
                                let n = mic_taps.len() as i32;
                                mic_idx = ((mic_idx as i32 + delta).rem_euclid(n)) as usize;
                                status = format!("mic: {}", mic_taps[mic_idx].1);
                            }
                        }
                        Command::LoadSource(src, new_chain) => {
                            match build_source(src, &pt.source) {
                                Ok(fresh) => {
                                    pt.source = fresh;
                                    chain = *new_chain;
                                    refresh_mics(&pt, &mut mic_taps, &mut mic_idx);
                                    status = format!("hot-reloaded: {}", pt.source.name());
                                }
                                Err(e) => status = format!("CONFIG ERROR: {e}"),
                            }
                        }
                        Command::LoadCar(car_cfg, src, new_chain) => {
                            match (build_source(src, &pt.source), Car::from_config(&car_cfg)) {
                                (Ok(fresh), Ok(mut car)) => {
                                    if let Some(old) = pt.car().or(parked_car.as_ref()) {
                                        car.carry_from(old);
                                    }
                                    parked_car = None;
                                    pt.source = fresh;
                                    pt.rig = Rig::Car(car);
                                    chain = *new_chain;
                                    refresh_mics(&pt, &mut mic_taps, &mut mic_idx);
                                    status = format!("hot-reloaded car: {}", car_cfg.name);
                                }
                                (Err(e), _) | (_, Err(e)) => status = format!("CONFIG ERROR: {e}"),
                            }
                        }
                    }
                }

                if producer.slots() < OUT_CHUNK {
                    thread::sleep(Duration::from_millis(1));
                    continue;
                }

                let n_in = rs.needed_input(OUT_CHUNK);
                let started = Instant::now();
                driver.apply(&mut pt, n_in as f64 * DT);
                let mic = mic_taps.get(mic_idx).map(|t| t.0);
                in_buf.clear();
                for _ in 0..n_in {
                    let flow = pt.step(DT);
                    let s = match &mut chain {
                        Chain::Exhaust(ch) => {
                            if let Some(ts) = pt.source.as_engine().and_then(|e| e.turbo_state()) {
                                // Same rule as spool.rs: recirc valves are barely heard.
                                let vent_key = if ts.recirc { 0.15 } else { 1.0 }
                                    * (ts.vent_kgs + ts.surge_kgs);
                                ch.turbo = catback_audio::TurboKeys {
                                    shaft_hz: (ts.shaft_rpm / 60.0) as f32,
                                    load: ts.load as f32,
                                    vent: vent_key as f32,
                                };
                            }
                            let sig = match (pt.source.as_engine(), mic) {
                                (Some(e), Some(m)) => e.mic_sample(m, flow) as f32,
                                _ => 0.0,
                            };
                            ch.process(sig)
                        }
                        Chain::Motor(ch) => {
                            if let Some(m) = pt.motor_state() {
                                ch.keys = MotorKeys {
                                    rotor_hz: (m.rpm / 60.0) as f32,
                                    torque: (m.torque_nm / m.torque_max_nm) as f32,
                                    cmd: m.cmd as f32,
                                };
                            }
                            ch.process()
                        }
                    };
                    in_buf.push(s);
                }
                out_buf.clear();
                rs.process(&in_buf, &mut out_buf);
                for &s in &out_buf {
                    if producer.push(s).is_err() {
                        break;
                    }
                }

                let rt = started.elapsed().as_secs_f32() / (n_in as f32 * DT as f32);
                rt_ema += (rt - rt_ema) * 0.05;
                for (i, &s) in in_buf.iter().enumerate() {
                    if i % 4 == 0 {
                        if scope.len() == SCOPE_LEN {
                            scope.pop_front();
                        }
                        scope.push_back(s);
                    }
                }

                chunks += 1;
                if chunks.is_multiple_of(4) {
                    if let Ok(mut snap) = shared.lock() {
                        snap.motor = pt.motor_state();
                        match pt.source.as_engine() {
                            Some(e) => {
                                snap.gauges = e.gauges();
                                snap.view = e.view();
                                snap.trace = e.cycle_trace();
                                snap.mic_label = mic_taps
                                    .get(mic_idx)
                                    .map(|t| t.1.clone())
                                    .unwrap_or_default();
                            }
                            None => {
                                // Motor: synthesize the shared gauge basics;
                                // the EV cluster reads snap.motor for the rest.
                                let m = snap.motor.clone().unwrap_or_default();
                                snap.gauges = Gauges {
                                    rpm: m.rpm,
                                    torque_nm: m.torque_nm,
                                    throttle: driver.intent.throttle,
                                    // A mounted Motor is READY; this also
                                    // gates dyno-curve recording.
                                    ignition: true,
                                    rev_limit_rpm: m.rpm_max,
                                    ..Default::default()
                                };
                                snap.view = Default::default();
                                snap.trace = Default::default();
                                snap.mic_label = String::new();
                            }
                        }
                        snap.engine_name = pt.source.name().to_string();
                        snap.drive = pt.car().map(|c| c.view());
                        snap.car_name = pt.car().map(|c| c.name.clone()).unwrap_or_default();
                        snap.assists = pt.car().map(|_| driver.assists);
                        snap.can_toggle_rig = pt.car().is_some() || parked_car.is_some();
                        snap.rt_factor = rt_ema;
                        snap.status = status.clone();
                        snap.scope.clear();
                        snap.scope.extend(scope.iter().copied());
                    }
                }
            }
        })
        .expect("spawn sim thread")
}
