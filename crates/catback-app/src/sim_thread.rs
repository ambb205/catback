//! The real-time simulation thread. Paced by the audio ring buffer: whenever
//! there's room for a chunk, simulate exactly the sim-time that chunk covers.
//! UI communication is a command channel in and a mutex'd snapshot out —
//! nothing on the audio callback path ever locks.

use catback_audio::{AudioParams, ExhaustChain, Resampler};
use catback_sim::{Engine, EngineConfig, Gauges, ViewState, DT, SIM_RATE};
use std::collections::VecDeque;
use std::sync::mpsc::Receiver;
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

pub enum Command {
    Throttle(f64),
    Ignition(bool),
    Starter(bool),
    Dyno(f64),
    /// Live audio-chain knob change from the cockpit.
    Audio(AudioParams),
    /// New engine plus its ready-built presentation chain (the app resolves
    /// and loads the impulse response so this thread never touches disk).
    Load(Box<EngineConfig>, Box<ExhaustChain>),
}

#[derive(Clone, Default)]
pub struct UiSnapshot {
    pub gauges: Gauges,
    pub view: ViewState,
    pub engine_name: String,
    /// Compute time / simulated time; must stay below 1.0 for real-time audio.
    pub rt_factor: f32,
    pub scope: Vec<f32>,
    pub status: String,
}

const OUT_CHUNK: usize = 256;
const SCOPE_LEN: usize = 1024;

pub fn spawn(
    mut engine: Engine,
    mut chain: ExhaustChain,
    mut producer: rtrb::Producer<f32>,
    out_rate: u32,
    rx: Receiver<Command>,
    shared: Arc<Mutex<UiSnapshot>>,
) -> JoinHandle<()> {
    thread::Builder::new()
        .name("catback-sim".into())
        .spawn(move || {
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
                        Command::Throttle(v) => engine.inputs.throttle = v,
                        Command::Ignition(b) => engine.inputs.ignition = b,
                        Command::Starter(b) => engine.inputs.starter = b,
                        Command::Dyno(v) => engine.inputs.dyno_nm = v,
                        Command::Audio(p) => chain.set_params(p),
                        Command::Load(cfg, new_chain) => match Engine::from_config(&cfg) {
                            Ok(mut fresh) => {
                                fresh.carry_from(&engine);
                                engine = fresh;
                                chain = *new_chain;
                                status = format!("hot-reloaded: {}", engine.name);
                            }
                            Err(e) => status = format!("CONFIG ERROR: {e}"),
                        },
                    }
                }

                if producer.slots() < OUT_CHUNK {
                    thread::sleep(Duration::from_millis(1));
                    continue;
                }

                let n_in = rs.needed_input(OUT_CHUNK);
                let started = Instant::now();
                in_buf.clear();
                for _ in 0..n_in {
                    let flow = engine.step(DT) as f32;
                    in_buf.push(chain.process(flow));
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
                if chunks % 4 == 0 {
                    if let Ok(mut snap) = shared.lock() {
                        snap.gauges = engine.gauges();
                        snap.view = engine.view();
                        snap.engine_name = engine.name.clone();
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
