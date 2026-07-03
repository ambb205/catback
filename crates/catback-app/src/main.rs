#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod cockpit;
mod driver;
mod hotreload;
mod sim_thread;

use anyhow::{anyhow, Context};
use catback_audio::{AudioParams, ExhaustChain, MotorChain, MotorChainParams, MotorLevels};
use catback_sim::config::PowerRef;
use catback_sim::{
    CarConfig, Engine, EngineConfig, GearRequest, Motor, MotorConfig, Powertrain, SIM_RATE,
};
use cockpit::Controls;
use sim_thread::{Chain, Command, SourceCfg, UiSnapshot};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1600.0, 900.0])
            .with_min_inner_size([1200.0, 720.0])
            .with_title("CATBACK // ENGINE SIMULATOR"),
        // The 3D engine view renders with depth testing through a glow paint
        // callback; eframe allocates no depth buffer unless asked, and 0.35
        // defaults to the wgpu renderer.
        renderer: eframe::Renderer::Glow,
        depth_buffer: 24,
        ..Default::default()
    };
    eframe::run_native(
        "catback",
        options,
        Box::new(|_cc| App::new().map_err(Into::into).map(|a| Box::new(a) as _)),
    )
}

struct App {
    shared: Arc<Mutex<UiSnapshot>>,
    tx: Sender<Command>,
    _audio: catback_audio::AudioOutput,
    _watcher: notify::RecommendedWatcher,
    watch_rx: Receiver<PathBuf>,
    pending_reload: Option<(PathBuf, Instant)>,
    status: String,
    controls: Controls,
    cockpit: cockpit::CockpitState,
    /// Sticky torque-gauge full-scale; grows to fit whatever engine is loaded.
    torque_scale: f64,
    /// UI-side crank angle: advanced by ω each frame, nudged toward the sim's
    /// snapshot so the animation is smooth between ~47 Hz snapshots.
    anim_theta: f64,
    /// UI-side auxiliary spin angle (visual only, geared far down): the turbo
    /// impeller on an engine, the rotor + gears on a motor.
    aux_spin: f64,
}

fn config_dir(name: &str) -> PathBuf {
    let cwd = PathBuf::from(name);
    if cwd.is_dir() {
        return cwd;
    }
    // Dev convenience: running from somewhere other than the workspace root.
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(name)
}

fn params_from(cfg: &EngineConfig) -> AudioParams {
    let a = &cfg.audio;
    AudioParams {
        volume: a.volume as f32,
        convolution: a.convolution as f32,
        lf_noise: a.lf_noise as f32,
        hf_noise: a.hf_noise as f32,
        brightness: a.brightness as f32,
        whine: a.whine as f32,
    }
}

fn motor_levels_from(cfg: &MotorConfig) -> MotorLevels {
    MotorLevels {
        volume: cfg.audio.volume as f32,
        convolution: cfg.audio.convolution as f32,
        gear: cfg.voice.gear_level as f32,
        magnetic: cfg.voice.magnetic_level as f32,
        inverter: cfg.voice.inverter_level as f32,
        body: cfg.voice.body_level as f32,
    }
}

/// EV Voice layout from the motor config (ADR-0015): mesh orders walk the
/// reduction stages (stage N's mesh = its input-shaft speed × teeth_in),
/// magnetic orders are the dominant 2p/4p force harmonics.
fn motor_chain_params(cfg: &MotorConfig) -> MotorChainParams {
    let v = &cfg.voice;
    let mut mesh_orders = Vec::new();
    let mut shaft_per_rotor = 1.0f32;
    for s in &v.gear_stages {
        mesh_orders.push(shaft_per_rotor * s.teeth_in as f32);
        shaft_per_rotor *= s.teeth_in as f32 / s.teeth_out as f32;
    }
    let p = v.pole_pairs as f32;
    MotorChainParams {
        mesh_orders,
        mag_orders: [2.0 * p, 4.0 * p],
        pole_pairs: p,
        carrier_hz: v.carrier_hz as f32,
        levels: motor_levels_from(cfg),
    }
}

/// Build the presentation chain for an engine config, loading its impulse
/// response. IR paths are workspace-root-relative; falls back to resolving
/// beside the config file's parent. Returns the chain plus a status note.
fn build_chain(cfg: &EngineConfig, engine_path: &Path) -> (ExhaustChain, String) {
    let params = params_from(cfg);
    let a = &cfg.audio;
    let Some(rel) = &a.impulse_response else {
        return (
            ExhaustChain::new(SIM_RATE, params, None),
            "dry (no IR)".into(),
        );
    };
    let candidate = PathBuf::from(rel);
    let path = if candidate.is_file() {
        candidate
    } else {
        engine_path
            .parent()
            .and_then(|p| p.parent())
            .map(|root| root.join(rel))
            .unwrap_or(candidate)
    };
    match catback_audio::load_ir_wav(&path, SIM_RATE) {
        Ok(ir) => {
            let name = path
                .file_name()
                .unwrap_or_default()
                .to_string_lossy()
                .into_owned();
            (
                ExhaustChain::new(SIM_RATE, params, Some(&ir)),
                format!("IR: {name}"),
            )
        }
        Err(e) => (
            ExhaustChain::new(SIM_RATE, params, None),
            format!("IR ERROR ({e}) — running dry"),
        ),
    }
}

/// Build the EV Voice chain for a motor config (same IR resolution rules).
fn build_motor_chain(cfg: &MotorConfig, motor_path: &Path) -> (MotorChain, String) {
    let ir = cfg.audio.impulse_response.as_ref().and_then(|rel| {
        let candidate = PathBuf::from(rel);
        let path = if candidate.is_file() {
            candidate
        } else {
            motor_path
                .parent()
                .and_then(|p| p.parent())
                .map(|root| root.join(rel))
                .unwrap_or(candidate)
        };
        catback_audio::load_ir_wav(&path, SIM_RATE).ok()
    });
    let note = if ir.is_some() { "IR loaded" } else { "dry (no IR)" };
    (
        MotorChain::new(SIM_RATE, motor_chain_params(cfg), ir.as_deref()),
        note.into(),
    )
}

/// A whine whose pitch disagrees with road speed is subtly, corrosively
/// wrong — warn when the voice tooth product and the gearbox disagree.
fn reduction_warning(cfg: &MotorConfig, car: &CarConfig) -> Option<String> {
    let mech = car.gearbox.ratios.first()? * car.gearbox.final_drive;
    ((cfg.reduction() - mech).abs() / mech > 0.02).then(|| {
        format!(
            "WARNING: voice reduction {:.2} ≠ gearbox {:.2}",
            cfg.reduction(),
            mech
        )
    })
}

/// Resolve a car's power-source reference: as-is, else workspace-root-
/// relative (the car file's parent's parent, mirroring IR resolution).
fn resolve_ref_path(car_path: &Path, r: &str) -> PathBuf {
    let candidate = PathBuf::from(r);
    if candidate.is_file() {
        return candidate;
    }
    car_path
        .parent()
        .and_then(|p| p.parent())
        .map(|root| root.join(r))
        .unwrap_or(candidate)
}

/// A `.ron` on disk is a car, an engine, or a motor; parse decides (each has
/// disjoint required fields, so exactly one deserializes).
enum LoadedConfig {
    Car(Box<CarConfig>, PathBuf),
    Engine(Box<EngineConfig>),
    Motor(Box<MotorConfig>),
}

fn load_config(path: &Path) -> Result<LoadedConfig, String> {
    let s = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    if let Ok(car) = CarConfig::from_ron_str(&s) {
        return Ok(LoadedConfig::Car(Box::new(car), path.to_path_buf()));
    }
    if let Ok(e) = EngineConfig::from_ron_str(&s) {
        return Ok(LoadedConfig::Engine(Box::new(e)));
    }
    MotorConfig::from_ron_str(&s).map(|m| LoadedConfig::Motor(Box::new(m)))
}

impl App {
    fn new() -> anyhow::Result<Self> {
        let engines = config_dir("engines");
        let cars = config_dir("cars");
        let motors = config_dir("motors");
        let path = std::env::args()
            .nth(1)
            .map(PathBuf::from)
            .unwrap_or_else(|| engines.join("thumper.ron"));

        let loaded = load_config(&path).map_err(|e| anyhow!("{}: {e}", path.display()))?;
        let mut controls = Controls::default();
        let (pt, chain, status) = match loaded {
            LoadedConfig::Car(car_cfg, car_path) => {
                match car_cfg.power_ref().map_err(|e| anyhow!(e))? {
                    PowerRef::Engine(eref) => {
                        let engine_path = resolve_ref_path(&car_path, eref);
                        let cfg = EngineConfig::load(&engine_path)
                            .map_err(|e| anyhow!("{}: {e}", engine_path.display()))?;
                        let engine = Engine::from_config(&cfg).map_err(|e| anyhow!(e))?;
                        let pt = Powertrain::with_car(engine, &car_cfg).map_err(|e| anyhow!(e))?;
                        let (chain, note) = build_chain(&cfg, &engine_path);
                        controls.audio = params_from(&cfg);
                        let status = format!("loaded {} · {} · {note}", car_cfg.name, cfg.name);
                        (pt, Chain::Exhaust(chain), status)
                    }
                    PowerRef::Motor(mref) => {
                        let motor_path = resolve_ref_path(&car_path, mref);
                        let cfg = MotorConfig::load(&motor_path)
                            .map_err(|e| anyhow!("{}: {e}", motor_path.display()))?;
                        let motor = Motor::from_config(&cfg).map_err(|e| anyhow!(e))?;
                        let pt = Powertrain::with_car(motor, &car_cfg).map_err(|e| anyhow!(e))?;
                        let (chain, note) = build_motor_chain(&cfg, &motor_path);
                        controls.motor_audio = motor_levels_from(&cfg);
                        let warn = reduction_warning(&cfg, &car_cfg)
                            .map(|w| format!(" · {w}"))
                            .unwrap_or_default();
                        let status =
                            format!("loaded {} · {} · {note}{warn}", car_cfg.name, cfg.name);
                        (pt, Chain::Motor(chain), status)
                    }
                }
            }
            LoadedConfig::Engine(cfg) => {
                let engine = Engine::from_config(&cfg).map_err(|e| anyhow!(e))?;
                let (chain, note) = build_chain(&cfg, &path);
                controls.audio = params_from(&cfg);
                let status = format!("loaded {} · {note}", engine.name);
                (Powertrain::dyno(engine), Chain::Exhaust(chain), status)
            }
            LoadedConfig::Motor(cfg) => {
                let motor = Motor::from_config(&cfg).map_err(|e| anyhow!(e))?;
                let (chain, note) = build_motor_chain(&cfg, &path);
                controls.motor_audio = motor_levels_from(&cfg);
                let status = format!("loaded {} · {note}", motor.name);
                (Powertrain::dyno(motor), Chain::Motor(chain), status)
            }
        };

        let (audio, producer) = catback_audio::start(4096, SIM_RATE).map_err(|e| anyhow!(e))?;
        let (tx, rx) = mpsc::channel();
        let shared = Arc::new(Mutex::new(UiSnapshot::default()));
        sim_thread::spawn(pt, chain, producer, audio.sample_rate, rx, shared.clone());
        let (watcher, watch_rx) =
            hotreload::watch(&[engines.as_path(), cars.as_path(), motors.as_path()])
                .context("watch config dirs")?;

        Ok(Self {
            shared,
            tx,
            _audio: audio,
            _watcher: watcher,
            watch_rx,
            pending_reload: None,
            status,
            controls,
            cockpit: cockpit::CockpitState::default(),
            torque_scale: 80.0,
            anim_theta: 0.0,
            aux_spin: 0.0,
        })
    }

    fn poll_hot_reload(&mut self) {
        while let Ok(p) = self.watch_rx.try_recv() {
            self.pending_reload = Some((p, Instant::now()));
        }
        // Small settle delay so we don't read a file mid-write.
        if let Some((path, at)) = self.pending_reload.clone() {
            if at.elapsed() > Duration::from_millis(150) {
                let name = path.file_name().unwrap_or_default().to_string_lossy();
                match load_config(&path) {
                    Ok(LoadedConfig::Car(car_cfg, car_path)) => match car_cfg.power_ref() {
                        Ok(PowerRef::Engine(eref)) => {
                            let engine_path = resolve_ref_path(&car_path, eref);
                            match EngineConfig::load(&engine_path) {
                                Ok(cfg) => {
                                    let (chain, chain_note) = build_chain(&cfg, &engine_path);
                                    self.controls.audio = params_from(&cfg);
                                    let _ = self.tx.send(Command::LoadCar(
                                        car_cfg,
                                        SourceCfg::Engine(Box::new(cfg)),
                                        Box::new(Chain::Exhaust(chain)),
                                    ));
                                    self.status = format!("reloading {name} · {chain_note}");
                                }
                                Err(e) => self.status = format!("RELOAD ERROR: {e}"),
                            }
                        }
                        Ok(PowerRef::Motor(mref)) => {
                            let motor_path = resolve_ref_path(&car_path, mref);
                            match MotorConfig::load(&motor_path) {
                                Ok(cfg) => {
                                    let (chain, chain_note) = build_motor_chain(&cfg, &motor_path);
                                    self.controls.motor_audio = motor_levels_from(&cfg);
                                    let warn = reduction_warning(&cfg, &car_cfg)
                                        .map(|w| format!(" · {w}"))
                                        .unwrap_or_default();
                                    let _ = self.tx.send(Command::LoadCar(
                                        car_cfg,
                                        SourceCfg::Motor(Box::new(cfg)),
                                        Box::new(Chain::Motor(chain)),
                                    ));
                                    self.status = format!("reloading {name} · {chain_note}{warn}");
                                }
                                Err(e) => self.status = format!("RELOAD ERROR: {e}"),
                            }
                        }
                        Err(e) => self.status = format!("RELOAD ERROR: {e}"),
                    },
                    Ok(LoadedConfig::Engine(cfg)) => {
                        let (chain, chain_note) = build_chain(&cfg, &path);
                        self.controls.audio = params_from(&cfg);
                        let _ = self.tx.send(Command::LoadSource(
                            SourceCfg::Engine(cfg),
                            Box::new(Chain::Exhaust(chain)),
                        ));
                        self.status = format!("reloading {name} · {chain_note}");
                    }
                    Ok(LoadedConfig::Motor(cfg)) => {
                        let (chain, chain_note) = build_motor_chain(&cfg, &path);
                        self.controls.motor_audio = motor_levels_from(&cfg);
                        let _ = self.tx.send(Command::LoadSource(
                            SourceCfg::Motor(cfg),
                            Box::new(Chain::Motor(chain)),
                        ));
                        self.status = format!("reloading {name} · {chain_note}");
                    }
                    Err(e) => self.status = format!("RELOAD ERROR: {e}"),
                }
                self.pending_reload = None;
            }
        }
    }

    fn handle_input(&mut self, ctx: &egui::Context) {
        let dt = ctx.input(|i| i.stable_dt).min(0.1);
        let (up, starter, ign_toggle, clutch, brake) = ctx.input(|i| {
            (
                i.key_down(egui::Key::W) || i.key_down(egui::Key::ArrowUp),
                i.key_down(egui::Key::S),
                i.key_pressed(egui::Key::I),
                i.key_down(egui::Key::C),
                i.key_down(egui::Key::Space),
            )
        });
        let rate = if up { 2.2 } else { -3.0 };
        self.controls.throttle = (self.controls.throttle + rate * dt).clamp(0.0, 1.0);
        self.controls.starter = starter;
        if ign_toggle {
            self.controls.ignition = !self.controls.ignition;
        }

        // Gearbox: sequential and direct-select, plus neutral and car reset.
        let shifts: Vec<GearRequest> = ctx.input(|i| {
            let mut v = Vec::new();
            if i.key_pressed(egui::Key::X) {
                v.push(GearRequest::Up);
            }
            if i.key_pressed(egui::Key::Z) {
                v.push(GearRequest::Down);
            }
            if i.key_pressed(egui::Key::N) {
                v.push(GearRequest::Neutral);
            }
            for (key, n) in [
                (egui::Key::Num1, 1),
                (egui::Key::Num2, 2),
                (egui::Key::Num3, 3),
                (egui::Key::Num4, 4),
                (egui::Key::Num5, 5),
                (egui::Key::Num6, 6),
            ] {
                if i.key_pressed(key) {
                    v.push(GearRequest::Select(n));
                }
            }
            v
        });
        for req in shifts {
            let _ = self.tx.send(Command::Shift(req));
        }
        if ctx.input(|i| i.key_pressed(egui::Key::R)) {
            let _ = self.tx.send(Command::ResetCar);
        }
        if ctx.input(|i| i.key_pressed(egui::Key::G)) {
            let _ = self.tx.send(Command::ToggleRig);
        }
        if ctx.input(|i| i.key_pressed(egui::Key::V)) {
            self.cockpit.view3d = !self.cockpit.view3d;
        }
        // Virtual mic: [M] walks the gas network, shift reverses.
        if ctx.input(|i| i.key_pressed(egui::Key::M)) {
            let delta = if ctx.input(|i| i.modifiers.shift) {
                -1
            } else {
                1
            };
            let _ = self.tx.send(Command::MicCycle(delta));
        }

        let _ = self
            .tx
            .send(Command::Throttle(self.controls.throttle as f64));
        let _ = self.tx.send(Command::Starter(self.controls.starter));
        let _ = self.tx.send(Command::Ignition(self.controls.ignition));
        let _ = self.tx.send(Command::ClutchKey(clutch));
        let _ = self.tx.send(Command::BrakeKey(brake));
        if self.controls.dyno_hold {
            let _ = self
                .tx
                .send(Command::DynoHold(Some(self.controls.dyno_rpm as f64)));
        } else {
            let _ = self.tx.send(Command::Dyno(self.controls.dyno as f64));
        }
        if self.controls.audio_changed {
            let _ = self.tx.send(Command::Audio(self.controls.audio));
            self.controls.audio_changed = false;
        }
        if self.controls.motor_audio_changed {
            let _ = self.tx.send(Command::MotorAudio(self.controls.motor_audio));
            self.controls.motor_audio_changed = false;
        }
        if self.controls.assists_changed {
            let _ = self.tx.send(Command::Assists(self.controls.assists));
            self.controls.assists_changed = false;
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.poll_hot_reload();
        self.handle_input(&ctx);

        let snap = self.shared.lock().map(|s| s.clone()).unwrap_or_default();
        if !snap.status.is_empty() && snap.status != "running" {
            self.status = snap.status.clone();
        }
        if snap.gauges.torque_nm > 0.85 * self.torque_scale {
            self.torque_scale = (snap.gauges.torque_nm * 1.4 / 50.0).ceil() * 50.0;
        }

        let cycle = catback_sim::mechanism::CYCLE;
        let dt = ctx.input(|i| i.stable_dt).min(0.1) as f64;
        self.anim_theta = catback_sim::wrap(self.anim_theta + snap.view.omega * dt, cycle);
        let diff = (snap.view.theta - self.anim_theta).rem_euclid(cycle);
        let signed = if diff > cycle / 2.0 {
            diff - cycle
        } else {
            diff
        };
        self.anim_theta = catback_sim::wrap(self.anim_theta + signed * 0.15, cycle);

        // Auxiliary display spin: real shaft speeds are a strobing blur at
        // frame rate, so gear them down — turbo 50:1, motor rotor 20:1.
        if let Some(m) = &snap.motor {
            let disp_rpm = m.rpm / 20.0;
            self.aux_spin = catback_sim::wrap(
                self.aux_spin + disp_rpm / 60.0 * std::f64::consts::TAU * dt,
                std::f64::consts::TAU,
            );
        } else if let Some(tb) = snap.view.banks.iter().find_map(|b| b.turbo.as_ref()) {
            let disp_rpm = tb.shaft_rpm as f64 / 50.0;
            self.aux_spin = catback_sim::wrap(
                self.aux_spin + disp_rpm / 60.0 * std::f64::consts::TAU * dt,
                std::f64::consts::TAU,
            );
        }

        cockpit::draw(
            ui,
            &snap,
            &mut self.controls,
            &mut self.cockpit,
            &self.status,
            self.torque_scale,
            self.anim_theta,
            self.aux_spin,
        );

        // The cockpit animates continuously.
        ctx.request_repaint();
    }
}
