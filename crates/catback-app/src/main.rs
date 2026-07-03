#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod cockpit;
mod driver;
mod hotreload;
mod sim_thread;

use anyhow::{anyhow, Context};
use catback_audio::{AudioParams, ExhaustChain};
use catback_sim::{CarConfig, Engine, EngineConfig, GearRequest, Powertrain, SIM_RATE};
use cockpit::Controls;
use sim_thread::{Command, UiSnapshot};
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
    /// UI-side turbo impeller angle (geared-down display spin; visual only).
    turbo_spin: f64,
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

/// Build the presentation chain for a config, loading its impulse response.
/// IR paths are workspace-root-relative; falls back to resolving beside the
/// engine file's parent. Returns the chain plus a status note.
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

/// Resolve a car's engine reference: as-is, else workspace-root-relative
/// (the car file's parent's parent, mirroring IR resolution).
fn resolve_engine_path(car_path: &Path, engine_ref: &str) -> PathBuf {
    let candidate = PathBuf::from(engine_ref);
    if candidate.is_file() {
        return candidate;
    }
    car_path
        .parent()
        .and_then(|p| p.parent())
        .map(|root| root.join(engine_ref))
        .unwrap_or(candidate)
}

/// A `.ron` on disk is either a car or an engine; parse decides (a car file
/// has `engine`/`mass_kg`, an engine file has `mechanism`, so exactly one
/// deserializes).
enum LoadedConfig {
    Car(Box<CarConfig>, PathBuf),
    Engine(Box<EngineConfig>),
}

fn load_config(path: &Path) -> Result<LoadedConfig, String> {
    let s = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    if let Ok(car) = CarConfig::from_ron_str(&s) {
        return Ok(LoadedConfig::Car(Box::new(car), path.to_path_buf()));
    }
    EngineConfig::from_ron_str(&s).map(|e| LoadedConfig::Engine(Box::new(e)))
}

impl App {
    fn new() -> anyhow::Result<Self> {
        let engines = config_dir("engines");
        let cars = config_dir("cars");
        let path = std::env::args()
            .nth(1)
            .map(PathBuf::from)
            .unwrap_or_else(|| engines.join("thumper.ron"));

        let loaded = load_config(&path).map_err(|e| anyhow!("{}: {e}", path.display()))?;
        let (pt, engine_cfg, status) = match loaded {
            LoadedConfig::Car(car_cfg, car_path) => {
                let engine_ref = match car_cfg.power_ref() {
                    Ok(catback_sim::config::PowerRef::Engine(e)) => e.to_string(),
                    Ok(catback_sim::config::PowerRef::Motor(_)) => {
                        return Err(anyhow!("motor cars: Task 7"))
                    }
                    Err(e) => return Err(anyhow!(e)),
                };
                let engine_path = resolve_engine_path(&car_path, &engine_ref);
                let cfg = EngineConfig::load(&engine_path)
                    .map_err(|e| anyhow!("{}: {e}", engine_path.display()))?;
                let engine = Engine::from_config(&cfg).map_err(|e| anyhow!(e))?;
                let pt = Powertrain::with_car(engine, &car_cfg).map_err(|e| anyhow!(e))?;
                let status = format!("loaded {} · {}", car_cfg.name, cfg.name);
                (pt, cfg, status)
            }
            LoadedConfig::Engine(cfg) => {
                let engine = Engine::from_config(&cfg).map_err(|e| anyhow!(e))?;
                let status = format!("loaded {}", engine.name);
                (Powertrain::dyno(engine), *cfg, status)
            }
        };
        let (chain, chain_note) = build_chain(&engine_cfg, &path);

        let (audio, producer) = catback_audio::start(4096, SIM_RATE).map_err(|e| anyhow!(e))?;
        let (tx, rx) = mpsc::channel();
        let shared = Arc::new(Mutex::new(UiSnapshot::default()));
        sim_thread::spawn(pt, chain, producer, audio.sample_rate, rx, shared.clone());
        let (watcher, watch_rx) =
            hotreload::watch(&[engines.as_path(), cars.as_path()]).context("watch config dirs")?;

        let controls = Controls {
            audio: params_from(&engine_cfg),
            ..Default::default()
        };
        Ok(Self {
            shared,
            tx,
            _audio: audio,
            _watcher: watcher,
            watch_rx,
            pending_reload: None,
            status: format!("{status} · {chain_note}"),
            controls,
            cockpit: cockpit::CockpitState::default(),
            torque_scale: 80.0,
            anim_theta: 0.0,
            turbo_spin: 0.0,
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
                    Ok(LoadedConfig::Car(car_cfg, car_path)) => {
                        let engine_ref = match car_cfg.power_ref() {
                            Ok(catback_sim::config::PowerRef::Engine(e)) => e.to_string(),
                            Ok(catback_sim::config::PowerRef::Motor(_)) => {
                                self.status = "motor cars: Task 7".into();
                                self.pending_reload = None;
                                return;
                            }
                            Err(e) => {
                                self.status = format!("RELOAD ERROR: {e}");
                                self.pending_reload = None;
                                return;
                            }
                        };
                        let engine_path = resolve_engine_path(&car_path, &engine_ref);
                        match EngineConfig::load(&engine_path) {
                            Ok(cfg) => {
                                let (chain, chain_note) = build_chain(&cfg, &engine_path);
                                self.controls.audio = params_from(&cfg);
                                let _ = self.tx.send(Command::LoadCar(
                                    car_cfg,
                                    Box::new(cfg),
                                    Box::new(chain),
                                ));
                                self.status = format!("reloading {name} · {chain_note}");
                            }
                            Err(e) => self.status = format!("RELOAD ERROR: {e}"),
                        }
                    }
                    Ok(LoadedConfig::Engine(cfg)) => {
                        let (chain, chain_note) = build_chain(&cfg, &path);
                        self.controls.audio = params_from(&cfg);
                        let _ = self.tx.send(Command::LoadEngine(cfg, Box::new(chain)));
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

        // Turbo impeller display spin: real shaft speed is a strobing blur at
        // frame rate, so show it geared down 50:1 — readable, visual-only.
        if let Some(tb) = snap.view.banks.iter().find_map(|b| b.turbo.as_ref()) {
            let disp_rpm = tb.shaft_rpm as f64 / 50.0;
            self.turbo_spin = catback_sim::wrap(
                self.turbo_spin + disp_rpm / 60.0 * std::f64::consts::TAU * dt,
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
            self.turbo_spin,
        );

        // The cockpit animates continuously.
        ctx.request_repaint();
    }
}
