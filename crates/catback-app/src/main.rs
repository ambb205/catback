#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod cockpit;
mod hotreload;
mod sim_thread;

use anyhow::{anyhow, Context};
use catback_sim::{Engine, EngineConfig};
use cockpit::Controls;
use sim_thread::{Command, UiSnapshot};
use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1180.0, 660.0])
            .with_title("CATBACK // ENGINE SIMULATOR"),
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
    /// Sticky torque-gauge full-scale; grows to fit whatever engine is loaded.
    torque_scale: f64,
}

fn engines_dir() -> PathBuf {
    let cwd = PathBuf::from("engines");
    if cwd.is_dir() {
        return cwd;
    }
    // Dev convenience: running from somewhere other than the workspace root.
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../engines")
}

impl App {
    fn new() -> anyhow::Result<Self> {
        let dir = engines_dir();
        let path = std::env::args()
            .nth(1)
            .map(PathBuf::from)
            .unwrap_or_else(|| dir.join("thumper.ron"));
        let cfg = EngineConfig::load(&path)
            .map_err(|e| anyhow!("{}: {e}", path.display()))?;
        let engine = Engine::from_config(&cfg).map_err(|e| anyhow!(e))?;
        let name = engine.name.clone();

        let (audio, producer) = catback_audio::start(4096).map_err(|e| anyhow!(e))?;
        let (tx, rx) = mpsc::channel();
        let shared = Arc::new(Mutex::new(UiSnapshot::default()));
        sim_thread::spawn(engine, producer, audio.sample_rate, rx, shared.clone());
        let (watcher, watch_rx) = hotreload::watch(&dir).context("watch engines dir")?;

        Ok(Self {
            shared,
            tx,
            _audio: audio,
            _watcher: watcher,
            watch_rx,
            pending_reload: None,
            status: format!("loaded {name}"),
            controls: Controls::default(),
            torque_scale: 80.0,
        })
    }

    fn poll_hot_reload(&mut self) {
        while let Ok(p) = self.watch_rx.try_recv() {
            self.pending_reload = Some((p, Instant::now()));
        }
        // Small settle delay so we don't read a file mid-write.
        if let Some((path, at)) = self.pending_reload.clone() {
            if at.elapsed() > Duration::from_millis(150) {
                match EngineConfig::load(&path) {
                    Ok(cfg) => {
                        let _ = self.tx.send(Command::Load(Box::new(cfg)));
                        self.status = format!(
                            "reloading {}",
                            path.file_name().unwrap_or_default().to_string_lossy()
                        );
                    }
                    Err(e) => self.status = format!("RELOAD ERROR: {e}"),
                }
                self.pending_reload = None;
            }
        }
    }

    fn handle_input(&mut self, ctx: &egui::Context) {
        let dt = ctx.input(|i| i.stable_dt).min(0.1);
        let (up, starter, ign_toggle) = ctx.input(|i| {
            (
                i.key_down(egui::Key::W) || i.key_down(egui::Key::ArrowUp),
                i.key_down(egui::Key::S),
                i.key_pressed(egui::Key::I),
            )
        });
        let rate = if up { 2.2 } else { -3.0 };
        self.controls.throttle = (self.controls.throttle + rate * dt).clamp(0.0, 1.0);
        self.controls.starter = starter;
        if ign_toggle {
            self.controls.ignition = !self.controls.ignition;
        }

        let _ = self.tx.send(Command::Throttle(self.controls.throttle as f64));
        let _ = self.tx.send(Command::Starter(self.controls.starter));
        let _ = self.tx.send(Command::Ignition(self.controls.ignition));
        let _ = self.tx.send(Command::Dyno(self.controls.dyno as f64));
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
        cockpit::draw(ui, &snap, &mut self.controls, &self.status, self.torque_scale);

        // The cockpit animates continuously.
        ctx.request_repaint();
    }
}
