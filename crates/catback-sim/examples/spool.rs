//! Turbo acceptance harness (spec 2026-07-02): lag, boost regulation, BOV
//! event, flutter (forced-None variant), overspeed — on a dyno-held engine so
//! the limiter never contaminates the measurement (the steady.rs lesson).
//! Writes spool.wav (wet chain, incl. whine/vent voices) for the ear.
//!
//! Usage: cargo run --release -p catback-sim --example spool [-- engines/i6_turbo.ron]

use catback_audio::{AudioParams, ExhaustChain, TurboKeys};
use catback_sim::config::BovConfig;
use catback_sim::{Engine, EngineConfig, Powertrain, DT, SIM_RATE};
use std::io::Write;
use std::path::{Path, PathBuf};

/// Dyno hold: PI on rpm error. Slow integrator + light proportional is
/// stable against the boost-torque ramp.
const HOLD_RPM: f64 = 3600.0;
const KP: f64 = 0.4;
const KI: f64 = 8.0;

fn main() {
    let path = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../engines/i6_turbo.ron")
        });
    let cfg = EngineConfig::load(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let turbo_cfg = cfg.exhaust.banks[0]
        .turbo
        .clone()
        .expect("spool.rs needs a turbo engine");
    let target = turbo_cfg.wastegate.boost_target_kpa;
    // Control (small turbo) vs showcase (big single) bands.
    let control = cfg.name.contains("COMMUTER");
    let (lag_lo, lag_hi) = if control { (0.03, 0.8) } else { (0.3, 2.5) };

    println!("=== SPOOL: {} (boost target {target:.0} kPa) ===", cfg.name);

    // ---- scenario 1: spool + hold + lift (BOV as configured) ----
    let mut pt = rig(&cfg);
    let (chain_params, ir) = chain_setup(&cfg, &path);
    let mut chain = ExhaustChain::new(SIM_RATE, chain_params, ir.as_deref());
    let mut wav: Vec<f32> = Vec::new();

    hold_at(&mut pt, HOLD_RPM, 3.0, 0.12, &mut chain, &mut wav); // settle at part throttle
    pt.engine_mut().inputs.throttle = 1.0; // the step; lag clock starts now
    let mut t = 0.0f64;
    let mut t_boost = f64::NAN;
    let mut shaft_peak = 0.0f64;
    let mut load_peak = 0.0f64;
    let mut boost_tail = Vec::new(); // last second of the WOT hold
    let wall = std::time::Instant::now();
    while t < 6.0 {
        step_held(&mut pt, HOLD_RPM, &mut chain, &mut wav);
        t += DT;
        let ts = pt.engine().turbo_state().unwrap();
        shaft_peak = shaft_peak.max(ts.shaft_rpm);
        load_peak = load_peak.max(ts.load);
        if t_boost.is_nan() && ts.boost_kpa >= 0.9 * target {
            t_boost = t;
        }
        if t > 5.0 {
            boost_tail.push(ts.boost_kpa);
        }
    }
    let boost_held = boost_tail.iter().sum::<f64>() / boost_tail.len() as f64;

    // Lift: BOV event.
    pt.engine_mut().inputs.throttle = 0.0;
    let (mut vent_peak, mut boost_after) = (0.0f64, f64::NAN);
    let mut t_lift = 0.0;
    while t_lift < 1.0 {
        step_held(&mut pt, HOLD_RPM, &mut chain, &mut wav);
        t_lift += DT;
        let ts = pt.engine().turbo_state().unwrap();
        vent_peak = vent_peak.max(ts.vent_kgs + ts.surge_kgs);
        if t_lift >= 0.8 && boost_after.is_nan() {
            boost_after = ts.boost_kpa;
        }
    }
    let rt = wall.elapsed().as_secs_f64() / (t + t_lift);

    println!("  time to 90% boost: {t_boost:5.2} s   (band {lag_lo}-{lag_hi})");
    println!("  boost held (5-6s): {boost_held:5.1} kPa (target {target:.0})");
    println!(
        "  shaft peak: {shaft_peak:7.0} rpm (max {:.0})",
        turbo_cfg.shaft.rpm_max
    );
    println!("  whine-key load peak: {load_peak:.2} (whine is knob x load^2)");
    println!("  lift: vent+surge peak {vent_peak:.3} kg/s, boost at +0.8s {boost_after:5.1} kPa");
    println!("  compute RT/DT = {rt:.2}");

    assert!(rt < 1.0, "slower than real time");
    assert!(
        (lag_lo..=lag_hi).contains(&t_boost),
        "time-to-boost {t_boost:.2}s outside [{lag_lo}, {lag_hi}] — tune shaft inertia / turbine area"
    );
    assert!(
        (0.85 * target..=1.15 * target).contains(&boost_held),
        "held boost {boost_held:.1} kPa vs target {target:.0} — tune wastegate area / WG_PBAND"
    );
    assert!(
        shaft_peak <= turbo_cfg.shaft.rpm_max * 1.04,
        "shaft grazed the overspeed clamp — wastegate too small"
    );
    assert!(
        load_peak > 0.6,
        "whine key must approach 1 at full boost (got {load_peak:.2}) — its \
         normalization has drifted from the map tuning again"
    );
    assert!(
        vent_peak > 0.02,
        "no vent event on lift ({vent_peak:.3} kg/s)"
    );
    // This reads the CHARGE node, which a compressor freewheeling at high
    // shaft rpm genuinely holds pressurized against the open BOV for a
    // moment — the instant collapse a driver sees is the plenum gauge
    // (throttle closed = vacuum). So the band asks for a strong decay, not
    // an instant one.
    assert!(
        boost_after < 0.45 * target,
        "charge pressure must decay after lift, still {boost_after:.1} kPa"
    );

    // ---- scenario 2: flutter (BOV forced off) ----
    let mut cfg2 = cfg.clone();
    cfg2.exhaust.banks[0].turbo.as_mut().unwrap().bov = BovConfig::None;
    let mut pt = rig(&cfg2);
    let mut chain2 = ExhaustChain::new(SIM_RATE, chain_params, ir.as_deref());
    hold_at(&mut pt, HOLD_RPM, 3.0, 0.12, &mut chain2, &mut wav);
    pt.engine_mut().inputs.throttle = 1.0;
    for _ in 0..(4.0 / DT) as usize {
        step_held(&mut pt, HOLD_RPM, &mut chain2, &mut wav);
    }
    pt.engine_mut().inputs.throttle = 0.0;
    let (mut onsets, mut prev_surge) = (0usize, 0.0f64);
    let mut t_f = 0.0;
    while t_f < 1.2 {
        step_held(&mut pt, HOLD_RPM, &mut chain2, &mut wav);
        t_f += DT;
        let s = pt.engine().turbo_state().unwrap().surge_kgs;
        if prev_surge <= 1e-4 && s > 1e-4 {
            onsets += 1;
        }
        prev_surge = s;
    }
    let rate = onsets as f64 / t_f;
    println!("  flutter (bov: None): {onsets} surge onsets in {t_f:.1}s ({rate:.0} Hz)");
    assert!(onsets >= 3, "no flutter with the BOV removed");
    assert!(
        (3.0..=80.0).contains(&rate),
        "flutter rate {rate:.0} Hz implausible"
    );

    let wav_path = PathBuf::from(format!(
        "{}_spool.wav",
        path.file_stem().unwrap_or_default().to_string_lossy()
    ));
    write_wav_mono16(&wav_path, &wav, SIM_RATE);
    println!(
        "  wrote {} ({:.1}s) — LISTEN to it",
        wav_path.display(),
        wav.len() as f64 * DT
    );
}

fn rig(cfg: &EngineConfig) -> Powertrain {
    let engine = Engine::from_config(cfg).expect("build engine");
    let mut pt = Powertrain::dyno(engine);
    // Crank and catch (bringup pattern).
    let mut caught = false;
    let mut t = 0.0;
    while t < 4.0 {
        pt.engine_mut().inputs.ignition = t >= 0.2;
        if !caught && pt.engine().rpm() > 1000.0 {
            caught = true;
        }
        pt.engine_mut().inputs.starter = t >= 0.2 && !caught;
        pt.step(DT);
        t += DT;
    }
    assert!(caught, "engine never caught");
    pt
}

/// One dyno-held step: PI brake toward `rpm`, chain fed with turbo keys.
fn step_held(pt: &mut Powertrain, rpm: f64, chain: &mut ExhaustChain, wav: &mut Vec<f32>) {
    let err = pt.engine().rpm() - rpm;
    let brake = (pt.dyno_nm() + KI * err * DT).clamp(0.0, 900.0);
    pt.set_dyno((brake + KP * err).clamp(0.0, 900.0));
    pt.step(DT);
    if let Some(ts) = pt.engine().turbo_state() {
        // Same rule as sim_thread: recirc valves are heard barely at all.
        let vent_key = if ts.recirc { 0.15 } else { 1.0 } * (ts.vent_kgs + ts.surge_kgs);
        chain.turbo = TurboKeys {
            shaft_hz: (ts.shaft_rpm / 60.0) as f32,
            load: ts.load as f32,
            vent: vent_key as f32,
        };
    }
    wav.push(chain.process(pt.engine().audio_signal() as f32));
}

fn hold_at(
    pt: &mut Powertrain,
    rpm: f64,
    secs: f64,
    throttle: f64,
    chain: &mut ExhaustChain,
    wav: &mut Vec<f32>,
) {
    pt.engine_mut().inputs.throttle = throttle;
    for _ in 0..(secs / DT) as usize {
        step_held(pt, rpm, chain, wav);
    }
}

fn chain_setup(cfg: &EngineConfig, path: &Path) -> (AudioParams, Option<Vec<f32>>) {
    let params = AudioParams {
        volume: cfg.audio.volume as f32,
        convolution: cfg.audio.convolution as f32,
        lf_noise: cfg.audio.lf_noise as f32,
        hf_noise: cfg.audio.hf_noise as f32,
        brightness: cfg.audio.brightness as f32,
        whine: cfg.audio.whine as f32,
    };
    let ir = cfg.audio.impulse_response.as_ref().and_then(|rel| {
        let root = path
            .parent()
            .and_then(|p| p.parent())
            .unwrap_or(Path::new("."));
        let ir_path = if Path::new(rel).is_file() {
            PathBuf::from(rel)
        } else {
            root.join(rel)
        };
        catback_audio::load_ir_wav(&ir_path, SIM_RATE).ok()
    });
    (params, ir)
}

fn write_wav_mono16(path: &Path, samples: &[f32], rate: u32) {
    let mut f = std::fs::File::create(path).expect("create wav");
    let data_len = (samples.len() * 2) as u32;
    let mut h = Vec::with_capacity(44);
    h.extend(b"RIFF");
    h.extend((36 + data_len).to_le_bytes());
    h.extend(b"WAVEfmt ");
    h.extend(16u32.to_le_bytes());
    h.extend(1u16.to_le_bytes()); // PCM
    h.extend(1u16.to_le_bytes()); // mono
    h.extend(rate.to_le_bytes());
    h.extend((rate * 2).to_le_bytes());
    h.extend(2u16.to_le_bytes());
    h.extend(16u16.to_le_bytes());
    h.extend(b"data");
    h.extend(data_len.to_le_bytes());
    f.write_all(&h).unwrap();
    let pcm: Vec<u8> = samples
        .iter()
        .flat_map(|s| (((s.clamp(-1.0, 1.0)) * 32767.0) as i16).to_le_bytes())
        .collect();
    f.write_all(&pcm).unwrap();
}
