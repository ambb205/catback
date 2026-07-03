//! Overrun-drone diagnosis: replay the reported maneuver — 2nd gear, WOT to
//! redline, lift, coast in gear — recording every virtual-mic tap at once,
//! plus the far-field chain wet (with IR) and dry (without).
//!
//! A drone that HOLDS frequency while rpm sweeps is a resonance (pipe mode,
//! muffler Helmholtz, IR mode); one that TRACKS rpm is the DFCO pumping tone.
//! The first tap along the gas path where a tone appears is where it is born;
//! taps downstream show what amplifies it. Predicted pipe/muffler mode
//! frequencies are printed for line-up.
//!
//! Writes drone_wet.wav (the isolated maneuver, listenable).
//!
//! Usage: cargo run --release -p catback-sim --example drone [-- cars/commuter.ron]

use catback_audio::{AudioParams, ExhaustChain};
use catback_sim::{CarConfig, Engine, EngineConfig, GearRequest, Powertrain, DT, SIM_RATE};
use rustfft::num_complex::Complex;
use rustfft::FftPlanner;
use std::io::Write;
use std::path::{Path, PathBuf};

const FFT_N: usize = 8192;
const HOP: usize = 2048;
const MAX_FREQ: f32 = 4000.0;
const CLUTCH_OPEN_RATE: f64 = 12.0;
const CLUTCH_CLOSE_RATE: f64 = 6.0;
const LAUNCH_ENGAGE_RATE: f64 = 1.4;
const COAST_END_RPM: f64 = 1700.0;

fn main() {
    let car_path = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../cars/commuter.ron"));
    let car_cfg =
        CarConfig::load(&car_path).unwrap_or_else(|e| panic!("{}: {e}", car_path.display()));
    let root = car_path
        .parent()
        .and_then(|p| p.parent())
        .unwrap_or(Path::new("."))
        .to_path_buf();
    let engine_ref = match car_cfg.power_ref() {
        Ok(catback_sim::config::PowerRef::Engine(e)) => e.to_string(),
        Ok(catback_sim::config::PowerRef::Motor(_)) => panic!("motor cars: engine harness only"),
        Err(e) => panic!("{e}"),
    };
    let engine_path = if Path::new(&engine_ref).is_file() {
        PathBuf::from(&engine_ref)
    } else {
        root.join(&engine_ref)
    };
    let eng_cfg = EngineConfig::load(&engine_path)
        .unwrap_or_else(|e| panic!("{}: {e}", engine_path.display()));
    println!("=== DRONE HUNT: {} // {} ===", car_cfg.name, eng_cfg.name);
    let shift_rpm = eng_cfg.ignition.rev_limit_rpm - 200.0;

    let params = AudioParams {
        volume: eng_cfg.audio.volume as f32,
        convolution: eng_cfg.audio.convolution as f32,
        lf_noise: eng_cfg.audio.lf_noise as f32,
        hf_noise: eng_cfg.audio.hf_noise as f32,
        brightness: eng_cfg.audio.brightness as f32,
        whine: eng_cfg.audio.whine as f32,
    };
    let ir = eng_cfg.audio.impulse_response.as_ref().and_then(|rel| {
        let p = if Path::new(rel).is_file() {
            PathBuf::from(rel)
        } else {
            root.join(rel)
        };
        catback_audio::load_ir_wav(&p, SIM_RATE).ok()
    });
    let mut chain_wet = ExhaustChain::new(SIM_RATE, params, ir.as_deref());
    let mut chain_dry = ExhaustChain::new(SIM_RATE, params, None);

    // ---- drive the maneuver ----
    let engine = Engine::from_config(&eng_cfg).expect("build engine");
    let mut pt = Powertrain::with_car(engine, &car_cfg).expect("build car");
    catch_and_idle(&mut pt);
    launch_to_gear2(&mut pt, shift_rpm);

    let taps = pt.engine().mic_taps();
    let n_taps = taps.len();
    let mut names: Vec<String> = taps.iter().map(|(_, l)| l.clone()).collect();
    names.push("FAR FIELD WET (chain+IR)".into());
    names.push("FAR FIELD DRY (chain, no IR)".into());
    let mut sigs: Vec<Vec<f32>> = vec![Vec::new(); n_taps + 2];
    let mut rpm_log: Vec<f32> = Vec::new();

    // 0.5 s of WOT context, then lift and coast in gear to COAST_END_RPM.
    let mut t = 0.0f64;
    let mut i = 0usize;
    loop {
        pt.engine_mut().inputs.throttle = if t < 0.5 { 1.0 } else { 0.0 };
        let flow = pt.step(DT);
        for (k, (tap, _)) in taps.iter().enumerate() {
            sigs[k].push(pt.engine().mic_sample(*tap, flow) as f32);
        }
        let sig = pt.engine().audio_signal() as f32;
        sigs[n_taps].push(chain_wet.process(sig));
        sigs[n_taps + 1].push(chain_dry.process(sig));
        if i % HOP == 0 {
            rpm_log.push(pt.engine().rpm() as f32);
        }
        t += DT;
        i += 1;
        if (t > 1.0 && pt.engine().rpm() < COAST_END_RPM) || t > 25.0 {
            break;
        }
    }
    let rpm_end = pt.engine().rpm();
    println!(
        "maneuver: lift at t=0.50s from {shift_rpm:.0} rpm, coast to {rpm_end:.0} rpm over {t:.1}s\n"
    );
    write_wav("drone_wet.wav", &sigs[n_taps]);
    println!("wrote drone_wet.wav ({t:.1}s)\n");

    // ---- predictions to line tones up against ----
    let view = pt.engine().view();
    let bank = &view.banks[0];
    let t_pipe: f32 =
        bank.pipe_cells.iter().map(|(tk, _)| tk).sum::<f32>() / bank.pipe_cells.len() as f32;
    let c = (1.4f64 * 287.0 * t_pipe as f64).sqrt();
    let l_pipe = eng_cfg.exhaust.banks[0].pipe.length_m;
    let ladder: Vec<String> = (1..=8)
        .map(|n| format!("{:.0}", n as f64 * c / (2.0 * l_pipe)))
        .collect();
    println!("--- predictions (main pipe avg {t_pipe:.0} K, c={c:.0} m/s) ---");
    println!(
        "  open-open pipe modes ({l_pipe} m): {} Hz",
        ladder.join(" / ")
    );
    if let Some(m) = &eng_cfg.exhaust.banks[0].muffler {
        let r = m.tailpipe.diameter_mm / 2000.0;
        let a = std::f64::consts::PI * r * r;
        let l_eff = m.tailpipe.length_m + 1.2 * r;
        let v = m.volume_l / 1000.0;
        let fh = c / (2.0 * std::f64::consts::PI) * (a / (v * l_eff)).sqrt();
        println!("  muffler Helmholtz (rough): {fh:.0} Hz");
    }
    println!("  DFCO pumping fundamental tracks rpm: rpm/60 x (cyl/2); harmonics 2x, 3x...\n");

    // ---- chain noise-envelope statistics (for tuning the noise floor) ----
    // Replicates the chain's pulsation tracker (A_FLOW_DC/A_NOISE_ENV in
    // catback-audio) on the recorded tailpipe flow: how much noise-driving
    // pulsation exists at WOT vs on the coast.
    {
        let (mut flow_dc, mut fast, mut bed) = (0.0f32, 0.0f32, 0.0f32);
        let (mut wot_acc, mut wot_n) = (0.0f64, 0u64);
        let (mut coast_acc, mut coast_n) = (0.0f64, 0u64);
        for (j, &f) in sigs[0].iter().enumerate() {
            flow_dc += (f - flow_dc) * 0.002;
            let pulsation = (f - flow_dc).abs();
            fast = (fast + (pulsation - fast) * 0.05).min(0.5);
            bed += (pulsation - bed) * 4e-5;
            let env = fast + bed;
            let tj = j as f64 * DT;
            if tj < 0.5 {
                wot_acc += env as f64;
                wot_n += 1;
            } else if tj > 0.8 {
                coast_acc += env as f64;
                coast_n += 1;
            }
        }
        println!(
            "--- chain noise envelope: WOT mean {:.4}, coast mean {:.4} (ratio {:.1}x) ---\n",
            wot_acc / wot_n as f64,
            coast_acc / coast_n as f64,
            (wot_acc / wot_n as f64) / (coast_acc / coast_n.max(1) as f64).max(1e-9)
        );
    }

    // ---- per-signal stationary-tone hunt over the coast ----
    let bin_hz = SIM_RATE as f32 / FFT_N as f32;
    let coast_from = ((0.8 * SIM_RATE as f64) as usize) / HOP; // past the lift burst
    println!("--- stationary tones during coast (freq holds while rpm sweeps) ---");
    for (k, name) in names.iter().enumerate() {
        let spec = stft(&sigs[k]);
        let tones = stationary_tones(&spec, &rpm_log, bin_hz, coast_from);
        let desc = if tones.is_empty() {
            "-".into()
        } else {
            tones
                .iter()
                .map(|(f, db, secs)| format!("{f:.0} Hz {db:.0} dB for {secs:.1}s"))
                .collect::<Vec<_>>()
                .join(",  ")
        };
        println!("  {name:32} {desc}");
    }

    // ---- tone salience: how far the pumping tone pokes out of each frame's
    // noise floor during the coast (median over frames). This is THE drone
    // metric — masking fixes should drive it down without inflating coast RMS.
    let ncyl = match &eng_cfg.mechanism {
        catback_sim::config::MechanismConfig::CrankSlider(c) => c.cylinders.len(),
    };
    println!("\n--- drone metrics over the coast (far field) ---");
    for k in [n_taps, n_taps + 1] {
        let spec = stft(&sigs[k]);
        let mut saliences: Vec<f32> = Vec::new();
        for (fi, frame) in spec.iter().enumerate().skip(coast_from) {
            let rpm = rpm_log[fi.min(rpm_log.len() - 1)];
            let f_pump = rpm / 60.0 * (ncyl as f32 / 2.0);
            if f_pump < 40.0 {
                continue;
            }
            // Strongest bin within ±15% of the predicted pumping fundamental.
            let b0 = ((0.85 * f_pump / bin_hz) as usize).max(1);
            let b1 = ((1.15 * f_pump / bin_hz) as usize).min(frame.len() - 1);
            let tone = frame[b0..=b1].iter().fold(-120.0f32, |a, &v| a.max(v));
            let mut sorted = frame.to_vec();
            sorted.sort_by(|a, b| a.total_cmp(b));
            let floor = sorted[sorted.len() / 2];
            saliences.push(tone - floor);
        }
        saliences.sort_by(|a, b| a.total_cmp(b));
        let med = saliences.get(saliences.len() / 2).copied().unwrap_or(0.0);
        let coast_start = (coast_from * HOP).min(sigs[k].len());
        let coast = &sigs[k][coast_start..];
        let rms = (coast.iter().map(|s| (s * s) as f64).sum::<f64>() / coast.len() as f64).sqrt();
        println!(
            "  {:32} tone salience median {med:5.1} dB above frame floor, coast RMS {rms:.4}",
            names[k]
        );
    }
    println!("\n--- top peaks per tap at rpm slices (H = on the pumping ladder) ---");
    for target in [5000.0f32, 3500.0, 2500.0] {
        let Some(frame) = rpm_log
            .iter()
            .enumerate()
            .skip(coast_from)
            .find(|(_, r)| **r <= target)
            .map(|(f, _)| f)
        else {
            continue;
        };
        let rpm = rpm_log[frame];
        let f_pump = rpm / 60.0 * (ncyl as f32 / 2.0);
        println!("  @ {rpm:.0} rpm (pumping fund {f_pump:.0} Hz):");
        for (k, name) in names.iter().enumerate() {
            let spec = stft(&sigs[k]);
            let frame = frame.min(spec.len() - 1);
            let pk = peaks(&spec[frame], bin_hz);
            let list: Vec<String> = pk
                .iter()
                .take(5)
                .map(|&(f, db)| {
                    let n = f / f_pump.max(1.0);
                    let harm = (n - n.round()).abs() < 0.12 && n >= 0.85;
                    format!("{f:.0}Hz {db:.0}dB{}", if harm { "H" } else { "" })
                })
                .collect();
            println!("    {name:32} {}", list.join("  "));
        }
    }
}

/// Crank, catch, settle to idle in neutral with the clutch open.
fn catch_and_idle(pt: &mut Powertrain) {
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
}

/// Scripted launch, shift to 2nd, and pull to `rpm_target` at WOT.
fn launch_to_gear2(pt: &mut Powertrain, rpm_target: f64) {
    pt.car_mut().unwrap().request_gear(GearRequest::Select(1));
    for _ in 0..(0.2 / DT) as usize {
        pt.step(DT);
    }
    loop {
        let rpm = pt.engine().rpm();
        let view = pt.car().unwrap().view();
        let g = view.gear.unwrap_or(0);
        if g >= 2 && rpm >= rpm_target {
            return;
        }
        if view.clutch < 1.0 {
            pt.engine_mut().inputs.throttle = if rpm < 4000.0 { 0.8 } else { 0.3 };
            let c = pt.car_mut().unwrap();
            c.inputs.clutch = (c.inputs.clutch + LAUNCH_ENGAGE_RATE * DT).min(1.0);
        } else if g < 2 && rpm >= 0.75 * rpm_target {
            while pt.car().unwrap().view().clutch > 0.05 {
                pt.engine_mut().inputs.throttle = 0.0;
                pt.car_mut().unwrap().inputs.clutch =
                    (pt.car().unwrap().view().clutch - CLUTCH_OPEN_RATE * DT).max(0.0);
                pt.step(DT);
            }
            pt.car_mut().unwrap().request_gear(GearRequest::Up);
            for _ in 0..(0.05 / DT) as usize {
                pt.step(DT);
            }
            while pt.car().unwrap().view().clutch < 1.0 {
                let c = pt.car_mut().unwrap();
                c.inputs.clutch = (c.inputs.clutch + CLUTCH_CLOSE_RATE * DT).min(1.0);
                pt.step(DT);
            }
            continue;
        } else {
            pt.engine_mut().inputs.throttle = 1.0;
        }
        pt.step(DT);
    }
}

/// Dominant-peak tracks that hold frequency (sd < 20 Hz) for ≥0.35 s while
/// rpm sweeps ≥ 250; returns (freq, mean dB, duration), strongest first.
fn stationary_tones(
    spec: &[Vec<f32>],
    rpm_log: &[f32],
    bin_hz: f32,
    from: usize,
) -> Vec<(f32, f32, f32)> {
    let lo = (60.0 / bin_hz) as usize;
    let hi = ((3500.0 / bin_hz) as usize).min(spec[0].len() - 1);
    let track: Vec<(f32, f32)> = spec
        .iter()
        .map(|fr| {
            let (mut bf, mut bd) = (0.0, -120.0);
            for b in lo..hi {
                if fr[b] > bd {
                    bd = fr[b];
                    bf = b as f32 * bin_hz;
                }
            }
            (bf, bd)
        })
        .collect();
    let win = (0.35 * SIM_RATE as f32 / HOP as f32) as usize;
    let mut out: Vec<(f32, f32, f32)> = Vec::new();
    let mut f0 = from;
    while f0 + win < track.len() {
        let freqs: Vec<f32> = track[f0..f0 + win].iter().map(|x| x.0).collect();
        let dbs: Vec<f32> = track[f0..f0 + win].iter().map(|x| x.1).collect();
        let mean = freqs.iter().sum::<f32>() / win as f32;
        let sd = (freqs.iter().map(|f| (f - mean).powi(2)).sum::<f32>() / win as f32).sqrt();
        let mean_db = dbs.iter().sum::<f32>() / win as f32;
        let r0 = rpm_log[f0.min(rpm_log.len() - 1)];
        let r1 = rpm_log[(f0 + win).min(rpm_log.len() - 1)];
        if sd < 20.0 && (r1 - r0).abs() > 250.0 && mean_db > -50.0 {
            // Extend while the tone holds.
            let mut end = f0 + win;
            while end < track.len() && (track[end].0 - mean).abs() < 30.0 {
                end += 1;
            }
            out.push((
                mean,
                mean_db,
                (end - f0) as f32 * HOP as f32 / SIM_RATE as f32,
            ));
            f0 = end;
        } else {
            f0 += 1;
        }
    }
    out.sort_by(|a, b| b.1.total_cmp(&a.1));
    out.truncate(3);
    out
}

/// Hann-windowed STFT, dB relative to the signal's global maximum.
fn stft(sig: &[f32]) -> Vec<Vec<f32>> {
    let mut planner = FftPlanner::new();
    let fft = planner.plan_fft_forward(FFT_N);
    let hann: Vec<f32> = (0..FFT_N)
        .map(|i| 0.5 * (1.0 - (std::f32::consts::TAU * i as f32 / FFT_N as f32).cos()))
        .collect();
    let bins = (MAX_FREQ / (SIM_RATE as f32 / FFT_N as f32)) as usize;
    let mut buf = vec![Complex::new(0.0f32, 0.0); FFT_N];
    let mut peak = 1e-12f32;
    let mut mags: Vec<Vec<f32>> = Vec::new();
    let mut pos = 0;
    while pos + FFT_N <= sig.len() {
        for i in 0..FFT_N {
            buf[i] = Complex::new(sig[pos + i] * hann[i], 0.0);
        }
        fft.process(&mut buf);
        let m: Vec<f32> = buf[..bins].iter().map(|c| c.norm()).collect();
        for &v in &m {
            peak = peak.max(v);
        }
        mags.push(m);
        pos += HOP;
    }
    mags.iter()
        .map(|m| {
            m.iter()
                .map(|v| 20.0 * (v / peak).max(1e-6).log10())
                .collect()
        })
        .collect()
}

/// Local maxima above the frame's noise floor, sorted by level.
fn peaks(frame: &[f32], bin_hz: f32) -> Vec<(f32, f32)> {
    let mut sorted = frame.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let floor = sorted[sorted.len() / 2];
    let mut out = Vec::new();
    for b in 3..frame.len() - 3 {
        let v = frame[b];
        if v > floor + 15.0 && v > -70.0 && (b - 2..b + 3).all(|k| frame[k] <= v) {
            out.push((b as f32 * bin_hz, v));
        }
    }
    out.sort_by(|a, b| b.1.total_cmp(&a.1));
    out
}

/// Minimal 16-bit mono PCM WAV writer (normalized).
fn write_wav(path: &str, sig: &[f32]) {
    let peak = sig.iter().fold(1e-9f32, |a, &s| a.max(s.abs()));
    let norm = 0.9 / peak;
    let mut f = std::fs::File::create(path).expect("create wav");
    let n_bytes = (sig.len() * 2) as u32;
    let mut h = Vec::with_capacity(44);
    h.extend(b"RIFF");
    h.extend((36 + n_bytes).to_le_bytes());
    h.extend(b"WAVEfmt ");
    h.extend(16u32.to_le_bytes());
    h.extend(1u16.to_le_bytes());
    h.extend(1u16.to_le_bytes());
    h.extend(SIM_RATE.to_le_bytes());
    h.extend((SIM_RATE * 2).to_le_bytes());
    h.extend(2u16.to_le_bytes());
    h.extend(16u16.to_le_bytes());
    h.extend(b"data");
    h.extend(n_bytes.to_le_bytes());
    f.write_all(&h).unwrap();
    let pcm: Vec<u8> = sig
        .iter()
        .flat_map(|s| ((((s * norm).clamp(-1.0, 1.0)) * 32767.0) as i16).to_le_bytes())
        .collect();
    f.write_all(&pcm).unwrap();
}
