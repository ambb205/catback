//! Throttle-blip diagnosis for the reported "trumpet" noise.
//!
//! Renders repeated lift/reapply at speed (the maneuver that triggers it),
//! then STFT-analyzes raw tailpipe flow and the dry presentation chain.
//! Prints peak tables at each throttle transition with harmonic
//! classification against the cycle fundamental (rpm/120) — a trumpet-like
//! honk shows up as strong peaks that do NOT ride the engine's harmonic
//! ladder, plus a frequency that holds while rpm sweeps.
//!
//! Writes `spectro_blip_{flow,dry}.png` and `blip_dry.wav` (listenable).
//!
//! Usage: cargo run -p catback-sim --example blip [-- engines/s54.ron]

use catback_audio::{AudioParams, ExhaustChain};
use catback_sim::{Engine, EngineConfig, Powertrain, DT, SIM_RATE};
use rustfft::num_complex::Complex;
use rustfft::FftPlanner;
use std::path::{Path, PathBuf};

const FFT_N: usize = 4096;
const HOP: usize = 1024;
const MAX_FREQ: f32 = 8000.0;
const IMG_H: usize = 400;

/// Blip pattern: WOT until 5 s, full lift 1.5 s, then cycles of
/// (LIFT_S at closed throttle, ON_S at 30%) — the reported repro.
const WOT_END: f64 = 5.0;
const LIFT_S: f64 = 0.7;
const ON_S: f64 = 0.7;
const TOTAL: f64 = 16.0;

fn main() {
    let path = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../engines/s54.ron"));
    let cfg = EngineConfig::load(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).expect("build engine"));
    println!("=== BLIP ANALYSIS: {} ===", pt.engine().name);
    println!(
        "scenario: catch, WOT to {WOT_END}s, then cycles of {LIFT_S}s lift / {ON_S}s throttle, end {TOTAL}s\n"
    );

    let params = AudioParams {
        volume: cfg.audio.volume as f32,
        convolution: cfg.audio.convolution as f32,
        lf_noise: cfg.audio.lf_noise as f32,
        hf_noise: cfg.audio.hf_noise as f32,
        brightness: cfg.audio.brightness as f32,
        whine: cfg.audio.whine as f32,
    };
    let mut chain_dry = ExhaustChain::new(SIM_RATE, params, None);

    // ---- render ----
    let mut flow_sig: Vec<f32> = Vec::new();
    let mut dry_sig: Vec<f32> = Vec::new();
    let mut rpm_log: Vec<f32> = Vec::new(); // one per HOP samples
    let mut thr_log: Vec<f32> = Vec::new();
    let mut map_log: Vec<f32> = Vec::new();
    let mut caught = false;
    let mut t = 0.0f64;
    let mut i = 0usize;
    let mut transitions: Vec<(f64, &'static str)> = Vec::new();
    let mut last_thr = 0.0f64;
    while t < TOTAL {
        pt.engine_mut().inputs.ignition = t >= 0.5;
        if !caught && pt.engine().rpm() > 1000.0 {
            caught = true;
        }
        pt.engine_mut().inputs.starter = t >= 0.5 && !caught && t < 3.0;
        // Allen's repro: full throttle, release to 0, then feather 0 <-> 30%.
        let thr = if t < 3.0 {
            0.0
        } else if t < WOT_END {
            1.0
        } else if t < WOT_END + 1.5 {
            0.0
        } else {
            let phase = (t - WOT_END - 1.5) % (LIFT_S + ON_S);
            if phase < LIFT_S {
                0.0
            } else {
                0.3
            }
        };
        if (thr - last_thr).abs() > 0.01 {
            transitions.push((t, if thr > last_thr { "tip-in" } else { "lift" }));
        }
        last_thr = thr;
        pt.engine_mut().inputs.throttle = thr;
        let flow = pt.step(DT) as f32;
        flow_sig.push(flow);
        dry_sig.push(chain_dry.process(pt.engine().audio_signal() as f32));
        if i % HOP == 0 {
            rpm_log.push(pt.engine().rpm() as f32);
            thr_log.push(thr as f32);
            map_log.push(pt.engine().gauges().map_kpa as f32);
        }
        t += DT;
        i += 1;
    }
    assert!(caught, "engine never caught");

    write_wav("blip_dry.wav", &dry_sig);
    println!("wrote blip_dry.wav ({}s at {} Hz)\n", TOTAL, SIM_RATE);

    // ---- analyze ----
    let signals: [(&str, &[f32]); 2] = [("flow", &flow_sig), ("dry", &dry_sig)];
    let mut specs: Vec<Vec<Vec<f32>>> = Vec::new();
    for (name, sig) in signals {
        let spec = stft(sig);
        write_spectrogram(&format!("spectro_blip_{name}.png"), &spec);
        specs.push(spec);
    }
    let bin_hz = SIM_RATE as f32 / FFT_N as f32;
    println!(
        "wrote spectro_blip_flow.png, spectro_blip_dry.png  ({} frames, bin {:.1} Hz)\n",
        specs[0].len(),
        bin_hz
    );

    // Peak tables at each transition +0.15 s and +0.6 s (early ring vs sustained).
    for &(tt, kind) in &transitions {
        for offs in [0.15f64, 0.6] {
            let st = (tt + offs) as f32;
            if st as f64 >= TOTAL {
                continue;
            }
            let frame = ((st * SIM_RATE as f32 - FFT_N as f32 / 2.0) / HOP as f32) as usize;
            let frame = frame.min(specs[0].len() - 1);
            let rpm = rpm_log[frame.min(rpm_log.len() - 1)];
            let f_cycle = rpm / 120.0;
            println!(
                "--- {kind} at t={tt:.2}s, slice t={st:.2}s  rpm={rpm:.0}  cycle fund={f_cycle:.1} Hz ---"
            );
            for (si, (name, _)) in signals.iter().enumerate() {
                let pk = peaks(&specs[si][frame], bin_hz);
                let list: Vec<String> = pk
                    .iter()
                    .take(8)
                    .map(|&(f, db)| {
                        let n = f / f_cycle.max(1.0);
                        let harm = (n - n.round()).abs() < 0.10 && n >= 0.9;
                        format!("{:.0}Hz {:.0}dB{}", f, db, if harm { "" } else { " *INH*" })
                    })
                    .collect();
                println!("  {name:4}: {}", list.join("  "));
            }
        }
    }

    // Stationary-tone detector, dry, 100..7000 Hz — trumpet register included.
    println!("\n--- stationary tones (dry, 100-7000 Hz): freq holds while rpm sweeps ---");
    let dry_spec = &specs[1];
    let lo = (100.0 / bin_hz) as usize;
    let hi = ((7000.0 / bin_hz) as usize).min(dry_spec[0].len() - 1);
    let track: Vec<(f32, f32)> = dry_spec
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
    let win = 14; // ~0.30 s
    let mut found = 0;
    let mut skip_until = 0usize;
    for f0 in 0..track.len().saturating_sub(win) {
        if f0 < skip_until {
            continue;
        }
        let freqs: Vec<f32> = track[f0..f0 + win].iter().map(|x| x.0).collect();
        let dbs: Vec<f32> = track[f0..f0 + win].iter().map(|x| x.1).collect();
        let mean = freqs.iter().sum::<f32>() / win as f32;
        let sd = (freqs.iter().map(|f| (f - mean).powi(2)).sum::<f32>() / win as f32).sqrt();
        let mean_db = dbs.iter().sum::<f32>() / win as f32;
        let r0 = rpm_log[f0.min(rpm_log.len() - 1)];
        let r1 = rpm_log[(f0 + win).min(rpm_log.len() - 1)];
        if sd < 25.0 && (r1 - r0).abs() > 300.0 && mean_db > -55.0 {
            let t0 = (f0 * HOP) as f32 / SIM_RATE as f32;
            println!(
                "  ~{mean:.0} Hz for {:.2}s starting t={t0:.2}s ({:.0} dB, rpm {} -> {})",
                win as f32 * HOP as f32 / SIM_RATE as f32,
                mean_db,
                r0 as i32,
                r1 as i32
            );
            found += 1;
            skip_until = f0 + win;
        }
    }
    if found == 0 {
        println!("  none found");
    }

    // Loudness trace: honks show as level spikes on lift windows.
    println!("\n--- dry RMS per 0.25 s (throttle, rpm, MAP) ---");
    let qtr = SIM_RATE as usize / 4;
    for (qi, chunk) in dry_sig.chunks(qtr).enumerate() {
        let rms = (chunk.iter().map(|s| s * s).sum::<f32>() / chunk.len() as f32).sqrt();
        let t0 = qi as f32 * 0.25;
        let hop_idx = ((t0 * SIM_RATE as f32) as usize / HOP).min(rpm_log.len() - 1);
        println!(
            "  t={t0:5.2}s  rms={rms:.4}  thr={:.1}  rpm={:.0}  map={:.0}kPa",
            thr_log[hop_idx], rpm_log[hop_idx], map_log[hop_idx]
        );
    }
}

/// Minimal 16-bit mono PCM WAV writer.
fn write_wav(path: &str, sig: &[f32]) {
    let peak = sig.iter().fold(1e-9f32, |a, &s| a.max(s.abs()));
    let norm = 0.9 / peak;
    let mut data = Vec::with_capacity(44 + sig.len() * 2);
    let n_bytes = (sig.len() * 2) as u32;
    data.extend_from_slice(b"RIFF");
    data.extend_from_slice(&(36 + n_bytes).to_le_bytes());
    data.extend_from_slice(b"WAVEfmt ");
    data.extend_from_slice(&16u32.to_le_bytes());
    data.extend_from_slice(&1u16.to_le_bytes()); // PCM
    data.extend_from_slice(&1u16.to_le_bytes()); // mono
    data.extend_from_slice(&SIM_RATE.to_le_bytes());
    data.extend_from_slice(&(SIM_RATE * 2).to_le_bytes());
    data.extend_from_slice(&2u16.to_le_bytes());
    data.extend_from_slice(&16u16.to_le_bytes());
    data.extend_from_slice(b"data");
    data.extend_from_slice(&n_bytes.to_le_bytes());
    for &s in sig {
        data.extend_from_slice(&(((s * norm).clamp(-1.0, 1.0) * 32767.0) as i16).to_le_bytes());
    }
    std::fs::write(path, data).expect("write wav");
}

/// Hann-windowed STFT, dB relative to the global maximum.
fn stft(sig: &[f32]) -> Vec<Vec<f32>> {
    let mut planner = FftPlanner::new();
    let fft = planner.plan_fft_forward(FFT_N);
    let hann: Vec<f32> = (0..FFT_N)
        .map(|i| 0.5 * (1.0 - (std::f32::consts::TAU * i as f32 / FFT_N as f32).cos()))
        .collect();
    let bins = (MAX_FREQ / (SIM_RATE as f32 / FFT_N as f32)) as usize;
    let mut frames = Vec::new();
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
    for m in mags {
        frames.push(
            m.iter()
                .map(|v| 20.0 * (v / peak).max(1e-6).log10())
                .collect(),
        );
    }
    frames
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

fn write_spectrogram(path: &str, spec: &[Vec<f32>]) {
    let w = spec.len();
    let bins = spec[0].len();
    let h = IMG_H.min(bins);
    let mut rgb = vec![0u8; w * h * 3];
    for (x, frame) in spec.iter().enumerate() {
        for y in 0..h {
            // y=0 at top = highest frequency; max-pool bins into rows
            let b0 = (bins - 1 - y * bins / h).saturating_sub(bins / h);
            let b1 = bins - 1 - y * bins / h;
            let db = frame[b0..=b1].iter().fold(-120.0f32, |a, &v| a.max(v));
            let t = ((db + 80.0) / 80.0).clamp(0.0, 1.0);
            let (r, g, b) = colormap(t);
            let idx = (y * w + x) * 3;
            rgb[idx] = r;
            rgb[idx + 1] = g;
            rgb[idx + 2] = b;
        }
    }
    let file = std::fs::File::create(path).expect("create png");
    let mut enc = png::Encoder::new(std::io::BufWriter::new(file), w as u32, h as u32);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    let mut writer = enc.write_header().expect("png header");
    writer.write_image_data(&rgb).expect("png data");
}

fn colormap(t: f32) -> (u8, u8, u8) {
    // black → purple → red → orange → yellow → white
    let stops = [
        (0.0, [0.0, 0.0, 0.0]),
        (0.25, [60.0, 0.0, 90.0]),
        (0.5, [200.0, 30.0, 30.0]),
        (0.75, [255.0, 150.0, 30.0]),
        (1.0, [255.0, 255.0, 220.0]),
    ];
    for w in stops.windows(2) {
        let ((t0, c0), (t1, c1)) = (w[0], w[1]);
        if t <= t1 {
            let f = (t - t0) / (t1 - t0);
            return (
                (c0[0] + (c1[0] - c0[0]) * f) as u8,
                (c0[1] + (c1[1] - c0[1]) * f) as u8,
                (c0[2] + (c1[2] - c0[2]) * f) as u8,
            );
        }
    }
    (255, 255, 255)
}
