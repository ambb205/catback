//! Deep audio analysis for the peg-throttle-then-lift scenario.
//!
//! Renders the maneuver, then STFT-analyzes three signals side by side:
//!   flow — raw tailpipe mass flow (pure physics)
//!   dry  — presentation chain without convolution
//!   wet  — full chain (what the app plays)
//!
//! Writes `spectro_{flow,dry,wet}.png` and prints per-slice peak tables with
//! harmonic classification (every legitimate engine tone is an integer
//! multiple of the cycle frequency rpm/120) plus a stationary-tone detector:
//! anything holding its frequency while rpm sweeps is an artifact.
//!
//! Usage: cargo run -p catback-sim --example spectrum [-- engines/s54.ron]

use catback_audio::{AudioParams, ExhaustChain};
use catback_sim::{Engine, EngineConfig, Powertrain, DT, SIM_RATE};
use rustfft::num_complex::Complex;
use rustfft::FftPlanner;
use std::path::{Path, PathBuf};

const FFT_N: usize = 4096;
const HOP: usize = 1024;
const MAX_FREQ: f32 = 8000.0;
const IMG_H: usize = 400;

fn main() {
    let path = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../engines/s54.ron"));
    let cfg = EngineConfig::load(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).expect("build engine"));
    println!("=== SPECTRUM ANALYSIS: {} ===", pt.engine().name);
    println!("scenario: catch, idle to 3s, throttle pegged 3s-7s, full lift at 7s, end 11s\n");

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
    let mut chain_wet = ExhaustChain::new(SIM_RATE, params, ir.as_deref());
    let mut chain_dry = ExhaustChain::new(SIM_RATE, params, None);

    // ---- render ----
    let total = 11.0;
    let mut flow_sig: Vec<f32> = Vec::new();
    let mut dry_sig: Vec<f32> = Vec::new();
    let mut wet_sig: Vec<f32> = Vec::new();
    let mut rpm_log: Vec<f32> = Vec::new(); // one per HOP samples
    let mut caught = false;
    let mut t = 0.0f64;
    let mut i = 0usize;
    while t < total {
        pt.engine_mut().inputs.ignition = t >= 0.5;
        if !caught && pt.engine().rpm() > 1000.0 {
            caught = true;
        }
        pt.engine_mut().inputs.starter = t >= 0.5 && !caught && t < 3.0;
        pt.engine_mut().inputs.throttle = if (3.0..7.0).contains(&t) { 1.0 } else { 0.0 };
        let flow = pt.step(DT) as f32;
        flow_sig.push(flow);
        let sig = pt.engine().audio_signal() as f32;
        dry_sig.push(chain_dry.process(sig));
        wet_sig.push(chain_wet.process(sig));
        if i % HOP == 0 {
            rpm_log.push(pt.engine().rpm() as f32);
        }
        t += DT;
        i += 1;
    }
    assert!(caught, "engine never caught");

    // ---- analyze ----
    let signals: [(&str, &[f32]); 3] = [("flow", &flow_sig), ("dry", &dry_sig), ("wet", &wet_sig)];
    let mut specs: Vec<Vec<Vec<f32>>> = Vec::new();
    for (name, sig) in signals {
        let spec = stft(sig);
        write_spectrogram(&format!("spectro_{name}.png"), &spec);
        specs.push(spec);
    }
    println!(
        "wrote spectro_flow.png, spectro_dry.png, spectro_wet.png  ({} frames, bin {:.1} Hz)\n",
        specs[0].len(),
        SIM_RATE as f32 / FFT_N as f32
    );

    let bin_hz = SIM_RATE as f32 / FFT_N as f32;
    let slice_times = [2.5f32, 5.0, 6.5, 7.05, 7.5, 9.0];
    for &st in &slice_times {
        let frame = ((st * SIM_RATE as f32 - FFT_N as f32 / 2.0) / HOP as f32) as usize;
        let frame = frame.min(specs[0].len() - 1);
        let rpm = rpm_log[(frame * HOP / HOP).min(rpm_log.len() - 1)];
        let f_cycle = rpm / 120.0; // everything engine-periodic is n × this
        println!("--- t={st:.2}s  rpm={rpm:.0}  cycle fundamental={f_cycle:.1} Hz ---");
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

    // ---- stationary-tone detector on the wet signal, 600..7000 Hz ----
    println!("\n--- stationary tones (wet, 600-7000 Hz): freq holds while rpm sweeps ---");
    let wet_spec = &specs[2];
    let lo = (600.0 / bin_hz) as usize;
    let hi = ((7000.0 / bin_hz) as usize).min(wet_spec[0].len() - 1);
    let track: Vec<(f32, f32)> = wet_spec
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
    let win = 20; // ~0.43 s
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
        let r0 = rpm_log[(f0 * HOP / HOP).min(rpm_log.len() - 1)];
        let r1 = rpm_log[((f0 + win) * HOP / HOP).min(rpm_log.len() - 1)];
        if sd < 30.0 && (r1 - r0).abs() > 400.0 && mean_db > -50.0 {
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
