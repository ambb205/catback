//! Muffler absorption sweep: does packing (absorption -> tailpipe friction)
//! damp the 500-800 Hz "whistle box" band, or amplify it?
//!
//! For absorption in {0.0, 0.45, 0.9}, run the same script (catch, dyno-held
//! steady points, then a limiter blip and full lift for overrun) and report
//! absolute levels: total RMS, 500-800 Hz band RMS, and the strongest peak in
//! that band, for raw tailpipe flow and the full wet chain.
//!
//! Usage: cargo run --release -p catback-sim --example mufflerx [-- engines/s54.ron]

use catback_audio::{AudioParams, ExhaustChain};
use catback_sim::{Engine, EngineConfig, Powertrain, DT, SIM_RATE};
use rustfft::num_complex::Complex;
use rustfft::FftPlanner;
use std::path::{Path, PathBuf};

const FFT_N: usize = 8192;
const HOP: usize = 2048;

struct Capture {
    label: &'static str,
    flow: Vec<f32>,
    wet: Vec<f32>,
}

fn main() {
    let path = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../engines/s54.ron"));
    let base = EngineConfig::load(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let ir = base.audio.impulse_response.as_ref().and_then(|rel| {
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
    println!("=== MUFFLER ABSORPTION SWEEP: {} ===", base.name);

    for absorption in [0.0, 0.45, 0.9] {
        let mut cfg = base.clone();
        for bank in &mut cfg.exhaust.banks {
            if let Some(m) = &mut bank.muffler {
                m.absorption = absorption;
            }
        }
        let caps = run_script(&cfg, ir.as_deref());
        println!("\nabsorption = {absorption}");
        for c in &caps {
            report(c);
        }
    }
}

fn run_script(cfg: &EngineConfig, ir: Option<&[f32]>) -> Vec<Capture> {
    let mut sim = Powertrain::dyno(Engine::from_config(cfg).expect("build engine"));
    let params = AudioParams {
        volume: cfg.audio.volume as f32,
        convolution: cfg.audio.convolution as f32,
        lf_noise: cfg.audio.lf_noise as f32,
        hf_noise: cfg.audio.hf_noise as f32,
        brightness: cfg.audio.brightness as f32,
        whine: cfg.audio.whine as f32,
    };
    let mut chain = ExhaustChain::new(SIM_RATE, params, ir);

    // Catch + idle.
    let mut t = 0.0;
    let mut caught = false;
    while t < 3.0 {
        sim.engine_mut().inputs.ignition = t >= 0.2;
        if !caught && sim.engine().rpm() > 1000.0 {
            caught = true;
        }
        sim.engine_mut().inputs.starter = t >= 0.2 && !caught;
        chain.process(sim.step(DT) as f32);
        t += DT;
    }
    assert!(caught, "engine never caught");

    let mut caps = Vec::new();

    // Dyno-held steady points at 60% and 80% of the limiter.
    for frac in [0.6, 0.8] {
        let target = frac * cfg.ignition.rev_limit_rpm;
        sim.engine_mut().inputs.throttle = 0.85;
        let mut i_acc = 0.0f64;
        let mut cap = Capture {
            label: if frac < 0.7 {
                "steady 60%"
            } else {
                "steady 80%"
            },
            flow: Vec::new(),
            wet: Vec::new(),
        };
        let mut pt = 0.0;
        while pt < 4.0 {
            let err = sim.engine().rpm() - target;
            i_acc = (i_acc + err * DT).clamp(-4000.0, 4000.0);
            sim.set_dyno((0.35 * err + 0.9 * i_acc).clamp(0.0, 2000.0));
            let flow = sim.step(DT) as f32;
            let wet = chain.process(flow);
            if pt >= 2.5 {
                cap.flow.push(flow);
                cap.wet.push(wet);
            }
            pt += DT;
        }
        caps.push(cap);
    }

    // Free-rev blip to the limiter, then full lift: overrun capture.
    sim.set_dyno(0.0);
    sim.engine_mut().inputs.throttle = 1.0;
    let mut pt = 0.0;
    while pt < 1.2 {
        chain.process(sim.step(DT) as f32);
        pt += DT;
    }
    sim.engine_mut().inputs.throttle = 0.0;
    let mut cap = Capture {
        label: "overrun",
        flow: Vec::new(),
        wet: Vec::new(),
    };
    let mut pt = 0.0;
    while pt < 2.0 {
        let flow = sim.step(DT) as f32;
        let wet = chain.process(flow);
        if pt >= 0.2 {
            cap.flow.push(flow);
            cap.wet.push(wet);
        }
        pt += DT;
    }
    caps.push(cap);
    caps
}

fn report(cap: &Capture) {
    let (f_rms, f_band, f_pk) = band_stats(&cap.flow);
    let (w_rms, w_band, w_pk) = band_stats(&cap.wet);
    println!(
        "  {:11} flow: rms {:8.5}  500-800Hz rms {:8.6} ({:5.1} dBr)  peak {:4.0}Hz | wet: rms {:6.4}  band rms {:7.5} ({:5.1} dBr)  peak {:4.0}Hz",
        cap.label,
        f_rms,
        f_band,
        20.0 * (f_band / f_rms.max(1e-12)).log10(),
        f_pk,
        w_rms,
        w_band,
        20.0 * (w_band / w_rms.max(1e-12)).log10(),
        w_pk,
    );
}

/// (total AC rms, 500-800 Hz band rms, peak frequency in band) via Welch PSD.
fn band_stats(sig: &[f32]) -> (f32, f32, f32) {
    let bin_hz = SIM_RATE as f32 / FFT_N as f32;
    let mut planner = FftPlanner::new();
    let fft = planner.plan_fft_forward(FFT_N);
    let hann: Vec<f32> = (0..FFT_N)
        .map(|i| 0.5 * (1.0 - (std::f32::consts::TAU * i as f32 / FFT_N as f32).cos()))
        .collect();
    // Window power normalization so band rms is comparable across runs.
    let wpow: f32 = hann.iter().map(|w| w * w).sum::<f32>() / FFT_N as f32;
    let bins = FFT_N / 2;
    let mut psd = vec![0.0f64; bins];
    let mut frames = 0;
    let mut buf = vec![Complex::new(0.0f32, 0.0); FFT_N];
    let mut pos = 0;
    while pos + FFT_N <= sig.len() {
        for i in 0..FFT_N {
            buf[i] = Complex::new(sig[pos + i] * hann[i], 0.0);
        }
        fft.process(&mut buf);
        for b in 0..bins {
            psd[b] += buf[b].norm_sqr() as f64;
        }
        frames += 1;
        pos += HOP;
    }
    let norm = 1.0 / (frames as f64 * FFT_N as f64 * FFT_N as f64 * wpow as f64);
    for p in &mut psd {
        *p *= norm;
    }
    let energy = |lo: f32, hi: f32| -> f64 {
        (1..bins)
            .filter(|&b| {
                let f = b as f32 * bin_hz;
                f >= lo && f < hi
            })
            .map(|b| psd[b])
            .sum::<f64>()
    };
    let total = energy(20.0, 16000.0);
    let band = energy(500.0, 800.0);
    let (mut pf, mut pv) = (0.0f32, 0.0f64);
    for b in (500.0 / bin_hz) as usize..(800.0 / bin_hz) as usize {
        if psd[b] > pv {
            pv = psd[b];
            pf = b as f32 * bin_hz;
        }
    }
    ((2.0 * total).sqrt() as f32, (2.0 * band).sqrt() as f32, pf)
}
