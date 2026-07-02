//! Steady-state operating-point analysis, away from the rev limiter.
//!
//! The spectrum/bringup scenarios peg the throttle with no load, so every
//! "high rpm" observation is really the rev limiter banging. This harness
//! holds honest operating points instead: a PI-controlled dyno brake pins
//! each target rpm at fixed throttle, then we capture and Welch-analyze the
//! tailpipe signal at several stages of the presentation chain:
//!
//!   flow    raw tailpipe mass flow (pure physics)
//!   body    chain with noise+brightness+IR off (DC-blocked flow only)
//!   dry     chain without convolution
//!   nonoise chain with lf/hf noise zeroed, IR on
//!   wet     full chain (what the app plays)
//!
//! Per point/stage: harmonic-to-noise ratio (energy in n x f_cycle combs vs
//! the rest, 20 Hz - 2 kHz and 2 k - 8 kHz), band energy split, top peaks
//! classified harmonic/inharmonic. Writes steady_<stem>.wav (wet, all points
//! concatenated) and steady_<stem>_dry.wav for listening.
//!
//! Usage: cargo run --release -p catback-sim --example steady [-- engines/s54.ron]

use catback_audio::{AudioParams, ExhaustChain};
use catback_sim::{Engine, EngineConfig, Powertrain, DT, SIM_RATE};
use rustfft::num_complex::Complex;
use rustfft::FftPlanner;
use std::io::Write;
use std::path::{Path, PathBuf};

const FFT_N: usize = 8192;
const HOP: usize = 2048;
const SETTLE_S: f64 = 2.5;
const CAPTURE_S: f64 = 2.0;

struct Stage {
    name: &'static str,
    chain: Option<ExhaustChain>,
    sig: Vec<f32>,
}

fn main() {
    let path = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../engines/s54.ron"));
    let cfg = EngineConfig::load(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).expect("build engine"));
    println!("=== STEADY-STATE ANALYSIS: {} ===", pt.engine.name);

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
    println!(
        "chain: vol={} conv={} lf={} hf={} bright={}  ir={}",
        params.volume,
        params.convolution,
        params.lf_noise,
        params.hf_noise,
        params.brightness,
        ir.as_ref().map(|i| i.len()).unwrap_or(0)
    );

    // Operating points: (target rpm, throttle). Keep clear of the limiter.
    let limit = cfg.ignition.rev_limit_rpm;
    let points: Vec<(f64, f64)> = vec![
        (0.30 * limit, 0.35),
        (0.45 * limit, 0.85),
        (0.60 * limit, 0.85),
        (0.80 * limit, 0.85),
    ];

    // Crank + catch + idle settle.
    let mut t = 0.0f64;
    let mut caught = false;
    while t < 3.0 {
        pt.engine.inputs.ignition = t >= 0.2;
        if !caught && pt.engine.rpm() > 1000.0 {
            caught = true;
        }
        pt.engine.inputs.starter = t >= 0.2 && !caught;
        pt.step(DT);
        t += DT;
    }
    assert!(caught, "engine never caught");

    let mk = |p: AudioParams, with_ir: bool| {
        ExhaustChain::new(SIM_RATE, p, if with_ir { ir.as_deref() } else { None })
    };
    let body_params = AudioParams {
        lf_noise: 0.0,
        hf_noise: 0.0,
        brightness: 0.0,
        ..params
    };
    let nonoise_params = AudioParams {
        lf_noise: 0.0,
        hf_noise: 0.0,
        ..params
    };

    let mut wav_wet: Vec<f32> = Vec::new();
    let mut wav_dry: Vec<f32> = Vec::new();

    for &(target, throttle) in &points {
        // Fresh chains per point so captures don't carry reverb tails across.
        let mut stages = vec![
            Stage {
                name: "flow",
                chain: None,
                sig: Vec::new(),
            },
            Stage {
                name: "body",
                chain: Some(mk(body_params, false)),
                sig: Vec::new(),
            },
            Stage {
                name: "dry",
                chain: Some(mk(params, false)),
                sig: Vec::new(),
            },
            Stage {
                name: "nonoise",
                chain: Some(mk(nonoise_params, true)),
                sig: Vec::new(),
            },
            Stage {
                name: "wet",
                chain: Some(mk(params, true)),
                sig: Vec::new(),
            },
        ];

        pt.engine.inputs.throttle = throttle;
        let mut dyno = pt.dyno_nm();
        let mut rpm_acc = 0.0f64;
        let mut rpm_n = 0usize;
        let (mut te, mut i_acc) = (0.0f64, 0.0f64);
        let mut phase_t = 0.0f64;
        while phase_t < SETTLE_S + CAPTURE_S {
            // PI on the dyno brake: positive error (rpm high) -> more brake.
            let err = pt.engine.rpm() - target;
            i_acc = (i_acc + err * DT).clamp(-4000.0, 4000.0);
            dyno = (0.35 * err + 0.9 * i_acc).clamp(0.0, 2000.0);
            pt.set_dyno(dyno);
            let flow = pt.step(DT) as f32;
            te += DT;
            let capturing = phase_t >= SETTLE_S;
            for s in &mut stages {
                let y = match &mut s.chain {
                    Some(c) => c.process(flow),
                    None => flow,
                };
                if capturing {
                    s.sig.push(y);
                }
            }
            if capturing {
                rpm_acc += pt.engine.rpm();
                rpm_n += 1;
            }
            phase_t += DT;
        }
        let _ = te;
        let rpm = rpm_acc / rpm_n as f64;
        let f_cycle = rpm / 120.0;
        println!(
            "\n--- target {target:.0} rpm @ thr {throttle:.2}  ->  held {rpm:.0} rpm  (cycle {f_cycle:.1} Hz, dyno {dyno:.0} Nm) ---"
        );
        if (rpm - target).abs() > 0.05 * target {
            println!("  !! controller missed the target; treat this point with suspicion");
        }

        for s in &stages {
            analyze(s.name, &s.sig, f_cycle as f32);
        }

        wav_wet.extend_from_slice(&stages[4].sig);
        wav_wet.extend(std::iter::repeat(0.0).take(SIM_RATE as usize / 5));
        wav_dry.extend_from_slice(&stages[2].sig);
        wav_dry.extend(std::iter::repeat(0.0).take(SIM_RATE as usize / 5));
    }

    let stem = path
        .file_stem()
        .unwrap_or_default()
        .to_string_lossy()
        .into_owned();
    write_wav_mono16(Path::new(&format!("steady_{stem}.wav")), &wav_wet, SIM_RATE);
    write_wav_mono16(
        Path::new(&format!("steady_{stem}_dry.wav")),
        &wav_dry,
        SIM_RATE,
    );
    println!("\nwrote steady_{stem}.wav (wet) and steady_{stem}_dry.wav");
}

/// Welch power spectrum -> HNR + band split + top peaks.
fn analyze(name: &str, sig: &[f32], f_cycle: f32) {
    let bin_hz = SIM_RATE as f32 / FFT_N as f32;
    let mut planner = FftPlanner::new();
    let fft = planner.plan_fft_forward(FFT_N);
    let hann: Vec<f32> = (0..FFT_N)
        .map(|i| 0.5 * (1.0 - (std::f32::consts::TAU * i as f32 / FFT_N as f32).cos()))
        .collect();
    let bins = FFT_N / 2;
    let mut psd = vec![0.0f64; bins];
    let mut frames = 0usize;
    let mut buf = vec![Complex::new(0.0f32, 0.0); FFT_N];
    let mut pos = 0;
    while pos + FFT_N <= sig.len() {
        for i in 0..FFT_N {
            buf[i] = Complex::new(sig[pos + i] * hann[i], 0.0);
        }
        fft.process(&mut buf);
        for b in 0..bins {
            psd[b] += (buf[b].norm_sqr()) as f64;
        }
        frames += 1;
        pos += HOP;
    }
    for p in &mut psd {
        *p /= frames as f64;
    }

    // Harmonic comb mask: +-1.5 bins around every n x f_cycle.
    let is_harm = |b: usize| {
        let f = b as f32 * bin_hz;
        let n = f / f_cycle;
        n >= 0.5 && (n - n.round()).abs() * f_cycle <= 1.5 * bin_hz
    };
    let mut split = |lo: f32, hi: f32| {
        let (mut h, mut r) = (0.0f64, 0.0f64);
        for b in 1..bins {
            let f = b as f32 * bin_hz;
            if f < lo || f >= hi {
                continue;
            }
            if is_harm(b) {
                h += psd[b];
            } else {
                r += psd[b];
            }
        }
        10.0 * (h / r.max(1e-30)).log10()
    };
    let hnr_lo = split(20.0, 2000.0);
    let hnr_hi = split(2000.0, 8000.0);

    let total: f64 = psd[1..].iter().sum();
    let band = |lo: f32, hi: f32| {
        let e: f64 = (1..bins)
            .filter(|&b| {
                let f = b as f32 * bin_hz;
                f >= lo && f < hi
            })
            .map(|b| psd[b])
            .sum();
        100.0 * e / total.max(1e-30)
    };
    println!(
        "  {name:7}: HNR {hnr_lo:5.1} dB (<2k) {hnr_hi:5.1} dB (2-8k) | bands% 20-150:{:.1} 150-400:{:.1} 400-1k:{:.1} 1-2.5k:{:.1} 2.5-5k:{:.1} 5-8k:{:.1} 8-16k:{:.1}",
        band(20.0, 150.0),
        band(150.0, 400.0),
        band(400.0, 1000.0),
        band(1000.0, 2500.0),
        band(2500.0, 5000.0),
        band(5000.0, 8000.0),
        band(8000.0, 16000.0),
    );

    // Top peaks with harmonic classification.
    let db: Vec<f32> = psd
        .iter()
        .map(|&p| 10.0 * (p.max(1e-30)).log10() as f32)
        .collect();
    let mut pk: Vec<(f32, f32)> = Vec::new();
    for b in 3..bins.min((8000.0 / bin_hz) as usize) - 3 {
        if (b - 2..b + 3).all(|k| db[k] <= db[b]) {
            pk.push((b as f32 * bin_hz, db[b]));
        }
    }
    pk.sort_by(|a, b| b.1.total_cmp(&a.1));
    let top: Vec<String> = pk
        .iter()
        .take(6)
        .map(|&(f, d)| {
            let n = f / f_cycle;
            let harm = (n - n.round()).abs() < 0.10 && n >= 0.9;
            format!(
                "{f:.0}Hz({:.0}dB){}",
                d - pk[0].1,
                if harm { "" } else { "*" }
            )
        })
        .collect();
    println!("           peaks: {}", top.join(" "));
}

fn write_wav_mono16(path: &Path, samples: &[f32], rate: u32) {
    let mut f = std::fs::File::create(path).expect("create wav");
    let data_len = (samples.len() * 2) as u32;
    let mut h = Vec::with_capacity(44);
    h.extend(b"RIFF");
    h.extend((36 + data_len).to_le_bytes());
    h.extend(b"WAVEfmt ");
    h.extend(16u32.to_le_bytes());
    h.extend(1u16.to_le_bytes());
    h.extend(1u16.to_le_bytes());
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
