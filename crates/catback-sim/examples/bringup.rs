//! Headless bring-up check for any engine config: crank, catch, idle, pull,
//! decel — printing an RPM trace, the compute headroom (RT/DT), and writing
//! the shaped exhaust signal to `<engine>.wav`.
//!
//! Usage: cargo run -p catback-sim --example bringup [-- engines/s54.ron]

use catback_audio::{AudioParams, ExhaustChain};
use catback_sim::{Engine, EngineConfig, Powertrain, DT, SIM_RATE};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::Instant;

fn main() {
    let path = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../engines/thumper.ron"));
    let cfg = EngineConfig::load(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let engine = Engine::from_config(&cfg).expect("build engine");
    let mut pt = Powertrain::dyno(engine);
    println!("=== {} ===", pt.engine().name);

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
        match catback_audio::load_ir_wav(&ir_path, SIM_RATE) {
            Ok(ir) => {
                println!(
                    "impulse response: {} ({} samples)",
                    ir_path.display(),
                    ir.len()
                );
                Some(ir)
            }
            Err(e) => {
                println!("IR ERROR ({e}) — running dry");
                None
            }
        }
    });
    let mut shaper = ExhaustChain::new(SIM_RATE, params, ir.as_deref());
    let mut samples: Vec<f32> = Vec::new();
    let mut caught = false;
    let (mut flow_peak, mut flow_rate_peak, mut flow_prev) = (0.0f64, 0.0f64, 0.0f64);

    // Script: crank+catch, 5 s idle (long enough for the IAC to settle),
    // pull to the limiter, then a long decel for overrun burble.
    let total = 12.0;
    let mut t = 0.0f64;
    let mut next_report = 0.0f64;
    let wall = Instant::now();
    while t < total {
        pt.engine_mut().inputs.ignition = t >= 0.5;
        let rpm = pt.engine().rpm();
        if !caught && rpm > 1000.0 {
            caught = true;
            println!("t={t:5.2}s  CAUGHT at {rpm:6.0} rpm");
        }
        pt.engine_mut().inputs.starter = t >= 0.5 && !caught && t < 4.0;
        pt.engine_mut().inputs.throttle = if t < 7.0 {
            0.0
        } else if t < 8.0 {
            (t - 7.0) * 0.8
        } else if t < 9.5 {
            0.8
        } else if (10.6..11.0).contains(&t) {
            // Quick stab mid-decel: the transient that exposes whistles.
            1.0
        } else {
            0.0
        };

        let flow = pt.step(DT);
        let sig = pt.engine().audio_signal();
        flow_peak = flow.abs().max(flow_peak);
        flow_rate_peak = ((flow - flow_prev) / DT).abs().max(flow_rate_peak);
        flow_prev = flow;
        samples.push(shaper.process(sig as f32));

        if t >= next_report {
            println!(
                "t={t:5.2}s  rpm={:6.0}  map={:5.1} kPa  torque={:6.1} Nm  thr={:4.2}",
                pt.engine().rpm(),
                pt.engine().gauges().map_kpa,
                pt.engine().gauges().torque_nm,
                pt.engine().gauges().throttle,
            );
            next_report += 0.5;
        }
        t += DT;
    }
    let rt = wall.elapsed().as_secs_f64() / total;

    let peak = samples.iter().fold(0.0f32, |a, &s| a.max(s.abs()));
    let rms = (samples.iter().map(|s| s * s).sum::<f32>() / samples.len() as f32).sqrt();
    println!("audio: peak={peak:.3} rms={rms:.3}   compute RT/DT={rt:.3}");
    println!(
        "raw tailpipe: |flow| peak={flow_peak:.3} kg/s   |dflow/dt| peak={flow_rate_peak:.0} kg/s²"
    );
    assert!(caught, "engine never caught — tuning needed");
    assert!(rt < 1.0, "sim is slower than real time (RT/DT={rt:.2})");

    let wav = PathBuf::from(format!(
        "{}.wav",
        path.file_stem().unwrap_or_default().to_string_lossy()
    ));
    write_wav_mono16(&wav, &samples, SIM_RATE);
    println!("wrote {}", wav.display());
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
