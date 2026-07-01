//! Headless bring-up check: crank the Thumper, catch, idle, pull to redline,
//! decel — printing an RPM trace and writing the shaped exhaust signal to
//! `thumper.wav` so the sound can be judged by ear before the app exists.

use catback_sim::{Engine, EngineConfig, DT, SIM_RATE};
use std::io::Write;
use std::path::Path;

const GAIN: f32 = 25.0;
const MASTER: f32 = 0.8;

fn main() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../engines/thumper.ron");
    let cfg = EngineConfig::load(&root).expect("load engines/thumper.ron");
    let mut engine = Engine::from_config(&cfg).expect("build engine");

    let mut samples: Vec<f32> = Vec::new();
    let (mut dc_x, mut dc_y) = (0.0f32, 0.0f32);
    let mut caught = false;

    let total = 8.0;
    let mut t = 0.0f64;
    let mut next_report = 0.0f64;
    while t < total {
        engine.inputs.ignition = t >= 0.5;
        let rpm = engine.rpm();
        if !caught && rpm > 1200.0 {
            caught = true;
            println!("t={t:5.2}s  CAUGHT at {rpm:6.0} rpm");
        }
        engine.inputs.starter = t >= 0.5 && !caught && t < 4.0;
        engine.inputs.throttle = if t < 4.0 {
            0.0
        } else if t < 5.0 {
            (t - 4.0) * 0.8
        } else if t < 6.5 {
            0.8
        } else {
            0.0
        };

        let flow = engine.step(DT);

        // Same shaping as the app's sim thread: gain → DC-block → soft clip.
        let x = flow as f32 * GAIN;
        dc_y = x - dc_x + 0.995 * dc_y;
        dc_x = x;
        samples.push(dc_y.tanh() * MASTER);

        if t >= next_report {
            println!(
                "t={t:5.2}s  rpm={:6.0}  map={:5.1} kPa  torque={:6.1} Nm  thr={:4.2}",
                engine.rpm(),
                engine.gauges().map_kpa,
                engine.gauges().torque_nm,
                engine.gauges().throttle,
            );
            next_report += 0.25;
        }
        t += DT;
    }

    let peak = samples.iter().fold(0.0f32, |a, &s| a.max(s.abs()));
    let rms = (samples.iter().map(|s| s * s).sum::<f32>() / samples.len() as f32).sqrt();
    println!("audio: peak={peak:.3} rms={rms:.3} over {:.1}s", total);
    assert!(caught, "engine never caught — tuning needed");

    write_wav_mono16(Path::new("thumper.wav"), &samples, SIM_RATE);
    println!("wrote thumper.wav");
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
