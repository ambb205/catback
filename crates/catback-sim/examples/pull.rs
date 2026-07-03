//! Drive acceptance harness (ADR-0008/0009): launch and pull through the
//! gears at WOT, then exercise the two signature clutch scenarios — stall on
//! a dumped clutch, and the money shift.
//!
//! Reports 0-60 mph / 0-100 km/h, quarter-mile time + trap speed, and the
//! rpm drop across every shift; writes pull.wav (full wet chain) of the pull.
//! The Showcase Car (e46_m3.ron) is judged against the published figures in
//! the printout; the Control Car (commuter.ron) has no published figures, so
//! it gets hard loose-ballpark asserts instead.
//!
//! Usage: cargo run --release -p catback-sim --example pull [-- cars/e46_m3.ron | cars/commuter.ron | cars/ev_sedan.ron]

use catback_audio::{AudioParams, ExhaustChain};
use catback_sim::config::PowerRef;
use catback_sim::{
    CarConfig, Engine, EngineConfig, GearRequest, Motor, MotorConfig, Powertrain, DT, SIM_RATE,
};
use std::io::Write;
use std::path::{Path, PathBuf};

const MPH60: f64 = 26.8224; // m/s
const KMH100: f64 = 100.0 / 3.6;
const QUARTER_M: f64 = 402.336;
const CLUTCH_OPEN_RATE: f64 = 12.0; // pedal travel per second
const CLUTCH_CLOSE_RATE: f64 = 6.0;
const LAUNCH_ENGAGE_RATE: f64 = 1.4;

fn main() {
    let car_path = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../cars/e46_m3.ron"));
    let car_cfg =
        CarConfig::load(&car_path).unwrap_or_else(|e| panic!("{}: {e}", car_path.display()));
    let root = car_path
        .parent()
        .and_then(|p| p.parent())
        .unwrap_or(Path::new("."))
        .to_path_buf();
    let engine_ref = match car_cfg.power_ref().unwrap_or_else(|e| panic!("{e}")) {
        PowerRef::Engine(e) => e.to_string(),
        PowerRef::Motor(m) => {
            let motor_path = resolve_ref(&root, m);
            let motor_cfg = MotorConfig::load(&motor_path)
                .unwrap_or_else(|e| panic!("{}: {e}", motor_path.display()));
            return ev_pull(&car_cfg, &motor_cfg);
        }
    };
    let engine_path = resolve_ref(&root, &engine_ref);
    let eng_cfg = EngineConfig::load(&engine_path)
        .unwrap_or_else(|e| panic!("{}: {e}", engine_path.display()));
    println!("=== PULL: {} // {} ===", car_cfg.name, eng_cfg.name);

    // Shift points derive from the engine, not the harness: the E46 shifts at
    // 7800 with its 8000 limiter, the commuter at 6300 with its 6500.
    let rev_limit = eng_cfg.ignition.rev_limit_rpm;
    let shift_rpm = rev_limit - 200.0;
    // Archetype bands per car (control-car doctrine: wide on purpose — they
    // catch a broken config or solver regression, not tenths). Cars with no
    // bands (the E46) are judged against published figures by eye.
    struct Bands {
        note_60: &'static str,
        note_quarter: &'static str,
        t100: Option<(f64, f64)>,
        quarter: Option<(f64, f64)>,
    }
    let name = car_cfg.name.as_str();
    let bands = if name.contains("Commuter") {
        Bands {
            note_60: "(econobox archetype; rigid tires = no traction limit)",
            note_quarter: "(econobox archetype ~16.5-19.5 s)",
            t100: Some((9.0, 13.0)),
            quarter: Some((16.5, 19.5)),
        }
    } else if name.contains("Turbo Sedan") {
        Bands {
            note_60: "(turbo sports-sedan archetype)",
            note_quarter: "(turbo sedan archetype ~12.5-15.0 s)",
            t100: Some((4.0, 6.5)),
            quarter: Some((12.5, 15.0)),
        }
    } else if name.contains("Hot Hatch") {
        // Modern GTI-class hatches run 0-100 in ~6-7.5 s and mid-14s
        // quarters; rigid tires shave a few tenths more off the launch.
        Bands {
            note_60: "(hot-hatch archetype)",
            note_quarter: "(hot-hatch archetype ~14.0-17.0 s)",
            t100: Some((5.8, 9.0)),
            quarter: Some((14.0, 17.0)),
        }
    } else {
        Bands {
            note_60: "(E46 M3 ~4.9-5.2; rigid tires = no traction limit)",
            note_quarter: "(E46 M3 ~13.5 s @ ~171 km/h)",
            t100: None,
            quarter: None,
        }
    };
    let (note_60, note_quarter) = (bands.note_60, bands.note_quarter);

    let params = AudioParams {
        volume: eng_cfg.audio.volume as f32,
        convolution: eng_cfg.audio.convolution as f32,
        lf_noise: eng_cfg.audio.lf_noise as f32,
        hf_noise: eng_cfg.audio.hf_noise as f32,
        brightness: eng_cfg.audio.brightness as f32,
        whine: eng_cfg.audio.whine as f32,
    };
    let ir = eng_cfg.audio.impulse_response.as_ref().and_then(|rel| {
        let ir_path = if Path::new(rel).is_file() {
            PathBuf::from(rel)
        } else {
            root.join(rel)
        };
        catback_audio::load_ir_wav(&ir_path, SIM_RATE).ok()
    });

    // ---- scenario 1: the pull ----
    let mut pt = build(&eng_cfg, &car_cfg);
    catch_and_idle(&mut pt);
    let mut chain = ExhaustChain::new(SIM_RATE, params, ir.as_deref());
    let mut wav: Vec<f32> = Vec::new();

    #[derive(PartialEq)]
    enum Phase {
        PreRev(f64),
        Launching,
        Driving,
        ShiftOpen,
        ShiftClose,
    }
    let mut phase = Phase::PreRev(1.0);
    pt.car_mut().unwrap().request_gear(GearRequest::Select(1));
    let mut t = 0.0f64;
    let mut t_launch = f64::NAN;
    let (mut t_60, mut t_100, mut t_quarter, mut trap_kmh) = (f64::NAN, f64::NAN, f64::NAN, 0.0);
    let mut shifts: Vec<(u8, f64, f64)> = Vec::new(); // (from gear, rpm at open, rpm at relock)
    let mut rpm_max_pull = 0.0f64;
    let wall = std::time::Instant::now();

    while t < 30.0 {
        let rpm = pt.engine().rpm();
        let gear = pt.car().unwrap().view().gear.unwrap_or(0);
        match phase {
            Phase::PreRev(ref mut left) => {
                // Hold ~4500 rpm against the open clutch, then go.
                pt.engine_mut().inputs.throttle = if rpm < 4500.0 { 0.55 } else { 0.10 };
                *left -= DT;
                if *left <= 0.0 {
                    phase = Phase::Launching;
                    t_launch = t;
                }
            }
            Phase::Launching => {
                pt.engine_mut().inputs.throttle = 1.0;
                let c = pt.car_mut().unwrap();
                c.inputs.clutch = (c.inputs.clutch + LAUNCH_ENGAGE_RATE * DT).min(1.0);
                if c.inputs.clutch >= 1.0 {
                    phase = Phase::Driving;
                }
            }
            Phase::Driving => {
                pt.engine_mut().inputs.throttle = 1.0;
                if rpm >= shift_rpm && gear >= 1 && (gear as usize) < car_cfg.gearbox.ratios.len() {
                    shifts.push((gear, rpm, f64::NAN));
                    phase = Phase::ShiftOpen;
                }
            }
            Phase::ShiftOpen => {
                pt.engine_mut().inputs.throttle = 0.0;
                let c = pt.car_mut().unwrap();
                c.inputs.clutch = (c.inputs.clutch - CLUTCH_OPEN_RATE * DT).max(0.0);
                if c.inputs.clutch <= 0.05 {
                    c.request_gear(GearRequest::Up);
                    phase = Phase::ShiftClose;
                }
            }
            Phase::ShiftClose => {
                let c = pt.car_mut().unwrap();
                c.inputs.clutch = (c.inputs.clutch + CLUTCH_CLOSE_RATE * DT).min(1.0);
                if c.inputs.clutch >= 1.0 {
                    pt.engine_mut().inputs.throttle = 1.0;
                    if let Some(s) = shifts.last_mut() {
                        s.2 = pt.engine().rpm();
                    }
                    phase = Phase::Driving;
                }
            }
        }

        pt.step(DT);
        if let Some(ts) = pt.engine().turbo_state() {
            // Same rule as spool.rs/sim_thread: recirc valves barely heard.
            let vent_key = if ts.recirc { 0.15 } else { 1.0 } * (ts.vent_kgs + ts.surge_kgs);
            chain.turbo = catback_audio::TurboKeys {
                shaft_hz: (ts.shaft_rpm / 60.0) as f32,
                load: ts.load as f32,
                vent: vent_key as f32,
            };
        }
        wav.push(chain.process(pt.engine().audio_signal() as f32));
        t += DT;

        let view = pt.car().unwrap().view();
        let v = view.speed_kmh / 3.6;
        if !t_launch.is_nan() {
            let te = t - t_launch;
            rpm_max_pull = rpm_max_pull.max(pt.engine().rpm());
            if t_60.is_nan() && v >= MPH60 {
                t_60 = te;
            }
            if t_100.is_nan() && v >= KMH100 {
                t_100 = te;
            }
            if t_quarter.is_nan() && view.distance_m >= QUARTER_M {
                t_quarter = te;
                trap_kmh = view.speed_kmh;
            }
        }
        if !t_quarter.is_nan() && t - t_launch > t_quarter + 1.5 {
            break;
        }
    }
    let rt = wall.elapsed().as_secs_f64() / t;

    println!("\n--- pull results (launch at t={t_launch:.2}s) ---");
    println!("  0-60 mph : {t_60:6.2} s   {note_60}");
    println!("  0-100 kmh: {t_100:6.2} s");
    println!("  1/4 mile : {t_quarter:6.2} s @ {trap_kmh:5.1} km/h   {note_quarter}");
    println!("  peak rpm in pull: {rpm_max_pull:.0}");
    println!("  shifts (gear: rpm at lift -> rpm when locked / expected from ratios):");
    let ratios = &car_cfg.gearbox.ratios;
    for (g, up, down) in &shifts {
        let expect = up * ratios[*g as usize] / ratios[*g as usize - 1];
        println!(
            "    {} -> {}: {up:5.0} -> {down:5.0}  (ratio predicts {expect:5.0})",
            g,
            g + 1
        );
    }
    println!("  compute RT/DT = {rt:.2}");
    write_wav_mono16(Path::new("pull.wav"), &wav, SIM_RATE);
    println!("  wrote pull.wav ({:.1}s)", wav.len() as f64 * DT);

    // Every car crosses the quarter in 4th: three shifts.
    let pull_ok = !t_100.is_nan() && !t_quarter.is_nan() && shifts.len() >= 3;
    assert!(pull_ok, "pull did not complete: check launch/shift logic");
    if let Some((lo, hi)) = bands.t100 {
        assert!(
            (lo..=hi).contains(&t_100),
            "0-100 km/h {t_100:.2} s outside the {lo}-{hi} s archetype band"
        );
    }
    if let Some((lo, hi)) = bands.quarter {
        assert!(
            (lo..=hi).contains(&t_quarter),
            "quarter {t_quarter:.2} s outside the {lo}-{hi} s archetype band"
        );
        println!("  archetype bands: PASS");
    }

    // ---- scenario 2a: clutch dump at idle, brake held -> stall ----
    // The brake pins the car, the locked driveline pins the crank: rpm must die.
    let mut pt = build(&eng_cfg, &car_cfg);
    catch_and_idle(&mut pt);
    pt.car_mut().unwrap().request_gear(GearRequest::Select(1));
    pt.car_mut().unwrap().inputs.brake = 1.0;
    run(&mut pt, 0.2);
    dump_clutch(&mut pt);
    let (rpm_avg, rpm_min, _) = observe(&mut pt, 1.5);
    println!("\n--- clutch dump at idle, brake held: avg rpm {rpm_avg:.0}, min {rpm_min:.0} ---");
    println!(
        "  {}",
        if rpm_avg < 250.0 {
            "PASS: engine stalls against the brake"
        } else {
            "FAIL: engine survived a braked dump"
        }
    );

    // ---- scenario 2b: free clutch dump at idle (informational) ----
    // The merge yanks the crank down hard; whether it *dies* there is a
    // low-rpm combustion-stability question the engine model doesn't have
    // yet, so today it lugs back up and crawls. Report, don't assert.
    let mut pt = build(&eng_cfg, &car_cfg);
    catch_and_idle(&mut pt);
    pt.car_mut().unwrap().request_gear(GearRequest::Select(1));
    run(&mut pt, 0.2);
    dump_clutch(&mut pt);
    let (rpm_avg, rpm_min, vmax) = observe(&mut pt, 1.5);
    println!("\n--- free clutch dump at idle: min rpm {rpm_min:.0}, avg {rpm_avg:.0}, car at {vmax:.1} km/h ---");
    println!(
        "  {}",
        if rpm_min < 500.0 {
            "lug confirmed (merge dragged the crank down); stall awaits low-rpm combustion instability"
        } else {
            "SUSPECT: the dump barely moved the crank — check clutch capacity"
        }
    );

    // ---- scenario 3: money shift (3rd near redline, grab 2nd) ----
    let mut pt = build(&eng_cfg, &car_cfg);
    catch_and_idle(&mut pt);
    launch_to(&mut pt, 3, 0.92 * rev_limit, shift_rpm);
    let rpm_before = pt.engine().rpm();
    let kmh = pt.car().unwrap().view().speed_kmh;
    // Clutch out, grab 2nd, dump it.
    while pt.car().unwrap().view().clutch > 0.05 {
        pt.engine_mut().inputs.throttle = 0.0;
        pt.car_mut().unwrap().inputs.clutch =
            (pt.car().unwrap().view().clutch - CLUTCH_OPEN_RATE * DT).max(0.0);
        pt.step(DT);
    }
    pt.car_mut().unwrap().request_gear(GearRequest::Select(2));
    run(&mut pt, 0.05);
    let mut rpm_peak = 0.0f64;
    for _ in 0..(1.0 / DT) as usize {
        let c = pt.car_mut().unwrap();
        c.inputs.clutch = (c.inputs.clutch + 20.0 * DT).min(1.0);
        pt.step(DT);
        rpm_peak = rpm_peak.max(pt.engine().rpm());
    }
    let limit = eng_cfg.ignition.rev_limit_rpm;
    println!(
        "\n--- money shift: 3rd at {rpm_before:.0} rpm / {kmh:.0} km/h -> 2nd dumped: peak {rpm_peak:.0} rpm (limiter {limit:.0}) ---"
    );
    println!(
        "  {}",
        if rpm_peak > limit + 500.0 {
            "PASS: wheels drove the crank past the limiter"
        } else {
            "FAIL: no over-rev"
        }
    );
}

fn resolve_ref(root: &Path, r: &str) -> PathBuf {
    if Path::new(r).is_file() {
        PathBuf::from(r)
    } else {
        root.join(r)
    }
}

/// The EV pull: pedal to the floor from rest (no clutch, no shifts), then
/// lift and let one-pedal regen bring the car back to rest. Bands are
/// EV-sedan archetype, pinned to the first measured run.
fn ev_pull(car_cfg: &CarConfig, motor_cfg: &MotorConfig) {
    use catback_audio::{MotorChain, MotorChainParams, MotorKeys, MotorLevels};
    println!("=== EV PULL: {} // {} ===", car_cfg.name, motor_cfg.name);

    // Voice/reduction coherence (spec): warn, don't fail.
    let mech = car_cfg.gearbox.ratios[0] * car_cfg.gearbox.final_drive;
    if (motor_cfg.reduction() - mech).abs() / mech > 0.02 {
        println!(
            "  WARNING: voice tooth product {:.2} vs gearbox reduction {mech:.2} — whine pitch will disagree with road speed",
            motor_cfg.reduction()
        );
    }

    let motor = Motor::from_config(motor_cfg).expect("build motor");
    let mut pt = Powertrain::with_car(motor, car_cfg).expect("build car");

    // Chain params from the voice config (same derivation as the app).
    let v = &motor_cfg.voice;
    let mut mesh_orders = Vec::new();
    let mut shaft_per_rotor = 1.0f32;
    for s in &v.gear_stages {
        mesh_orders.push(shaft_per_rotor * s.teeth_in as f32);
        shaft_per_rotor *= s.teeth_in as f32 / s.teeth_out as f32;
    }
    let p = v.pole_pairs as f32;
    let mut chain = MotorChain::new(
        SIM_RATE,
        MotorChainParams {
            mesh_orders,
            mag_orders: [2.0 * p, 4.0 * p],
            pole_pairs: p,
            carrier_hz: v.carrier_hz as f32,
            levels: MotorLevels {
                volume: motor_cfg.audio.volume as f32,
                convolution: motor_cfg.audio.convolution as f32,
                gear: v.gear_level as f32,
                magnetic: v.magnetic_level as f32,
                inverter: v.inverter_level as f32,
                body: v.body_level as f32,
            },
        },
        None,
    );
    let mut wav: Vec<f32> = Vec::new();
    let tick = |pt: &mut Powertrain, wav: &mut Vec<f32>, chain: &mut MotorChain| {
        pt.step(DT);
        let m = pt.motor_state().unwrap();
        chain.keys = MotorKeys {
            rotor_hz: (m.rpm / 60.0) as f32,
            torque: (m.torque_nm / m.torque_max_nm) as f32,
            cmd: m.cmd as f32,
        };
        wav.push(chain.process());
    };

    // Launch: pedal to the floor from rest. No clutch, no shifts.
    let wall = std::time::Instant::now();
    let (mut t, mut t_100, mut t_quarter, mut trap_kmh) = (0.0f64, f64::NAN, f64::NAN, 0.0);
    pt.source.set_pedal(1.0);
    while t < 30.0 {
        tick(&mut pt, &mut wav, &mut chain);
        t += DT;
        let view = pt.car().unwrap().view();
        if t_100.is_nan() && view.speed_kmh / 3.6 >= KMH100 {
            t_100 = t;
        }
        if t_quarter.is_nan() && view.distance_m >= QUARTER_M {
            t_quarter = t;
            trap_kmh = view.speed_kmh;
            break;
        }
    }
    let peak_rpm = pt.motor_state().unwrap().rpm;

    // Lift: one-pedal regen to rest — no brake.
    let soc_lift = pt.motor_state().unwrap().soc;
    pt.source.set_pedal(0.0);
    let mut t_stop = f64::NAN;
    let t0 = t;
    while t - t0 < 30.0 {
        tick(&mut pt, &mut wav, &mut chain);
        t += DT;
        if t_stop.is_nan() && pt.car().unwrap().view().speed_kmh < 3.0 {
            t_stop = t - t0;
            break;
        }
    }
    let soc_rest = pt.motor_state().unwrap().soc;
    let rt = wall.elapsed().as_secs_f64() / t;

    println!("\n--- EV pull results ---");
    println!("  0-100 kmh: {t_100:6.2} s   (EV-sedan archetype)");
    println!("  1/4 mile : {t_quarter:6.2} s @ {trap_kmh:5.1} km/h");
    println!("  peak motor rpm: {peak_rpm:.0}");
    println!("  lift at {trap_kmh:.0} km/h -> rest in {t_stop:.1} s on regen alone");
    println!(
        "  SOC: {:.1}% at lift -> {:.1}% at rest",
        soc_lift * 100.0,
        soc_rest * 100.0
    );
    println!("  compute RT/DT = {rt:.2}");
    write_wav_mono16(Path::new("pull_ev.wav"), &wav, SIM_RATE);
    println!("  wrote pull_ev.wav ({:.1}s)", wav.len() as f64 * DT);

    // Archetype bands, pinned to the first measured run (5.00 s / 13.29 s,
    // 2026-07-02) — they catch a broken config or solver regression, not
    // tenths (control-car doctrine).
    assert!(
        (4.2..=5.8).contains(&t_100),
        "0-100 {t_100:.2} s outside EV-sedan band"
    );
    assert!(
        (12.5..=14.5).contains(&t_quarter),
        "quarter {t_quarter:.2} s outside band"
    );
    assert!(!t_stop.is_nan(), "regen alone must bring the car to rest");
    assert!(soc_rest > soc_lift, "regen must charge the battery");
    println!("  archetype bands: PASS");
}

fn build(eng_cfg: &EngineConfig, car_cfg: &CarConfig) -> Powertrain {
    let engine = Engine::from_config(eng_cfg).expect("build engine");
    Powertrain::with_car(engine, car_cfg).expect("build car")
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

fn run(pt: &mut Powertrain, secs: f64) {
    for _ in 0..(secs / DT) as usize {
        pt.step(DT);
    }
}

/// Near-instant engagement, no throttle.
fn dump_clutch(pt: &mut Powertrain) {
    for _ in 0..(0.05 / DT) as usize {
        let c = pt.car_mut().unwrap();
        c.inputs.clutch = (c.inputs.clutch + 20.0 * DT).min(1.0);
        pt.step(DT);
    }
}

/// (avg rpm, min rpm, max km/h) over `secs`.
fn observe(pt: &mut Powertrain, secs: f64) -> (f64, f64, f64) {
    let (mut acc, mut min, mut vmax) = (0.0, f64::MAX, 0.0f64);
    let n = (secs / DT) as usize;
    for _ in 0..n {
        pt.step(DT);
        let rpm = pt.engine().rpm();
        acc += rpm;
        min = min.min(rpm);
        vmax = vmax.max(pt.car().unwrap().view().speed_kmh);
    }
    (acc / n as f64, min, vmax)
}

/// Scripted launch + upshifts until `gear` is engaged and rpm reaches `rpm_target`.
fn launch_to(pt: &mut Powertrain, gear: u8, rpm_target: f64, shift_rpm: f64) {
    pt.car_mut().unwrap().request_gear(GearRequest::Select(1));
    run(pt, 0.2);
    // Slip it out at part throttle, then drive.
    loop {
        let rpm = pt.engine().rpm();
        let view = pt.car().unwrap().view();
        let g = view.gear.unwrap_or(0);
        if g >= gear && rpm >= rpm_target {
            return;
        }
        if view.clutch < 1.0 {
            pt.engine_mut().inputs.throttle = if rpm < 4000.0 { 0.8 } else { 0.3 };
            let c = pt.car_mut().unwrap();
            c.inputs.clutch = (c.inputs.clutch + LAUNCH_ENGAGE_RATE * DT).min(1.0);
        } else if rpm >= shift_rpm && g < gear {
            // Quick scripted shift.
            while pt.car().unwrap().view().clutch > 0.05 {
                pt.engine_mut().inputs.throttle = 0.0;
                pt.car_mut().unwrap().inputs.clutch =
                    (pt.car().unwrap().view().clutch - CLUTCH_OPEN_RATE * DT).max(0.0);
                pt.step(DT);
            }
            pt.car_mut().unwrap().request_gear(GearRequest::Up);
            run(pt, 0.05);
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
