//! The Driveline seam: clutch+box+spring against a caller-owned axle.
use catback_sim::{CarConfig, Driveline, Engine, EngineConfig, GearRequest, DT};
use std::path::Path;

fn thumper() -> Engine {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let cfg = EngineConfig::load(&root.join("engines/thumper.ron")).unwrap();
    Engine::from_config(&cfg).unwrap()
}

fn e46_driveline() -> Driveline {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let cfg = CarConfig::load(&root.join("cars/e46_m3.ron")).unwrap();
    Driveline::from_config(&cfg).unwrap()
}

/// Crank and catch, clutch open, neutral.
fn start(engine: &mut Engine, dl: &mut Driveline) {
    let mut t = 0.0;
    let mut caught = false;
    while t < 4.0 {
        engine.inputs.ignition = t >= 0.2;
        if !caught && engine.rpm() > 1000.0 {
            caught = true;
        }
        engine.inputs.starter = t >= 0.2 && !caught;
        dl.step(engine, 0.0, DT);
        t += DT;
    }
    assert!(caught, "engine never caught");
}

#[test]
fn dumped_clutch_against_held_axle_stalls() {
    let mut engine = thumper();
    let mut dl = e46_driveline();
    start(&mut engine, &mut dl);
    dl.request_gear(GearRequest::Select(1));
    for _ in 0..(0.2 / DT) as usize {
        dl.step(&mut engine, 0.0, DT);
    }
    assert_eq!(dl.gear(), Some(1));
    // Dump the clutch with the axle held at zero speed: crank must die.
    for _ in 0..(1.5 / DT) as usize {
        dl.clutch = (dl.clutch + 20.0 * DT).min(1.0);
        dl.step(&mut engine, 0.0, DT);
    }
    assert!(
        engine.rpm() < 250.0,
        "engine survived a dump against a held axle: {:.0} rpm",
        engine.rpm()
    );
}

#[test]
fn neutral_delivers_no_axle_torque() {
    let mut engine = thumper();
    let mut dl = e46_driveline();
    start(&mut engine, &mut dl);
    engine.inputs.throttle = 0.6;
    for _ in 0..(0.5 / DT) as usize {
        let out = dl.step(&mut engine, 0.0, DT);
        assert_eq!(out.axle_nm, 0.0, "neutral must not push the axle");
    }
}

#[test]
fn in_gear_wot_drives_the_axle_forward() {
    let mut engine = thumper();
    let mut dl = e46_driveline();
    start(&mut engine, &mut dl);
    dl.request_gear(GearRequest::Select(1));
    for _ in 0..(0.2 / DT) as usize {
        dl.step(&mut engine, 0.0, DT);
    }
    engine.inputs.throttle = 1.0;
    // Slip the clutch in against a free axle and integrate it like a small
    // flywheel: torque must appear and spin it up hard.
    let mut omega_axle = 0.0_f64;
    let axle_inertia = 60.0; // wheels + reflected car-ish, just for the test
    let mut peak_nm = 0.0_f64;
    for _ in 0..(2.0 / DT) as usize {
        dl.clutch = (dl.clutch + 1.4 * DT).min(1.0);
        let out = dl.step(&mut engine, omega_axle, DT);
        omega_axle += out.axle_nm / axle_inertia * DT;
        peak_nm = peak_nm.max(out.axle_nm);
    }
    assert!(omega_axle > 5.0, "axle never spun up: {omega_axle:.2} rad/s");
    assert!(peak_nm > 500.0, "1st-gear axle torque too small: {peak_nm:.0} Nm");
}
