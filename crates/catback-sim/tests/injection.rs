//! Port injection: ambient is air, fuel is metered at the throttle, and the
//! running mixture lands near the configured AFR (ADR-0013).
use catback_sim::{Engine, EngineConfig, Powertrain, DT};

#[test]
fn plenum_mixture_approaches_config_afr() {
    let cfg = EngineConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../engines/i4_commuter.ron"
    )))
    .unwrap();
    let afr = cfg.fuel.afr;
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).unwrap());
    // Crank, catch, settle at part throttle.
    let mut t = 0.0;
    while t < 6.0 {
        pt.engine_mut().inputs.ignition = t >= 0.2;
        pt.engine_mut().inputs.starter = t >= 0.2 && pt.engine().rpm() < 400.0;
        pt.engine_mut().inputs.throttle = if t > 3.0 { 0.3 } else { 0.0 };
        pt.step(DT);
        t += DT;
    }
    assert!(
        pt.engine().rpm() > 500.0,
        "engine must run, got {}",
        pt.engine().rpm()
    );
    // Mixture: plenum air-to-fuel mass ratio ≈ afr (±25% — wall film /
    // transport slop is fine, an order-of-magnitude miss is not).
    let (fuel, air) = pt.engine().plenum_mix();
    let got_afr = air / fuel.max(1e-12);
    assert!(
        (got_afr - afr).abs() / afr < 0.25,
        "plenum AFR {got_afr:.1} vs config {afr:.1}"
    );
    assert!(pt.engine().fuel_total_g() > 0.0);
    assert!(pt.engine().fuel_flow_gs() > 0.0);
}

#[test]
fn dyno_hold_pins_rpm_under_wot() {
    let cfg = EngineConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../engines/i4_commuter.ron"
    )))
    .unwrap();
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).unwrap());
    let mut t = 0.0;
    while t < 3.0 {
        pt.engine_mut().inputs.ignition = t >= 0.2;
        pt.engine_mut().inputs.starter = t >= 0.2 && pt.engine().rpm() < 400.0;
        pt.step(DT);
        t += DT;
    }
    pt.engine_mut().inputs.throttle = 0.85;
    pt.set_dyno_hold(3500.0, 2000.0);
    while t < 8.0 {
        pt.step(DT);
        t += DT;
    }
    assert!(
        (pt.engine().rpm() - 3500.0).abs() < 150.0,
        "hold missed: {:.0} rpm",
        pt.engine().rpm()
    );
    assert!(pt.dyno_nm() > 10.0, "brake is doing work");
}

#[test]
fn cycle_trace_fills_with_combustion_shape() {
    let cfg = EngineConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../engines/i4_commuter.ron"
    )))
    .unwrap();
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).unwrap());
    let mut t = 0.0;
    while t < 6.0 {
        pt.engine_mut().inputs.ignition = t >= 0.2;
        pt.engine_mut().inputs.starter = t >= 0.2 && pt.engine().rpm() < 400.0;
        pt.engine_mut().inputs.throttle = if t > 3.0 { 0.4 } else { 0.0 };
        pt.step(DT);
        t += DT;
    }
    let tr = pt.engine().cycle_trace();
    assert_eq!(tr.p.len(), 512);
    let p_max = tr.p.iter().cloned().fold(0.0f32, f32::max);
    let p_min = tr.p.iter().cloned().fold(f32::MAX, f32::min);
    assert!(p_max > 8e5, "combustion peak visible, got {p_max}");
    assert!(p_min > 0.0 && p_min < 2e5, "intake stroke near ambient");
    // Peak pressure must sit just after TDC-fire (bin 0): within the first
    // eighth of the cycle (or wrapped just before it).
    let peak_bin = tr
        .p
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .unwrap()
        .0;
    assert!(
        peak_bin < 64 || peak_bin > 480,
        "peak near TDC, got bin {peak_bin}"
    );
    let t_max = tr.torque.iter().cloned().fold(f32::MIN, f32::max);
    assert!(t_max > 0.0, "power strokes show positive torque");
}

#[test]
fn friction_grows_with_cylinder_pressure() {
    // Same engine, same speed, wide-open vs closed throttle: peak cylinder
    // pressure differs hugely, so the load-friction term must too.
    let mut cfg = EngineConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../engines/i4_commuter.ron"
    )))
    .unwrap();
    cfg.crank.friction_load_nm_per_bar = 0.2;
    let mut e = Engine::from_config(&cfg).unwrap();
    e.inputs.ignition = true;
    // Motor it externally at fixed speed, throttle open then closed.
    let mut spin = |e: &mut Engine, throttle: f64| -> f64 {
        e.inputs.throttle = throttle;
        let (mut th, om) = (0.0, 300.0);
        let mut last = 0.0;
        for _ in 0..48_000 {
            e.set_crank(th, om);
            let _ = e.step_gas(DT);
            th = (th + om * DT) % (2.0 * std::f64::consts::TAU);
            last = e.friction_load_nm();
        }
        last
    };
    let open = spin(&mut e, 1.0);
    let closed = spin(&mut e, 0.0);
    assert!(
        open > closed * 1.5,
        "WOT peaks must cost more: {open} vs {closed}"
    );
}

#[test]
fn gauges_carry_fuel_block() {
    let cfg = EngineConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../engines/i4_commuter.ron"
    )))
    .unwrap();
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).unwrap());
    let mut t = 0.0;
    while t < 5.0 {
        pt.engine_mut().inputs.ignition = t >= 0.2;
        pt.engine_mut().inputs.starter = t >= 0.2 && pt.engine().rpm() < 400.0;
        pt.step(DT);
        t += DT;
    }
    let g = pt.engine().gauges();
    assert!((g.afr - cfg.fuel.afr).abs() < 1e-9);
    assert!(g.fuel_gs > 0.0 && g.fuel_total_g > 0.0);
    assert!(g.phi > 0.3 && g.phi < 2.5, "phi plausible, got {}", g.phi);
}
