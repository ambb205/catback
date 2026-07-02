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
        pt.engine.inputs.ignition = t >= 0.2;
        pt.engine.inputs.starter = t >= 0.2 && pt.engine.rpm() < 400.0;
        pt.engine.inputs.throttle = if t > 3.0 { 0.3 } else { 0.0 };
        pt.step(DT);
        t += DT;
    }
    assert!(
        pt.engine.rpm() > 500.0,
        "engine must run, got {}",
        pt.engine.rpm()
    );
    // Mixture: plenum air-to-fuel mass ratio ≈ afr (±25% — wall film /
    // transport slop is fine, an order-of-magnitude miss is not).
    let (fuel, air) = pt.engine.plenum_mix();
    let got_afr = air / fuel.max(1e-12);
    assert!(
        (got_afr - afr).abs() / afr < 0.25,
        "plenum AFR {got_afr:.1} vs config {afr:.1}"
    );
    assert!(pt.engine.fuel_total_g() > 0.0);
    assert!(pt.engine.fuel_flow_gs() > 0.0);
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
        pt.engine.inputs.ignition = t >= 0.2;
        pt.engine.inputs.starter = t >= 0.2 && pt.engine.rpm() < 400.0;
        pt.step(DT);
        t += DT;
    }
    let g = pt.engine.gauges();
    assert!((g.afr - cfg.fuel.afr).abs() < 1e-9);
    assert!(g.fuel_gs > 0.0 && g.fuel_total_g > 0.0);
    assert!(g.phi > 0.3 && g.phi < 2.5, "phi plausible, got {}", g.phi);
}
