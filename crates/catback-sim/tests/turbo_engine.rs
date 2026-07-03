//! The turbo I6 must idle, then build boost toward the wastegate target at
//! held WOT on the dyno — lag, boost, and regulation emerging end-to-end.

use catback_sim::{Engine, EngineConfig, Powertrain, DT};

#[test]
fn turbo_i6_idles_then_boosts_to_target() {
    let cfg = EngineConfig::from_ron_str(include_str!("../../../engines/i6_turbo.ron"))
        .expect("parse i6_turbo");
    let engine = Engine::from_config(&cfg).expect("build turbo engine");
    let mut pt = Powertrain::dyno(engine);

    // Crank and catch.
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
    assert!(caught, "turbo engine never caught");

    let ts = pt.engine().turbo_state().expect("turbo engine exposes state");
    assert!(
        ts.boost_kpa < 10.0,
        "no boost at idle, got {:.1} kPa",
        ts.boost_kpa
    );

    // WOT against a PI-held dyno load (a fixed load would either stall the
    // pre-boost engine or let the boosted one hit the limiter — the
    // steady.rs lesson: never measure a pegged-throttle free-rev).
    pt.engine_mut().inputs.throttle = 1.0;
    let mut boost_peak = 0.0f64;
    let mut shaft_peak = 0.0f64;
    let mut brake = 0.0f64;
    for _ in 0..(6.0 / DT) as usize {
        let err = pt.engine().rpm() - 4200.0;
        brake = (brake + 8.0 * err * DT).clamp(0.0, 900.0);
        pt.set_dyno((brake + 0.4 * err).clamp(0.0, 900.0));
        pt.step(DT);
        let ts = pt.engine().turbo_state().unwrap();
        boost_peak = boost_peak.max(ts.boost_kpa);
        shaft_peak = shaft_peak.max(ts.shaft_rpm);
    }
    let target = pt.engine().turbo_state().unwrap().boost_target_kpa;
    assert!(
        boost_peak > 0.6 * target,
        "6 s of loaded WOT must approach target ({target:.0} kPa), peaked {boost_peak:.1}"
    );
    assert!(
        shaft_peak <= pt.engine().turbo_state().unwrap().shaft_rpm_max * 1.05 + 1.0,
        "overspeed clamp respected, peaked {shaft_peak:.0}"
    );
    let rpm = pt.engine().rpm();
    assert!(
        rpm > 3000.0 && rpm < 5500.0,
        "dyno hold sane, got {rpm:.0} rpm"
    );
}

#[test]
fn na_engine_has_no_turbo_state() {
    let cfg = EngineConfig::from_ron_str(include_str!("../../../engines/i4_commuter.ron")).unwrap();
    let engine = Engine::from_config(&cfg).unwrap();
    assert!(engine.turbo_state().is_none());
    assert!(engine.gauges().turbo.is_none());
}
