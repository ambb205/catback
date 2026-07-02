//! The virtual mic must produce a live, sane signal at every tap: finite,
//! AC content present (it's listening to a running engine, not a constant),
//! and amplitudes in the chain's nominal range so the cockpit knobs behave
//! the same wherever the mic sits.

use catback_sim::{Engine, EngineConfig, Powertrain, DT};

#[test]
fn every_tap_is_live_and_in_range() {
    let cfg = EngineConfig::from_ron_str(include_str!("../../../engines/i4_commuter.ron"))
        .expect("parse commuter");
    let engine = Engine::from_config(&cfg).expect("build engine");
    let mut pt = Powertrain::dyno(engine);

    // Crank, catch, and hold part throttle so every part of the network is fed.
    let mut caught = false;
    let mut t = 0.0;
    while t < 4.0 {
        pt.engine.inputs.ignition = t >= 0.2;
        if !caught && pt.engine.rpm() > 1000.0 {
            caught = true;
        }
        pt.engine.inputs.starter = t >= 0.2 && !caught;
        pt.engine.inputs.throttle = if t >= 2.5 { 0.3 } else { 0.0 };
        pt.step(DT);
        t += DT;
    }
    assert!(caught, "engine never caught");

    let taps = pt.engine.mic_taps();
    assert!(taps.len() >= 10, "commuter should expose the full tap walk");
    assert_eq!(taps[0].1, "HEADER SUM (DEFAULT)");

    // Capture 0.5 s per tap while running.
    for (tap, label) in &taps {
        let (mut min, mut max) = (f64::MAX, f64::MIN);
        for _ in 0..(0.5 / DT) as usize {
            let flow = pt.step(DT);
            let s = pt.engine.mic_sample(*tap, flow);
            assert!(s.is_finite(), "{label}: non-finite sample");
            min = min.min(s);
            max = max.max(s);
        }
        let swing = max - min;
        assert!(swing > 1e-4, "{label}: dead tap (swing {swing:.2e})");
        assert!(
            max.abs().max(min.abs()) < 20.0,
            "{label}: out of range ({min:.2}..{max:.2})"
        );
    }
}
