//! The virtual mic must produce a live, sane signal at every tap: finite,
//! AC content present (it's listening to a running engine, not a constant),
//! and amplitudes in the chain's nominal range so the cockpit knobs behave
//! the same wherever the mic sits.

use catback_sim::{Engine, EngineConfig, Powertrain, DT};

/// Crank/catch/part-throttle, then capture 0.5 s per tap while running.
/// Returns the tap count. Part throttle makes little boost on a turbo
/// engine, but the Charge/TurbineOut taps still see AC (compressor ripple,
/// exhaust pulses), which is all "live" requires.
fn walk_all_taps(cfg_str: &str) -> usize {
    let cfg = EngineConfig::from_ron_str(cfg_str).expect("parse config");
    let engine = Engine::from_config(&cfg).expect("build engine");
    let mut pt = Powertrain::dyno(engine);

    let mut caught = false;
    let mut t = 0.0;
    while t < 4.0 {
        pt.engine_mut().inputs.ignition = t >= 0.2;
        if !caught && pt.engine().rpm() > 1000.0 {
            caught = true;
        }
        pt.engine_mut().inputs.starter = t >= 0.2 && !caught;
        pt.engine_mut().inputs.throttle = if t >= 2.5 { 0.3 } else { 0.0 };
        pt.step(DT);
        t += DT;
    }
    assert!(caught, "engine never caught");

    let taps = pt.engine().mic_taps();
    assert_eq!(taps[0].1, "HEADER SUM (DEFAULT)");

    for (tap, label) in &taps {
        let (mut min, mut max) = (f64::MAX, f64::MIN);
        for _ in 0..(0.5 / DT) as usize {
            let flow = pt.step(DT);
            let s = pt.engine().mic_sample(*tap, flow);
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
    taps.len()
}

#[test]
fn every_tap_is_live_and_in_range() {
    let n = walk_all_taps(include_str!("../../../engines/i4_commuter.ron"));
    assert!(n >= 10, "commuter should expose the full tap walk, got {n}");
}

#[test]
fn every_turbo_tap_is_live() {
    let n = walk_all_taps(include_str!("../../../engines/i6_turbo.ron"));
    assert!(n >= 13, "turbo engine adds Charge + TurbineOut, got {n}");
}

#[test]
fn turbo_engine_exposes_turbo_taps() {
    let cfg = EngineConfig::from_ron_str(include_str!("../../../engines/i6_turbo.ron"))
        .expect("parse i6_turbo");
    let engine = Engine::from_config(&cfg).expect("build engine");
    let labels: Vec<String> = engine.mic_taps().into_iter().map(|(_, l)| l).collect();
    assert!(labels.iter().any(|l| l.contains("CHARGE")), "{labels:?}");
    assert!(
        labels.iter().any(|l| l.contains("TURBINE OUT")),
        "{labels:?}"
    );

    let na = EngineConfig::from_ron_str(include_str!("../../../engines/i4_commuter.ron")).unwrap();
    let na_engine = Engine::from_config(&na).unwrap();
    let na_labels: Vec<String> = na_engine.mic_taps().into_iter().map(|(_, l)| l).collect();
    assert!(!na_labels
        .iter()
        .any(|l| l.contains("CHARGE") || l.contains("TURBINE")));
}
