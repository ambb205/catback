use catback_sim::{Engine, EngineConfig, Powertrain, DT, SIM_RATE};
use rustfft::num_complex::Complex;
use rustfft::FftPlanner;

#[test]
fn packed_muffler_does_not_amplify_tailpipe_whistle_band() {
    let base = EngineConfig::from_ron_str(include_str!("../../../engines/s54.ron"))
        .expect("load s54 config");

    let empty = with_absorption(base.clone(), 0.0);
    let packed = with_absorption(base, 0.95);

    let empty_band = lift_off_flow_band_ratio(empty, 500.0, 800.0);
    let packed_band = lift_off_flow_band_ratio(packed, 500.0, 800.0);

    assert!(
        packed_band <= empty_band * 1.5 + 0.01,
        "packed muffler amplified the whistle band: empty={empty_band:.3}, packed={packed_band:.3}"
    );
}

fn with_absorption(mut cfg: EngineConfig, absorption: f64) -> EngineConfig {
    for bank in &mut cfg.exhaust.banks {
        if let Some(muffler) = &mut bank.muffler {
            muffler.absorption = absorption;
        }
    }
    cfg
}

fn lift_off_flow_band_ratio(cfg: EngineConfig, lo_hz: f32, hi_hz: f32) -> f32 {
    let mut pt = Powertrain::dyno(Engine::from_config(&cfg).expect("build engine"));
    let mut flow = Vec::new();
    let mut caught = false;
    let mut t = 0.0;
    while t < 6.0 {
        pt.engine_mut().inputs.ignition = t >= 0.5;
        if !caught && pt.engine().rpm() > 1000.0 {
            caught = true;
        }
        pt.engine_mut().inputs.starter = t >= 0.5 && !caught && t < 3.0;
        pt.engine_mut().inputs.throttle = if (3.0..5.0).contains(&t) { 1.0 } else { 0.0 };
        flow.push(pt.step(DT) as f32);
        t += DT;
    }
    assert!(caught, "engine should catch for the lift-off probe");

    band_ratio(&flow, 5.08, 5.28, lo_hz, hi_hz)
}

fn band_ratio(sig: &[f32], t0: f64, t1: f64, lo_hz: f32, hi_hz: f32) -> f32 {
    const FFT_N: usize = 8192;

    let a = (t0 * SIM_RATE as f64) as usize;
    let b = ((t1 * SIM_RATE as f64) as usize).min(sig.len());
    let seg = &sig[a..b];
    let n = FFT_N.min(seg.len()).next_power_of_two() / 2;
    let n = n.max(2048).min(seg.len());
    let off = (seg.len() - n) / 2;

    let mut planner = FftPlanner::new();
    let fft = planner.plan_fft_forward(n);
    let mut buf: Vec<Complex<f32>> = (0..n)
        .map(|i| {
            let w = 0.5 - 0.5 * (std::f32::consts::TAU * i as f32 / n as f32).cos();
            Complex::new(seg[off + i] * w, 0.0)
        })
        .collect();
    fft.process(&mut buf);

    let mut total = 0.0;
    let mut band = 0.0;
    for (i, c) in buf[..n / 2].iter().enumerate() {
        let f = i as f32 * SIM_RATE as f32 / n as f32;
        if (30.0..=3000.0).contains(&f) {
            let e = c.norm_sqr();
            total += e;
            if (lo_hz..=hi_hz).contains(&f) {
                band += e;
            }
        }
    }

    band / total.max(1e-12)
}
