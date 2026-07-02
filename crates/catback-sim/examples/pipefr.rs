//! Measure the acoustic frequency response of a bare Pipe: pop the inlet cell
//! with a pressure impulse and FFT the outlet mass flow. This is the transfer
//! that every blowdown edge and every bit of valve-jet noise must survive to
//! reach the tailpipe — if it's a brick wall, the engine can't have HF rasp.
//!
//! Usage: cargo run --release -p catback-sim --example pipefr

use catback_sim::gas::{Pipe, Volume};
use rustfft::num_complex::Complex;
use rustfft::FftPlanner;

const DT: f64 = 1.0 / 48_000.0;
const N: usize = 1 << 15; // 0.68 s — long enough for the tail to die

fn measure(label: &str, length: f64, diameter: f64) {
    let mut pipe = Pipe::new(length, diameter, 0.0, catback_sim::gas::ofr_stoich(14.7)).unwrap();
    let mut inlet = Volume::new_ambient(1.0);
    let mut outlet = Volume::new_ambient(1.0);
    // +20 kPa impulse in the inlet cell.
    pipe.inlet_mut().energy *= 1.0 + 20_000.0 / 101_325.0 / 2.5;

    let mut sig = Vec::with_capacity(N);
    for _ in 0..N {
        let f = pipe.step(Some(&mut inlet), Some(&mut outlet), DT);
        inlet.apply();
        outlet.apply();
        sig.push(f as f32);
    }

    let mut planner = FftPlanner::new();
    let fft = planner.plan_fft_forward(N);
    let mut buf: Vec<Complex<f32>> = sig.iter().map(|&s| Complex::new(s, 0.0)).collect();
    fft.process(&mut buf);
    let bin = 48_000.0 / N as f32;
    let mag = |f: f32| {
        let b = (f / bin) as usize;
        // Max over a small neighborhood so we read mode peaks, not nulls.
        let w = ((50.0 / bin) as usize).max(1);
        (b.saturating_sub(w)..(b + w).min(N / 2))
            .map(|k| buf[k].norm())
            .fold(0.0f32, f32::max)
    };
    let m0 = mag(150.0);
    print!("{label:26} ref@150Hz  ");
    for f in [300.0, 600.0, 1000.0, 2000.0, 3000.0, 5000.0] {
        print!("{:.0}Hz:{:6.1}dB  ", f, 20.0 * (mag(f) / m0).log10());
    }
    println!();
}

fn main() {
    println!("pipe impulse->outlet flow, dB relative to 150 Hz response:");
    measure("primary 0.55m x 42mm", 0.55, 0.042);
    measure("main pipe 2.4m x 50mm", 2.4, 0.050);
    measure("tailpipe 0.5m x 50mm", 0.5, 0.050);
    measure("V8 pipe 2.6m x 57mm", 2.6, 0.057);
}
