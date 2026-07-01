//! Uniform partitioned convolution (overlap-save) for impulse-response
//! reverb on the engine signal. Block size 256 at the sim rate ≈ 5 ms of
//! added latency; cost is a couple of FFTs plus one complex MAC pass per
//! partition per block — cheap even for multi-second IRs.

use rustfft::num_complex::Complex;
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::sync::Arc;

pub struct Convolver {
    block: usize,
    fft: Arc<dyn Fft<f32>>,
    ifft: Arc<dyn Fft<f32>>,
    /// FFT of each zero-padded IR partition.
    parts: Vec<Vec<Complex<f32>>>,
    /// Frequency-domain delay line of recent input spectra, newest first.
    fdl: VecDeque<Vec<Complex<f32>>>,
    /// Sliding time-domain input window, length 2·block.
    time_in: Vec<f32>,
    fill: usize,
    out_q: VecDeque<f32>,
    scratch: Vec<Complex<f32>>,
    acc: Vec<Complex<f32>>,
}

impl Convolver {
    /// `ir` is normalized to unit energy so the wet path preserves loudness.
    pub fn new(ir: &[f32], block: usize) -> Option<Self> {
        if ir.is_empty() {
            return None;
        }
        let energy = ir.iter().map(|s| (*s as f64).powi(2)).sum::<f64>().sqrt();
        if energy < 1e-9 {
            return None;
        }
        let scale = (1.0 / energy) as f32;

        let n = 2 * block;
        let mut planner = FftPlanner::new();
        let fft = planner.plan_fft_forward(n);
        let ifft = planner.plan_fft_inverse(n);

        let parts: Vec<Vec<Complex<f32>>> = ir
            .chunks(block)
            .map(|chunk| {
                let mut buf = vec![Complex::new(0.0, 0.0); n];
                for (i, &s) in chunk.iter().enumerate() {
                    buf[i].re = s * scale;
                }
                fft.process(&mut buf);
                buf
            })
            .collect();
        let fdl = (0..parts.len())
            .map(|_| vec![Complex::new(0.0, 0.0); n])
            .collect();

        Some(Self {
            block,
            fft,
            ifft,
            parts,
            fdl,
            time_in: vec![0.0; n],
            fill: 0,
            out_q: VecDeque::with_capacity(n),
            scratch: vec![Complex::new(0.0, 0.0); n],
            acc: vec![Complex::new(0.0, 0.0); n],
        })
    }

    pub fn process(&mut self, x: f32) -> f32 {
        self.time_in[self.block + self.fill] = x;
        self.fill += 1;
        if self.fill == self.block {
            self.run_block();
            self.fill = 0;
        }
        self.out_q.pop_front().unwrap_or(0.0)
    }

    fn run_block(&mut self) {
        let n = 2 * self.block;
        for i in 0..n {
            self.scratch[i] = Complex::new(self.time_in[i], 0.0);
        }
        self.fft.process(&mut self.scratch);
        let mut spectrum = self.fdl.pop_back().expect("fdl non-empty");
        spectrum.copy_from_slice(&self.scratch);
        self.fdl.push_front(spectrum);

        self.acc.fill(Complex::new(0.0, 0.0));
        for (x_spec, h_spec) in self.fdl.iter().zip(&self.parts) {
            for i in 0..n {
                self.acc[i] += x_spec[i] * h_spec[i];
            }
        }
        self.ifft.process(&mut self.acc);
        let norm = 1.0 / n as f32;
        // Overlap-save: the first half is circular garbage; keep the second.
        for i in self.block..n {
            self.out_q.push_back(self.acc[i].re * norm);
        }
        self.time_in.copy_within(self.block..n, 0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unit_impulse_ir_passes_signal_through_delayed() {
        let block = 64;
        let mut c = Convolver::new(&[1.0], block).unwrap();
        let input: Vec<f32> = (0..512).map(|i| (i as f32 * 0.13).sin()).collect();
        let out: Vec<f32> = input.iter().map(|&x| c.process(x)).collect();
        // Streaming latency is block−1 samples; after that the signal must match.
        let lat = block - 1;
        for i in 0..(512 - block) {
            assert!(
                (out[i + lat] - input[i]).abs() < 1e-4,
                "sample {i}: {} vs {}",
                out[i + lat],
                input[i]
            );
        }
    }

    #[test]
    fn shifted_impulse_ir_delays_signal() {
        let block = 64;
        let mut ir = vec![0.0; 10];
        ir[5] = 1.0;
        let mut c = Convolver::new(&ir, block).unwrap();
        let input: Vec<f32> = (0..512).map(|i| if i == 0 { 1.0 } else { 0.0 }).collect();
        let out: Vec<f32> = input.iter().map(|&x| c.process(x)).collect();
        let peak = out
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
            .unwrap()
            .0;
        assert_eq!(peak, block - 1 + 5);
    }
}
