//! Real-time audio output: lock-free ring buffer into a cpal stream, plus the
//! sim-rate → device-rate resampler. The sim thread produces; the audio
//! callback consumes; underruns play silence.

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{FromSample, SizedSample};

pub struct AudioOutput {
    _stream: cpal::Stream,
    pub sample_rate: u32,
}

/// Open the default output device and start a stream fed by the returned producer.
/// `ring_frames` bounds the buffered audio (and therefore the output latency).
pub fn start(ring_frames: usize) -> Result<(AudioOutput, rtrb::Producer<f32>), String> {
    let host = cpal::default_host();
    let device = host
        .default_output_device()
        .ok_or("no audio output device")?;
    let config = device
        .default_output_config()
        .map_err(|e| format!("no default output config: {e}"))?;
    let sample_rate = config.sample_rate();

    let (producer, consumer) = rtrb::RingBuffer::<f32>::new(ring_frames);
    let stream = match config.sample_format() {
        cpal::SampleFormat::F32 => build::<f32>(&device, config.into(), consumer)?,
        cpal::SampleFormat::I16 => build::<i16>(&device, config.into(), consumer)?,
        cpal::SampleFormat::U16 => build::<u16>(&device, config.into(), consumer)?,
        other => return Err(format!("unsupported sample format {other}")),
    };
    stream.play().map_err(|e| e.to_string())?;
    Ok((
        AudioOutput {
            _stream: stream,
            sample_rate,
        },
        producer,
    ))
}

fn build<T: SizedSample + FromSample<f32>>(
    device: &cpal::Device,
    config: cpal::StreamConfig,
    mut consumer: rtrb::Consumer<f32>,
) -> Result<cpal::Stream, String> {
    let channels = config.channels as usize;
    device
        .build_output_stream(
            config,
            move |data: &mut [T], _| {
                for frame in data.chunks_mut(channels) {
                    let s = consumer.pop().unwrap_or(0.0);
                    for out in frame {
                        *out = T::from_sample(s);
                    }
                }
            },
            |e| eprintln!("audio stream error: {e}"),
            None,
        )
        .map_err(|e| e.to_string())
}

/// Turns raw tailpipe mass flow (kg/s) into a speaker-ready sample.
///
/// Two components: the DC-blocked flow itself (body/thump), and its time
/// derivative (monopole radiation — far-field pressure goes as dQ/dt — which
/// carries the brightness and rasp). Soft-clipped with tanh.
pub struct ExhaustShaper {
    dt: f32,
    prev_flow: f32,
    dc_x: f32,
    dc_y: f32,
}

const GAIN_FLOW: f32 = 1.5;
const GAIN_DERIV: f32 = 0.0006;
const MASTER: f32 = 0.8;

impl ExhaustShaper {
    pub fn new(sim_rate: u32) -> Self {
        Self {
            dt: 1.0 / sim_rate as f32,
            prev_flow: 0.0,
            dc_x: 0.0,
            dc_y: 0.0,
        }
    }

    pub fn process(&mut self, flow_kg_s: f32) -> f32 {
        let x = flow_kg_s * GAIN_FLOW;
        self.dc_y = x - self.dc_x + 0.995 * self.dc_y;
        self.dc_x = x;
        let deriv = (flow_kg_s - self.prev_flow) / self.dt * GAIN_DERIV;
        self.prev_flow = flow_kg_s;
        (self.dc_y + deriv).tanh() * MASTER
    }
}

/// Linear-interpolation resampler. Adequate for the skeleton; the engine
/// signal has little content near Nyquist. Revisit if aliasing is audible.
pub struct Resampler {
    /// Input samples consumed per output sample.
    step: f64,
    t: f64,
    prev: f32,
}

impl Resampler {
    pub fn new(in_rate: u32, out_rate: u32) -> Self {
        Self {
            step: in_rate as f64 / out_rate as f64,
            t: 0.0,
            prev: 0.0,
        }
    }

    /// Input samples required to yield at least `out` output samples.
    pub fn needed_input(&self, out: usize) -> usize {
        (out as f64 * self.step).ceil() as usize + 2
    }

    pub fn process(&mut self, input: &[f32], output: &mut Vec<f32>) {
        for &x in input {
            while self.t < 1.0 {
                output.push(self.prev + (x - self.prev) * self.t as f32);
                self.t += self.step;
            }
            self.t -= 1.0;
            self.prev = x;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unity_rate_passes_through() {
        let mut rs = Resampler::new(48000, 48000);
        let mut out = Vec::new();
        rs.process(&[1.0, 2.0, 3.0, 4.0], &mut out);
        assert_eq!(out.len(), 4);
        assert!((out[3] - 4.0).abs() < 1e-6 || (out[3] - 3.0).abs() < 1e-6);
    }

    #[test]
    fn downsample_ratio_is_respected() {
        let mut rs = Resampler::new(48000, 44100);
        let input: Vec<f32> = (0..48000).map(|i| (i as f32 * 0.001).sin()).collect();
        let mut out = Vec::new();
        rs.process(&input, &mut out);
        let expected = 44100.0;
        assert!((out.len() as f32 - expected).abs() < 10.0, "{}", out.len());
    }
}
