//! Real-time audio output: lock-free ring buffer into a cpal stream, plus the
//! sim-rate → device-rate resampler and the exhaust presentation chain
//! (noise, filters, impulse-response convolution). The sim thread produces;
//! the audio callback consumes; underruns play silence.

mod convolver;

pub use convolver::Convolver;

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{FromSample, SizedSample};

pub struct AudioOutput {
    _stream: cpal::Stream,
    pub sample_rate: u32,
}

/// Open the default output device and start a stream fed by the returned producer.
/// `ring_frames` bounds the buffered audio (and therefore the output latency).
/// If the device supports `preferred_rate`, use it — running the stream at the
/// sim rate makes the resampler a passthrough (no aliasing possible).
pub fn start(
    ring_frames: usize,
    preferred_rate: u32,
) -> Result<(AudioOutput, rtrb::Producer<f32>), String> {
    let host = cpal::default_host();
    let device = host
        .default_output_device()
        .ok_or("no audio output device")?;
    let mut config = device
        .default_output_config()
        .map_err(|e| format!("no default output config: {e}"))?;
    if config.sample_rate() != preferred_rate {
        if let Ok(supported) = device.supported_output_configs() {
            for range in supported {
                if range.sample_format() == config.sample_format()
                    && range.min_sample_rate() <= preferred_rate
                    && range.max_sample_rate() >= preferred_rate
                {
                    config = range.with_sample_rate(preferred_rate);
                    break;
                }
            }
        }
    }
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

/// Mix/character knobs for the presentation chain, set per engine config.
#[derive(Clone, Copy, Debug)]
pub struct AudioParams {
    pub volume: f32,
    /// Impulse-response wet mix, 0 (dry) .. 1 (fully convolved).
    pub convolution: f32,
    pub lf_noise: f32,
    pub hf_noise: f32,
    /// Scales the dQ/dt radiation term (rasp/edge).
    pub brightness: f32,
}

impl Default for AudioParams {
    fn default() -> Self {
        Self {
            volume: 1.0,
            convolution: 0.65,
            lf_noise: 0.15,
            hf_noise: 0.1,
            brightness: 1.0,
        }
    }
}

/// Turns raw tailpipe mass flow (kg/s) into a speaker-ready sample:
///
/// body (DC-blocked flow) + brightness (band-limited dQ/dt radiation term)
/// + turbulence noise (LF rumble / HF hiss, amplitude-modulated by flow)
/// → tanh soft clip → output low-pass → impulse-response convolution mix.
pub struct ExhaustChain {
    params: AudioParams,
    dt: f32,
    prev_flow: f32,
    dc_x: f32,
    dc_y: f32,
    bright_lp: f32,
    /// Slow mean-flow tracker; noise rides the *pulsation* around it, so
    /// steady flow makes no noise (a mean-flow-scaled version whooshed like
    /// wind whenever the throttle opened).
    flow_dc: f32,
    noise_env: f32,
    rng: u32,
    noise_lf: f32,
    noise_hf_lp: f32,
    out_lp: f32,
    out_lp2: f32,
    conv: Option<Convolver>,
}

const GAIN_FLOW: f32 = 1.5;
const GAIN_DERIV: f32 = 0.0006;
const MASTER: f32 = 0.65;
const LF_NOISE_SCALE: f32 = 10.0;
const HF_NOISE_SCALE: f32 = 1.5;
/// One-pole coefficients (per 48 kHz sample): brightness LP ~3.5 kHz, mean
/// flow ~5 Hz, pulsation envelope ~400 Hz (fast enough to burst per blowdown),
/// LF noise LP ~250 Hz, HF noise split ~1.5 kHz, output ~7.5 kHz ×2 poles.
const A_BRIGHT: f32 = 0.37;
/// ~15 Hz: fast enough to track limiter bounce and decel swings (so they
/// don't read as "pulsation" and roar), slow enough to keep firing pulses.
const A_FLOW_DC: f32 = 0.002;
const A_NOISE_ENV: f32 = 0.05;
const A_NOISE_LF: f32 = 0.032;
const A_NOISE_HF: f32 = 0.18;
const A_OUT: f32 = 0.625;

/// Convolution block size at the sim rate (~5 ms latency).
pub const CONV_BLOCK: usize = 256;

impl ExhaustChain {
    pub fn new(sim_rate: u32, params: AudioParams, ir: Option<&[f32]>) -> Self {
        Self {
            params,
            dt: 1.0 / sim_rate as f32,
            prev_flow: 0.0,
            dc_x: 0.0,
            dc_y: 0.0,
            bright_lp: 0.0,
            flow_dc: 0.0,
            noise_env: 0.0,
            rng: 0x2545_F491,
            noise_lf: 0.0,
            noise_hf_lp: 0.0,
            out_lp: 0.0,
            out_lp2: 0.0,
            conv: ir.and_then(|ir| Convolver::new(ir, CONV_BLOCK)),
        }
    }

    pub fn has_ir(&self) -> bool {
        self.conv.is_some()
    }

    /// Live-update the mix knobs (the IR itself only changes on reload).
    pub fn set_params(&mut self, params: AudioParams) {
        self.params = params;
    }

    fn white(&mut self) -> f32 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 17;
        self.rng ^= self.rng << 5;
        self.rng as f32 / u32::MAX as f32 * 2.0 - 1.0
    }

    pub fn process(&mut self, flow_kg_s: f32) -> f32 {
        let x = flow_kg_s * GAIN_FLOW;
        self.dc_y = x - self.dc_x + 0.995 * self.dc_y;
        self.dc_x = x;

        let deriv = (flow_kg_s - self.prev_flow) / self.dt * GAIN_DERIV;
        self.prev_flow = flow_kg_s;
        self.bright_lp += (deriv - self.bright_lp) * A_BRIGHT;
        let bright = self.bright_lp * self.params.brightness;

        self.flow_dc += (flow_kg_s - self.flow_dc) * A_FLOW_DC;
        let pulsation = (flow_kg_s - self.flow_dc).abs();
        self.noise_env = (self.noise_env + (pulsation - self.noise_env) * A_NOISE_ENV).min(0.5);
        let w = self.white();
        self.noise_lf += (w - self.noise_lf) * A_NOISE_LF;
        self.noise_hf_lp += (w - self.noise_hf_lp) * A_NOISE_HF;
        let hf = w - self.noise_hf_lp;
        let noise = (self.noise_lf * self.params.lf_noise * LF_NOISE_SCALE
            + hf * self.params.hf_noise * HF_NOISE_SCALE)
            * self.noise_env;

        let soft = (self.dc_y + bright + noise).tanh();

        let mut y = soft;
        if let Some(conv) = &mut self.conv {
            let wet = conv.process(y);
            let mix = self.params.convolution.clamp(0.0, 1.0);
            y = y * (1.0 - mix) + wet * mix;
        }
        // Soft limiter: IR early reflections can stack hot on pops.
        y = (y * MASTER * self.params.volume).tanh();
        // Band-limit AFTER the last nonlinearity — limiter-generated harmonics
        // above here would otherwise alias through the resampler and read as
        // sweeping whistles on hard transients.
        self.out_lp += (y - self.out_lp) * A_OUT;
        self.out_lp2 += (self.out_lp - self.out_lp2) * A_OUT;
        self.out_lp2
    }
}

/// Load an impulse response WAV: mono-ized, resampled to `target_rate`,
/// truncated, and tail-tamed. Real rooms (especially concrete ones) have
/// high-Q modes that ring for seconds; convolving the engine with that ring
/// produces stationary whistle tones that hang on after lift-off (measured:
/// a ~620 Hz garage mode at −11 dB). An imposed exponential decay keeps the
/// early reflections — the "space" character — but caps how long any mode
/// can ring.
pub fn load_ir_wav(path: &std::path::Path, target_rate: u32) -> Result<Vec<f32>, String> {
    const MAX_SECONDS: usize = 2;
    /// Imposed decay, dB per second (keeps early reflections, kills ring).
    const TAIL_DECAY_DB_PER_S: f32 = 90.0;
    let mut reader =
        hound::WavReader::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let spec = reader.spec();
    let channels = spec.channels.max(1) as usize;

    let interleaved: Vec<f32> = match spec.sample_format {
        hound::SampleFormat::Float => reader
            .samples::<f32>()
            .collect::<Result<_, _>>()
            .map_err(|e| e.to_string())?,
        hound::SampleFormat::Int => {
            let norm = 1.0 / (1i64 << (spec.bits_per_sample - 1)) as f32;
            reader
                .samples::<i32>()
                .map(|s| s.map(|v| v as f32 * norm))
                .collect::<Result<_, _>>()
                .map_err(|e| e.to_string())?
        }
    };
    let mut mono: Vec<f32> = interleaved
        .chunks(channels)
        .map(|frame| frame.iter().sum::<f32>() / channels as f32)
        .collect();

    if spec.sample_rate != target_rate {
        let mut rs = Resampler::new(spec.sample_rate, target_rate);
        let mut out = Vec::with_capacity(mono.len() * 2);
        rs.process(&mono, &mut out);
        mono = out;
    }

    let max_len = MAX_SECONDS * target_rate as usize;
    mono.truncate(max_len);
    for (i, s) in mono.iter_mut().enumerate() {
        let t = i as f32 / target_rate as f32;
        *s *= 10f32.powf(-TAIL_DECAY_DB_PER_S * t / 20.0);
    }
    if mono.is_empty() {
        return Err(format!("{}: empty impulse response", path.display()));
    }
    Ok(mono)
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
