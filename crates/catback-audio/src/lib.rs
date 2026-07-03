//! Real-time audio output: lock-free ring buffer into a cpal stream, plus the
//! sim-rate → device-rate resampler and the exhaust presentation chain
//! (noise, filters, impulse-response convolution). The sim thread produces;
//! the audio callback consumes; underruns play silence.

mod convolver;
mod scrub;

pub use convolver::Convolver;
pub use scrub::{ScrubLayer, ScrubParams};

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
    /// Turbulence modulation depth on the flow body, 0 (clean) .. 1 (the
    /// tonal signal is never heard un-modulated).
    pub lf_noise: f32,
    /// Additive HF hiss riding flow pulsation.
    pub hf_noise: f32,
    /// Scales the dQ/dt radiation term (rasp/edge).
    pub brightness: f32,
    /// Turbo voice level, 0..1: scales the whine partials and the steady
    /// boost whoosh (the vent psshh stays independent — it's an event, and
    /// Recirc already quiets it at the key). NA engines leave this 0.
    pub whine: f32,
}

impl Default for AudioParams {
    fn default() -> Self {
        Self {
            volume: 1.0,
            convolution: 0.65,
            lf_noise: 0.8,
            hf_noise: 0.1,
            brightness: 1.0,
            whine: 0.0,
        }
    }
}

/// Per-sample physical turbo state driving the chain's turbo voices
/// (ADR-0012): whine partials at shaft harmonics, hiss keyed to vent/surge
/// flow. Zero keys = the voices are skipped entirely (NA bit-identity).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TurboKeys {
    /// Shaft rotation frequency, Hz (rpm / 60).
    pub shaft_hz: f32,
    /// 0..1: spin × forward flow. Collapses during surge — flutter AM for free.
    pub load: f32,
    /// BOV + surge backflow, kg/s.
    pub vent: f32,
}

/// Turns the engine's audio signal (collector gauge pressure sum, scaled —
/// see `Engine::audio_signal`) into a speaker-ready sample. Faithful port of
/// engine-sim's synthesizer (ADR-0010):
///
/// jitter → ~1.9 kHz antialias → [clean d/dt × DF_F_MIX × brightness]
/// + [DC-blocked direct × turbulence modulation] + HF hiss
/// → fully-wet exhaust-IR convolution (the timbre/EQ stage)
/// → AGC leveler → volume → tanh → output LP.
///
/// The true-scale derivative dominates above ~16 Hz, so the tonal ladder is
/// coherent at every frequency (low-end oomf included); the noise-modulated
/// direct term adds LF turbulence texture; the recorded-exhaust IR imposes a
/// real exhaust's spectral balance and body on that excitation.
pub struct ExhaustChain {
    params: AudioParams,
    dt: f32,
    /// Input micro-jitter: short history read at a smoothed random delay.
    jit_buf: [f32; 16],
    jit_pos: usize,
    jit_delay: f32,
    /// Input antialias (two cascaded poles ≈ 1.9 kHz).
    aa1: f32,
    aa2: f32,
    prev: f32,
    dc_x: f32,
    dc_y: f32,
    /// Slow mean-flow tracker; the HF hiss rides the *pulsation* around it,
    /// so steady flow makes no hiss (a mean-flow-scaled version whooshed
    /// like wind whenever the throttle opened).
    flow_dc: f32,
    noise_env: f32,
    /// Slow mean of pulsation: hiss bed filling gaps between crackle pops.
    noise_bed: f32,
    rng: u32,
    mod_lp: f32,
    noise_hf_lp: f32,
    out_lp: f32,
    out_lp2: f32,
    /// AGC (Ange's leveling filter): fast peak tracker + smoothed gain
    /// toward LEVELER_TARGET. Normalizes idle vs WOT vs muffled-vs-open
    /// loudness, so per-engine `volume` is taste, not compensation.
    lev_peak: f32,
    lev_gain: f32,
    conv: Option<Convolver>,
    /// Set by the caller each sample when a turbo exists; Default = silent.
    pub turbo: TurboKeys,
    whine_ph: [f32; 2],
    vent_env: f32,
}

/// Ange's crossfade between the derivative term and the direct term. The
/// derivative is at TRUE d/dt scale, so 0.01 · 2πν ≫ 0.99 for ν ≳ 16 Hz:
/// the CLEAN derivative dominates the whole audible range (the tonal ladder
/// stays coherent at every frequency — earlier ports that modulated or
/// attenuated the low end all read as "motorbike, no oomf"), while the
/// noise-modulated direct term adds LF texture underneath. The fully-wet
/// exhaust IR is the EQ that turns this bright excitation into a car.
const DF_F_MIX: f32 = 0.01;
/// Two cascaded one-poles ≈ Ange's 1900 Hz Butterworth-4 input antialias:
/// the tonal input carries no content above ~2 kHz; everything brighter is
/// noise, jitter sidebands, and the IR.
const A_AA: f32 = 0.22;
const MASTER: f32 = 0.65;
const HF_NOISE_SCALE: f32 = 1.5;
/// Max input jitter in samples (~0.15 ms at 48 kHz) and trajectory smoothing.
const JITTER_SAMPLES: f32 = 7.0;
const JITTER_SMOOTH: f32 = 0.5;
/// One-pole coefficients (per 48 kHz sample): mean flow ~15 Hz, pulsation
/// envelope ~400 Hz (fast enough to burst per blowdown), modulation noise
/// ~2 kHz, HF hiss split ~1.5 kHz, output ~7.5 kHz ×2 poles.
/// ~15 Hz: fast enough to track limiter bounce and decel swings (so they
/// don't read as "pulsation" and roar), slow enough to keep firing pulses.
const A_FLOW_DC: f32 = 0.002;
const A_NOISE_ENV: f32 = 0.05;
/// Hiss bed: a slow (~0.5 s) mean of pulsation on top of the fast envelope,
/// so overrun crackle pops leave texture in the gaps between them. Dies with
/// pulsation — an off engine stays silent (not mean-flow wind).
const A_NOISE_BED: f32 = 4e-5;
const BED_GAIN: f32 = 1.0;
const A_MOD: f32 = 0.23;
/// Restores unit-ish RMS after the one-pole LP on the modulation noise.
const MOD_NORM: f32 = 2.8;
const A_NOISE_HF: f32 = 0.18;
const A_OUT: f32 = 0.625;
/// Leveler constants, ported from engine-sim's leveling_filter (target
/// 30000/32768, gain clamp [1e-5, 1.9], per-sample peak decay 0.999).
const LEVELER_TARGET: f32 = 0.9;
const LEVELER_MAX_GAIN: f32 = 1.9;
const LEVELER_MIN_GAIN: f32 = 1e-5;
const LEVELER_PEAK_DECAY: f32 = 0.999;

/// Turbo voices (ADR-0012). Whine partials at low shaft harmonics — the
/// blade-pass fundamental is ultrasonic; what an ear calls "spool whine" is
/// this harmonic cluster sweeping up with shaft speed. Levels are taste
/// constants; the per-engine `whine` knob scales the whole voice.
const WHINE_PARTIALS: [(f32, f32); 2] = [(2.0, 1.0), (3.0, 0.55)];
const WHINE_GAIN: f32 = 0.05;
const WHINE_F_MAX: f32 = 9_000.0;
/// Vent hiss: envelope smoothing and level per kg/s of vent/surge flow.
const A_VENT: f32 = 0.02;
const VENT_GAIN: f32 = 1.4;
/// Steady intake whoosh under boost, keyed to load and scaled by the same
/// `whine` knob (the knob owns the whole intake-side turbo voice; the vent
/// psshh stays independent — it's an event, and Recirc already quiets it).
const WHOOSH_GAIN: f32 = 0.02;

/// Convolution block size at the sim rate (~5 ms latency).
pub const CONV_BLOCK: usize = 256;

impl ExhaustChain {
    pub fn new(sim_rate: u32, params: AudioParams, ir: Option<&[f32]>) -> Self {
        Self {
            params,
            dt: 1.0 / sim_rate as f32,
            jit_buf: [0.0; 16],
            jit_pos: 0,
            jit_delay: 0.0,
            aa1: 0.0,
            aa2: 0.0,
            prev: 0.0,
            dc_x: 0.0,
            dc_y: 0.0,
            flow_dc: 0.0,
            noise_env: 0.0,
            noise_bed: 0.0,
            rng: 0x2545_F491,
            mod_lp: 0.0,
            noise_hf_lp: 0.0,
            out_lp: 0.0,
            out_lp2: 0.0,
            lev_peak: 0.0,
            lev_gain: 1.0,
            conv: ir.and_then(|ir| Convolver::new(ir, CONV_BLOCK)),
            turbo: TurboKeys::default(),
            whine_ph: [0.0; 2],
            vent_env: 0.0,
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

    pub fn process(&mut self, sig: f32) -> f32 {
        // Input micro-jitter: read the signal history at a smoothed random
        // fractional delay. Decorrelates successive engine cycles the way
        // real turbulent propagation does — a pure tone stops being pure.
        self.jit_buf[self.jit_pos & 15] = sig;
        let target = JITTER_SAMPLES * 0.5 * (self.white() + 1.0);
        self.jit_delay += (target - self.jit_delay) * JITTER_SMOOTH;
        let back = 1.0 + self.jit_delay; // 1..8 samples behind the write
        let d = back.floor() as usize;
        let frac = back.fract();
        let s0 = self.jit_buf[self.jit_pos.wrapping_sub(d) & 15];
        let s1 = self.jit_buf[self.jit_pos.wrapping_sub(d + 1) & 15];
        let x = s0 + (s1 - s0) * frac;
        self.jit_pos = self.jit_pos.wrapping_add(1);

        // Band-limit the tonal input (≈1.9 kHz, as engine-sim does): the IR
        // receives a clean excitation; brightness above comes from noise,
        // jitter sidebands, and the IR itself.
        self.aa1 += (x - self.aa1) * A_AA;
        self.aa2 += (self.aa1 - self.aa2) * A_AA;
        let xa = self.aa2;

        // DC block ~10 Hz.
        self.dc_y = xa - self.dc_x + 0.9987 * self.dc_y;
        self.dc_x = xa;
        let f = self.dc_y;

        // True-scale derivative — with DF_F_MIX this dominates above ~16 Hz.
        let deriv = (xa - self.prev) / self.dt;
        self.prev = xa;

        // Pulsation envelope (fast) + bed (slow mean) drive the HF hiss.
        self.flow_dc += (sig - self.flow_dc) * A_FLOW_DC;
        let pulsation = (sig - self.flow_dc).abs();
        self.noise_env = (self.noise_env + (pulsation - self.noise_env) * A_NOISE_ENV).min(0.5);
        self.noise_bed += (pulsation - self.noise_bed) * A_NOISE_BED;
        let env = self.noise_env + BED_GAIN * self.noise_bed;
        let w = self.white();
        self.noise_hf_lp += (w - self.noise_hf_lp) * A_NOISE_HF;
        let hf = w - self.noise_hf_lp;
        let hiss = hf * self.params.hf_noise * HF_NOISE_SCALE * env;

        // Ange's mix, verbatim: clean derivative + noise-modulated direct
        // term (`~MOD` knob = his airNoise). The tonal ladder stays coherent
        // at ALL frequencies via the derivative; the modulated direct term
        // is LF texture underneath, and the fully-wet exhaust IR restores
        // the spectral balance (it is the EQ). No nonlinearity before the
        // convolution — engine-sim clips only at the very end.
        self.mod_lp += (w - self.mod_lp) * A_MOD;
        let depth = self.params.lf_noise.clamp(0.0, 1.0);
        let modulation = 1.0 - depth + depth * self.mod_lp * MOD_NORM;
        let v_in =
            deriv * DF_F_MIX * self.params.brightness + f * modulation * (1.0 - DF_F_MIX) + hiss;

        let mut y = v_in;
        if let Some(conv) = &mut self.conv {
            let wet = conv.process(y);
            let mix = self.params.convolution.clamp(0.0, 1.0);
            y = y * (1.0 - mix) + wet * mix;
        }
        // Turbo voices: whine partials + vent hiss + boost whoosh, keyed to
        // physical state (ADR-0012), post-convolution because they radiate
        // from the intake side, not through the exhaust IR. Skipped entirely
        // at zero keys so the NA path stays bit-identical (including the
        // RNG sequence).
        let tk = self.turbo;
        if tk.load > 0.0 || tk.vent > 0.0 || self.vent_env > 1e-5 {
            self.vent_env += (tk.vent.min(1.0) - self.vent_env) * A_VENT;
            let g = self.params.whine * tk.load * tk.load * WHINE_GAIN;
            if g > 0.0 {
                let mut whine = 0.0;
                for (i, (mult, lvl)) in WHINE_PARTIALS.iter().enumerate() {
                    let f = tk.shaft_hz * mult;
                    if f > 0.0 && f < WHINE_F_MAX {
                        self.whine_ph[i] = (self.whine_ph[i] + f * self.dt).fract();
                        whine += lvl * (std::f32::consts::TAU * self.whine_ph[i]).sin();
                    }
                }
                y += whine * g;
            }
            let whoosh = self.params.whine * tk.load * WHOOSH_GAIN;
            let hiss_env = self.vent_env * VENT_GAIN + whoosh;
            if hiss_env > 1e-6 {
                let w = self.white();
                y += w * hiss_env;
            }
        }
        // AGC toward a constant perceived level (Ange's leveling filter).
        self.lev_peak *= LEVELER_PEAK_DECAY;
        if y.abs() > self.lev_peak {
            self.lev_peak = y.abs();
        }
        let target =
            (LEVELER_TARGET / self.lev_peak.max(1e-9)).clamp(LEVELER_MIN_GAIN, LEVELER_MAX_GAIN);
        self.lev_gain = 0.9 * self.lev_gain + 0.1 * target;
        y *= self.lev_gain;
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

/// Per-sample physical motor state driving the EV Voice (ADR-0015).
/// Zero keys = digital silence — an EV at rest is quiet.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorKeys {
    /// Rotor mechanical rotation, Hz (rpm / 60).
    pub rotor_hz: f32,
    /// Shaft torque / torque_max, signed (−1..1). |torque| keys gear and
    /// magnetic gain, so regen sings the same voice descending.
    pub torque: f32,
    /// |torque command| / torque_max, 0..1 — the inverter current proxy.
    pub cmd: f32,
}

/// Live-tweakable EV Voice levels (cockpit knobs + config trims).
#[derive(Clone, Copy, Debug)]
pub struct MotorLevels {
    pub volume: f32,
    pub convolution: f32,
    pub gear: f32,
    pub magnetic: f32,
    pub inverter: f32,
    /// Broadband roar under the tones (speed × load keyed).
    pub body: f32,
}

/// Static voice layout, derived from MotorVoiceConfig by the app:
/// mesh_orders[i] = mesh cycles per rotor revolution for stage i,
/// mag_orders = [2p, 4p] (dominant magnetic-force harmonics).
#[derive(Clone, Debug)]
pub struct MotorChainParams {
    pub mesh_orders: Vec<f32>,
    pub mag_orders: [f32; 2],
    pub pole_pairs: f32,
    pub carrier_hz: f32,
    pub levels: MotorLevels,
}

/// EV Voice partial ceiling — everything at or above is culled, so high
/// rotor speeds never alias through the resampler.
const EV_F_MAX: f32 = 18_000.0;
/// Taste constants (starting points; Allen's ear is the instrument):
const EV_GEAR_GAIN: f32 = 0.030;
const EV_GEAR_H2: f32 = 0.4;
const EV_MAG_GAIN: f32 = 0.012;
const EV_INV_GAIN: f32 = 0.006;
const EV_INV_SIDEBAND: f32 = 0.5;
/// The inverter carrier fades as speed rises (in a real car it's masked by
/// road noise once moving; a constant 10 kHz tone reads as a flying saucer).
const EV_INV_SPEED_FADE: f32 = 0.7;
/// Broadband body: white → one-pole LP, gain keyed to speed × load.
const EV_BODY_GAIN: f32 = 0.03;
const A_EV_BODY: f32 = 0.15;
/// Slow amplitude shimmer on the tonal layers (~15 Hz noise, 25% depth) —
/// a pure tone stops being pure, same doctrine as the exhaust jitter.
const EV_AM_DEPTH: f32 = 0.25;
const A_EV_AM: f32 = 0.002;

/// The EV Voice (ADR-0015): additive partials, every frequency and gain a
/// function of the keys. Reuses the exhaust chain's tail — optional room IR,
/// AGC leveler, volume/tanh, output LP — so an EV is "recorded" in the same
/// space as an engine.
pub struct MotorChain {
    params: MotorChainParams,
    dt: f32,
    /// mesh (2 per stage) + magnetic (2) + carrier (3) oscillator phases.
    phases: Vec<f32>,
    conv: Option<Convolver>,
    rng: u32,
    /// Slow noise for the tonal shimmer and the body's LP state.
    am_lp: f32,
    body_lp: f32,
    lev_peak: f32,
    lev_gain: f32,
    out_lp: f32,
    out_lp2: f32,
    pub keys: MotorKeys,
}

impl MotorChain {
    pub fn new(sim_rate: u32, params: MotorChainParams, ir: Option<&[f32]>) -> Self {
        let n = params.mesh_orders.len() * 2 + 2 + 3;
        Self {
            params,
            dt: 1.0 / sim_rate as f32,
            phases: vec![0.0; n],
            conv: ir.and_then(|ir| Convolver::new(ir, CONV_BLOCK)),
            rng: 0x9E37_79B9,
            am_lp: 0.0,
            body_lp: 0.0,
            lev_peak: 0.0,
            lev_gain: 1.0,
            out_lp: 0.0,
            out_lp2: 0.0,
            keys: MotorKeys::default(),
        }
    }

    pub fn set_levels(&mut self, levels: MotorLevels) {
        self.params.levels = levels;
    }

    fn white(&mut self) -> f32 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 17;
        self.rng ^= self.rng << 5;
        self.rng as f32 / u32::MAX as f32 * 2.0 - 1.0
    }

    /// Advance one oscillator and return its contribution, or 0 if culled.
    fn osc(phase: &mut f32, f: f32, dt: f32) -> f32 {
        if f <= 20.0 || f >= EV_F_MAX {
            return 0.0;
        }
        *phase = (*phase + f * dt).fract();
        (std::f32::consts::TAU * *phase).sin()
    }

    pub fn process(&mut self) -> f32 {
        let k = self.keys;
        let lv = self.params.levels;
        let load = k.torque.abs().min(1.0);
        let spd = (k.rotor_hz / 250.0).min(1.0);
        let mut y = 0.0f32;
        let mut i = 0;

        // Slow shimmer on the tonal layers: without it the sines are
        // laboratory-pure and the whole voice reads flying-saucer.
        let w = self.white();
        self.am_lp += (w - self.am_lp) * A_EV_AM;
        let shimmer = 1.0 - EV_AM_DEPTH + EV_AM_DEPTH * self.am_lp * 12.0;

        // Gear whine: fundamental + 2nd harmonic per mesh, gain ∝ torque.
        for &ord in &self.params.mesh_orders {
            for (mult, lvl) in [(1.0, 1.0), (2.0, EV_GEAR_H2)] {
                let f = k.rotor_hz * ord * mult;
                y += Self::osc(&mut self.phases[i], f, self.dt)
                    * lvl
                    * lv.gear
                    * load
                    * shimmer
                    * EV_GEAR_GAIN;
                i += 1;
            }
        }
        // Magnetic whine: dominant force harmonics, grows with speed & load.
        for &ord in &self.params.mag_orders {
            let f = k.rotor_hz * ord;
            y += Self::osc(&mut self.phases[i], f, self.dt)
                * lv.magnetic
                * (0.25 + 0.75 * load)
                * spd
                * shimmer
                * EV_MAG_GAIN;
            i += 1;
        }
        // Inverter: carrier + sidebands spreading at ±2·f_elec, gain ∝ cmd,
        // fading with speed (its real-world signature is parking-lot speeds).
        let fe = self.params.pole_pairs * k.rotor_hz;
        let inv_gain = lv.inverter * k.cmd * (1.0 - EV_INV_SPEED_FADE * spd) * EV_INV_GAIN;
        for (df, lvl) in [
            (0.0, 1.0),
            (2.0 * fe, EV_INV_SIDEBAND),
            (-2.0 * fe, EV_INV_SIDEBAND),
        ] {
            let f = self.params.carrier_hz + df;
            y += Self::osc(&mut self.phases[i], f, self.dt) * lvl * inv_gain;
            i += 1;
        }
        // Body: broadband gear-contact/bearing roar under the tones, rising
        // with speed and load. This grounds the whine in a machine.
        self.body_lp += (w - self.body_lp) * A_EV_BODY;
        y += self.body_lp * lv.body * load * spd * EV_BODY_GAIN;

        if let Some(conv) = &mut self.conv {
            let wet = conv.process(y);
            let mix = lv.convolution.clamp(0.0, 1.0);
            y = y * (1.0 - mix) + wet * mix;
        }
        // Same leveler/limiter/LP tail as the exhaust chain — but bypassed
        // in true silence so zero keys stay digitally zero (the leveler
        // would otherwise pump denormals up toward its target).
        if y == 0.0 && self.lev_peak < 1e-9 {
            return 0.0;
        }
        self.lev_peak *= LEVELER_PEAK_DECAY;
        if y.abs() > self.lev_peak {
            self.lev_peak = y.abs();
        }
        let target =
            (LEVELER_TARGET / self.lev_peak.max(1e-9)).clamp(LEVELER_MIN_GAIN, LEVELER_MAX_GAIN);
        self.lev_gain = 0.9 * self.lev_gain + 0.1 * target;
        y *= self.lev_gain;
        y = (y * MASTER * lv.volume).tanh();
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
    /// Decay starts after this grace period: short exhaust IRs (Ange's
    /// sound library, < ~0.8 s) pass through untouched; multi-second room
    /// tails still get their high-Q modes tamed.
    const TAIL_GRACE_S: f32 = 0.3;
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
        let t = (i as f32 / target_rate as f32 - TAIL_GRACE_S).max(0.0);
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

    fn drive(chain: &mut ExhaustChain, n: usize) -> Vec<f32> {
        // Deterministic pseudo-engine input.
        (0..n)
            .map(|i| {
                let t = i as f32 / 48_000.0;
                chain.process(0.2 * (t * 90.0 * std::f32::consts::TAU).sin())
            })
            .collect()
    }

    #[test]
    fn zero_turbo_keys_is_bit_identical() {
        let p = AudioParams {
            whine: 1.0,
            ..Default::default()
        };
        let mut a = ExhaustChain::new(48_000, p, None);
        let mut b = ExhaustChain::new(48_000, p, None);
        b.turbo = TurboKeys::default(); // explicit no-op
        let (ya, yb) = (drive(&mut a, 4800), drive(&mut b, 4800));
        assert_eq!(ya, yb, "NA path must be untouched");
    }

    /// Normalized power at one frequency (Goertzel). The AGC levels total
    /// RMS, so the voices must be detected where they live: a spectral line
    /// for the whine, a broadband tilt for the hiss.
    fn goertzel(v: &[f32], f: f32, rate: f32) -> f32 {
        let w = std::f32::consts::TAU * f / rate;
        let c = 2.0 * w.cos();
        let (mut s1, mut s2) = (0.0f32, 0.0f32);
        for &x in v {
            let s0 = x + c * s1 - s2;
            s2 = s1;
            s1 = s0;
        }
        (s1 * s1 + s2 * s2 - c * s1 * s2) / (v.len() as f32 * v.len() as f32)
    }

    /// First-difference energy over total energy: rises with broadband HF.
    fn hf_tilt(v: &[f32]) -> f32 {
        let d: f32 = v.windows(2).map(|w| (w[1] - w[0]).powi(2)).sum();
        let e: f32 = v.iter().map(|s| s * s).sum();
        d / e.max(1e-12)
    }

    #[test]
    fn whine_and_vent_add_energy() {
        let p = AudioParams {
            whine: 1.0,
            ..Default::default()
        };
        let mut quiet = ExhaustChain::new(48_000, p, None);
        let mut loud = ExhaustChain::new(48_000, p, None);
        loud.turbo = TurboKeys {
            shaft_hz: 1500.0,
            load: 1.0,
            vent: 0.0,
        };
        let (yq, yl) = (drive(&mut quiet, 9600), drive(&mut loud, 9600));
        // First whine partial sits at 2 × shaft_hz = 3 kHz.
        let (gq, gl) = (
            goertzel(&yq, 3000.0, 48_000.0),
            goertzel(&yl, 3000.0, 48_000.0),
        );
        assert!(
            gl > 10.0 * gq,
            "whine line must stand at 3 kHz: {gl:.2e} vs {gq:.2e}"
        );

        let mut vent = ExhaustChain::new(48_000, p, None);
        vent.turbo = TurboKeys {
            shaft_hz: 0.0,
            load: 0.0,
            vent: 0.25,
        };
        let yv = drive(&mut vent, 9600);
        assert!(
            hf_tilt(&yv) > 2.0 * hf_tilt(&yq),
            "vent hiss must brighten the output: {} vs {}",
            hf_tilt(&yv),
            hf_tilt(&yq)
        );
    }

    #[test]
    fn whine_knob_gates_the_whine() {
        let p = AudioParams {
            whine: 0.0,
            ..Default::default()
        };
        let mut a = ExhaustChain::new(48_000, p, None);
        let mut b = ExhaustChain::new(48_000, p, None);
        b.turbo = TurboKeys {
            shaft_hz: 1500.0,
            load: 1.0,
            vent: 0.0,
        };
        // whine=0 and vent=0: the turbo branch may run but must contribute ~0.
        let (ya, yb) = (drive(&mut a, 4800), drive(&mut b, 4800));
        let diff: f32 = ya.iter().zip(&yb).map(|(x, y)| (x - y).abs()).sum();
        assert!(
            diff < 1e-3,
            "whine knob at 0 silences the voice, diff {diff}"
        );
    }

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

    fn motor_params() -> MotorChainParams {
        MotorChainParams {
            mesh_orders: vec![21.0, 27.0 * 21.0 / 63.0],
            mag_orders: [6.0, 12.0],
            pole_pairs: 3.0,
            carrier_hz: 10_000.0,
            levels: MotorLevels {
                volume: 1.0,
                convolution: 0.0,
                gear: 1.0,
                magnetic: 1.0,
                inverter: 1.0,
                body: 1.0,
            },
        }
    }

    fn drive_motor(chain: &mut MotorChain, keys: MotorKeys, n: usize) -> Vec<f32> {
        chain.keys = keys;
        (0..n).map(|_| chain.process()).collect()
    }

    #[test]
    fn ev_voice_is_exactly_silent_at_zero_keys() {
        let mut c = MotorChain::new(48_000, motor_params(), None);
        let y = drive_motor(&mut c, MotorKeys::default(), 4800);
        assert!(
            y.iter().all(|&s| s == 0.0),
            "zero keys must be digital silence"
        );
    }

    #[test]
    fn mesh_line_tracks_speed_and_torque() {
        // 100 rotor Hz × order 21 = 2100 Hz mesh line under load.
        let keys = MotorKeys {
            rotor_hz: 100.0,
            torque: 0.8,
            cmd: 0.8,
        };
        let mut c = MotorChain::new(48_000, motor_params(), None);
        let y = drive_motor(&mut c, keys, 9600);
        let on = goertzel(&y, 2100.0, 48_000.0);
        let off = goertzel(&y, 2700.0, 48_000.0); // no partial lives here
        assert!(
            on > 10.0 * off,
            "mesh line at 2100 Hz: {on:.2e} vs {off:.2e}"
        );

        // Regen (negative torque) sings the same line — |torque| keys the gain.
        let regen = MotorKeys {
            rotor_hz: 100.0,
            torque: -0.8,
            cmd: 0.8,
        };
        let mut c2 = MotorChain::new(48_000, motor_params(), None);
        let y2 = drive_motor(&mut c2, regen, 9600);
        assert!(goertzel(&y2, 2100.0, 48_000.0) > 10.0 * off, "regen voice");
    }

    #[test]
    fn partials_above_nyquist_guard_are_culled() {
        // 1000 rotor Hz × 21 = 21 kHz ≥ the 18 kHz cull: with only the mesh
        // layer active, nothing may sound (no fold-back through the guard).
        let mut p = motor_params();
        p.levels.magnetic = 0.0;
        p.levels.inverter = 0.0;
        p.levels.body = 0.0;
        p.mesh_orders = vec![21.0];
        let keys = MotorKeys {
            rotor_hz: 1000.0,
            torque: 1.0,
            cmd: 0.0,
        };
        let mut c = MotorChain::new(48_000, p, None);
        let y = drive_motor(&mut c, keys, 9600);
        let rms = (y.iter().map(|s| s * s).sum::<f32>() / y.len() as f32).sqrt();
        assert!(rms < 1e-4, "culled partial must not sound: rms {rms:.2e}");
    }
}
