//! Tire scrub: slide-keyed bandpass noise (ADR-0016). A presentation-chain
//! component in the ExhaustChain/MotorChain mold, excited by an EXTERNAL
//! vehicle model (drive-sim wheels): contact-patch slide speed and load in,
//! grip information out. Purely additive — zero feedback into any physics.

/// One-pole coefficient for a time constant at a sample rate.
fn one_pole(tau_s: f32, dt: f32) -> f32 {
    1.0 - (-dt / tau_s).exp()
}

#[derive(Clone, Copy, Debug)]
pub struct ScrubParams {
    pub volume: f32,
    /// Slide speed where scrub becomes audible, m/s.
    pub slide_min_ms: f32,
    /// Slide speed of full excitation, m/s.
    pub slide_full_ms: f32,
}

impl Default for ScrubParams {
    fn default() -> Self {
        Self {
            volume: 0.5,
            slide_min_ms: 0.8,
            slide_full_ms: 6.0,
        }
    }
}

pub struct ScrubLayer {
    p: ScrubParams,
    dt: f32,
    /// Amplitude target (set per tick), envelope state.
    target: f32,
    env: f32,
    /// Slower-smoothed excitation for the filter center frequency.
    xs: f32,
    x_raw: f32,
    /// Chamberlin state-variable filter state.
    low: f32,
    band: f32,
    rng: u32,
}

impl ScrubLayer {
    pub fn new(sim_rate: u32, params: ScrubParams) -> Self {
        Self {
            p: params,
            dt: 1.0 / sim_rate as f32,
            target: 0.0,
            env: 0.0,
            xs: 0.0,
            x_raw: 0.0,
            low: 0.0,
            band: 0.0,
            rng: 0x2F6E_2B1D,
        }
    }

    pub fn set_params(&mut self, p: ScrubParams) {
        self.p = p;
    }

    /// Per 48 kHz tick: total slide speed over the wheels (m/s, load-share
    /// weighted) and total load fraction (sum fz / m*g — ~1.0 grounded).
    pub fn set_excitation(&mut self, slide_ms: f32, load_frac: f32) {
        let x = ((slide_ms - self.p.slide_min_ms)
            / (self.p.slide_full_ms - self.p.slide_min_ms).max(1e-6))
        .clamp(0.0, 1.0);
        self.x_raw = x;
        self.target = x * x * load_frac.clamp(0.0, 1.5);
    }

    fn white(&mut self) -> f32 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 17;
        self.rng ^= self.rng << 5;
        (self.rng as f32 / u32::MAX as f32) * 2.0 - 1.0
    }

    pub fn process(&mut self) -> f32 {
        // Asymmetric envelope: fast in (5 ms), slow out (60 ms) — no zipper.
        let a = if self.target > self.env {
            one_pole(0.005, self.dt)
        } else {
            one_pole(0.060, self.dt)
        };
        self.env += (self.target - self.env) * a;
        // Pitch key follows excitation on its own, gentler clock (20 ms).
        self.xs += (self.x_raw - self.xs) * one_pole(0.020, self.dt);

        // Bandpass noise: center rises with slide speed.
        let fc = 350.0 + 250.0 * self.xs;
        let f = 2.0 * (std::f32::consts::PI * fc * self.dt).sin();
        let q = 1.2;
        let input = self.white();
        self.low += f * self.band;
        let high = input - self.low - q * self.band;
        self.band += f * high;

        self.band * self.env * self.p.volume
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rms(layer: &mut ScrubLayer, n: usize) -> f32 {
        let mut acc = 0.0f64;
        for _ in 0..n {
            let s = layer.process() as f64;
            acc += s * s;
        }
        (acc / n as f64).sqrt() as f32
    }

    #[test]
    fn silent_when_gripping() {
        let mut l = ScrubLayer::new(48_000, ScrubParams::default());
        l.set_excitation(0.0, 1.0);
        rms(&mut l, 1_000); // warmup
        assert!(rms(&mut l, 10_000) < 1e-4, "must be silent with zero slide");
        // Below the audibility threshold too.
        l.set_excitation(0.5, 1.0);
        rms(&mut l, 1_000);
        assert!(
            rms(&mut l, 10_000) < 1e-4,
            "sub-threshold slide must stay silent"
        );
    }

    #[test]
    fn louder_with_more_slide() {
        let levels: Vec<f32> = [2.0f32, 5.0]
            .iter()
            .map(|&slide| {
                let mut l = ScrubLayer::new(48_000, ScrubParams::default());
                l.set_excitation(slide, 1.0);
                rms(&mut l, 4_800); // warmup past the attack
                rms(&mut l, 24_000)
            })
            .collect();
        assert!(
            levels[1] > levels[0] * 2.0,
            "slide 5 m/s must clearly out-shout 2 m/s: {levels:?}"
        );
        assert!(
            levels[0] > 1e-3,
            "2 m/s of slide must be audible: {levels:?}"
        );
    }

    #[test]
    fn stable_and_bounded_under_toggling() {
        let mut l = ScrubLayer::new(48_000, ScrubParams::default());
        for block in 0..200 {
            let slide = if block % 2 == 0 { 6.0 } else { 0.0 };
            l.set_excitation(slide, 1.2);
            for _ in 0..1_000 {
                let s = l.process();
                assert!(s.is_finite(), "sample must stay finite");
                assert!(s.abs() < 4.0, "sample out of range: {s}");
            }
        }
    }
}
