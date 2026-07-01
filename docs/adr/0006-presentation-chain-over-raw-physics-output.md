# The physics output is finished by a presentation chain, tuned per engine

Physics decides the sound's *character* (ADR-0001, ADR-0005); it does not decide how
the sound is *heard*. The raw tailpipe signal is anechoic-dry and purely deterministic,
which reads as synthetic no matter how good the gas model is. So the last stage is a
presentation chain, mirroring AngeTheGreat's approach: flow-modulated turbulence noise
(LF rumble + HF hiss), band-limited brightness, an output low-pass, and convolution with
a recorded room impulse response (partitioned FFT, block 256). Per-engine mix knobs live
in the engine config's `audio:` section and hot-reload like everything else.

## Consequences

- Perceived realism is now split across two layers: if a config sounds *wrong* (firing
  cadence, resonance, response), fix the physics; if it sounds *fake* (dry, tonal,
  buzzy), fix the chain or the IR choice.
- Engine configs reference IR WAV files by workspace-relative path (`assets/…`), so
  configs are no longer fully self-contained.
- The noise components are synthesized, not simulated — a deliberate exception to
  ADR-0001's physics-derivation rule, bounded to stochastic texture that a 0D/1D gas
  model fundamentally cannot produce.
