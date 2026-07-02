# The audio stage is a faithful port of engine-sim's synthesizer

**Final state (after three ear-tested iterations, see history below):** the
audio source is the summed collector gauge pressure, pre-muffler — found
independently by ear with the virtual mic, and where engine-sim taps too.
The chain is engine-sim's synthesizer ported verbatim: input micro-jitter →
~1.9 kHz antialias → clean true-scale derivative (×0.01, dominant above
~16 Hz — the tonal ladder stays coherent at every frequency) + noise-
modulated direct term → fully-wet convolution with engine-sim's own
recorded-exhaust IRs (assets/ange/, MIT) → AGC leveler → volume → clamp.
Deceleration fuel cut was REMOVED: the DFCO pump tone was piston
displacement, measured insensitive to every downstream and fueling-side
treatment; with no cut the engine never motors, so the tone cannot exist —
overrun is a quietly firing engine with dilution misfires and burble, and
the old decel-explosion failure is bounded by the afterburn caps and the
misfire model. Muffling as *timbre* now belongs to the IR choice; the gas
muffler remains physical (backpressure, reflections into the collector).
The salience metric below stops being meaningful after the collector tap:
a healthy harmonic ladder scores like a naked sine — the ear is the judge.

## History: how each wrong version failed

The presentation chain's tonal core was DC-blocked tailpipe mass flow with a
small additive derivative term for "brightness", plus additive noise scaled by
flow pulsation. Two failures traced back to it (2026-07-02, control-car
sessions): the DFCO overrun pumping tone stood naked as a pure sweeping sine
(a drone), and engines barely sounded different from each other — the
low-frequency fundamental dominated every engine's output while the mid/high
structure where character lives sat 6 dB/oct too low.

Both are the same wrong transform. Far-field radiation from a pipe opening is
p ∝ dQ/dt, so the chain now uses a band-limited **derivative** term as the
tonal core (crossover ~100 Hz; the `brightness` knob scales it), with the flow
body underneath for warmth. And additive noise cannot mask a spectral line, so
the **whole tonal sum** (body + radiation) is **amplitude-modulated** by
low-passed noise (`lf_noise` is the depth, ~0.8: the tonal signal is never
heard clean, and a pure tone's own energy is redistributed into sidebands),
with the input micro time-jittered (~0.15 ms smoothed) to decorrelate
successive cycles. This mirrors what makes AngeTheGreat's engine-sim sound
alive — verified against his source: his output is derivative-dominated, his
direct term is fully noise-modulated (`airNoise = 1.0` on every shipped
engine), and he jitters every sample. One deliberate departure: Ange leaves
his derivative path clean, which is safe only because he has no fuel cut and
therefore no naked periodic tone — copied verbatim, the clean path re-exposed
the DFCO pumping line at full strength (first cut of this ADR measured only
−24 dB; the ear caught it). Modulation must wrap everything tonal. The jitter
is irrelevant below ~1 kHz (0.15 ms ≈ 0.14 rad at 150 Hz) — it earns its keep
on rasp, not on the fundamental.

Measured on the in-gear coast harness (examples/drone.rs): overrun tone
salience fell 37 dB on the commuter I4 (58.4 → 21.2 dB above frame floor) and
31 dB on the S54 (46.7 → 15.7), with no stationary-tone regressions. At steady load the
commuter now reads 75–78 % below 150 Hz (a boring commuter) while the S54
spreads 150 Hz–5 kHz with its 400 Hz–1 kHz howl at 6,400 rpm — the engines
finally diverge, and steady-state rasp exists at all.

## Consequences

- `lf_noise` changed meaning: modulation depth (0..1, typical 0.8), not
  additive LF rumble level. Config volumes and depths need ear retuning after
  any chain change; the harness numbers above are the objective baseline.
- Alternatives considered and rejected: additive noise beds and denser overrun
  crackle alone (measured ≤6 dB salience improvement — additive noise cannot
  mask a line); softening DFCO into Ange-style always-on idle fueling
  (realistic modern EFI behavior kept; one variable at a time).
- The physics is untouched: the 1D pipes already carried the character (unlike
  Ange's 0D volumes, which have no pipe acoustics and synthesize character
  entirely in the audio stage). Complaints about *what* an engine sounds like
  still route to physics; *how alive* it sounds routes here (ADR-0006's split
  stands).
- HNR at steady points drops by design (tone energy moves into sidebands);
  don't chase old HNR numbers when tuning.
