# Exhaust acoustics come from discretized 1D pipes in the gas network, not DSP

Pipe sound character (resonance, drone, rasp, pipe-length tuning) is produced by
modeling each exhaust pipe as a chain of small 0D cells joined by faces carrying a
mass-flow state (gas inertance): a staggered compliance/inertance ladder that
propagates pressure waves at the physical sound speed and reflects them at the open
end. Cells are ~30 mm (CFL-safe at the 48 kHz step rate); faces get linear wall
friction plus turbulent (velocity-dependent) friction and a sonic bound, which keeps
resonances physical without damping small-signal acoustics.

## Considered Options

- **Digital waveguides / delay lines** (plus filters): cheaper and cleaner at high
  frequencies, but they live outside the gas model — they can't carry mean flow,
  temperature-dependent sound speed, or backpressure, all of which we get for free
  by staying inside the 0D network (a pipe is just more ADR-0003 volumes).
- **Convolution with impulse responses**: good for fixed cabin/speaker character
  (may still be added at the very end of the chain later), but it can't respond to
  exhaust geometry changes, which is the point of the project (ADR-0001).

## Consequences

- Exhaust backpressure is now emergent — adding pipe length costs real torque.
- Pipes multiply sim cost roughly 5× (RT/DT ≈ 0.15–0.2 for a V8 with two 2.8 m
  pipes); acceptable, headroom remains.
