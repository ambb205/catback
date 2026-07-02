# The EV Voice is state-keyed additive synthesis, not a wave simulation

ADR-0001 derives audio from physics — for engines, the tailpipe of a
simulated gas network. A Motor has no gas network, and simulating its
electromagnetics at audio rate would buy nothing audible. The EV Voice is
therefore chain-side additive synthesis in which every partial's frequency
and gain is a function of simulated mechanical state — gear-mesh orders from
motor speed × tooth counts scaled by transmitted torque, magnetic orders
from pole pairs × speed, an inverter carrier with speed-spread sidebands
scaled by current demand. This extends the turbo-whine precedent (ADR-0012:
chain-synthesized partials keyed to physical shaft state) from one garnish
layer to the entire voice. No samples, no scripted envelopes; config changes
(tooth counts, pole pairs, carrier frequency) are audible, preserving the
bolt-on/builder property and the Correct Character bar.

## Considered Options

- **Near-silence**: EVs are quiet, skip synthesis. A dead soundstage in an
  audio-first sim; regen and load would be inaudible. Rejected.
- **Sample/granular playback of recordings**: highest surface realism, but
  violates physics-derived doctrine — config changes would change nothing,
  and the sound could never be wrong in an informative way. Rejected.
- **Electromagnetic simulation** (slot/pole force waves on a structural
  model): the honest analogue of the gas network, at absurd cost and with
  parameters no config author possesses. Rejected.

## Consequences

- The presentation chain grows an EV voice module fed by per-tick
  MotorVoice state (speed, torque, command magnitude) at sim rate.
- Partials are culled near Nyquist; the quiet EV floor may expose chain
  noise the engines masked (accepted forcing function for gain staging).
- Reference Recording doctrine applies unchanged: a pinned real EV pull is
  the ear truth, judged by kind-of-sound, not indistinguishability.
