# Audio is synthesized from simulated gas dynamics, not samples or a procedural synth

The point of the project is to *hear* configuration changes (cam timing, exhaust geometry, firing order) authentically. We therefore synthesize sound from the simulated exhaust pressure/flow itself, the way AngeTheGreat's Engine Sim does — not from recorded samples or an RPM-driven synth patch.

## Success bar

The fidelity target is **correct character**, decided explicitly: layout, firing order, and gas geometry must produce the right *kind* of sound (a V12 howls, a crossplane V8 rumbles) and configuration changes must be audible. "Indistinguishable from a recording" is explicitly *not* the bar — physics-derived synthesis cannot reach it, and the project is not judged against it.

## Consequences

- The simulation must produce exhaust-flow output at a rate resamplable to 44.1/48 kHz audio, in real time. This puts a hard per-step time budget (~tens of microseconds) on the entire physics stack and dictates the threading architecture (sim/audio decoupled from UI, lock-free handoff).
- Audio realism is bounded by the gas-dynamics model, not by DSP polish. If a config doesn't sound right, the fix is in the simulation.

## Considered Options

- **Hybrid physics-informed synthesis** (low-rate sim driving a pulse-train synth): far cheaper, but exhaust/intake geometry changes would no longer authentically change the sound — defeats the premise.
- **Sample/granular playback**: sounds most "real" per hour of work, but is not simulation.
