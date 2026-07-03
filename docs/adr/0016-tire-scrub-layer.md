# Tire scrub is a chain-side layer excited by external vehicle state

The drive project (catback_the_drive) needs the ear to carry grip
information: a tire crossing its friction peak should be audible before the
car visibly rotates. Following the ADR-0012/0015 precedent — chain-side
synthesis keyed to simulated physical state — the scrub layer is bandpass
noise whose amplitude tracks contact-patch slide energy (slide speed ×
normal load, summed over the wheels) and whose center frequency rises with
slide speed. The exciting state comes from OUTSIDE this crate: catback-audio
defines the DSP and the excitation interface (`set_excitation(slide_ms,
load_frac)` per tick); the vehicle model owns the physics. Silent while
tires grip, purely additive after the engine chain, zero feedback into any
simulation.

## Considered Options

- **Sample playback of skid recordings**: violates physics-derived doctrine
  (ADR-0001); a chassis-config change would change nothing audible. Rejected.
- **Contact-patch vibration simulation** (stick-slip at audio rate): the
  honest analogue of the gas network, but tire acoustics parameters are
  unobtainable and the win over keyed noise is inaudible at v1. Rejected.
- **Scrub synthesized inside drive-sim**: keeps the DSP next to the tire
  model, but splits the presentation chain across two repos and two mix
  points. The chain lives here (ADR-0006). Rejected.

## Consequences

- catback-audio grows `ScrubLayer`/`ScrubParams`; any consumer with a tire
  model (drive-sim today, a future catback-app drive mode) can excite it.
- The excitation contract is deliberately physical (m/s and load fraction,
  not a 0..1 "skid amount"), so retuning tires retunes the sound.
- Engine-only catback-app is unaffected; the layer exists only where a
  vehicle model feeds it.
