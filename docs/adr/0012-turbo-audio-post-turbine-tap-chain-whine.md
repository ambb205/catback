# Turbo banks tap audio post-turbine; whine is chain-synthesized from shaft state

The muffled character of a turbo exhaust IS the turbine extracting pulse
energy — a microphone upstream of it cannot hear that. So the per-bank audio
node moves: NA banks keep the collector (ADR-0010), turbo banks tap the
turbine-outlet volume, and `audio_signal` sums each bank's node. The MicTap
cycler gains Charge Volume and Turbine Outlet taps so pre/post-turbine can
be A/B'd by ear.

Spool whine cannot come from the gas path: shaft harmonics live at 1–5 kHz
and above, past what the 1D pipe ladder honestly produces. The presentation
chain synthesizes it — partials at low multiples of the *physical* shaft
frequency, gain keyed to compressor flow × pressure ratio, scaled by a
per-engine `whine` knob. Likewise BOV psshh and boost whoosh are chain hiss
keyed to physical vent/compressor mass flow, the existing blowdown-jet
pattern. Doctrine unchanged (ADR-0006/0010): physics owns character, the
chain owns recording realism, and every chain source is keyed to physical
state — never a scripted envelope.

## Consequences

- `audio_signal` becomes bank-aware; the pre/post-turbine A/B is itself an
  acceptance listen (the difference should be dramatic).
- The chain gains a whine synthesizer and two new noise keys (vent flow,
  compressor flow); `whine` joins the audio config and cockpit knobs.
- Whine timbre is a taste loop judged by ear against the Reference
  Recordings, like every chain addition before it.
