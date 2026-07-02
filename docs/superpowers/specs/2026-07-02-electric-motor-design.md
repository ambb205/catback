# Electric Motor Phase — Design

2026-07-02. Approved direction: pure EV as a second Power Source behind the
Powertrain seam (the "PowerSource enum" option). Companion decisions:
ADR-0014 (architecture), ADR-0015 (audio). Glossary terms in CONTEXT.md.
Hybrids are explicitly a later phase that composes on top of this one.

## Goal

Drive an EV that sounds and feels like one. Priorities, in Allen's order of
interest: the full EV voice (gear whine, magnetic whine, inverter whine,
descending regen), one-pedal Tesla-style driving feel, motor as a
first-class declarative config, an EV showcase car, and an honest (plain)
motor in the engine view.

Showcase is badge-free per post-S54 doctrine (archetype character, not a
specific car's numbers):

- **EV sedan** (`motors/ev_sedan.ron` + `cars/ev_sedan.ron`): a
  Model-3-class single-motor rear-drive sedan — ~200 kW / ~420 Nm class,
  ~9:1 single reduction, ~1750 kg. Tuned for the archetype: silent at rest,
  clean rising whine under power, firm one-pedal decel with the whine
  falling back down. Ear truth is a pinned Tesla Model 3 pull clip
  (recordings are real cars by nature; configs are not badges).

## Non-goals (v1 EV)

- Hybrids, multi-motor / AWD, torque vectoring.
- Traction control and wheelspin (the Car rig has rigid tires today; an EV
  that would light up its tires simply accelerates — same fiction the ICE
  cars live with).
- Battery realism beyond power caps + state of charge: no thermal model, no
  voltage sag, no range anxiety, no charging.
- Reverse, creep mode, hill hold, AVAS pedestrian noise.
- Artsy 3D motor visuals (copper, coils, glow) — deferred to a beauty pass,
  exactly as the engine view got one.
- Published-figure pull assertions — archetype bands only.

## Architecture

ADR-0007 made the Engine a torque source evaluated at (θ, ω) under one
rotational integrator. A Motor is the same kind of thing with a much simpler
answer, so it slots in at that seam (ADR-0014):

```
PowerSource
 ├─ Engine — gas network → shaft torque + tailpipe flow (audio source)
 └─ Motor  — torque envelope → shaft torque + MotorVoice state (audio source)
Rig
 ├─ Dyno — works for both (motor dynos exist; hold + sweep unchanged)
 └─ Car — Driveline (EV: single ratio, clutch permanently locked) → wheels
```

New pieces:

- **Motor** (`catback-sim/src/motor.rs`): torque envelope
  `T_avail(ω) = min(T_max, P_max/ω)` up to `rpm_max`, additionally capped by
  Battery discharge power. Regen side mirrors it with its own smaller caps
  and tapers linearly to zero below ~10 km/h so the car settles at rest.
  A first-order lag (~5–10 ms, the inverter current loop) smooths the torque
  command; mechanical torque is otherwise ripple-free (ripple is acoustic,
  ADR-0015, not mechanical). Rotor inertia plays the crank-inertia role.
- **One-Pedal mapping** (Driver layer, virtual-foot rule holds): accelerator
  travel maps torque command from −full-regen (released) through zero (at a
  configurable ~15–20% zero point) to +full drive. Brake pedal is friction
  brakes only, on top. Clutch and gear keys are inert in an EV car; there is
  no starter and no ignition — a loaded Motor is simply ready.
- **Battery**: three numbers and one state — `discharge_kw`, `regen_kw`,
  `capacity_kwh`, and state of charge integrating energy through a fixed
  round-trip efficiency (a code constant, not config — nobody tunes a sim
  by battery efficiency). Regen clamps to zero at 100% SOC (real cars do).
  Default session start ~80% so regen works out of the box. SOC affects
  nothing else in v1.
- **PowerSource enum** in `powertrain.rs`, mirroring `Rig`. `Driveline::step`
  and the Dyno arm take the source generically: ask torque at (θ, ω),
  integrate, hand back the typed audio source (tailpipe flow for engines,
  MotorVoice state for motors). ICE paths are untouched — no motor config →
  byte-identical behavior.
- **EV Driveline**: the existing Driveline with `ratios: [single reduction]`
  and the clutch constructed locked at full capacity. Driveline compliance
  (ADR-0008) comes free — the launch shudder and lift-off shunt of a real EV
  are the spring doing its job. Watch item: one-pedal torque crosses zero
  constantly; if the spring makes zero-crossings clunky, a small command
  deadband/slew near zero is the sanctioned cure (Risks).

### Numerical notes

- The Motor adds one first-order lag state and no gas elements — compute
  cost is negligible next to any engine. RT/DT headroom is a non-issue; the
  harness still asserts it.
- Torque envelope and regen taper are C0-continuous by construction; no new
  stiffness anywhere.

## Sound design (ADR-0015)

No gas network, so the EV Voice is chain-side additive synthesis — the same
doctrine as turbo whine (ADR-0012): every partial's frequency and gain is a
function of *simulated state* (motor speed, torque), never a scripted
envelope, never a sample. The sim streams MotorVoice state per tick; the
presentation chain synthesizes at sim rate and reuses the existing room
IR/filter tail.

| Sound | Source |
| --- | --- |
| Gear whine (the Tesla pull sound) | Partials at mesh frequency per reduction stage (motor rpm × tooth count) + 2nd harmonic; gain keyed to transmitted torque |
| Magnetic whine | Partials at electrical orders (pole pairs × mech speed and multiples); gain grows with speed and torque |
| Inverter whine (parking-lot spaceship) | Carrier cluster at `carrier_hz` (~10 kHz) with sidebands spreading at multiples of electrical frequency; gain keyed to current proxy (torque command magnitude) |
| Regen descent | Emergent — same layers keyed to \|torque\|, falling in pitch as the car slows |
| Silence at rest | Emergent — zero speed and zero torque zero every gain |

Partials above ~18 kHz are culled (no aliasing at high rpm). Tooth counts,
pole pairs, carrier frequency, and per-layer level trims live in the motor
config, so a different motor genuinely sounds different — the same
bolt-on/builder property the turbo phase proved.

## Config schema (sketch — plan pins exact names/units)

`motors/ev_sedan.ron`:

```ron
MotorConfig(
    name: "EV sedan motor",
    torque_max_nm: 420.0,
    power_max_kw: 200.0,
    rpm_max: 14000.0,
    rotor_inertia_kgm2: 0.05,
    command_lag_s: 0.008,
    regen: ( torque_max_nm: 200.0, power_max_kw: 75.0 ),
    one_pedal: ( zero_point: 0.18 ),
    battery: ( capacity_kwh: 60.0, discharge_kw: 250.0, regen_kw: 75.0 ),
    voice: (
        gear_stages: [ (teeth_in: 21, teeth_out: 63), (teeth_in: 27, teeth_out: 81) ],
        pole_pairs: 3,
        carrier_hz: 10000.0,
        gear_level: 1.0, magnetic_level: 1.0, inverter_level: 1.0,
    ),
)
```

Car Configs gain `motor:` as the alternative to `engine:` (exactly one must
be set; every existing car file parses unchanged, ADR-0009 composition rule
holds). An EV car's gearbox has exactly one ratio; a clutch section, if
present, is ignored (the driveline is constructed locked). Validation: caps
positive, `rpm_max` above base speed (`power/torque`), exactly one ratio for
motor cars — messages name the offending field, matching existing style.
At car load, the voice `gear_stages` tooth product is checked against the
car's overall reduction (ratio × final drive) and a mismatch warns — a
whine whose pitch disagrees with road speed is subtly, corrosively wrong.

## Cockpit

- **Cluster swap**: with a Motor loaded, the tach yields the hero slot to a
  **power meter** (kW, needle swinging into a shaded regen zone below zero,
  scale from config caps). Speed stays prominent; a **battery bar** shows
  SOC; motor rpm is a small readout. Gear/clutch indicators, ignition, and
  mic-tap selection (a gas-network concept) hide.
- **Engine view**: v1 placeholder — rotor disc and reduction gears spun by
  UI-side extrapolation like the pistons. Honest but plain; the beauty pass
  is deferred. `[V]` 2D fallback shows the same minimal motor section.
- **Hot reload**: motor configs reload like engine configs; `carry_from`
  preserves rotor speed, SOC, and pedal state.

## Acceptance

Numeric bands are pinned during implementation once the model exists to
measure (turbo-phase practice); the shape of each assertion is fixed here.

- **Unit tests** (`motor.rs`): envelope crossover at base speed, power-cap
  dominance at high rpm, regen taper reaching exactly zero at rest,
  one-pedal map monotonic with correct zero point, SOC falls under drive /
  rises under regen / clamps regen at 100%.
- **Voice tests**: partial frequencies track speed exactly (mesh = rpm/60 ×
  teeth), Nyquist culling engages, output is silent at zero speed and zero
  torque.
- **Pull**: EV-sedan scenario in `examples/pull.rs` — 0–100 and quarter-mile
  inside loose Model-3-class archetype bands; a lift-off segment asserting
  the car decelerates on regen alone (no brake) and settles to rest.
- **Ear truth**: Tesla Model 3 pull clip pinned in
  `docs/reference-recordings.md`; EV Voice judged by Correct Character —
  right kind of sound, config changes audible (halve a tooth count, hear the
  whine drop an octave).
- **Regression**: no motor config → identical ICE behavior; all existing
  tests, pulls, and harnesses pass; RT/DT within budget.

## Risks

1. **One-pedal zero-crossings vs driveline spring** — constant torque sign
   flips may excite lash-like clunk; sanctioned cure is a small command
   deadband/slew near zero, tuned by ear.
2. **Whine is a taste-tuning loop** with Allen's ear as the instrument
   (turbo lesson) — keep the knob surface small: per-layer levels, tooth
   counts, carrier frequency, nothing else.
3. **Room IR coloration near 10 kHz** — the exhaust-tuned presentation tail
   may dull or hype the inverter layer; if so, give the EV Voice a lighter
   chain variant (documented, not hacked).
4. **A quiet car exposes the noise floor** — hiss and resampling artifacts
   inaudible under a V8 may be audible under an EV; may force chain gain
   staging cleanup (a good forcing function, but budget for it).
