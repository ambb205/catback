# Turbo Phase — Design

2026-07-02. Approved direction: forced induction as shaft-coupled gas-network
elements (the "approach A" grill). Companion decisions: ADR-0011 (physics),
ADR-0012 (audio). Glossary terms in CONTEXT.md.

## Goal

Hear a turbo. Priorities, in Allen's order of interest: the sounds (spool
whine, blow-off *psshh*, surge flutter, muffled exhaust), boost-and-lag feel
in the Car rig, turbo as a config bolt-on for any engine, a new showcase
engine, and the turbo drawn in the engine view.

Showcases are deliberately badge-free (lesson from the S54 era: chasing a
specific car's sound is a tuning trap; archetype character is the bar):

- **Turbo I6** (`engines/i6_turbo.ron` + a sports-sedan Car Config): ~3.0 L
  inline-6, one *big* single turbo. Tuned for drama — real lag, loud
  vent-to-atmosphere Blow-Off Valve, prominent whine.
- **Turbo commuter** (`engines/i4_commuter_turbo.ron` + hot-hatch Car
  Config): the Control Engine with a small, fast-spooling turbo and a
  *recirculating* valve — what real economy turbos have and why you never
  hear them psshh. Mild whoosh, subtle whine, still boring. Control doctrine
  holds: if the boring turbo sounds like a rally car, the fault is systemic.

## Non-goals (v1 turbo)

- Twin-scroll, variable-geometry, sequential, or electric turbos.
- Superchargers (the Compressor element is reusable for them later).
- Anti-lag, launch control, overspeed/overboost damage, knock, EGT limits.
- Badge configs (no S55/S58) and published-figure pull assertions — new cars
  assert loose archetype bands only.
- Multiple turbos per bank. One Turbo per Exhaust Bank; the V8 gets twins
  for free later by configuring both banks.

## Architecture

Gas path with a turbo (NA engines keep today's wiring untouched):

```
ambient → COMPRESSOR → charge volume → throttle → plenum → runners → chambers
chambers → primaries → collector → TURBINE → turbine outlet → pipe → muffler → ambient
                          └──── WASTEGATE (bypass) ────┘
charge volume → BLOW-OFF VALVE → ambient (Vented) | compressor inlet (Recirc) | absent (None)
```

New pieces, all built from existing machinery:

- **Charge Volume**: a plain `Volume` (intercooler + piping). Boost lives
  here. Intercooling is a first-order heat exchange toward ambient with an
  `intercooler_effectiveness` knob.
- **Turbine**: a restrictive orifice (`orifice_mass_flow`) between the
  bank's collector and a small turbine-outlet `Volume`. Power is extracted
  from each parcel that passes — `W_t = η_t · ṁ · cp · T_up ·
  (1 − PR^((1−γ)/γ))` — deposited on the shaft; the parcel arrives
  downstream cooler and calmer. Backpressure and pulse-energy extraction
  (the muffled turbo note) follow.
- **Compressor**: a flow element from ambient into the Charge Volume. An
  *analytic* map — no digitized turbo data: the pressure ratio it can
  sustain rises with shaft speed² and droops with flow; mass flow is driven
  by conductance × (capable head − actual charge pressure). Delivered air
  is heated by compression work (`T_out = T_in · (1 + (PR^((γ−1)/γ) − 1)/η_c)`);
  it consumes shaft power `W_c`.
- **Turbo Shaft**: one new state per turbo, `I · dω/dt = W_t/ω − W_c/ω −
  c_f·ω`, with a small floor spin. Turbo lag IS this equation.
- **Wastegate**: a bypass orifice around the Turbine, opening
  proportionally on boost error toward `boost_target` (slewed, like the IAC
  valve). Caps boost.
- **Blow-Off Valve**: a spring-loaded orifice on the Charge Volume, opening
  on (charge − plenum) pressure differential — i.e., when the throttle
  closes against boost. `Vented` dumps to ambient (loud), `Recirc` returns
  to the compressor inlet (quiet), `None` invites Surge.

**Surge** is intended to be emergent: when charge pressure exceeds the
compressor's capable head, flow reverses through the compressor; the Charge
Volume blows down, capability recovers, the compressor pumps it back up —
a limit-cycle oscillation (flutter) whose rate falls out of the volume size
and conductance. Fallback if numerically unstable: a prescribed oscillation
while the operating point sits in the surge region.

**Boost torque emerges** — denser charge → more fresh mass per intake
stroke → bigger burn. No torque multiplier anywhere. Fueling follows air
automatically through the existing AFR config.

### Numerical notes

- The compressor–charge coupling may be stiff (strong conductance into a
  small volume); sub-step it like the pipes if needed.
- Shaft ω is clamped to `[floor, shaft_rpm_max × 1.05]`; hitting the top
  clamp in a harness is a failure (wastegate must prevent it).
- Compute budget: a turbo adds ~2 volumes + ~4 flow elements + 1 ODE —
  small next to the pipe ladders. RT/DT must stay comfortably under the
  V8's ~0.4 watermark; the harness asserts it.

## Sound design

| Sound | Source |
| --- | --- |
| Spool whine | Chain-synthesized partials at low multiples of *physical* shaft frequency (plus slight inharmonicity/narrowband noise); gain keyed to compressor flow × pressure ratio; per-engine `whine` audio knob |
| BOV *psshh* | Physical vent transient + chain hiss keyed to vent mass flow (same pattern as blowdown-jet noise) |
| Surge flutter *chu-chu-chu* | Emergent flow-reversal cycle amplitude-modulating the whine and intake noise |
| Muffled exhaust note | Emergent: turbo banks tap audio at the turbine outlet (ADR-0012) |
| Intake whoosh under boost | Chain hiss keyed to compressor mass flow |
| Torque surge | Emergent through the Powertrain — audible as the pull hardens mid-gear |

Doctrine unchanged (ADR-0006/0010): physics owns character, chain owns
recording realism. The whine is chain-side because shaft harmonics live at
1–5 kHz+, above what the 1D pipe ladder honestly produces — but it is keyed
to physical state (shaft speed, load), never to a scripted envelope.

## Config schema (sketch — plan pins exact names/units)

Per-bank optional section in the engine RON:

```ron
turbo: Some((
    shaft: ( inertia, friction, rpm_max ),
    compressor: ( pr_max, flow_capacity ),      // "size": sets lag AND whine pitch
    turbine: ( area, efficiency ),
    wastegate: ( boost_target_kpa ),
    bov: Vented(( threshold_kpa, area )),        // | Recirc((..)) | None
    charge_volume_l: 8.0,
    intercooler_effectiveness: 0.7,
)),
```

Audio section gains `whine: f64` (0 = off; NA engines omit it). Defaults
chosen so the three knobs that matter are turbo size, boost target, and BOV
variant. Flipping the I6's BOV to `None` in RON should audibly swap psshh
for flutter — the bolt-on/builder acceptance test.

## Cockpit, engine view, mic

- **Gauges**: boost (plenum gauge pressure — vacuum at idle, boost under
  load, like a real gauge) and turbo shaft rpm.
- **Engine view**: turbo cross-section per bank — turbine housing colored
  by the existing black-body palette (turbine inlets run hot enough to
  glow), impeller spun by UI-side extrapolation like the pistons, a brief
  puff flash at the BOV on vent events.
- **MicTaps**: add Charge Volume and Turbine Outlet taps; default
  `HeaderSum` sums each bank's audio node (collector for NA banks, turbine
  outlet for turbo banks).

## Acceptance

Numeric bands (spool times, pull figures) are pinned during implementation
once the model exists to measure — same practice as the commuter's idle
bands. The *shape* of each assertion is fixed here.

- **`examples/spool.rs`** (new harness): dyno-held rpm, throttle step —
  assert time-to-90%-of-target-boost within a band (lag exists and
  converges; commuter turbo markedly quicker than the big single), steady
  boost holds the wastegate target, shaft never hits the overspeed clamp.
  Throttle lift — assert a BOV vent event (charge pressure decays with a
  vent-flow spike) for `Vented`/`Recirc`, and ≥3 flow-reversal cycles for
  `None` (flutter).
- **Pulls**: sports-sedan and hot-hatch scenarios in `examples/pull.rs`
  with loose archetype bands; turbo commuter must beat the NA commuter.
- **Ear truth**: badge-free reference clips added to
  `docs/reference-recordings.md` (big-single-turbo I6; modern turbo hatch);
  judged per the Reference Recording doctrine.
- **Regression**: NA engine configs untouched and code path unchanged (no
  turbo config → no new elements); all existing tests, pulls, and harnesses
  pass; RT/DT within budget.

## Risks

1. Compressor–charge coupling stiffness → sub-stepping (known cure).
2. Emergent surge may misbehave → prescribed-oscillation fallback is
   explicitly acceptable.
3. Whine is a taste-tuning loop with Allen's ear as the instrument —
   expect iterations; keep the knob surface small so the loop is short.
