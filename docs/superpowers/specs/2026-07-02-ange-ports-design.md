# Ange ports: species chemistry, empirical data hooks, and cheap audible wins

Design for porting the improvements identified in the 2026-07-02 engine-sim
comparison (seven-subsystem dig against `angethegreat_reference/`), in the
order Allen chose: Tier 3 first, then Tier 2, then Tier 1. The turbo phase
(ADR-0011/0012) shipped before this work; everything here must preserve its
behavior and re-pass its harnesses.

Item numbers (P1–P10) refer to the comparison report's ranked port list
(recorded in the session and in auto-memory `ange-comparison`).

## Decisions made during brainstorming

- **P10 fuel entry:** fuel is injected at the intake (throttle → plenum
  boundary), not premixed at ambient. Ambient becomes real air. Allen also
  asked for Ange-style fuel tracking on the UI (consumption + AFR).
- **P6 coupling:** burn duration couples to rpm + load (MAP) + dilution.
- **P8 scope:** all four instruments — cylinder pressure scope, PV diagram,
  angle-resolved torque, fuel/AFR cluster.
- **Execution:** tiers land in order T3 → T2 → T1, each tier re-validated
  (tests + harnesses + ear gate) before the next starts. Inline execution,
  no subagents (standing preference).

## Tier 3 — species chemistry + port injection (P10)

### Volume species (gas.rs)

`Volume` replaces `fresh: f64` with two species masses, both subsets of
`mass`:

- `fuel: f64` — unburned fuel vapor, kg.
- `o2: f64` — oxygen, kg.
- Inert (N₂ + combustion products) is implicit: `mass − fuel − o2`. It is
  never stored, so species always sum to total mass by construction.

Accumulators `dfuel`/`do2` mirror `dfresh` today and are applied in
`Volume::apply` with the same clamping discipline (each species clamped to
`[0, mass]`).

Gas **properties stay fixed air constants** (R_AIR = 287, γ = 1.4, CV, CP).
Composition drives chemistry only, never the equation of state. This is a
documented simplification: it keeps every tuned acoustic/pipe constant valid
and avoids the molar rewrite (Ange's mole-count expansion push is judged
inaudible relative to its retuning risk).

`transfer`, `withdraw`, `deposit`, and pipe advection carry donor-mass
fractions of fuel and O₂ exactly as `fresh` rides today. `withdraw` returns
`(dm, h, fuel_frac, o2_frac)`; `deposit` takes the two fractions. The turbo's
enthalpy-explicit machines need no other change.

Ambient construction: `o2 = 0.232 · mass` (mass fraction of O₂ in air),
`fuel = 0`.

### Reaction

A single `react`-style primitive owns all burning (chamber and afterburn):

```
ofr_stoich = 0.232 · afr            // kg O₂ per kg fuel, from config afr
burned     = min(requested_fuel, v.fuel, v.o2 / ofr_stoich)
v.fuel    -= burned
v.o2      -= burned · ofr_stoich
v.de      += burned · lhv · combustion_efficiency
```

Heat release is per kg of **fuel** (`lhv·η`), replacing today's per-kg-charge
`lhv/(1+afr)·η` — the same total energy for a stoichiometric charge, cleaner
accounting for off-stoich ones. Products join the implicit inert pool.

Behavioral upgrades that fall out:

- **Partial burns leave real unburned fuel** for the exhaust (today only
  outright misfires do). Expect a richer burble feed; afterburn caps bound it.
- **Afterburn becomes O₂-limited**: `gas::afterburn` calls `react` with the
  rate-limited fuel amount; the existing AFTERBURN_TEMP/RATE/T_CAP guards
  stay untouched.

### Injection (engine.rs)

Each step, the fuel mass metered is proportional to the air mass that flowed
through the throttle into the plenum:

```
dm_fuel = dm_air_throttle / afr
plenum.deposit-like fuel add (same enthalpy per kg as plenum gas; no
vaporization cooling in v1 — documented simplification)
```

Because idle bleed and the IAC are components of throttle area, idle fueling
is automatic — injection is unconditional, so the no-DFCO invariant from
ADR-0010 (the engine must never become a pure periodic pump) holds by
construction. Under boost the compressor pumps pure air; fuel joins
downstream of the charge volume, physically right for port injection.

`afr` is read from `FuelConfig` but held as a live field on the engine so
future mixture logic (boost enrichment, lean cruise) can move it without
another plumbing change. No enrichment logic ships in this phase.

### Combustion gating (combustion.rs)

The tuned idle lope / overrun burble constants re-key onto a quantity that is
numerically what `fresh/mass` is today:

```
charge_frac = fuel · (1 + afr) / mass      // "combustible fraction"
```

`MISFIRE_FRESH_FRAC` (0.18), `DILUTION_KNEE` (0.8), and the sigma constants
apply to `charge_frac` unchanged. Additionally, ignition refuses charges with
equivalence ratio φ outside ~[0.5, 1.9] (Ange's window), where
`φ = (fuel/o2) / (1/ofr_stoich)`.

### UI face

`Gauges` gains a fuel block: instantaneous fuel flow (g/s), trip total (g),
commanded AFR, and actual φ at spark for chamber 1. Tier 3 ships a minimal
text readout of these in the existing gauge area (so the tier's ear gate can
see fueling); the proper fuel/AFR cluster arrives with the Tier 2 combustion
panel (P8) and replaces the readout.

### Validation

- New unit tests: species conservation through transfer/pipes/react/afterburn;
  react is fuel- and O₂-limited; ambient composition sane.
- All six engines through bringup / steady / blip / drone / pull / spool with
  existing bands intact. Physics shifts are absorbed by retuning **configs**,
  never by widening bands without physical justification.
- `tests/mic_taps.rs` extended for unchanged tap behavior.
- Ear gate: fresh steady/blip/pull WAVs for Allen at tier end.
- New ADR: species tracking + port injection (supersedes the "composition is
  one scalar" language of ADR-0003's implementation notes).

## Tier 2 — data hooks, coupling, instruments, dyno hold

### P5 — head flow tables (valvetrain.rs, config.rs)

`ValveConfig` gains optional `flow_table: Vec<(f64, f64)>` — points of
(lift_mm, CFM at 28 inH₂O), the industry flow-bench standard, so published
head data pastes in directly. At load time each point inverts our own
`orifice_mass_flow` at the reference drop (Δp = 28 inH₂O ≈ 6,985 Pa,
T = 293 K, CFM → kg/s via standard air density) to yield effective area vs
lift. `Valve::area(phi)` interpolates lift → effective area when a table is
present (the table subsumes `cd`); absent, today's geometric
`min(π·d·lift, seat)` is unchanged. No shipped engine opts in until tuned
against harnesses; candidate data: EJ25 and M52B28 tables from the reference
library.

### P6 — load-coupled burn duration (combustion.rs)

```
dur = burn_duration_deg · ω/(ω + ω_knee) · (MAP/P_ATM)^(-0.2) · (1 + 1.2·dilution)
```

- `ω/(ω+ω_knee)`: turbulence stand-in — burn angle rises toward an asymptote
  as flame speed scales with piston speed. Config `burn_duration_deg` becomes
  the high-rpm asymptote, keeping existing configs meaningful.
- `ω_knee`: shared constant (start ~1000 rpm), not config — knob surface
  stays small; tuned at the harness/ear gate.
- `(MAP/P_ATM)^(-0.2)`: Metghalchi–Keck-flavored load term — boost tightens
  the burn, closed-throttle vacuum slows it. MAP is plenum pressure, passed
  into `Combustion::step`.
- Dilution stretch unchanged.

This shifts idle and part-throttle character on all engines by design; the
harness sweep plus Allen's ear gate the constants.

### P7 — load-dependent friction (engine.rs, config.rs)

Chen–Flynn-style peak-pressure term added to crank friction:

```
t_friction += k_load · p_peak_gauge        // k_load in Nm/bar, p in bar gauge
```

`p_peak_gauge` is the mean of the per-chamber cycle-peak pressures,
EMA-smoothed over ~2 cycles; `k_load` is a new `CrankConfig` field
(`friction_load_nm_per_bar`, serde default small enough that NA engines are
barely affected). Under boost, mechanical losses grow honestly. Pull/spool
bands re-verified; configs retuned if a band slips.

### P8 — cockpit combustion instruments (engine.rs, sim_thread.rs, cockpit.rs)

Sim side: a cycle sampler records per step into **512 cycle-angle bins**
(running averages, Ange's dyno-cluster pattern): chamber-1 pressure,
chamber-1 volume, instantaneous shaft torque. One struct, sampled inside
`step_gas`, snapshotted to the UI at the existing 4-chunk cadence.

Cockpit gains a combustion panel with four read-only instruments:

1. Cylinder pressure vs cycle angle (chamber 1).
2. PV diagram (linear axes first; log-log later if wanted).
3. Angle-resolved torque trace (replaces nothing — the EMA gauge stays).
4. Fuel/AFR cluster (Tier 3's gauge block).

No new physics; display only.

### P9 — dyno speed-hold (powertrain.rs, steady.rs, app)

`Rig::Dyno` splits into modes:

- `Brake(nm)` — today's behavior, default.
- `Hold { rpm, max_nm }` — PI controller servoing brake torque within
  `[0, max_nm]`, absorb-only (no motoring).

The PI controller is promoted from `examples/steady.rs`, which is refactored
to use the powertrain implementation (one controller, not two). App: HOLD
toggle + target-rpm drag control in the dyno panel.

## Tier 1 — limiter, advance curve, tests, clamp

### P1 — timed rev limiter (combustion.rs, config.rs)

`IgnitionConfig` gains `limiter_hold_s` (serde default **0.10 s**; Ange ships
0.5 s which reads as a slow bounce — ours starts snappier, tuned by ear).
Crossing `rev_limit` arms a hold timer in `Combustion` (which gains `dt` via
its step call); while it runs no sparks fire even after rpm falls back — the
dwell is the bounce-bark texture. Cut charges pop via afterburn; existing
rate/temperature caps bound loudness. Guards: `blip.rs` stationary-tone
detector plus a limiter-hold scenario.

### P2 — ignition advance curve (combustion.rs, config.rs)

Optional `timing_curve: Vec<(f64, f64)>` (rpm, deg BTDC) on `IgnitionConfig`;
linear interpolation, clamped ends; scalar `timing_deg_btdc` stays as the
fallback so no config breaks. `Combustion` computes the spark angle from
current rpm each step (target moves slowly at 48 kHz; crossing detection
unaffected). NA engines get modest 3-point curves cribbed from the reference
library's shapes (idle retard → mid-range advance), verified against
steady/pull bands.

### P3 — gas conservation tests (gas.rs tests)

Ported node-level verification:

- Adiabatic compression: change `geom` with piston-work bookkeeping
  (mirroring `set_crank`), assert W = ΔE to 1e-4 relative.
- Ideal-gas identity `p·V = m·R·T` across random states.
- Orifice exchange run to full equalization conserves mass and energy.
- Species/element conservation through transfer, react, afterburn (with
  Tier 3).

### P4 — pressure-equilibrium flow clamp (gas.rs)

In `exchange` only (0D↔0D orifice flow; pipes keep their momentum physics),
clamp per-step transferred mass at the closed-form equalizing value, derived
for our mass/enthalpy accounting (analog of Ange's
`pressureEquilibriumMaxFlow`):

```
dm_eq = (E_a·V_b − E_b·V_a) / (cp·T_a·(V_a + V_b))
```

The 0.25·mass guard stays as the outer bound. Kills single-step overshoot
through large valve areas into near-TDC chamber volumes. Verified by a
one-giant-step test (no overshoot past equalization) and by confirming
steady/blip spectra don't regress.

## Cross-cutting

- **Order:** T3 → T2 → T1, harness re-validation and config retuning inside
  each tier. Bands hold; configs move.
- **Ear gates:** after Tier 3 and at the end — steady/blip/pull WAVs rendered
  for Allen.
- **ADR:** one new ADR (species + injection). Everything else is incremental
  and rides existing ADRs.
- **Non-goals this phase:** boost enrichment / mixture control logic (the
  `afr` input merely enables it), vaporization cooling, variable gas
  properties (molar EOS), per-cylinder injection, dyno motoring, VTEC-style
  cam switching, `.mr` importer.
