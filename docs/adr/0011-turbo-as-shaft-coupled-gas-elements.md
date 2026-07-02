# A Turbo is gas-network elements coupled by a shaft state

The turbo phase cashes the check ADR-0003 wrote: forced induction arrives as
new node types, not a rewrite. A Turbo is a Turbine flow element (collector →
turbine outlet, extracting parcel enthalpy) and a Compressor flow element
(ambient → Charge Volume, consuming power) coupled by one new rotational
state, the Turbo Shaft: `I·dω/dt = τ_turbine − τ_compressor − τ_friction`.
The compressor's capability is a small *analytic* map (pressure ratio rises
with ω², droops with flow) — parameterized knobs, not digitized turbo data.
Wastegate and Blow-Off Valve are proportional orifices in the style of the
IAC valve. Turbos attach per Exhaust Bank, so twin-turbo V8s compose from
the same part. Lag, boost torque (via fresh-mass density — no multiplier
anywhere), and compressor Surge (flow reversal against the Charge Volume,
the flutter limit cycle) are emergent; a prescribed surge oscillation is the
sanctioned fallback if the emergent one is numerically unstable.

## Considered Options

- **Map-based turbomachinery**: digitized real compressor/turbine maps with
  efficiency islands. More accurate at the extremes, but the data is
  inherently badge-specific, the entry/tuning burden is large, and nothing
  audible differs at archetype level. Rejected.
- **Parametric boost**: a lag filter on throttle×rpm scaling torque, sounds
  triggered by a state machine. Cheapest, but the turbine's muffling of the
  exhaust can't emerge, the gas network shaped for this goes unused, and
  every sound becomes a scripted trigger. Betrays ADR-0001. Rejected.

## Consequences

- Engine wiring becomes conditional on the config: NA engines build today's
  exact network (zero new elements, zero regression surface).
- `Engine` gains shaft state in `carry_from`, `view`, and `gauges`; the
  cockpit gains boost and shaft-rpm readouts.
- The compressor–charge coupling may need sub-stepping (stiffness), same
  remedy as the pipes.
