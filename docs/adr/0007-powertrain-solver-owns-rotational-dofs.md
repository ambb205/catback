# The Powertrain solver owns every rotational DOF; Engine becomes a torque source

The driving phase ends the crank's reign as the only rotational state: a stick-slip clutch couples it to a gearbox input shaft and a car's reflected inertia. We move integration of *all* rotational states — including the crank — out of `Engine` into a Powertrain solver. `Engine::step` shrinks to "advance the gas network and evaluate gas/friction/starter torque at the (θ, ω) it is given". Every Rig runs the same path: on the Dyno the solver integrates one DOF (crank against the Dyno Brake), in a Car it integrates the full chain. The clutch's lock/unlock switching therefore never spans a module boundary, and there is exactly one integrator to trust.

## Considered Options

- **Load port on Engine**: Engine keeps integrating its own ω; the driveline supplies a per-step load torque (plus extra inertia when locked), the way `dyno_nm` already enters. Minimal surgery, but clutch lock becomes either a reflected-inertia hack or a constraint spanning two modules, and two integrators whose disagreement is a standing bug class. Rejected after explicit discussion.

## Consequences

- `Engine::step`'s contract changes; `carry_from`, `view`, `gauges`, and the examples that drive `step` directly all adapt.
- The Dyno Brake stops being a special case inside Engine and becomes just the simplest Rig the solver can host.
