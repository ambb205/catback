# Mechanics are kinematic (virtual work), not a rigid-body constraint solver

Every real engine layout (inline, V, boxer, W, radial, Wankel) is a single degree-of-freedom mechanism: all part positions are pure functions of crank angle. We therefore model mechanics kinematically — chamber volume as a closed-form function of crank angle per layout — and compute gas torque by virtual work (`torque = Σ pressure × dV/dθ`), integrating one rotational DOF. The reference project (AngeTheGreat's Engine Sim) uses a full rigid-body constraint solver instead; we deliberately deviate.

The mechanical side is exposed as a `Mechanism` abstraction (crank angle in → chamber volumes and drawing geometry out), so a dynamics-based implementation could replace it later without touching the rest of the sim.

## Consequences

- New engine layouts are new geometry modules, not new physics.
- Audio and gauges are unaffected — cylinder-pressure→crank-torque is identical in both formulations.
- Genuinely out of reach without swapping the Mechanism: emergent mechanical failure (thrown rods), free-piston engines, rod/crank flexibility. Accepted.

## Considered Options

- **Rigid-body constraint solver** (Ange's approach): emergent mechanical dynamics, but ~a month of solver engineering before first sound, a per-step cost tax at ~10 kHz+ sim rates, and no audible benefit. Rejected after explicit discussion.
