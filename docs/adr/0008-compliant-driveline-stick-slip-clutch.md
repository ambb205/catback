# The driveline is compliant; the clutch is true stick-slip

The Clutch is a dry-friction element with real stick-slip states — open, slipping at capacity, or locked — so stalling on a dumped clutch, slipping a launch, and money-shift over-revs all *emerge* rather than being scripted (the drivetrain analog of ADR-0001's physics-derived audio). The Driveline is not rigid: a lumped torsional spring-damper (clutch-hub springs + halfshaft wind-up) sits between a small gearbox-input inertia and the car's reflected inertia. Because of that compliance, locking the clutch only merges the crank with the small input inertia — a numerically benign transition — while drive torque always flows through the spring, so launch bucking and shift shunt emerge physically.

## Considered Options

- **Rigid driveline**: clutch lock welds the crank to the full reflected vehicle inertia in one step; all realism and all numerical risk concentrate in the switching logic. Rejected.
- **Slip-only clutch (no true lock)** and **scripted shift events**: simpler, but stalls/slips/money-shifts get faked or lost — they are the point of the phase. Rejected.

## Consequences

- One stiffness/damping pair to tune; the driveline resonance it creates (tens of Hz) is real behavior (shunt/bucking), not an artifact — tune it, don't remove it.
- Tires are rigid in v1: wheel speed ≡ car speed × ratio, so no wheelspin/burnouts — a clutch dump resolves as a lurch and/or stall. A slip tire can be inserted later without changing this architecture.
