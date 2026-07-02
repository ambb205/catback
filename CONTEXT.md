# Catback

A real-time internal-combustion engine simulator in Rust. Engines are declarative configs, simulated as gas dynamics at audio rates so the sound is physically derived, and presented through a cockpit-style instrumentation UI.

## Language

**Engine Config**:
A declarative data file fully describing one engine — mechanism geometry, firing order, cams, and gas network layout.
_Avoid_: script, preset

**Mechanism**:
The single degree-of-freedom geometric model of an engine's moving parts; maps crank angle to Chamber volumes and drawing geometry.
_Avoid_: physics engine, constraint solver

**Chamber**:
A variable-volume gas space whose pressure does work on the crank — the space above a piston, or a Wankel rotor face.
_Avoid_: cylinder (as the general term; a cylinder is one kind of chamber)

**Gas Network**:
The graph of Volumes connected by Flow Elements through which intake air, fuel, and exhaust move. Its tailpipe node is the audio source signal.

**Volume**:
A lumped (0D) gas region with pressure/temperature/mixture state — intake manifold, chamber, exhaust runner, collector, atmosphere.

**Flow Element**:
A connection between two Volumes that computes mass flow from pressure differential and effective flow area — throttle, valve, pipe, restriction.

**Pipe**:
A 1D duct in the Gas Network: a chain of small Volumes joined by faces that carry gas inertia, so pressure waves propagate and reflect. Pipe acoustics (and backpressure) live here.
_Avoid_: duct, tube

**Primary**:
The per-cylinder exhaust Pipe from a chamber's exhaust valve (closed end) to its Exhaust Bank's collector.
_Avoid_: header tube

**Runner**:
The per-cylinder intake Pipe from the plenum to the intake valve (closed end).
_Avoid_: intake tract

**Muffler**:
An expansion-chamber Volume plus exit tailpipe Pipe at the end of an Exhaust Bank. Reflects pulse energy by area mismatch. Its `absorption` config is reserved for a future non-reflective packing model; it must not be simulated as extra tailpipe flow resistance.
_Avoid_: silencer

**Exhaust Bank**:
A group of Chambers whose exhaust valves feed one shared collector Volume and tailpipe. The firing spacing *within* a bank shapes the exhaust character (uneven spacing is the crossplane-V8 rumble).
_Avoid_: header, manifold (as the general term)

**Dyno Brake**:
The adjustable crank load that lets the engine hold steady-state RPM under throttle.
_Avoid_: dynamometer (we model the load, not a measurement device)

**Cockpit**:
The instrumentation UI — gauges, oscilloscopes, animated engine cross-section, and controls.
_Avoid_: dashboard, HUD

**Correct Character**:
The audio fidelity bar: layout, firing order, and gas geometry produce the right *kind* of sound, and config changes are audible. Explicitly not "indistinguishable from a recording."

**Showcase Engine**:
An engine config that defines v1 acceptance — the BMW S54 inline-6 and a crossplane V8 must both exhibit Correct Character.
