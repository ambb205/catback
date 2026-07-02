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

**Turbo**:
A forced-induction unit in the Gas Network: a Turbine and a Compressor coupled by a Turbo Shaft, attached to one Exhaust Bank. Configured per bank, so twins compose on a V8.
_Avoid_: turbocharger (in code/config), snail

**Turbo Shaft**:
The rotational state (speed + inertia) coupling a Turbo's Turbine to its Compressor. Turbo lag is this inertia integrating turbine-minus-compressor torque.

**Turbine**:
The exhaust-side Flow Element of a Turbo: a restrictive orifice between an Exhaust Bank's collector and its pipe that extracts enthalpy from passing gas and feeds the Turbo Shaft. Its pulse-energy extraction is the muffled turbo exhaust note.

**Compressor**:
The intake-side Flow Element of a Turbo: pumps ambient air into the Charge Volume, capability set by Turbo Shaft speed through an analytic map (no digitized turbo data), consuming shaft power.

**Charge Volume**:
The Volume between Compressor and throttle — intercooler plus piping. Boost lives here; the Blow-Off Valve protects it.

**Boost**:
Gauge pressure above atmospheric on the intake side. The cockpit boost gauge reads the plenum, like a real one: vacuum at idle, Boost under load.

**Wastegate**:
A bypass Flow Element around the Turbine whose opening is servoed to hold the configured boost target.

**Blow-Off Valve**:
A spring-loaded Flow Element venting the Charge Volume when the throttle closes against Boost — to atmosphere (Vented, the psshh), back to the compressor inlet (Recirc, quiet), or absent (None, which invites Surge).
_Avoid_: dump valve

**Surge**:
Flow reversal through the Compressor when charge pressure exceeds what it can sustain at current shaft speed. The resulting limit-cycle oscillation is turbo flutter (chu-chu-chu).

**Power Source**:
The torque-producing unit a Rig loads — an Engine or a Motor. Exactly one per session; the Powertrain solver drives either through the same seam (ADR-0014).
_Avoid_: power unit, prime mover

**Motor**:
The electric Power Source: a torque envelope (constant torque to base speed, constant power beyond) commanded by the accelerator through a brief inverter lag. No gas network; its sound is the EV Voice.
_Avoid_: engine (for electric machines), e-machine

**Battery**:
A Motor's energy store, modeled as discharge/regen power caps plus a state of charge that integrates energy. Not a range or thermal model; at 100% it clamps Regen.

**Regen**:
Braking by running the Motor as a generator — charges the Battery within its own torque/power caps and tapers to zero near rest so the car settles.
_Avoid_: engine braking (that's the ICE analogue)

**One-Pedal**:
The accelerator mapping for a Motor: released pedal commands full Regen, a low-travel zero point crosses to drive torque, full travel commands full drive. The brake pedal adds friction brakes only.
_Avoid_: creep mode

**EV Voice**:
The synthesized sound of a Motor — gear-mesh, magnetic, and inverter partials whose every frequency and gain is keyed to simulated speed and torque (ADR-0015). Replaces the tailpipe as the audio source when a Motor is loaded.
_Avoid_: fake engine noise, sample playback

**Dyno Brake**:
The adjustable crank load that lets the engine hold steady-state RPM under throttle.
_Avoid_: dynamometer (we model the load, not a measurement device)

**Rig**:
What the crank is loaded by in a session: the Dyno Brake for measurement, or a Car for driving. Exactly one Rig is active at a time.
_Avoid_: mode, test bench

**Powertrain**:
The engine plus everything it spins — Clutch, Gearbox, Driveline, and the Car's reflected mass — treated as one rotational system.
_Avoid_: drivetrain

**Clutch**:
The dry-friction coupling between the crank and the Gearbox input. It can be open, slipping, or locked; its torque capacity scales with pedal position.

**Gearbox**:
The ratio-selecting element of the Driveline; exactly one gear (or neutral) is engaged at a time.
_Avoid_: transmission, tranny

**Driveline**:
The mechanical path from the Clutch disc to the wheels: Gearbox, final drive, and their lumped torsional compliance.
_Avoid_: drivetrain, transmission (as the general term)

**Car Config**:
A declarative data file fully describing one car — mass, gear ratios, final drive, wheel radius, Road Loads — and referencing the Engine Config that powers it. Cars and engines compose by reference, never by embedding.
_Avoid_: vehicle preset

**Road Load**:
The speed-dependent force resisting a moving Car: aerodynamic drag plus rolling resistance.

**Assist**:
A driver aid that operates the driver's own controls — pedals, shifter — the way a human foot or hand would. Assists never act on the Powertrain directly.
_Avoid_: driving mode, arcade mode

**Cockpit**:
The instrumentation UI — gauges, instrument plots, the 3D hero engine view (mechanism + exhaust + turbo; `[V]` falls back to the 2D cross-section), and controls.
_Avoid_: dashboard, HUD

**Correct Character**:
The audio fidelity bar: layout, firing order, and gas geometry produce the right *kind* of sound, and config changes are audible. Explicitly not "indistinguishable from a recording."

**Showcase Engine**:
An engine config that defines v1 acceptance — the BMW S54 inline-6 and a crossplane V8 must both exhibit Correct Character.

**Showcase Car**:
The Car Config that defines driving acceptance — a BMW E46 M3 around the S54, judged by a benchmark pull (0–100, quarter mile, per-shift rpm drops against published figures) plus ear.

**Control Engine**:
An engine config whose job is diagnostic contrast, not acceptance: an archetype so ordinary that a layperson's ear knows exactly what it should sound like (the commuter inline-4). If it sounds wrong the way a Showcase Engine does, the fault is systemic; if it sounds normal, the fault is in the showcase config. It must stay boring — muffled-realistic, mild — because tuning it to sound interesting destroys its diagnostic value.
_Avoid_: test engine, demo engine

**Control Car**:
The Car Config around a Control Engine — an ordinary commuter car. Its benchmark pull asserts loose archetype ballparks, not published figures.
_Avoid_: mule

**Reference Recording**:
A pinned real-world audio clip that serves as the ear-truth when judging a config's sound. "Sounds right" means "matches the Reference Recording's kind of sound," which keeps ear-acceptance testable regardless of the listener's car expertise.
