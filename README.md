# Catback

A real-time internal-combustion engine simulator in Rust with physics-derived audio —
the sound is synthesized from the simulated exhaust flow itself, so configuration
changes (cams, compression, exhaust) are *audible*. Inspired by AngeTheGreat's Engine Sim.

See `CONTEXT.md` for the project glossary and `docs/adr/` for the architectural decisions.

## Run

```
cargo run -p catback-app                            # Thumper 500 single, on the dyno
cargo run -p catback-app -- engines/s54.ron         # BMW S54 inline-6, on the dyno
cargo run -p catback-app -- engines/v8_crossplane.ron
cargo run -p catback-app -- cars/e46_m3.ron         # S54 mounted in the E46 M3 — drive it
```

Controls: `W` / `↑` throttle · `S` starter (hold) · `I` ignition toggle · dyno load via slider.

Start the engine like a real one: turn ignition on (`I`), hold the starter (`S`)
until it catches, then drive it with `W`.

## Driving

Load a car config and the engine mounts in a Car rig: stick-slip clutch, six-speed,
compliant driveline, longitudinal car (see ADR-0007/0008/0009). Extra controls:
`C` clutch (hold) · `Space` brake (hold) · `X`/`Z` shift up/down · `1`-`6` direct gear ·
`N` neutral · `R` reset to the start line · `G` swap between Car and Dyno rigs.

Four assists (all toggleable in the cockpit) make the keyboard livable: auto-clutch
launch, stall guard, auto-clutch shift, and downshift auto-blip. They only operate the
same pedal inputs a human would — turn them all off for the full manual experience,
money shifts included.

## Engine and car configs

Engines are declarative RON files in `engines/`; cars in `cars/` reference an engine
by path. The app watches both directories and hot-reloads on save — edit values while
the engine is running and hear the change.

## Headless bring-up

```
cargo run -p catback-sim --example bringup -- engines/s54.ron
```

Cranks, starts and revs any engine without a window, prints an RPM/MAP/torque trace
plus compute headroom, and writes the exhaust audio to `<engine>.wav`.

```
cargo run --release -p catback-sim --example pull -- cars/e46_m3.ron
```

The drive acceptance harness: launches the Showcase Car through a full-throttle pull
(0-60 / 0-100 / quarter mile vs published figures, per-shift rpm drops, `pull.wav`),
then checks the braked clutch dump stalls and the money shift over-revs.

## Workspace

- `crates/catback-sim` — mechanism (kinematic, virtual-work torque), 0D gas network,
  valvetrain, combustion. Fixed 48 kHz step rate.
- `crates/catback-audio` — cpal output, lock-free ring buffer, resampler.
- `crates/catback-app` — egui cockpit, sim thread, hot reload.
