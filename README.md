# Catback

A real-time internal-combustion engine simulator in Rust with physics-derived audio —
the sound is synthesized from the simulated exhaust flow itself, so configuration
changes (cams, compression, exhaust) are *audible*. Inspired by AngeTheGreat's Engine Sim.

See `CONTEXT.md` for the project glossary and `docs/adr/` for the architectural decisions.

## Run

```
cargo run -p catback-app                            # Thumper 500 single
cargo run -p catback-app -- engines/s54.ron         # BMW S54 inline-6
cargo run -p catback-app -- engines/v8_crossplane.ron
```

Controls: `W` / `↑` throttle · `S` starter (hold) · `I` ignition toggle · dyno load via slider.

Start the engine like a real one: turn ignition on (`I`), hold the starter (`S`)
until it catches, then drive it with `W`.

## Engine configs

Engines are declarative RON files in `engines/`. The app watches the directory and
hot-reloads on save — edit values while the engine is running and hear the change.

## Headless bring-up

```
cargo run -p catback-sim --example bringup -- engines/s54.ron
```

Cranks, starts and revs any engine without a window, prints an RPM/MAP/torque trace
plus compute headroom, and writes the exhaust audio to `<engine>.wav`.

## Workspace

- `crates/catback-sim` — mechanism (kinematic, virtual-work torque), 0D gas network,
  valvetrain, combustion. Fixed 48 kHz step rate.
- `crates/catback-audio` — cpal output, lock-free ring buffer, resampler.
- `crates/catback-app` — egui cockpit, sim thread, hot reload.
