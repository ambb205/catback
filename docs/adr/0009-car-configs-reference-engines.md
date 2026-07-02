# Cars are separate configs that reference engines

A car is defined in its own declarative Car Config (mass, gear ratios, final drive, wheel radius, Road Loads) that references the Engine Config powering it by path. Engine Configs stay pure engine descriptions. The builder fantasy is engine-swapping — drop the V8 into the S54's car — so composition is by reference, never by embedding. The app loads either an engine (Dyno Rig) or a car (Car Rig).

## Considered Options

- **Drivetrain block inside the engine RON**: one file, simpler loading, but welds car identity to engine identity and muddies what an Engine Config is. Rejected.
