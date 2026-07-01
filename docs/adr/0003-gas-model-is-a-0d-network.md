# The gas model is a network of 0D volumes connected by flow elements

Air/fuel/exhaust are modeled as a graph: lumped-parameter (0D) volumes (intake manifold, cylinders, exhaust runners, collector, atmosphere) connected by flow elements (throttle, intake/exhaust valves, pipes/restrictions). Each volume holds pressure/temperature/mixture state; flow elements compute mass flow from the pressure differential and an effective flow area.

v1 ships naturally aspirated only, but forced induction is an explicit near-term requirement — the network shape exists so a supercharger or turbo is added as new node types (compressor, turbine, wastegate + a turbo shaft state), not a rewrite of the gas path.

## Consequences

- Exhaust pressure/flow at the network's tailpipe node is the audio source signal (see ADR-0001).
- Fixed-pipeline shortcuts (throttle→cylinder→out) are off the table even where they'd be simpler, because they'd block forced induction.
