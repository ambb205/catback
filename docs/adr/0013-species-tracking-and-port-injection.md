# 13. Species tracking and port injection

Date: 2026-07-02

## Status

Accepted. Refines the composition model of ADR-0003.

## Context

Composition was one scalar: the mass of premixed "fresh" charge, created by
fiat at the ambient boundary. That cannot express air-fuel ratio as an
operating variable, O2-limited burning, or residual-gas dilution measured
against oxygen — all of which matter for forced induction (boost enrichment,
lean/rich behavior) and honest exhaust chemistry. The reference simulator
(engine-sim) tracks fuel/inert/O2 molar fractions with stoichiometric
react(); its model is the direct inspiration.

## Decision

Volumes track two species masses — unburned fuel and O2 — with inert
(N2 + combustion products) as the implicit remainder, so species sum to
total mass by construction. A single react() primitive owns all burning
(chamber and exhaust afterburn): fuel consumption requires O2 at the
stoichiometric ratio derived from the config AFR; heat release is per kg of
fuel (LHV × efficiency). Fuel enters the network as a metered mass flow at
the throttle → plenum boundary, proportional to the air that flowed,
targeting the engine's live `afr` input. Injection is unconditional — the
no-DFCO invariant of ADR-0010 holds by construction. Ignition refuses
equivalence ratios outside ~[0.5, 1.9]; cycle variability scales the fuel
actually burned, so weak cycles leave real unburned fuel for the exhaust.

Gas *properties* remain fixed air constants (R = 287, γ = 1.4): composition
drives chemistry only, never the equation of state. No vaporization cooling.

## Consequences

- AFR is now an input: boost enrichment and lean cruise become config/logic
  changes, not model changes.
- Afterburn is O2- and fuel-limited; partial burns feed burble honestly.
- The turbo compresses pure air; fuel joins downstream (port injection).
- Molar effects (mole-count growth pushing pressure, composition-dependent
  gas constants) are deliberately not modeled.
