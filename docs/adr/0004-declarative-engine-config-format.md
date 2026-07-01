# Engines are defined in our own declarative config format, not Piranha scripts

Engine definitions (geometry, banks/cylinders, firing order, cams, intake/exhaust) are declarative data files in our own format, edited by hand and hot-reloaded by the running app. We do not implement compatibility with Piranha (`.mr`), the scripting language of AngeTheGreat's Engine Sim, despite its large community library of engine definitions.

## Considered Options

- **Piranha/`.mr` compatibility**: instant access to hundreds of community engines, but means reimplementing a scripting language interpreter before the simulator exists, and our simulation parameters won't map 1:1 anyway. Rejected for v1; a best-effort one-way `.mr` importer remains possible later without changing this decision.
