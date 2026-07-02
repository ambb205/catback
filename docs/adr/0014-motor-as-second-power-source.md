# A Motor is a second Power Source behind the Powertrain seam

ADR-0007 already reduced the Engine to "evaluate shaft torque at the (θ, ω)
you are given" under one rotational integrator. An electric Motor is another
answerer of that same question, so EV support introduces a `PowerSource`
enum (Engine | Motor) at the Powertrain seam — the same pattern `Rig` uses
for Dyno vs Car. The Driveline and Dyno arms drive the source generically;
the audio source becomes typed (tailpipe flow for engines, MotorVoice state
for motors). EV cars reuse the existing Driveline with a single reduction
ratio and a permanently locked clutch, so driveline compliance (ADR-0008)
— the launch shudder, the lift-off shunt — comes free.

## Considered Options

- **Parallel ElectricPowertrain**: a separate powertrain type leaves ICE
  code untouched but duplicates the rig, driveline, and benchmark machinery
  — two copies to keep in sync forever. Rejected.
- **Motor as degenerate Engine config**: least new plumbing, but it pollutes
  the gas-network domain model (chamberless engines, fake firing orders) and
  every engine assumption grows a special case. Rejected.

## Consequences

- `Driveline::step` and the Dyno arm change signature from `&mut Engine` to
  the PowerSource; call sites, `carry_from`, views, and gauges adapt.
- The tailpipe stops being *the* universal audio signal; the audio source is
  per-PowerSource (see ADR-0015).
- Car Configs gain `motor:` as the alternative to `engine:` (exactly one);
  existing car files parse unchanged (ADR-0009 holds).
- The cockpit selects its gauge cluster by PowerSource.
