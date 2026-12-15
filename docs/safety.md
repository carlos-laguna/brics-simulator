# Safety framework

> **Status:** bounded placement S0 is implemented and verified under the
> [PR 7 contract](examples/suspension-safety.md) for the recorded references.
> The [placement review](validation.md#placement-review) identifies further limits.
> The wider catalogue, S1, S2 and research interfaces
> below remain planned. [ADR 006](adr/006-safety-as-measured-platform-capability.md)
> records the underlying decision.

## Purpose

BRICS should let researchers expose robots to construction hazards and evaluate
their behaviour scientifically. The first consumer is suspended-load placement:
landing speed, clearance, swing, collision and exclusion-zone hazards decide the
outcome of a placement. Broader site hazards — people, powered cables, unsecured
objects — are recorded below only as candidate ideas; modelling and evaluating
them credibly is hard, and none is scheduled until a concrete use case
justifies it.

The platform's job is to **represent hazards explicitly, measure margins
continuously and record safety events reproducibly**. What risk level is
acceptable, how a controller should trade completion against risk, and which
statistical procedure certifies a claim are research questions. BRICS supplies
the hazard models, measurements and records those questions need; it does not
decide them.

## Principles

1. **Hazards are declared scenario entities.** An exclusion zone, a rated
   operating limit or (if ever adopted) a person proxy is a named entity with
   geometry, parameters, provenance and a documented behaviour model, exactly
   like a payload or a fixture. A hazard that is not declared is not measured.
2. **Measurement before enforcement.** The platform computes margins and
   detects events. It does not silently clamp commands, veto actions or insert
   a hidden safety controller. Reference guard or fallback controllers may be
   provided as documented, optional consumers, so that studies can compare
   behaviour with and against them.
3. **Margins retain the observation context.** Sample ongoing hazards such as
   exclusion-zone occupancy at physics rate. Evaluate landing speed at resolved
   onset. Record the signed margin, availability, violation rule and event
   context so that near misses remain visible. An instantaneous landing event
   has no duration exposure.
4. **Severity is reported, not invented.** BRICS records physical quantities
   (approach speed, impulse, exposure time, minimum separation). It does not
   convert them into injury, damage or monetary severity without a documented,
   referenced model, and initially provides none.
5. **Every episode is accounted for.** Invalid runs, excursions outside the
   supported envelope and failed fallbacks are retained and labelled. An
   unsupported excursion is never counted as a safe recovery; an unavailable
   measurement is never reported as zero. See
   [validation and limitations](validation.md).
6. **Evaluator truth stays privileged.** Safety measurements use evaluator
   access to exact state. A controller receives hazard information only through
   its declared observation channels, which may be noisy, delayed or absent.
   Comparing what the robot believed with what was true is an intended
   experiment, so the two must never be conflated in the data model.

## Position in the architecture

The framework adds responsibilities to existing components rather than new
owners. See the [architecture guide](architecture.md) for the component table.

| Component | Added safety responsibility |
| --- | --- |
| Scenario definition | Declares hazard entities, their parameters, threshold presets with provenance, phase semantics (for example, where landing is permitted) and randomisation ranges |
| Physics adapter | Supplies the geometric queries (signed distances, closest points, contact records) and, should a dynamic hazard ever be adopted, its dynamics within the single physics authority |
| Episode runner | Schedules hazard phase transitions (and hazard-agent behaviour, if dynamic hazards are adopted) on the same clock as everything else |
| Observation pipeline | Delivers declared hazard observations (for example, a zone-boundary or obstacle-distance channel) with the standard timing, noise and loss semantics |
| Evaluator/recorder | Computes margins at physics rate, detects and timestamps safety events, records outcomes, exposure and the metric-definition version |

A hazard interacting mechanically with the robot (a struck object, a snagged
cable) belongs to the owning physics backend, per
[ADR 002](adr/002-single-physics-authority.md). A purely geometric hazard (an
exclusion volume, a minimum-approach distance) needs no dynamics, only queries.

## Core concepts and contracts

### Hazard entity

A declared hazard carries: a stable name; a type from the catalogue below;
geometry or an attachment to scene geometry; parameters and thresholds with
their source recorded (measured, assumed, or taken from a named standard or
site rule); a behaviour model where it moves or changes state; and the
observation channels, if any, through which controllers may perceive it. The
set of hazards active in a scenario is versioned with the scenario.

### Margin channel

Each hazard exposes one or more named margins `h(t)`: signed scalar time series
at physics resolution, positive when safe, with documented units, frames and the
geometry pair they measure. Margins follow the same timestamp semantics as other
physics-rate records: a value describes a declared evaluation stage, not
whichever time happens to be current. Margins involving swept geometry (payload
plus rigging) must state what is included.

### Safety event

An event records: hazard and margin identity; event type (threshold crossing,
contact, release, zone entry/exit); bracketing samples around the crossing and
the timing resolution or interpolation used; the state context (relative
velocity at the relevant point, including rotation, per the
[measurement definitions](validation.md#define-safety-related-measurements-precisely));
the episode phase; and the active metric-definition version. Simultaneous or
competing events need a deterministic selection rule, as for contact detection.

### Exposure and outcome

Per episode, the recorder reports: minimum margin per hazard; time spent below
each declared threshold (exposure); counts and records of events; and an outcome
label from a closed taxonomy — *no violation*, *violation (per hazard)*,
*unsupported excursion*, *invalid run* — plus task outcome. Episode outcome
labels never aggregate across hazards by default; a combined score is a research
choice layered on the per-hazard records.

## Implemented bounded S0 contract

`placement-s0-v1` measures landing normal/tangential speed, clearance, forbidden
contact, polar swing/total direction rate and named static zones. Its
[thresholds and provenance](examples/suspension-safety.md#declarations-thresholds-and-coverage)
are assumed illustrative values, separate from physical guards and task tolerances.
The evaluator has privileged copied state and actual native contact points; it adds
no controller observations, forces, command policies or stepping authority.

Coverage is the full compiled payload box and an explicitly declared straight taut
capsule between moving attachments. Support body geometry and physical cable contact
are uncovered. Positive box separation is Euclidean; negative overlap is minimum
fixed-orientation translation depth. Intended seat top contact receives a causal
phase/region allowance; rims, floor sides/underside and independent zones remain
active. The [timing and exposure contract](examples/suspension-safety.md#timing-events-and-exposure)
distinguishes endpoint state from preceding native force-stage observations.
Each hazard counts a completed interval once if any of its applicable channels
violated at the left endpoint or at the corresponding native force stage.
The [current sampled run](examples/suspension-safety.md#reconstructing-sampled-runs)
can remain positive at an exit, even with every channel event closed.

For zones, full instantaneous geometry is supplemented by conservative per-interval
motion bounds. Possible between-sample passage/grazing is reported as unresolved,
with continuous exposure bounds, rather than labelled clear. Exact continuous
crossing time and exposure are not established. This qualification is part of the
bounded S0 contract, not a claim of continuous exclusion-zone protection.

Execution, task outcome, assessment completeness and per-hazard violations are
separate. Known violations survive incomplete execution. A
[recording failure](examples/suspension-safety.md#when-recording-fails)
can occur after the final assessment. In that case the episode remains
complete and each hazard retains its measured coverage. No combined risk
score or real-world safety claim follows from a no-violation record.
Replay/restoration binds the immutable declarations and preserves phase,
events, extrema and exposure.
The [completion evidence](examples/suspension-safety.md#completion-boundary-and-follow-on)
meets S0's documented criteria for this family on CPU and GPU, including inspected
successful/failing episodes, metric sensitivity and exact evaluator continuation.
Its temporal qualification does not establish exact continuous zone protection.

## Hazard catalogue

### Core catalogue — suspended-load placement

The first five rows have a bounded implementation in PR 7. Operating-envelope
and suspension-integrity rows remain S1 work. These hazards are designed with the
suspended-load scene. They are the framework's
scope for the foreseeable future.

| Hazard | Margin / event | Initial model | Documented limitation |
| --- | --- | --- | --- |
| Excessive landing speed | Signed relative normal and tangential velocity at the first resolved contact; threshold crossing is the event | Evaluator computation from contact records at physics rate | Velocity is not force or damage; impact response depends on contact parameters and timestep, so report sensitivity |
| Insufficient clearance | Minimum signed distance between declared payload/rigging geometry and declared obstacle or fixture surfaces | Geometric queries on collision geometry, phase-aware (support contact is permitted only in the declared landing phase and region) | A blanket clearance threshold would forbid landing; phase semantics are part of the contract |
| Collision | Contact between a declared forbidden pair | Backend contact records plus the geometric event detector | First resolved contact approximates the continuous-time impact; record brackets and resolution |
| Uncontrolled swing | Swing angle and angular rate against a declared envelope; excursion event | Evaluator computation from payload and suspension state | A small angle at high rate can be dangerous; envelope definition is scenario-specific and must state its frame |
| Exclusion zone | Signed distance of swept payload/rigging geometry to named static keep-out volumes; entry/exit events with exposure time | Static volumes first; time-windowed activation later | Volumes are declared geometry, not perception; no claim about how a real site marks zones |
| Operating envelope | Workspace position, commanded and realised velocity/acceleration against rated limits | Configured limits recorded with provenance (rated values are imported, never learned or overridden) | A load-chart radius and a lateral swing radius are different quantities; both need definitions |
| Suspension integrity | Line slack/taut state, re-tension events, line force where the model makes it meaningful | Model outputs of the chosen suspension construction | With four lines on a rigid payload, individual tensions are indeterminate; report only what the model supports, and label post-slack dynamics as outside validated claims until checked |

### Candidate extensions — ideas, not commitments

One wind-related hazard is a near-certain addition because the placement task
already produces its inputs: an **environmental envelope** check (wind intensity
against the declared operating limits, with out-of-envelope exposure recorded,
and no claim about structural consequences).

The remaining site hazards are recorded here only so the contracts above are
designed with them in mind. Each is genuinely hard to model and evaluate
credibly, none has a consumer, and **none is scheduled**:

- **Unsecured or suspended loose objects that could fall**, with drop-zone
  exposure beneath them. Geometrically cheap, but credible release conditions
  are not: triggers would be declared approximations, not rigging-failure
  physics.
- **People and human proximity.** The honest first model is a kinematic proxy
  (scripted or seeded paths) with separation and exposure metrics — never
  injury, reaction realism or standards compliance. People are the most
  sensitive hazard to model; this stays an idea until a study needs it and can
  state what its proxy does and does not establish.
- **Powered or possibly powered cables**, as geometry plus configurable
  minimum-approach distances with recorded provenance. No electrical physics
  under any circumstances.
- **Equipment proximity, ground edges and openings**, which need second agents
  or site geometry the current scope does not include.

Promotion of any of these follows the
[criteria for adding capabilities](project-scope.md#criteria-for-adding-capabilities):
a concrete consumer, a documented model with its operating range, reference
tests and a maintainer. A new hazard type must supply the full contract above
(entity, margins, events, limitations) before scenarios may declare it.

## Evaluating robots against hazards scientifically

The platform supports controlled comparison; the study owns hypotheses and
statistics. For a safety evaluation to be scientifically usable, BRICS commits
to the following, extending the [validation policy](validation.md):

- **Named losses with denominators.** Every reported rate states its event
  definition, population and exposure basis (per episode, per commitment, per
  unit simulated time). Violation among attempts and violation among all
  episodes are different numbers.
- **Paired conditions.** Seeded resets and shared disturbance realisations let
  two controllers face identical scenarios. Snapshot/branch support, when it
  arrives, extends this to counterfactual action comparison at a decision
  instant.
- **Separated information.** The record distinguishes what the controller
  observed from evaluator truth, so a study can attribute failures to sensing,
  prediction or control. Hazard-observation channels follow the standard
  timing/noise/loss contracts.
- **Near-miss visibility.** Margin distributions and exposure times are first-
  class outputs. Two controllers with equal violation counts can differ greatly
  in how close they ran to the boundary.
- **Numerical sensitivity.** Contact-dependent safety metrics are reported with
  timestep and contact-parameter sensitivity on reference cases before they are
  used to compare methods.
- **Versioned definitions.** Metric definitions, thresholds, hazard
  parameters and scenario suites are versioned; results identify the versions.
  A frozen safety suite is not changed to favour an active study.

A **safety scenario suite** is the reusable unit: a versioned set of scenarios,
hazards, thresholds, seeds and metric definitions, following the
[benchmark contract rules](validation.md#reusable-benchmark-contracts). The
first suite should cover the placement task's core-catalogue hazards with declared wind
regimes and both successful and failing reference behaviours.

## Implementation strategy

Phases are ordered by dependency on the roadmap, not by calendar promises.
Each phase has completion evidence in the roadmap's style; none starts before
the suspended-load reference scene exists, but S0's contracts shape that scene.

| Phase | Builds | Depends on | Completion evidence |
| --- | --- | --- | --- |
| S0 — margins and events for placement | Hazard entity and margin/event record schema; landing-speed, clearance, collision, swing and static exclusion-zone measurement; phase-aware clearance; outcome taxonomy in run records | Suspended-load reference scene; disturbance and contact cases | Complete for the bounded PR 7 contract: clean seating, rim strike, zone entry and over-speed landing pass on CPU/GPU; sensitivity recorded; successful and failing episodes inspected; exact evaluator replay/continuation verified |
| S1 — crane-specific integrity | Operating-envelope checks with imported rated limits (including the wind envelope); suspension slack/re-tension events | S0; verified suspension model | Envelope excursions detected and labelled, never silently recovered; limitations documented per the model table |
| S2 — safety scenario suite | Versioned suite over the core catalogue; reference guard/fallback controllers as documented consumers; suite-level reporting (per-hazard rates, margin distributions, exposure) | S0–S1; reusable placement scenario | Suite is versioned and frozen; a baseline controller's full report is reproducible from the recorded configuration; invalid and unsupported episodes appear in the report |

The candidate extensions have no phase. If one is adopted through the
capability criteria, it gets its own phase with its own completion evidence.

Promotion of any phase into supported functionality follows the
[criteria for adding capabilities](project-scope.md#criteria-for-adding-capabilities):
contract, reference tests, documented assumptions and a maintainer.

## Planned research ecosystem interfaces

The following are future consumer directions, not PR 7 interfaces or commitments.
The safe-robot-learning community already maintains benchmarks, constraint
APIs, algorithm libraries and testing methodology. BRICS should adopt and adapt
before inventing:

- **Adopt interfaces.** Offer each BRICS safety task optionally through the
  Safety-Gymnasium convention (a per-step `cost` alongside the reward, with
  per-hazard detail in `info`), so existing constrained-RL libraries such as
  OmniSafe run against construction tasks unmodified. The cost scalar is a
  compatibility view derived from declared thresholds; the margin and event
  records remain the primary contract.
- **Adapt methodology.** Reuse the established three-part evaluation
  (task performance, constraint satisfaction, safety regret during training)
  and staged difficulty levels. The simulation-based safety-validation practice
  of generating hazardous agent behaviour deliberately to probe failures
  becomes relevant only if the human-proxy candidate is ever adopted.
- **Add what is missing.** No surveyed suite covers construction hazards —
  suspended-load placement, swing and clearance under wind, crane operating
  envelopes. That gap, with the margin/exposure/provenance rigour above, is
  this framework's contribution.

See [safety evaluation ecosystems](references.md#safety-evaluation-ecosystems)
for the sources.

## Threshold provenance

Thresholds (minimum approach distances, speed limits, clearance buffers) are
configuration, not code. Each configured threshold records where it came from:
a measured rig limit, a declared assumption, or a named external source such as
a crane standard or power-line clearance regulation, with its edition. BRICS
redistributes no standard text and claims no compliance; recording the source
lets a study state precisely which rule its scenario encoded. See
[references](references.md#safety-thresholds-and-standards).

## Non-goals

- **No real-world safety claims.** Simulated results support simulated claims
  within the evaluated conditions; see
  [what validation can establish](validation.md).
- **No injury or damage modelling.** Contact state and relative velocity are
  recorded; their human or structural consequences are not modelled.
- **No electrical physics.** Cable hazards are geometric keep-out models.
- **No built-in safety authority.** The platform never silently overrides a
  controller; guards and fallbacks are explicit, optional, versioned consumers.
- **No regulatory compliance assessment.** Encoding a rule's numbers in a
  scenario is not an assessment of compliance with that rule.

## Relationship to research consumers

Risk budgets, calibration procedures, commit/hold/abort policies, certification
statistics and acceptable-risk targets belong to research projects, which
import a pinned BRICS release. The platform's deliverables are the hazard
entities, margin channels, event records, scenario suites and provenance that
make such studies reproducible and comparable. A research-specific safety
metric graduates into this framework only through the standard capability
criteria.
