# Interpretability bridge

> **Status:** exploratory proposal. Nothing on this page is implemented or
> scheduled. It records a design direction for connecting model-internal
> signals — beliefs, predictions, activations — to the simulated scene, so the
> idea is reviewable before any build decision. The
> [safety framework](safety.md) is independent of it, but the two share the
> evaluator's truth records.

## The idea

A controller or world model running against BRICS maintains internal state:
estimated payload pose, predicted trajectories, uncertainty over contact
events, and — for learned components — activations and features that
mechanistic interpretability tools can extract. Today those internals are
invisible to the experiment record. The proposal is a platform-level
**introspection bus**: a declared, timestamped side channel through which a
consumer publishes named internal quantities during an episode, which BRICS
records aligned with physics state and can overlay on the scene in replay or
live view.

The scientific value comes from alignment, not visualisation alone. Because the
evaluator holds exact truth, any published belief channel can be scored
automatically against reality at matched timestamps; because episodes are
seeded, internal signals can be compared across repeated, controlled
conditions. That turns interpretability
questions into controlled simulation experiments:

- Does this activation track true swing phase, or the delayed observation of
  it?
- Which features become active in the seconds before a rim strike that the
  controller failed to avoid?
- How well calibrated is a published belief or risk estimate against the
  evaluator's ground truth, episode after episode?

## Architecture sketch

The bus follows the existing component boundaries
([architecture](architecture.md)); it adds no new physics or timing authority.

| Element | Owner | Responsibility |
| --- | --- | --- |
| Probe manifest | Consumer (research code) | Declares each published channel: name, dtype/shape, units or "unitless activation", frame if spatial, model identity/version, and the hook that produces it |
| Introspection bus | BRICS | Receives channel samples tagged with episode, tick and capture time; validates against the manifest; never blocks or steps physics |
| Trace record | BRICS | Stores samples with the run record, aligned to the same clock as commands, observations and events |
| Alignment and scoring | BRICS evaluator | Joins traces with evaluator truth and safety events at matched times; computes declared comparisons (error, calibration, lead/lag against events) |
| Overlay renderer | BRICS (optional viewer) | Draws declared spatial channels in the scene — belief poses, predicted trajectories, uncertainty regions, risk fields — and non-spatial channels as synchronised timelines |
| Model hooks | Consumer | Framework-specific extraction (forward hooks, feature dictionaries, probes); BRICS depends on the manifest and samples, never on the ML framework |

Three boundaries keep the experiment honest:

1. **Write-only for the consumer.** Introspection channels are outputs. A
   policy must not read the bus, and nothing on the bus flows back into
   observations. The bus can never become a covert channel for privileged
   state.
2. **Observation access is unchanged.** Publishing internals does not grant
   the model extra inputs, and overlay rendering of evaluator truth is for
   humans and analysis, never delivered to the policy.
3. **No timing authority.** The bus is sampled at declared boundaries of the
   runner's existing schedule. A slow probe may drop samples (recorded as
   dropped); it must not stall physics. Live viewing is best-effort; the
   recorded trace is the scientific artefact.

## Further phases

Capabilities beyond the recording, scoring and viewing phases below are under
internal consideration and are deliberately not specified here. They will be
documented when their design is mature and their prerequisites exist.

## What each side owns

Consistent with the [platform/application boundary](architecture.md#platform-and-application-boundary):
BRICS owns the manifest schema, transport, recording, time alignment, truth
scoring and overlay rendering. Research code owns hooks, feature extraction,
probing methods and all interpretation. The bus is
useful well below mechanistic interpretability — a classical estimator
publishing its state estimate and covariance already benefits from automatic
truth scoring — which gives the capability a maintainable core independent of
any ML framework.

## Phasing

| Phase | Builds | Prerequisite | Evidence it works |
| --- | --- | --- | --- |
| I0 — trace contract and recording | Probe manifest, bus, trace storage in run records | Episode runner and run records | A reference consumer (naive estimator) publishes belief channels; traces align with truth within one tick; dropped samples recorded |
| I1 — replay overlay | Offline viewer overlaying spatial channels and event-synchronised timelines on recorded episodes | I0, a basic scene viewer | A recorded failure episode can be inspected with belief, prediction and margin overlays in one timeline |
| I2 — truth scoring | Declared automatic comparisons: estimate error, prediction error at matched horizons, event lead/lag, calibration summaries | I0, safety event records | Scores reproduce hand-computed references on test traces |
| I3 — live view | Streaming overlay during execution, read-only and loss-tolerant | I1 | Live session demonstrably changes neither trajectories nor records versus headless |

## Risks and honesty

- **Overhead:** publishing large activation tensors at control rate may be
  expensive; the manifest should encourage summaries and make full-tensor
  capture an explicit replay-time choice.
- **Interpretation risk:** an overlay makes a belief legible, not correct, and
  a correlated feature is not a mechanism. Truth scoring (I2) quantifies
  accuracy; it does not establish that the model uses what it represents.
- **Scope risk:** the bus must not grow into a general telemetry platform;
  each phase needs a concrete consumer, per the
  [capability criteria](project-scope.md#criteria-for-adding-capabilities).

## Candidate tooling

Time-aligned multimodal logging with a replay viewer is established
engineering: [rerun](https://rerun.io) records typed components on entity paths
over a timeline, with Python bindings and existing simulator-introspection use.
Evaluate it as the recording and viewing substrate for I0–I1 before building
anything bespoke; BRICS's own contribution would then be the probe manifest,
the truth-alignment layer and the scoring, which is where the scientific value
sits.
