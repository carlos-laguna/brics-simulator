# Platform roadmap

The [reference examples](index.md#read-in-this-order) are building blocks for a
future suspended-load placement task under wind and imperfect sensing.
Start with a controller that uses ground-truth state, then
compare it with one that uses camera estimates. The sequence below is provisional.
Each stage depends on evidence from the preceding work.

## Verified references

- [Free fall](examples/free-fall.md), [suspended motion](examples/pendulum.md)
  and [checkpoint restoration](examples/suspension-checkpoints.md) establish the
  bounded CPU and GPU references.
- [Vertical actuation](examples/suspension-actuation.md),
  [prescribed wind](examples/suspension-wind.md) and
  [fixture contact](examples/suspension-contact.md) cover a taut load and a
  frictionless tray. Seating shares the load with the suspension.
- [Placement safety measurements](examples/suspension-safety.md) cover
  landing speed, clearance, forbidden contact, swing and static zones.
  Replay and restoration preserve evaluator history.
  Zone exposure includes bounds for unresolved crossings.
- The [offline reader](examples/suspension-safety.md#inspect-one-completed-recording-offline)
  checks a completed `brics safety` recording without running the engine.
  The [placement review](validation.md#placement-review) documents the
  corrections and the limits that still apply.

## Checkout experiments

The [solver comparison](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/suspension_solver/PROTOCOL.md)
informed the pendulum. The [hook, sling and block](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/hook_load/README.md)
are a separate **static** design. The OpenUSD articulation list omitted
the hook. Newton on CPU stopped at the fixed support before returning a
model. The [block suspension](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md)
runs a separate free box with a centred eye on CPU. Compare fixed releases
with [a moving support](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#move-the-support)
on two driven slides. A third run [adds a receiver](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#measure-seat-transfer)
and measures how the two bands and the line carry the load. A shorter
return stroke makes the casting [strike the right guide](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#measure-a-guide-strike)
during a shallow descent. The line limit stays fixed.
A [measured view](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#locate-the-loads)
shows both contacts and the clear control from recorded CPU steps.
These experiments are excluded from the package.

## Near-term milestones

Before simulating the imported design, compare its bodies, joint connections,
limits and attachment frames with the source. For a controller, trace a
delayed observation through the decision, applied command and resulting
motion. The [platform choice](adr/005-isaac-lab-and-newton.md) leaves
Isaac Lab task integration and sensing as future work.

| Planned stage | Evidence needed to proceed |
| --- | --- |
| Reusable placement task | Repeatable reset, timed observations and actions, and the same physical and safety results as the reference for identical inputs. |
| One articulated rig | Check dimensions, joint motion and attachment frames against independent references. Verify driven travel and hoisting within the supported range. |
| Rendered scene and cameras | Align the rig, component and fixture with collision geometry. Check photorealistic images against known projections and timestamps. Verify that rendering preserves dynamics. |
| State-based placement | Verify fixture interaction and define what counts as seating or release. Run a reference controller under varied wind, offsets and delays. Inspect successes and failures. |
| Camera-driven placement | Measure pose errors and missing estimates under changes in lighting and occlusion. Check that the controller only receives its declared observations. |
| Comparative evaluation | Compare controllers under matched conditions. Reproduce task, contact, sensing and per-hazard results, including unsuccessful and incomplete runs. |

Review the integrated scene before relying on its measurements. Recheck the
geometry and motion bounds behind each safety channel for the selected rig.
Before comparing controllers, audit observation access, timing and how failures
enter the results. The [validation guide](validation.md) sets out the reference
checks and the additional evidence needed for real-rig accuracy claims.

## Engineering information

Plan for a robot to consult [issued task information](architecture.md#engineering-information-for-a-task)
alongside its observations. Once a reference task works, try a note, a drawing
and a survey result for one fixture. Test whether the robot uses the right
revision and requests clarification when information conflicts. Compare a
curated BIM extract with the drawing before considering wider import support.

## Sim-to-real evaluation

Plan for [timed observations](architecture.md#time-commands-and-observations)
and reproducible domain randomisation in the placement interface. Keep a fixed
reference case. Record what varied, the values actually used and what the
controller could observe.

Once a working scene and synchronised rig data are available, compare commands,
motion and perception errors on matched trials. Calibrate the model first. Use
measured uncertainty to guide variation and report deliberate stress tests
separately. Consider learned corrections only if they improve predictions on
independent real trials over simpler baselines.

## Minimum modular structure

Keep one [owner of dynamics](architecture.md#one-owner-of-dynamics). Controllers
submit commands, the renderer follows the physical state and the evaluator records
outcomes. Introduce shared interfaces when working examples show what they need
in common.

## Packaging and deployment foundations

Preserve the [headless and installed checks](distribution.md). Record asset sources,
licences and conversions. Keep original models, visual detail and collision geometry
distinct. Document any optional renderer or user-supplied assets so the base
references remain reproducible without them.

## Deferred decisions

[Later safety phases](safety.md#implementation-strategy), a reusable benchmark,
the [interpretability bridge](interpretability.md), additional backends, ROS 2 and
RTX LiDAR remain separate proposals. Revisit each when a concrete use case meets
the [criteria for adding capabilities](project-scope.md#criteria-for-adding-capabilities).
