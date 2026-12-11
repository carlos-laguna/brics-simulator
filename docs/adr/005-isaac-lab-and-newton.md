# 005: Start with kit-less Isaac Lab and Newton

**Status:** Accepted on 2026-11-19.

## Context

BRICS needs a manageable path from small physics checks to suspended-load tasks,
sensors and parallel training. The [platform decision brief](platform-decision-brief.md)
records the alternatives, hardware constraints and distribution considerations.

## Decision

Use kit-less Isaac Lab with Newton as the initial simulation environment. Start
with headless reference cases, then introduce the Isaac Lab task layer. Add sensors
when a task needs them, using full Isaac Sim for capabilities such as RTX LiDAR or
its ROS 2 bridge.

This selects a shared environment for those later capabilities in place of the
[native MuJoCo first](001-mujoco-and-bounded-backend-portability.md) and
[Unreal rendering](003-optional-rendering-and-middleware.md) proposals. Preserve
plain application inputs and results, and obtain NVIDIA software separately.

## Consequences

The original verified simulation workflow used an NVIDIA GPU. Pin tested dependencies
and document each task's requirements. Every new solver, contact model or sensor
needs its own reference checks. Other engines remain options for specific
unsupported needs.

Packaging clarification agreed on 2026-12-08: provide Newton and Warp through one
optional `newton` extra, with CPU/GPU selection handled separately at runtime.
The extra was implemented on 2026-12-09, with native CPU checks for the free-fall
example; on 2026-12-10 the native GPU, pinned-container and development-image
checks also passed (see the example guide's verification record). This preserves
the selected physics environment; see the
[dependency and device policy](../architecture.md#dependencies-and-execution-devices).

At the 2026-12-05 verification, the [free-fall example](../examples/free-fall.md)
called Newton's semi-implicit Euler solver directly inside the Isaac Lab image.
The task layer, MJWarp suspension model and sensor integrations were then future
work. Keep exact runtime versions and test results in the example guide.

PR 1 adds the [fixed-anchor taut pendulum](../examples/pendulum.md), using Newton's
MuJoCo solver with separate CPU (MuJoCo C) and GPU (MuJoCo Warp) references. Its
optional dependencies are pinned to the tested 3.12.0 baseline. This implements
a bounded suspension reference within the existing decision. Checkpoint restoration
was outside PR 1; task-layer and sensor integrations remain later work. PR 2 adds a bounded
0.2 s slack/unloading/re-tension family within the same solver decision; it does
not extend support to general rope impacts or moving anchors.

PR 3 adds [bounded suspension checkpoints](../examples/suspension-checkpoints.md)
within the same pinned solver decision. CPU and GPU state transfers remain distinct;
this is no new promise of backend or checkpoint portability. Actuation, wind and
restore-through-contact retain their own validation gates.

PR 4 adds a [bounded jointed velocity servo](../examples/suspension-actuation.md)
within this decision. Its native actuator, finite support mass, Euler integration
and non-zero commanded checkpoints have separate CPU/GPU references. The existing
fixed-anchor paths and pins remain unchanged. PR 4 alone establishes no wind or
contact capability.

PR 5 adds [bounded prescribed payload-COM wind loading](../examples/suspension-wind.md)
through Newton's body-force transfer on the same pinned CPU/GPU paths. One constant
baseline and deterministic gust have force/application-point, momentum, sensitivity
and disturbed continuation references. This remains a prescribed-load approximation;
contact restoration, safety S0, persistence and portability retain separate gates.


PR 6 adds a [bounded box/tray contact family](../examples/suspension-contact.md)
within the same pins and single-physics-authority decision. Native primitive box
collision and a separately verified contact-family convergence tolerance provide
partial load-sharing seating, rim response and same-environment continuation.
This is no general assembly, calibrated-impact, portability or safety S0 claim.
