<a id="001-start-with-native-mujoco"></a>

# ADR 001 · Start with native MuJoCo

**Status:** Rejected on 2026-11-19 in favour of [ADR 005](005-isaac-lab-and-newton.md).

## Original proposal

Use native MuJoCo as the first physics backend for suspended-load experiments.
It offered a small Python setup and CPU access. Keep experiment inputs and results
independent of engine objects, with other backends added only for demonstrated needs.

## Why it was rejected

The [platform review](platform-decision-brief.md) favoured Isaac Lab with Newton as
the starting environment for physics, later sensors and parallel training. This
replaced the plan to start with native MuJoCo and later integrate Unreal.

The rejection concerns the initial backend choice. Bounded backend independence
remains part of the [architecture](../architecture.md#bounded-backend-independence).
A separate MuJoCo backend remains an option for independent comparison.

## Consequences

The original GPU workflow now has a [native CPU alternative](../examples/free-fall.md#verification-record).
For [suspension](../examples/pendulum.md#solver-and-compliance), Newton already
uses MuJoCo C on CPU and MuJoCo Warp on GPU. Newton owns the simulation in
both cases. Any additional backend must declare its approximations. Shared
inputs alone cannot establish equivalent dynamics.
