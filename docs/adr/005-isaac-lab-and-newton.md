<a id="005-start-with-kit-less-isaac-lab-and-newton"></a>

# ADR 005 · Start with kit-less Isaac Lab and Newton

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

## What runs today

The [free-fall example](../examples/free-fall.md#verification-record) called
Newton’s semi-implicit Euler solver directly in the pinned Isaac Lab image on
2026-12-05. The packaging agreement on 2026-12-08 separated installing Newton
and Warp from choosing a device. Native CPU free fall followed on 2026-12-09.
Native GPU, pinned-container and development-image checks passed on 2026-12-10.

BRICS still calls Newton directly. The optional `newton` extra supplies Newton,
Warp, MuJoCo and MuJoCo Warp for native runs. The pinned Isaac Lab container
supplies its own engine packages. **Isaac Lab tasks and sensor integration
remain planned.** See [dependencies and devices](../architecture.md#dependencies-and-execution-devices).

[Suspension](../examples/pendulum.md) uses Newton’s MuJoCo solver with separate
CPU and GPU checks. See the guides for [checkpoint restoration](../examples/suspension-checkpoints.md),
[vertical actuation](../examples/suspension-actuation.md), [prescribed wind](../examples/suspension-wind.md),
[tray contact](../examples/suspension-contact.md) and
[placement measurements](../examples/suspension-safety.md). Each defines its
own operating limits and verification evidence.
