<a id="003-use-unreal-for-rendering-and-sensors"></a>

# ADR 003 · Use Unreal for rendering and sensors

**Status:** Rejected on 2026-11-19 in favour of [ADR 005](005-isaac-lab-and-newton.md).

## Original proposal

Use Unreal Engine 5 as the planned optional renderer and sensor producer, connected
to the physics backend through timestamped poses and visual state. Retain direct
Python execution and add ROS 2 only when needed.

## Why it was rejected

The [platform review](platform-decision-brief.md) favoured Isaac Lab's route from
physics to sensors and training. The Unreal route would add a separate runtime
integration, coordinate conversions, image synchronisation and maintenance before
a task had demonstrated the need for Unreal's scenery.

The rejection concerns Unreal as the planned rendering route. Optional rendering
and middleware, headless execution and explicit sensor timing remain design
principles. Unreal may be reconsidered for a task that needs its capabilities.

## Consequences

Develop headless reference cases first. Add sensors through the selected Isaac
environment and full Isaac Sim where required by a task. Any integration must follow
the physics ownership rule in [ADR 002](002-single-physics-authority.md) and the
[timing and observation contract](../architecture.md#time-commands-and-observations).
The original GPU workflow left CPU-only operation open. Today the
[headless references](../architecture.md#dependencies-and-execution-devices)
also run on CPU. Future sensors need their own hardware checks.
