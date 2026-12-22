<a id="002-give-one-backend-ownership-of-physics-and-one-runner-ownership-of-stepping"></a>

# ADR 002 · Give one backend ownership of physics and one runner ownership of stepping

**Status:** Accepted on 2026-12-05, confirming the approach used by the
[free-fall example](../examples/free-fall.md).

## Context

Suspension, payload motion and contact interact. Splitting them between independently
stepped engines would require a validated coupling method. Rendering and middleware
must also follow a common simulation timeline.

## Decision

One backend owns all mechanically interacting bodies and contacts in each world.
One runner requests fixed-duration physics steps and coordinates control, observation
and rendering schedules. Controllers and force models supply inputs; renderer and
ROS callbacks never step physics. Independent worlds may have their own runners.

## Consequences

This gives clear ownership of state and time. Switching engines during contact or
coupling engines within one world would require a new decision and validation.
Fixed stepping alone does not guarantee physical accuracy or identical results
across machines.

The current free-fall function owns one Newton model and its stepping loop. A general
episode runner and sensor scheduling remain planned. Their timing and reset rules
belong in the [architecture](../architecture.md#time-commands-and-observations).
