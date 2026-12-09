# 001: Start with native MuJoCo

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
Native MuJoCo remains a possible CPU option or independent comparison; Newton's
MJWarp solver is a separate integration within the selected stack.

## Consequences

The initially verified simulation environment needed an NVIDIA GPU. Newton CPU
execution for the free-fall example now has its own native installation and
[reference checks](../examples/free-fall.md#verification-record). This does not add
a MuJoCo backend. Additional backends must declare their approximations; shared
inputs do not guarantee equivalent dynamics.
