# Architecture decision records

ADRs record the reasons and trade-offs behind significant technical choices.
The [architecture guide](../architecture.md) describes the resulting design;
the [project scope](../project-scope.md) defines the problem it should serve.

## Register

The platform review concluded on 2026-11-19. The implementation review on 2026-12-05
confirmed the physics ownership and Python decisions already followed by the code.

| Record | Decision | Status |
|---|---|---|
| [001](001-mujoco-and-bounded-backend-portability.md) | Start with native MuJoCo | Rejected |
| [002](002-single-physics-authority.md) | Give one backend ownership of physics and one runner ownership of stepping | Accepted |
| [003](003-optional-rendering-and-middleware.md) | Use Unreal for rendering and sensors | Rejected |
| [004](004-python-application-layer.md) | Use Python for the application layer | Accepted |
| [005](005-isaac-lab-and-newton.md) | Start with kit-less Isaac Lab and Newton | Accepted |
| [006](006-safety-as-measured-platform-capability.md) | Represent safety as declared hazards and evaluator-owned measurement | Accepted |

[Read the platform decision brief](platform-decision-brief.md).

## Lifecycle

Use the [short template](template.md), with one specific choice per title and a few
paragraphs explaining its reason and consequences. Use the next unused three-digit
identifier; keep existing identifiers and file paths when clarifying their wording.

New records are **Proposed** until agreed, then **Accepted**, **Rejected** or
**Deferred**. Use ISO dates (`YYYY-MM-DD`) for status changes. When confirming an
existing implementation choice, record the review date and link its evidence.
Acceptance records agreement; implemented capabilities need their own code and checks.

Use **Superseded** when replacing a previously accepted decision, linking both
records. Rejected proposals remain historical records. Explain which choice was
rejected and which principles still apply. Clarifications can shorten wording while
preserving the original choice and outcome; a substantive reversal needs a new ADR.

Keep detailed contracts in the architecture guide, setup commands in the README
and contribution guide, and verification evidence beside the example. Link them
from ADRs instead of copying them.
