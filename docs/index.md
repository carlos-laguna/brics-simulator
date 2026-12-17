# BRICS documentation

BRICS means **Building Robotics Intelligence & Construction Simulator**.
It is an open-source construction robotics project, currently focused on
simulation of suspended-load handling and placement.

> **Implementation status:** BRICS packages headless Newton free-fall and fixed-anchor
> suspension APIs and CLIs, including taut release and bounded slack/unloading/re-tension.
> It provides CSV/JSON records and scene-specific replay/restore probes. Suspension
> checkpoints preserve bounded same-device continuation in memory. A separate
> [jointed servo](examples/suspension-actuation.md) adds bounded actuation and commanded
> continuation. [Bounded wind loading](examples/suspension-wind.md) adds a prescribed
> horizontal COM load, one deterministic gust and disturbed continuation. A
> [bounded receiving tray](examples/suspension-contact.md) adds load-sharing seating,
> rim response and contact continuation. [Bounded safety S0](examples/suspension-safety.md)
> measures hazards in that scene and preserves assessment history on restoration.
> Persistent and portable checkpoints remain outside the verified scope.

The [roadmap](roadmap.md) extends the mechanical reference cases towards
photorealistic camera scenes, reference perception pipelines and perception-driven
placement. These capabilities remain planned.

## Read in this order

| Page | Question it answers |
|---|---|
| [Project scope](project-scope.md) | What does the platform serve first, and how can its scope grow? |
| [Architecture](architecture.md) | Who owns physics, time, observations and integration boundaries? |
| [Validation and limitations](validation.md) | What evidence supports a result, and what can the simulator not establish? |
| [Safety framework](safety.md) | Which hazards can BRICS measure and which remain proposals? |
| [Interpretability bridge](interpretability.md) | How could model internals be recorded and shown with the scene? (exploratory) |
| [Reference commands](commands.md) | Which scene accepts an option and what does the exit status mean? |
| [Free-fall reference example](examples/free-fall.md) | What does the first working example do and how is it verified? |
| [Pendulum reference](examples/pendulum.md) | How are taut motion, bounded transitions, native tension and compliance verified? |
| [Suspension checkpoints](examples/suspension-checkpoints.md) | What native state and timing are preserved, and what remains unverified? |
| [Suspension actuation](examples/suspension-actuation.md) | What does the bounded velocity servo establish? |
| [Suspension wind](examples/suspension-wind.md) | How do prescribed loads reach dynamics and survive disturbed continuation? |
| [Receiving-fixture contact](examples/suspension-contact.md) | How are bounded seating, rim response, native contact records and continuation verified? |
| [Placement safety S0](examples/suspension-safety.md) | What do landing, clearance, forbidden contact, swing and zone measurements establish? |
| [Distribution](distribution.md) | What do the artifacts contain, and which installation and tooling checks apply? |
| [Platform roadmap](roadmap.md) | What should we build next, and what must wait? |
| [Architecture decisions](adr/README.md) | Which choices have been made and which are still open? |
| [References](references.md) | Which external documents and research informed this plan? |

The repository README owns installation instructions. CONTRIBUTING.md owns the
contribution workflow. This documentation describes the platform scope and technical
design without duplicating their setup commands.

## How to interpret these pages

- **Implemented** requires code and relevant checks. Documentation alone is not
  evidence that a capability exists.
- **Planned** describes the current intended implementation, subject to review.
- **Proposed** is the status of a decision awaiting the team's agreement.
- **Accepted** records an agreed technical direction, even if some implementation
  work is still planned.
- **Rejected** records a proposal that was not selected. Check the stated reason;
  related principles may still apply.
- **Superseded** records a formerly accepted decision replaced by another ADR.
- **Deferred** means deliberately outside the immediate implementation scope.

Accepting an ADR records agreement with a direction; it does not change the
implementation status of that direction. Update status statements when the
corresponding implementation is merged and verified.
