# Platform roadmap

> **Status:** proposed implementation sequence. These milestones are not delivery
> promises, and planned capabilities should not be described as implemented.

## Near-term milestones

| Milestone | Deliverable | Completion evidence |
|---|---|---|
| Development environment | Importable package and kit-less Isaac Lab GPU setup | Package import and Newton GPU stepping verified |
| Free-fall reference example | Small Python API, installed CLI, CSV/JSON records and the `brics determinism` probe | Complete: native and pinned-container checks pass on CPU and GPU, the development image builds and runs, and the probe is exact in every verified environment |
| Suspended-load reference scene | Documented payload, suspension and commands | Complete for the bounded reference: equilibrium, swing, commands, explicit units/frames and same-environment replay/restoration (see [validation](validation.md#determinism-and-state-restoration)) |
| Construction asset and camera reference scene | One inspected rig or crane asset, component and receiving fixture, with photorealistic camera observations | Asset dimensions and transforms checked; known camera projections and image/state timing verified; rendering preserves reference dynamics within stated tolerances |
| Reference perception pipeline | An example estimator consuming camera observations through a documented interface | Errors measured against separate ground truth across declared poses, lighting and occlusion cases; failed estimates recorded |
| Disturbance and contact cases | Prescribed wind, landing and fixture interaction | Complete for prescribed COM wind and the bounded frictionless tray: independent forces/moments, contact records and numerical sensitivity studies |
| Reusable placement scenario | Configurable placement task with observation and metric contracts | Documented assumptions, reset behaviour and successful/unsuccessful reference cases |
| Safety margins and events | Hazard entities with margin channels and event records for the placement task ([safety framework](safety.md), phase S0) | Complete for bounded PR 7: CPU/GPU core references, contact-metric sensitivity, inspected failures and exact evaluator continuation; conservative zone temporal bounds remain explicit |
| Perception-driven placement | A controller using image-derived estimates in the verified placement scenario | Successful and unsuccessful runs under declared sensing variations; comparison with an explicitly identified ground-truth reference controller; observation access checked |
| Optional integrations | Isaac Sim RTX LiDAR or ROS 2 bridge | Demonstrated need and verified timing, transforms and reset behaviour |

The free-fall packaging implementation includes the Newton extra, a thin
`brics free-fall` CLI, CSV trajectories, versioned JSON run records, useful
failure messages and a `brics determinism` replay/restore probe. Native and
pinned-container checks pass on CPU and GPU, and the development image builds
and runs; evidence covers this scenario and solver only. The
[verification record](examples/free-fall.md#verification-record) has the
details and the README gives the commands.

The [taut pendulum reference](examples/pendulum.md) now covers the fixed-anchor
part of the suspended-load row, including equilibrium, native tension, swing and
timestep refinement on CPU and GPU. A deliberately bounded 0.2 s
slack/unloading/re-tension family now has force, impulse and sensitivity references.
A solver-specific in-memory replay/restore probe now covers this bounded scene,
including transitions and divergent destinations. The separate
[jointed velocity servo](examples/suspension-actuation.md) adds bounded commands,
limits and commanded replay/restoration. [Prescribed COM wind loading](examples/suspension-wind.md)
adds constant-load and deterministic-gust force, moment, impulse, sensitivity and
same-device disturbed continuation references. This completes only the bounded
prescribed-load portion of the disturbance/contact row. The
[PR 6 receiving-tray slice](examples/suspension-contact.md) adds one explicit box
proxy, bounded load-sharing seating and rim response, force/moment/impulse records,
sensitivity checks and continuation through contact. Assess each milestone against
its own completion criteria:

- Suspended-load reference: its documented completion criteria are met by the bounded
  fixed-anchor, servo, wind and contact equilibrium, swing, command and continuation evidence;
  they do not generalise to arbitrary loads, rig mechanisms or slack actuated contact.
- Disturbance/contact: its force/moment, record and sensitivity criteria are met
  for the prescribed-load and one frictionless tray family. Calibrated impact and
  general fixture interaction remain outside this completed bounded reference.
- Construction asset/camera: procedural collision boxes are not an inspected crane
  asset or camera reference; this milestone remains open.
- Perception: no estimator or image observations are added; this milestone remains open.
- Reusable placement: deterministic reference profiles and task outcomes are useful
  prerequisites, not the full configurable placement/observation contract; remains open.
- Safety S0: [PR 7](examples/suspension-safety.md) completes the bounded declaration,
  margin/event, landing/clearance/collision/swing/zone and exposure contract. Its
  final verification ledger establishes core references, sensitivity, inspected
  failure records and exact evaluator continuation on CPU/GPU. Conservative possible
  zone crossings remain explicit; exact continuous occupancy/exposure is not claimed. This does
  not complete S1, S2 or a reusable safety benchmark.
- Perception-driven placement and optional integrations remain open.

The first application guides priorities. New users and evidence can change
their order. After packaging, camera and estimator investigations can accompany
the mechanical reference cases. Perception-driven placement depends on both
verified mechanics and a checked observation pipeline. These stages do not
require a general asset importer or a complete construction site.

## Minimum modular structure

Start with a few well-separated functions or modules. Preserve boundaries
between scenario/configuration, backend-specific operations, observations and
measurements, and command-line or integration code. Configuration and results
should not expose native engine handles to callers.

Do not create an empty package for every box in the architecture diagram.
Extract a shared backend interface when working examples establish its
requirements. A plugin registry, universal scene language, service framework
and second engine are not prerequisites for the first supported examples.

## Packaging and deployment foundations

Keep the contributor environment small. The current GPU environment is pinned by its
image digest, with package versions recorded in the free-fall reference. The
optional `newton` extra pins Newton, Warp, MuJoCo and MuJoCo Warp to that baseline.
Keep dependency installation separate from runtime CPU/GPU selection, following the
[dependency and device policy](architecture.md#dependencies-and-execution-devices).
Native CPU and GPU checks exercise all supported reference scenes. Update the
project metadata, lockfile, Docker, CI and setup documentation together when
dependencies change. Keep development and documentation tools in their respective
groups, and keep top-level package imports lightweight.

Verify an installed wheel outside the repository checkout, as well as native
and container execution. Use a headless CLI with explicit configuration and
reliable failure exits before adding services or orchestration infrastructure.

The Docker image is a development environment, not an accuracy or cross-hardware
reproducibility guarantee. Record the tested image digest, code/assets and
resolved dependencies for reference runs. Add GPU integration jobs only when
there is an implemented integration with a defined check.

## Deferred decisions

Future backends, asset formats and integrations need concrete requirements,
capability declarations and validation. The later
[safety framework phases](safety.md#implementation-strategy) (the versioned
safety suite and any adopted candidate hazards) and the
[interpretability bridge](interpretability.md)
remain proposals until the placement scenario and its first consumers exist. Reassess dependencies when a supported
case exposes a documented limitation. Keep architectural decisions in the
[ADR register](adr/README.md).

Learning exercises and individual study milestones can use this sequence, but
their schedules, methods and results are maintained outside the platform roadmap.
