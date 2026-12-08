# Platform roadmap

> **Status:** proposed implementation sequence. These milestones are not delivery
> promises, and planned capabilities should not be described as implemented.

## Near-term milestones

| Milestone | Deliverable | Completion evidence |
|---|---|---|
| Development environment | Importable package and kit-less Isaac Lab GPU setup | Package import and Newton GPU stepping verified |
| Free-fall reference example | Small Python API and installed CLI | Input checks, two time steps, non-zero initial velocities and zero steps verified. Native installation and installed CLI pending. |
| Suspended-load reference scene | Documented payload, suspension and commands | Equilibrium and swing reference cases; explicit units and frames |
| Construction asset and camera reference scene | One inspected rig or crane asset, component and receiving fixture, with photorealistic camera observations | Asset dimensions and transforms checked; known camera projections and image/state timing verified; rendering preserves reference dynamics within stated tolerances |
| Reference perception pipeline | An example estimator consuming camera observations through a documented interface | Errors measured against separate ground truth across declared poses, lighting and occlusion cases; failed estimates recorded |
| Disturbance and contact cases | Prescribed wind, landing and fixture interaction | Correct forces/moments, contact records and numerical sensitivity studies |
| Reusable placement scenario | Configurable placement task with observation and metric contracts | Documented assumptions, reset behaviour and successful/unsuccessful reference cases |
| Perception-driven placement | A controller using image-derived estimates in the verified placement scenario | Successful and unsuccessful runs under declared sensing variations; comparison with an explicitly identified ground-truth reference controller; observation access checked |
| Optional integrations | Isaac Sim RTX LiDAR or ROS 2 bridge | Demonstrated need and verified timing, transforms and reset behaviour |

The next implementation milestone remains the free-fall packaging work: verify a
clean native Python 3.12 installation, declare the Newton extra, add a thin
`brics free-fall` CLI, save a CSV trajectory and parameter/version record, and
verify installed-wheel execution natively on GPU and in the pinned container.
Document both setup paths and useful failures for invalid inputs and missing
dependencies. CPU execution is a separate verification task.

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
image digest, with package versions recorded in the free-fall reference. Implement
the agreed optional `newton` extra for Newton and Warp in the next packaging milestone.
Keep dependency installation separate from runtime CPU/GPU selection, following the
[dependency and device policy](architecture.md#dependencies-and-execution-devices).
The extra remains unimplemented, and CPU execution remains unverified. Update the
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
capability declarations and validation. Reassess dependencies when a supported
case exposes a documented limitation. Keep architectural decisions in the
[ADR register](adr/README.md).

Learning exercises and individual study milestones can use this sequence, but
their schedules, methods and results are maintained outside the platform roadmap.
