# BRICS

**Building Robotics Intelligence & Construction Simulator**

An open-source construction robotics simulation project, initially focused on
reusable simulation of suspended-load handling and placement.

BRICS was initiated by Carlos Laguna Sanchez during his MPhil research at the University
of Cambridge.

> **Status:** The headless Newton free-fall example passes its GPU reference tests
> in the kit-less Isaac Lab environment.

## Vision

BRICS aims to help researchers and developers build, test and evaluate robots
operating in construction environments.

The platform will build on existing simulation technologies and add
construction-specific assets, scenarios, physical models and evaluation tools.
The goal is to connect industry data with reproducible robotics experiments.

## First reference use case

The initial use case is suspended-load handling and placement under wind
disturbances and imperfect sensing. The group's physical rig and SwingRL task
provide initial requirements and candidate assets. BRICS aims to provide
reusable scenarios, observations and measurements for different controllers
and learning systems.

Planned perception workflows will connect simulated camera observations to
estimates of component and fixture pose, then use those estimates for placement
control. A bounded photorealistic scene will support this work, with camera and
perception checks alongside the mechanical reference cases.

Research projects can guide requirements and contribute reusable capabilities.
Their hypotheses, model architectures and study results are maintained
separately. BRICS does not depend on any individual thesis or trained model.

See [project scope](docs/project-scope.md) for the initial operating scope,
deferred capabilities and the boundary between platform and research work.

## Intended architecture

- **Kit-less Isaac Lab with Newton first:** develop a small, verified physics example
  before a complete suspended-load task.
- **Bounded backend independence:** keep experiment, command, observation and
  evaluation meanings separate from native engine objects. Preserve explicit
  backend-specific models and solver settings.
- **[One physics authority](docs/adr/002-single-physics-authority.md):**
  one backend owns the interacting world for each
  episode; one runner coordinates all requests to advance simulation time.
- **Task-specific sensors:** add full Isaac Sim for RTX LiDAR or ROS 2.
- **[Python application layer](docs/adr/004-python-application-layer.md):**
  use Python with native simulation libraries, adding
  lower-level components only for a demonstrated need.

The platform choice is recorded in [ADR 005](docs/adr/005-isaac-lab-and-newton.md).
Read the [architecture guide](docs/architecture.md),
[validation and limitations](docs/validation.md) and
[ADR register](docs/adr/README.md).

## Longer-term vision

- **Construction tasks:** Scenarios for component handling, assembly, lifting
  and earthmoving.
- **Domain-relevant physics:** Rigid-body interactions, wind loading and,
  progressively, deformable terrain and material behaviour.
- **Perception:** Photorealistic camera scenes, observation pipelines and
  interfaces for evaluating perception-driven construction tasks.
- **Industry data:** Import pipelines for BIM, point clouds and other construction
  assets, preserving relevant metadata and coordinate information.
- **Experimentation:** Configurable scenarios, recorded observations and actions,
  and task-specific evaluation metrics.
- **Extensibility:** Modular components that allow new tasks, assets and simulation
  integrations to be added.

These are longer-term development goals, not currently supported features or
commitments for the first platform milestone. In particular, excavation, broad
BIM/point-cloud ingestion, arbitrary crane mechanisms and multiple interacting
physics engines are outside the immediate scope.

## Development principles

- Build small, complete examples before expanding the platform.
- Reuse established simulation tools where appropriate.
- Keep construction-domain logic separate from simulator-specific implementation.
- Document physical assumptions and validate behaviour against suitable
  reference cases.
- Record configuration, dependency and asset versions to support reproducible
  experiments.
- Keep installation, testing and contribution workflows straightforward.

## Getting started

Use Python 3.12 and uv for package and documentation work.

```bash
uv sync --locked --python 3.12 --group dev --group docs
uv run --no-sync python -c "import brics; print(brics.__file__)"
uv run --no-sync ruff check .
uv run --no-sync ruff format --check .
uv run --no-sync pytest
uv run --no-sync mkdocs build --strict
```

With the project virtual environment activated, you can also run `pytest` directly.
The default run checks input validation and skips tests marked `gpu`, printing how
to run them. GitHub Actions uses this host workflow. The container command below
runs the physics checks on your GPU.

For the same package import check in Docker, run
`docker compose run --build --rm brics-dev`.

### Run the free-fall check on an NVIDIA GPU

On a Linux workstation, install a compatible NVIDIA driver, Docker Engine with
Compose, and the NVIDIA Container Toolkit configured for Docker. Check the host with
`nvidia-smi`, then check GPU access from a container:

```bash
docker run --rm --gpus all ubuntu:24.04 nvidia-smi -L
```

Once both commands list your GPU, run this from the BRICS checkout:

```bash
./scripts/test-gpu -v
```

The first run pulls the pinned kit-less Isaac Lab image directly from NVIDIA.
Docker mounts your source and tests read-only. Save edits on the host and rerun the
command. The writable `outputs/` directory persists after the container exits.
The GPU check uses the image's Python and pytest. Once the GPU driver and container
toolkit are configured, Docker supplies the Python environment for this workflow.

Expect eight passing GPU cases. Six combine the `10ms` and `5ms` step sizes with
initial velocities of zero, +2 and -2 m/s. Each checks every recorded sample against
the expected numerical trajectory. The other two check a run with zero steps and
failure when solver arithmetic produces non-finite output.
The launcher forwards pytest arguments, so use `./scripts/test-gpu -k 10ms` to run
the three coarser cases.

This workflow runs the example from the mounted checkout. The
[free-fall reference guide](docs/examples/free-fall.md) explains the Python API,
assumptions, tolerances and verified environment. The example lives in
`brics.examples.free_fall` and uses Newton directly within the Isaac Lab image.

Inside the Isaac Compose service, you can run `python -m pytest` directly, or
`python -m pytest -m gpu` to select GPU tests. Compose sets `BRICS_RUN_GPU_TESTS=1`
to enable them and disables pytest's cache for the read-only checkout. Missing
simulation dependencies, unavailable GPUs and failed assertions cause test failures.

For a native installation with the simulator dependencies and GPU already configured,
use `BRICS_RUN_GPU_TESTS=1 python -m pytest -m gpu`. The variable enables execution
of GPU tests in the current environment.

For host setup, see the [NVIDIA Container Toolkit guide](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
For image contents and terms, see [NVIDIA's container setup](https://docs.nvidia.com/isaaclab/3.0/isaac-lab/installation)
and the [Isaac Sim licence FAQ](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/common/license-faq.html).

## Documentation and next steps

- [Documentation overview](docs/index.md)
- [Project scope](docs/project-scope.md)
- [Architecture](docs/architecture.md)
- [Validation and limitations](docs/validation.md)
- [Platform roadmap](docs/roadmap.md)
- [Architecture decision records](docs/adr/README.md)
- [References](docs/references.md)

The next packaging milestone is a tested native installation and an installed CLI
for the free-fall example, with trajectory and run records. The agreed packaging
direction is one optional `newton` extra containing Newton and Warp; this extra is
not yet implemented. CPU/GPU selection is a separate runtime choice; support must
be verified for each scenario and solver. The recorded simulation checks currently
cover `cuda:0`; CPU execution remains to be verified. See the
[dependency and device policy](docs/architecture.md#dependencies-and-execution-devices).

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for branch conventions, pull requests,
testing guidance and architecture decision records.

The project is at an early stage, and its interfaces may change substantially.

Before starting a substantial change, open an issue describing the problem,
proposed approach and expected behaviour.

## Licence

Original BRICS code and documentation use [Apache License 2.0](LICENSE)
(`Apache-2.0`). Third-party software and assets retain their respective licences.
Users install Isaac software separately. See the
[distribution guidance](docs/adr/platform-decision-brief.md#who-pays-in-practice).
BRICS's licence does not grant rights to that third-party material.
The documentation site's [licence bundle](docs/assets/licenses.txt) accompanies
its generated assets.
