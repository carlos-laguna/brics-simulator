# BRICS

**Building Robotics Intelligence & Construction Simulator**

An open-source construction robotics simulation project, initially focused on
reusable simulation of suspended-load handling and placement.

BRICS was initiated by Carlos Laguna Sanchez during his MPhil research at the University
of Cambridge.

> **Status:** Free fall and the fixed-anchor suspension reference have installed CLIs,
> CSV/JSON records and CPU/GPU physical references. Free fall also has a verified
> replay/restore determinism probe. Suspension supports taut release, a bounded
> 0.2 s slack/unloading/re-tension family and same-device in-memory checkpoints.
> A separate bounded jointed velocity servo adds command/effort records and
> same-device commanded continuation; see the
> [actuation guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-actuation.md).
> The [wind guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-wind.md)
> adds bounded prescribed payload-COM loads, one deterministic gust and disturbed
> continuation. The [contact guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-contact.md)
> adds one bounded receiving tray, load-sharing seating, rim strikes and contact
> continuation. The [safety S0 guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-safety.md)
> adds bounded hazard measurement and evaluator continuation. Reusable placement
> remains later work.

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

See [project scope](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/project-scope.md) for the initial operating scope,
deferred capabilities and the boundary between platform and research work.

## Intended architecture

- **Kit-less Isaac Lab with Newton first:** develop a small, verified physics example
  before a complete suspended-load task.
- **Bounded backend independence:** keep experiment, command, observation and
  evaluation meanings separate from native engine objects. Preserve explicit
  backend-specific models and solver settings.
- **[One physics authority](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/adr/002-single-physics-authority.md):**
  one backend owns the interacting world for each
  episode; one runner coordinates all requests to advance simulation time.
- **Task-specific sensors:** add full Isaac Sim for RTX LiDAR or ROS 2.
- **[Python application layer](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/adr/004-python-application-layer.md):**
  use Python with native simulation libraries, adding
  lower-level components only for a demonstrated need.

The platform choice is recorded in [ADR 005](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/adr/005-isaac-lab-and-newton.md).
Read the [architecture guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/architecture.md),
[validation and limitations](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/validation.md) and
[ADR register](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/adr/README.md).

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
uv run --no-sync mypy
uv run --no-sync pytest
uv run --no-sync mkdocs build --strict
```

With the project virtual environment activated, you can also run `pytest` directly.
The default run checks application behaviour and skips physics tests marked `cpu`
or `gpu`, printing how to enable them. Installed-wheel checks are separate.
GitHub Actions checks the host suite, a clean base wheel installation and CPU
physics through an installed wheel. GPU checks require a GPU workstation.

For the installed CLI help check in Docker, run
`docker compose run --build --rm brics-dev`.

### Native installation and the reference CLIs

From the checkout, install the optional engine and development tools:

```bash
uv sync --locked --python 3.12 --extra newton --group dev
uv run --no-sync brics free-fall --device cpu --output-dir outputs/free-fall-cpu
```

Use `--device cuda:0` on a configured NVIDIA workstation. The default device is
`cuda:0`; a missing GPU causes an error rather than switching to CPU. CPU and GPU
support are verified separately for free fall and the fixed-anchor suspension. Both
devices use the same `newton` extra; it installs Newton 1.6.1, Warp 1.17.0,
MuJoCo 3.12.0 and MuJoCo Warp 3.12.0. The latter two supply the suspension solver.

Run the pendulum with the same installation, selecting `cuda:0` explicitly for GPU:

```bash
uv run --no-sync brics pendulum --device cpu --output-dir outputs/pendulum-cpu
```

Its default is a 1 kg payload, nominal 1 m line, 0.05 rad release from rest and
3000 steps of 0.002 s. The [pendulum guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/pendulum.md) defines the
preload, compliance, accepted parameter ranges, native tension and its evaluation
time. For the bounded transition family, choose initial extension/radial speed,
0.25–0.5 ms steps and at most 0.2 s, for example:

```bash
uv run --no-sync brics pendulum --device cpu --initial-extension-m -0.01 --initial-radial-velocity-m-s 0.08 --time-step-s 0.0005 --steps 400 --output-dir outputs/pendulum-transition
```

`brics pendulum --help` works without an engine installation.

`brics determinism --device cpu --output-dir outputs/probe-cpu` runs the
replay/restore determinism probe for free fall and records `probe.json`;
see the [probe guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/free-fall.md#determinism-probe).
For suspension, add `--scene pendulum`; `--destination divergent` exercises a declared
diagnostic history before restore. The [checkpoint guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-checkpoints.md)
defines absolute-time continuation, exact comparisons, compatibility and raw records.
For the jointed support, use `brics actuation --device cpu --output-dir outputs/servo`.
Its default sequence holds, lowers at 50 mm/s, stops, returns and holds again.
`--sequence lower-limit` or `upper-limit` exercises native compliant travel limits;
`--effort-limit-n 22` exposes actuator saturation. Use
`brics determinism --scene actuation --destination divergent` with a new output
folder to probe commanded continuation. The
[actuation guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-actuation.md)
defines the separate physical envelope and timing.

For prescribed payload loading, the installed `brics wind` command defaults to a
constant +0.2 N world-X load and a held support. This is force, not wind velocity.
Baseline, gust increment and their sum must each remain within ±0.2 N. A gust uses
integer interval-start steps and a positive duration; all three gust flags are
required together. For example, at the default 2 ms step:

```bash
brics wind --device cpu --force-x-world-n 0.2 --output-dir outputs/wind-constant
brics wind --device cuda:0 --force-x-world-n 0 --gust-start-step 250 --gust-duration-steps 500 --gust-increment-x-world-n 0.2 --sequence motion --output-dir outputs/wind-gust
brics determinism --scene wind --device cpu --force-x-world-n 0 --gust-start-step 250 --gust-duration-steps 500 --gust-increment-x-world-n 0.2 --sequence motion --snapshot-step 500 --destination divergent --output-dir outputs/wind-probe
```

The [wind guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-wind.md)
defines the narrower disturbed initial-angle envelope, native force/timing records,
physical references and immutable original-future continuation. `brics wind --help`
needs no engine. The same installed-wheel and pinned-container workflows exercise
all four scenes and their probes; there are no additional dependencies.

The default free-fall experiment starts at 1 m, with zero vertical velocity and gravity
-9.81 m/s², and takes 40 steps of 0.01 s. Use `brics free-fall --help` to see the
unit-labelled flags. Each run needs a new output directory. It contains
`trajectory.csv` and `run.json`, including parameters, dependency versions,
code hash, device information and an explicit outcome. See the
[record format and failures](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/free-fall.md#command-line-and-record-format).

`uv lock` resolves dependencies; `uv sync --extra newton` selects the engine for
installation. Use `uv run --no-sync` after that sync so subsequent commands use
the selected environment. Ordinary imports and CLI help work without the extra.

To verify the package as users install it, these Linux commands build a wheel,
create a temporary environment and run copied tests outside the source checkout:

```bash
# Base installation: imports, CLI and host checks; engines must be absent.
uv run --no-sync python scripts/check_wheel.py
# Native installation with the extra and actual CPU reference cases.
uv run --no-sync python scripts/check_wheel.py --device cpu
# On a configured GPU workstation: the same wheel checks on GPU.
uv run --no-sync python scripts/check_wheel.py --device cuda:0
```

The native checker installs the wheel with dependencies exported from `uv.lock`.
It checks module locations and the installed console entry point. For an existing
wheel, pass `--wheel path/to/brics.whl`. In another Python 3.12 environment,
`uv pip install 'path/to/brics.whl[newton]'` selects the published extra; without
the exported lock constraints, transitive dependencies may resolve differently.

The [distribution guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/distribution.md)
defines artifact checks, inline typing support and the verified platform boundary:
Python 3.12 on Linux x86-64. Other platforms and interpreter versions are unverified.

<a id="run-the-free-fall-check-on-an-nvidia-gpu"></a>

### Run physics checks on an NVIDIA GPU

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

The supported GPU suites cover free fall and the suspension reference. The latter
includes shallow slack, unloading, re-tension,
nominal-length activation, impulse balance and numerical sensitivity. The default
repository run also discovers the PR 0 experiment tests. The free-fall references
combine the `10ms` and `5ms` step sizes with
initial velocities of zero, +2 and -2 m/s. Each checks every recorded sample against
the expected numerical trajectory. Additional cases check zero steps, numeric input
conversion and non-finite output, exercise the CLI and records, and run the
determinism probe and its recorded CLI form.
The launcher forwards pytest arguments, so use `./scripts/test-gpu -k 10ms` to run
the three coarser free-fall cases. Use `./scripts/test-gpu -k pendulum` to select
the pendulum checks.

This workflow runs the example from the mounted checkout. The
[free-fall reference guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/free-fall.md) explains the Python API,
assumptions, tolerances and verified environment. The example lives in
`brics.examples.free_fall` and uses Newton directly within the Isaac Lab image.

To run the installed CLI or verify a wheel in that same pinned environment:

```bash
./scripts/run-isaac free-fall --device cuda:0 --output-dir free-fall-isaac
./scripts/run-isaac pendulum --device cuda:0 --output-dir pendulum-isaac
./scripts/test-gpu-wheel
```

These launchers build a wheel on the host and install it into a temporary container
virtual environment that inherits the image's engine dependencies. They clear the
source `PYTHONPATH`; the wheel checker also verifies module locations and engine
versions. The image's packages are not re-resolved or upgraded. `run-isaac` executes
from the mounted `outputs/` directory, so the example saves to
`outputs/free-fall-isaac/` on the host. Built wheels are retained under
`dist/isaac-wheel-*/`. uv must be available on the host for these two launchers.

Inside the Isaac Compose service, you can run `python -m pytest` directly, or
`python -m pytest -m gpu` to select GPU tests. Compose sets `BRICS_RUN_GPU_TESTS=1`
to enable them and disables pytest's cache for the read-only checkout. Missing
simulation dependencies, unavailable GPUs and failed assertions cause test failures.

For a native installation with the simulator dependencies and GPU already configured,
use `BRICS_RUN_GPU_TESTS=1 python -m pytest -m gpu`. The variable enables execution
of GPU tests in the current environment. For CPU reference checks, use
`BRICS_RUN_CPU_TESTS=1 python -m pytest -m cpu`. Enabling a suite makes missing
dependencies or devices failures, rather than skips.

For host setup, see the [NVIDIA Container Toolkit guide](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
For image contents and terms, see [NVIDIA's container setup](https://docs.nvidia.com/isaaclab/3.0/isaac-lab/installation)
and the [Isaac Sim licence FAQ](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/common/license-faq.html).

## Receiving-fixture contact

The optional engine extra also runs a freely rotating box collision proxy against
one shallow receiving tray. The unchanged servo permits a **partial load-sharing
seat**: the default approach leaves about 7.81 N in the tendon and 2 N on the tray.
The rim reference is a valid unsuccessful attempt. No new dependencies are needed.

```bash
uv run --no-sync brics contact --reference seat --device cpu --output-dir outputs/contact-seat
uv run --no-sync brics contact --reference rim --device cuda:0 --output-dir outputs/contact-rim
uv run --no-sync brics determinism --scene contact --reference release --snapshot-step 1100 --destination divergent --device cuda:0 --output-dir outputs/contact-release-probe
```

Records include physics-rate JSONL with every raw contact interval, endpoint CSV,
actual construction, stage clocks, event/dwell history and separate replay/restore
reports. The [contact guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-contact.md)
defines geometry, frictionless regularisation, numerical limits, failed candidates
and the PR 7 handoff. Passing these examples is not safety S0 or calibrated impact.

## Placement safety S0

S0 measures declared landing speed, phase-aware payload/rigging clearance, forbidden
contact, swing angle/rate and static exclusion zones around the unchanged contact
world. Assumed thresholds never alter commands, forces or collision response. Full
physics-rate records retain events, exposure, task outcome and execution status
separately; exact replay/restore includes evaluator history.

```bash
uv run --no-sync brics safety --reference seat --device cpu --output-dir outputs/safety-seat
uv run --no-sync brics safety --reference overspeed --device cuda:0 --output-dir outputs/safety-fast
uv run --no-sync brics determinism --scene safety --reference zone --snapshot-step 500 --destination divergent --device cuda:0 --output-dir outputs/safety-zone-probe
```

References are `seat`, `rim`, `zone`, `overspeed`, `hold` and `release`. The
[safety guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-safety.md)
defines thresholds, compiled box geometry, the straight taut rigging capsule,
causal seat permission, native point velocities and conservative zone crossing
bounds. Possible between-sample crossings remain unresolved; this is not continuous
zone protection. Passing S0 establishes simulated measurement only, not real-world
safety, calibrated impact/injury, compliance, a safety controller or a risk bound.

## Documentation and next steps

- [Documentation overview](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/index.md)
- [Project scope](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/project-scope.md)
- [Architecture](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/architecture.md)
- [Validation and limitations](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/validation.md)
- [Platform roadmap](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/roadmap.md)
- [Architecture decision records](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/adr/README.md)
- [References](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/references.md)

The free-fall packaging milestone is verified: native and pinned-container
checks pass on CPU and GPU, the development image builds and runs, and the
determinism probe is exact in every verified environment. The fixed-anchor taut
pendulum and bounded suspension transitions now supply the first supported
suspended-load references. Same-device suspension checkpoints now have replay and
continuation checks. The bounded jointed servo adds verified commands and actuated
continuation. Prescribed constant COM loading and one deterministic gust now have
force, impulse and disturbed continuation references. The bounded receiving-tray
contact slice adds load-sharing seating, rim response and contact continuation;
its [contract and verification](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-contact.md)
remain distinct from complete load transfer and reusable placement. PR 7 adds
bounded S0 measurement with its own [contract and verification](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-safety.md). Device support must be
verified for each scenario and solver; see the
[dependency and device policy](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/architecture.md#dependencies-and-execution-devices).

## Contributing

See [CONTRIBUTING.md](https://github.com/carlos-laguna/brics-simulator/blob/main/CONTRIBUTING.md) for branch conventions, pull requests,
testing guidance and architecture decision records.

The project is at an early stage, and its interfaces may change substantially.

Before starting a substantial change, open an issue describing the problem,
proposed approach and expected behaviour.

## Licence

Original BRICS code and documentation use [Apache License 2.0](https://github.com/carlos-laguna/brics-simulator/blob/main/LICENSE)
(`Apache-2.0`). Third-party software and assets retain their respective licences.
Users install Isaac software separately. See the
[distribution guidance](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/adr/platform-decision-brief.md#who-pays-in-practice).
BRICS's licence does not grant rights to that third-party material.
The documentation site's [licence bundle](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/assets/licenses.txt) accompanies
its generated assets.
