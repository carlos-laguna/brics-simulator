# BRICS

**Building Robotics Intelligence & Construction Simulator** is an open-source
Python package for construction robotics. Simulate how a suspended load
responds to a gust or lands on a tray. The examples run without a graphical
interface and record motion, contact and hazards. An integrated crane,
cameras and autonomous placement remain [planned](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/roadmap.md).
The [hook experiment](#checkout-experiments) checks static geometry only.

## Getting started

From the root of a [source checkout](https://github.com/carlos-laguna/brics-simulator) on **Linux x86-64** with
**Python 3.12** and **uv**, try free fall on CPU. No GPU or container is needed.

```bash
uv sync --locked --python 3.12 \
  --extra newton
uv run --no-sync brics free-fall \
  --device cpu \
  --output-dir outputs/first-fall
```

Expect `outputs/first-fall/run.json` with status `completed` and
`trajectory.csv` with **41 samples**. The sphere starts at 1 m and falls
to about 0.196 m after 0.4 s. There is no ground. Use a new output directory
for every run. See the [reference calculation](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/free-fall.md#reference-calculation).

### Native installation and the reference CLIs

The [first run](#getting-started) installs the optional `newton` extra and
selects CPU explicitly. The default device is `cuda:0`. A missing device causes an error.
CPU and GPU have [separate checks](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/architecture.md#dependencies-and-execution-devices).
For example, use `uv run --no-sync brics wind --help` in the checkout.

| Run with `brics` | What to look for |
| --- | --- |
| [`free-fall`](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/free-fall.md) | Check a recorded trajectory against gravity and the solver’s time step. |
| [`pendulum`](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/pendulum.md) | Swing from a fixed anchor or test shallow slack and re-tension in runs of up to 0.2 s. |
| [`actuation`](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-actuation.md) | Compare commanded and actual vertical support motion. |
| [`wind`](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-wind.md) | Apply a horizontal force in newtons at the load’s centre of mass, with an optional gust. |
| [`contact`](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-contact.md) | Compare seating, a rim strike and lift-away from one frictionless tray. |
| [`safety`](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-safety.md) | Measure landing speed, clearance, forbidden contact, swing and static exclusion zones without intervention. |

Use [`brics determinism --scene NAME`](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/commands.md) to check replay
and restoration for any row. Free fall reconstructs from a sample.
[Suspension checkpoints](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-checkpoints.md)
stay in memory in the same process on the same device.

## Receiving-fixture contact

Try the box and tray with the same installation.

```bash
uv run --no-sync brics contact \
  --reference seat --device cpu \
  --output-dir outputs/seat
```

The seated load still hangs partly from the line. The tray supports about
2 N and the line about 7.81 N. The `release` case lifts away from the tray
while the line stays attached. See [load sharing](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-contact.md#load-sharing-seating-and-the-unchanged-servo).

<a id="placement-safety-s0"></a>

## Placement safety measurements

A run can finish, seat the load and exceed a speed limit. Read the
[task outcome and each hazard](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-safety.md#outcomes-and-incomplete-observations)
separately. Thresholds are illustrative. Zone crossings between samples can
remain unresolved. These simulated measurements cannot certify real-world safety.

**Without an engine**, use the base package to
[inspect a completed `brics safety` recording](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/examples/suspension-safety.md#inspect-one-completed-recording-offline)
with `brics.safety_record.inspect_safety_record`. Keep the manifest, JSONL
and CSV together. It checks the saved evidence without replaying the physics.

## Installing a built wheel

In a fresh Python 3.12 environment, use `uv pip install path/to/brics.whl`
with the actual wheel path for the base package. Append `[newton]` to the
path inside quotes for simulation. This can resolve different transitive
versions. Use the [locked wheel checks](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/distribution.md#repeatable-checks)
to reproduce the tested dependencies.

## Checkout experiments

Run the [block suspension](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md)
on CPU to see a free box pitch and swing. Give it an upward velocity to
see the line go slack and take up the load again.
Then [move the support](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#move-the-support)
sideways and lower the block by 500 mm. Add a receiver to
[measure how the seat and line share the weight](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#measure-seat-transfer).
You can also [measure a guide strike](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#measure-a-guide-strike)
by shortening the return stroke. All four commands check replay from reset.
[Locate the loads](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#locate-the-loads)
in a drawing of the two approaches and a clear descent. These examples
run only from the checkout.

The [solver comparison](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/suspension_solver/PROTOCOL.md)
and [hook, sling and block](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/hook_load/README.md)
are excluded from the distributions. The hook example checks **static geometry
only**. OpenUSD’s articulation list omitted the hook and Newton’s CPU import
stopped at the fixed support. Motion and tension in that imported design
remain unverified.

## Development checks

For CLI help, tests and documentation without the engine, use this setup.
It replaces the native selection in the same environment. Repeat the
[first sync](#getting-started) before running physics again.

```bash
uv sync --locked --python 3.12 --group dev --group docs
uv run --no-sync brics --help
uv run --no-sync ruff check .
uv run --no-sync ruff format --check .
uv run --no-sync mypy
uv run --no-sync pytest
uv run --no-sync mkdocs build --strict
```

Host tests include source experiments. Device, installed-package and
archive checks have separate prerequisites. See [distribution checks](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/distribution.md#repeatable-checks)
for wheel installation, typing and contents. CI checks the base and CPU
installations. The development container checks CLI help with
`docker compose run --build --rm -T brics-dev`.

With the native engine installed, choose the line for your device.

```bash
BRICS_RUN_CPU_TESTS=1 uv run --no-sync python -m pytest -m cpu
BRICS_RUN_GPU_TESTS=1 uv run --no-sync python -m pytest -m gpu
```

<a id="run-the-free-fall-check-on-an-nvidia-gpu"></a>

### Run physics checks on an NVIDIA GPU

For the pinned Isaac Lab container, install an NVIDIA driver, Docker Engine
with Compose and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
Check access from the host and a container, then run the source tests.

```bash
nvidia-smi
docker run --rm --gpus all ubuntu:24.04 nvidia-smi -L
./scripts/test-gpu -v
```

The launcher uses the image’s Python and pytest with the checkout mounted
read-only. Pass `-k pendulum` to select the pendulum tests. To check the
installed CLI and wheel in the same image, use uv on the host.

```bash
./scripts/run-isaac free-fall --device cuda:0 --output-dir free-fall-isaac
./scripts/run-isaac pendulum --device cuda:0 --output-dir pendulum-isaac
./scripts/test-gpu-wheel
```

These launchers build a wheel under `dist/isaac-wheel-*/` and install it
in a temporary environment using the image’s engines. Relative output
paths for `run-isaac` start in the mounted `outputs/` directory. See
[NVIDIA’s setup guide](https://docs.nvidia.com/isaaclab/3.0/isaac-lab/installation)
and [licence FAQ](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/common/license-faq.html).

## Documentation and next steps

<a id="vision"></a>
<a id="first-reference-use-case"></a>
<a id="longer-term-vision"></a>

### Project scope

Carlos Laguna Sanchez started BRICS during his MPhil research at the
University of Cambridge. The [first use case](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/project-scope.md)
is suspended-load placement under wind and imperfect sensing. The
[roadmap](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/roadmap.md) sets out the rig, camera and controller
checks needed for that task. Wider construction workflows, terrain
simulation and general BIM import remain longer-term goals.

<a id="intended-architecture"></a>
<a id="development-principles"></a>

### Architecture and evidence

BRICS calls Newton directly. The [platform decision](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/adr/005-isaac-lab-and-newton.md)
distinguishes the pinned Isaac Lab environment from future task integration.
Follow the [architecture](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/architecture.md), [validation guide](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/validation.md)
and [decision register](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/adr/README.md) for ownership, assumptions and
evidence. The [documentation site](https://carlos-laguna.github.io/brics-simulator/)
collects the guides and references.

## Contributing

See [CONTRIBUTING.md](https://github.com/carlos-laguna/brics-simulator/blob/main/CONTRIBUTING.md) for branch conventions, pull requests,
testing guidance and architecture decision records.

The project is at an early stage, and its interfaces may change substantially.

Before starting a substantial change, open an issue describing the problem,
proposed approach and expected behaviour.

## Licence

Original BRICS code and documentation use [Apache License 2.0](https://github.com/carlos-laguna/brics-simulator/blob/main/LICENSE)
(`Apache-2.0`). Third-party software and assets retain their respective licences.
For the container workflow, obtain Isaac software separately. See the
[distribution guidance](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/adr/platform-decision-brief.md#who-pays-in-practice).
BRICS's licence does not grant rights to that third-party material.
The documentation site's [licence bundle](https://github.com/carlos-laguna/brics-simulator/blob/main/docs/assets/licenses.txt) accompanies
its generated assets.
