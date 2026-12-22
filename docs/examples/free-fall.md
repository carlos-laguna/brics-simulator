# Free-fall reference example

BRICS simulates a rigid sphere under uniform gravity using Newton's semi-implicit
Euler solver. The example checks the connection between physical inputs, the solver
and recorded results. Source and installed-wheel checks cover CPU and GPU, both
natively and inside the pinned kit-less Isaac Lab image. The repository README
owns setup and verification commands for both native and container workflows.

## Python interface

Import `simulate_free_fall` from `brics.examples.free_fall`. It creates a fresh model
and state for each call and accepts these arguments.

| Argument | Meaning |
| --- | --- |
| `initial_height_m` | Initial height of the sphere's centre in metres |
| `initial_velocity_z_m_s` | Signed initial vertical velocity in metres per second |
| `gravity_z_m_s2` | Constant signed vertical acceleration in metres per second squared |
| `time_step_s` | Positive, finite duration of each physics step in seconds |
| `steps` | Non-negative integer number of physics steps |
| `device` | Explicit `cpu` or `cuda:N` device; defaults to `cuda:0` and never silently falls back |

Device selection is separate from dependency installation. Both CPU and GPU need
Newton and Warp, supplied by the optional `newton` extra. These checks cover free fall
with the semi-implicit Euler solver. [Suspension](pendulum.md#verification-record)
has separate CPU and GPU checks with Newton’s MuJoCo solver. See the
[dependency and device policy](../architecture.md#dependencies-and-execution-devices).

Positive Z points upwards. A positive initial velocity launches the sphere upwards.
Gravity is normally negative. The sphere has radius 0.1 m, with its centre of mass
at its geometric centre. The experiment omits ground, contacts and drag. Its height
can therefore become negative as it falls through the world origin.

The result is a list of immutable `FreeFallSample` objects. Each contains `time_s`,
`height_m` and `velocity_z_m_s` as ordinary Python floats. The list has `steps + 1`
entries, beginning with the initial state at time zero. Each later entry records
the state after one completed step, with time calculated from the step index.
Zero steps returns one initial sample.

A non-finite timestamp, height or vertical velocity raises `SimulationError`, a
subclass of `RuntimeError`. This
includes solver overflow from finite inputs. Numerical accuracy is verified for
the cases below; finite output alone gives no accuracy guarantee for other inputs.

Newton writes each step into a second state buffer. BRICS swaps the buffers so the
completed state becomes the next input. Recording copies scalars into each sample,
allowing the solver to reuse its buffers while earlier samples retain their values.
Reading these arrays back to the host each step is suitable for this small diagnostic.
Batched training will need a recording strategy that reduces device transfers.

`FreeFallConfig` is an immutable, validated representation of the same inputs,
with defaults matching the CLI. Validation needs no engine. The original
`simulate_free_fall` function signature remains available and uses the same
validation. Missing Newton or Warp produces an installation hint; a missing
device reports the available devices. Unrelated import and backend failures keep
their original exceptions and tracebacks.

Physical inputs use Python's `numbers.Real` contract and are converted to plain
floats before validation, simulation and recording. Integers and real scalar types
such as `fractions.Fraction` are accepted; booleans and non-real types are rejected.
This also applies to pendulum inputs and the probe's timestep and tolerance.

## Command-line and record format

The installed entry point is `brics free-fall`; `python -m brics free-fall` is
equivalent. The command defaults to height 1 m, vertical velocity 0 m/s, gravity
-9.81 m/s², 40 steps and a 0.01 s timestep. Each physical argument has a
unit-labelled option, such as `--initial-height-m` or `--time-step-s`.
`--output-dir` is required and must name a directory that does not already exist.

The CLI parses arguments, constructs `FreeFallConfig` and calls the recorder.
The recorder calls the existing physics function. Neither the CLI nor the recorder
advances simulation time itself. No new physics backend or solver was introduced.

`trajectory.csv` has the columns `time_s`, `height_m`, `velocity_z_m_s` and one
row per sample, including time zero. Floats are written without intentional rounding.
`run.json` has `schema_version: 1` and records:

- Scenario, validated parameters, solver and the fixed sphere/no-contact assumptions.
  The backend block is supplied by the scene module's `backend_description()`,
  so recorded provenance is owned by the code that builds the model and a new
  scene cannot inherit another scene's facts.
- Start/finish UTC times, separately from the simulated timestamps in the CSV.
- The installed BRICS Python source hash, Python/platform information and installed
  distribution versions, including transitive dependencies.
- The requested device, and its resolved identity after a successful simulation.
  GPU records include UUID, architecture, CUDA API/toolkit versions and an NVIDIA
  driver inventory where `nvidia-smi` is available. A missing inventory is `null`.
- The container image reference supplied by the Compose launchers, or `null` for
  a native run. This field is a launcher declaration, not automatic image detection.
- The outcome and, on success, the CSV filename, sample count and SHA-256 hash.
  On failure, the exception type and message are recorded instead.

A new run starts with status `running`. The complete CSV and JSON documents are
written through temporary files; status becomes `completed` only after the CSV
has been written. Caught simulation and output errors produce status `failed`
where the filesystem remains writable. An interrupted process can leave `running`
or temporary files. Consumers must require `completed` and check the CSV hash;
file existence alone does not establish a valid run. Atomic replacement protects
against partial documents, but is not a power-loss durability guarantee.

If writing a failure report also fails, the shared recorder attaches a note to
the primary exception and tries once to write a reduced failed record. This can
omit environment and backend details. Both attempts require strict finite JSON.
If neither succeeds, the original exception still propagates. The
[rules for retaining assessed safety samples](suspension-safety.md#when-recording-fails) apply only to that
scene's ordinary episode recordings.

Malformed input is rejected before creating a run directory. Existing directories
are never overwritten. A numerical failure writes no trajectory because the physics
function returns samples only when all steps succeed. An output-writing failure
can leave files, but never a successfully completed record for that failure.

| Exit code | Meaning |
| --- | --- |
| 0 | Completed run, or requested help |
| 1 | Expected dependency/device/numerical/output error, with a message on stderr |
| 2 | Invalid or missing command-line arguments |

Unexpected backend exceptions are recorded and re-raised, preserving their traceback
and a non-zero process exit. Run records support inspection and rerunning the stated
experiment; they are not simulator checkpoints or a bitwise reproducibility promise.

## Determinism probe

`brics determinism` implements the
[determinism and state restoration checks](../validation.md#determinism-and-state-restoration)
for this scene and writes `probe.json`. **Replay** runs the reference twice with
identical inputs and compares every sample. **Restore** rebuilds the scene from the
recorded sample at `--snapshot-step` and compares the continuation against the
uninterrupted run. Height and velocity are compared in their SI units against
`--tolerance`, which defaults to zero (exact equality); time labels are host
bookkeeping derived from the step index and are not compared. Batch invariance is
not applicable, because this scenario has no parallel execution.

The reconstruction uses height and vertical velocity because this reference has
constant gravity and no excited rotation or other motion. Exact agreement is
evidence for these tested continuations; it does not establish a general checkpoint
format or restoration of every engine field. A scene with contact or hidden solver
state needs a separate completeness assessment and an engine-level snapshot before
paired-comparison claims. The comparator rejects non-finite heights or velocities
in either trajectory, including invalid later samples.

A probe that completes but detects differences is a completed record with
`results.passed: false` and exit code 1; dependency, device and numerical
failures are recorded as `failed`, also with exit code 1. Exit code 2 reports
invalid arguments, as for `free-fall`.

See [reference commands](../commands.md) for the scene options, capture limits
and how to distinguish a completed difference from an execution failure.
A [failed probe](../commands.md#inspect-a-failed-probe) can report progress
on each local clock, including the last finite sample before overflow.

The explicit selector `--scene free-fall` is equivalent to the original command.
`--scene pendulum` selects the separate [suspension checkpoint probe](suspension-checkpoints.md),
which compares absolute clocks and solver-specific continuation. It does not change
this reconstruction interface or extend its claims. Both comparators now reject
non-finite subtraction results as well as non-finite operands.

## Reference calculation

The test uses three initial velocities, 0, +2 and -2 m/s, at two step sizes. Every
trajectory starts at 1 m with gravity -9.81 m/s² and ends at 0.40 s.

| Step size | Number of steps | Number of samples |
| --- | --- | --- |
| 0.010 s | 40 | 41 |
| 0.005 s | 80 | 81 |

For elapsed time `t`, initial height `z0`, initial velocity `v0`, acceleration `g`
and step size `dt`, the independent reference equations are

```text
velocity = v0 + g * t
continuous_height = z0 + v0 * t + 0.5 * g * t**2
solver_height = continuous_height + 0.5 * g * t * dt
```

Semi-implicit Euler updates velocity before position. It uses the end velocity to
advance position for the whole step. Under constant gravity, this differs from the
average velocity by `0.5 * g * dt`. After `t / dt` steps, the accumulated height
difference is `0.5 * g * t * dt`.

For release from rest at 0.40 s, the continuous height is 0.21520 m. The expected
solver heights are 0.19558 m at 10 ms and 0.20539 m at 5 ms. Halving the step size
halves this integration error. The test checks every recorded sample against the
solver equations, including the initial sample.

The absolute tolerance is 0.000001 s for timestamps, 0.00001 m for height and
0.00001 m/s for velocity, with relative tolerance disabled. These allow float32
round-off over up to 80 steps and resolve the millimetre-scale integration error.
Review these tolerances when changing the solver or extending the run duration.

## Test coverage

- The 19 original host input cases check non-integer and negative step counts, non-positive time
  steps, and NaN or infinity in the physical inputs and time step. A boolean step
  count is rejected even though Python treats booleans as integer subclasses.
- Six reference cases per device cover all three initial velocities and both time steps. Starting
  with a non-zero velocity detects an initialisation that accidentally ignores it.
- One case per device requests zero steps with height 2.5 m and velocity -1.5 m/s. These
  values are exactly representable in float32, so the initial sample is checked
  with exact equality.
- One case per device uses a finite time step of `1e20` s to overflow the solver's position
  calculation. It checks that the function raises an error for the invalid state.

- Four CLI cases per device exercise both step sizes, zero steps and numerical
  failure. Exported CSV samples are compared against the independent equations.
- Four determinism cases per device check exact replay and restore at snapshot
  steps 1, 20 and 39, plus a recorded CLI probe. Host cases cover probe inputs,
  comparison logic, probe records and exit codes without the engine.
- Additional host cases check dependency errors, explicit device selection,
  argument handling, run records, failure propagation and protection of existing data.

Input validation happens before Newton is imported. Ordinary `pytest` skips CPU
and GPU integration cases. `BRICS_RUN_CPU_TESTS=1` and `BRICS_RUN_GPU_TESTS=1`
independently enable them; once enabled, missing dependencies/devices fail the run.
The Isaac Compose service sets the GPU variable, and the source launcher selects
the `gpu` marker.

`scripts/check_wheel.py` creates a temporary environment, installs the wheel,
copies tests outside the checkout and invokes pytest with Python's `-I` mode and
pytest's `importlib` import mode. It clears source `PYTHONPATH`, checks module paths
and runs the installed console script from another directory. The base check also
asserts that the engines are absent. With `--device cpu` or `--device cuda:0`, it
installs the extra and enables actual integration cases for that device.

The container wheel check uses an isolated BRICS installation inheriting the pinned
image's engine and pytest, verifies the declared engine version constraints, and
does not install or upgrade those dependencies. Native dependency installation
and compatibility with the pinned image are therefore separate checks.

## Verification record

### Source-based GPU baseline, 5 December 2026

Checked against the following environment. The image tag identifies
the upstream release image. Python distribution versions were read from that image.

| Component | Observed value |
| --- | --- |
| Image tag | `nvcr.io/nvidia/isaac-lab:3.0.0-kitless` |
| Pinned image digest | `sha256:d47169952b55effb46dba8f79761d381532b521561ecba38a3019adc7648884b` |
| Container Python | 3.12.3 |
| Installed `isaaclab` distribution | 28.0.0 |
| Newton | 1.6.1 |
| Warp | 1.17.0 |
| Container pytest | 9.1.1 |
| GPU | NVIDIA GeForce RTX 5070 Ti |
| Driver | 595.99.02 |

The host run passed 19 cases and skipped eight GPU cases. The GPU launcher passed
all eight GPU cases and deselected the 19 host cases. The extended installed-wheel
check passed in a clean Python 3.12.15 environment. These results establish the
example's numerical behaviour under the stated conditions. Construction contact,
suspension and sensor models need their own reference cases as they are introduced.

### Packaging and native CPU checks, 9 December 2026

The implementation was checked on Linux x86-64 with Python 3.12.16, Newton 1.6.1,
Warp 1.17.0 and NumPy 2.5.5. Clean native installations used the project's locked
dependencies. The base wheel passed 44 checks with 24 physics cases skipped; the
CPU wheel passed 56 checks with 12 GPU cases skipped. Both ran outside the checkout
and exercised the installed CLI. The CPU result covers all eight physics cases
and four CLI/recording cases for this solver.

Installed-wheel GPU checks, the pinned-container CLI/wheel checks and the updated
development-image build/run remained unverified in that session: no NVIDIA device
was exposed and Docker socket access was denied. Compose configuration was checked.
Both gaps were closed on 10 December: the installed-wheel GPU checks in the
next entry, and the container checks in the one after it.

### Determinism probe and native GPU checks, 10 December 2026

Checked natively on Linux x86-64 with Python 3.12.15, Newton 1.6.1, Warp 1.17.0,
NumPy 2.5.5 and an NVIDIA GeForce RTX 5070 Ti (driver 595.99.02). Results:

- The determinism probe passed with **zero worst-case difference** — replay and
  restore exactly identical — on both `cpu` and `cuda:0`, at snapshot steps 1,
  20 and 39 over 40 steps of 10 ms, through the library and the recorded CLI.
- The full checkout suite passed 109 cases with both device flags enabled
  (3 installed-wheel-only skips), covering all earlier CPU and GPU references.
- `scripts/check_wheel.py --device cuda:0` passed 96 cases in a clean
  environment outside the checkout, closing the previously pending
  installed-wheel GPU verification for this scenario and solver.

Exactness here establishes determinism for this single-body scene, solver and
machine only. It is not a cross-hardware promise, and scenes with contact or
hidden solver state must re-run the probe with an engine-level snapshot.

### Container verification, 10 December 2026

Checked on the same workstation against the pinned image digest recorded in the
5 December entry:

- A fresh `brics:dev` build ran the installed CLI help without the engine,
  listing both commands.
- `./scripts/test-gpu` passed all 16 GPU cases in the pinned image, including
  the four determinism cases.
- `./scripts/test-gpu-wheel` passed 96 cases for a freshly built wheel
  inheriting the image's engine, after a launcher fix: the image's Python has
  pip but no `ensurepip`, so `check_wheel.py` now creates the child environment
  without pip and installs the wheel from the launching interpreter
  (`pip --python`). The native base and CPU wheel checks re-passed with the
  modified script (80 and 96 cases).
- `./scripts/run-isaac determinism --device cuda:0` recorded an exact probe
  through the installed CLI inside the container; `probe.json` carries the
  image digest.

This closes the free-fall packaging milestone's verification items. Current CI
also checks base and CPU wheel installations, documentation and the development
container; GPU and pinned Isaac-container checks remain workstation commands.
The [distribution verification record](../distribution.md#verification-record)
records the later repository audit without replacing these historical results.
