# Suspended-load pendulum reference

**Status: PR 3, 11 December 2026.** The supported fixed-anchor, single-line
reference uses Newton's MuJoCo upper-limit spatial tendon and a rigid payload
attached at its centre of mass (COM). It has a validated configuration, Python
API, installed CLI, CSV/JSON records and actual CPU/GPU reference tests.
The [PR 0 investigation](#pr-0-investigation-historical) remains below as evidence.

This is a fixed **nominal** length with declared numerical compliance. It is not
an exactly inextensible line or a calibrated rope. PR 2 adds a deliberately bounded
slack/unloading/re-tension family. The fixed-anchor contract excludes moving anchors,
wind, contact and safety S0. PR 3 adds
[same-device in-memory checkpoints and a recorded replay/restore probe](suspension-checkpoints.md).
PR 4 adds a separate [jointed velocity servo](suspension-actuation.md), preserving
these fixed-anchor contracts. PR 5 adds a separate [prescribed COM wind family](suspension-wind.md).
PR 6 adds a separate [receiving-tray contact family](suspension-contact.md). These
extensions do not widen the fixed-anchor contract or establish safety S0.

## Python interface and operating envelope

```python
from brics.examples.pendulum import PendulumConfig, simulate_pendulum

samples = simulate_pendulum(PendulumConfig(device="cpu"))
```

The API takes an immutable `PendulumConfig`, constructs a fresh model and returns
a caller-owned list of immutable `PendulumSample` objects. Engine objects remain
inside the implementation. Configuration and ordinary imports work without optional
engine dependencies. `backend_description(config)` belongs to this scene and returns
fresh model, solver and timing metadata for its recorder.

| Input | Default | Accepted range |
| --- | ---: | --- |
| `nominal_length_m` | 1 m | 0.5–2 m |
| `mass_kg` | 1 kg | 0.5–2 kg |
| `initial_angle_rad` | 0.05 rad | −0.05 to +0.05 rad; zero is vertical |
| `gravity_z_m_s2` | −9.81 m/s² | −20 to −1 m/s² |
| `time_step_s` | 0.002 s | 0.001–0.004 s |
| `steps` | 3000 | Non-negative integer, excluding booleans; at most 6 s total |
| `device` | `cuda:0` | Explicit `cpu` or `cuda:N`; unavailable devices fail without fallback |
| `initial_extension_m` | 0.0004 m | Signed initial radius minus nominal length; −0.01 to +0.0004 m |
| `initial_radial_velocity_m_s` | 0 m/s | Outward radial COM speed; −0.08 to +0.08 m/s |

The original preload and zero initial speed select the **taut release** family,
with the timestep, duration, gravity and length ranges in the table. Changing either
initial extension or radial speed selects the **transition** family, restricted to:

- Nominal length **1 m**, gravity **−9.81 m/s²** and mass **0.5–2 kg**.
- Initial angle **−0.05 to +0.05 rad**, signed extension **−10 to +0.4 mm**,
  radial speed **−0.08 to +0.08 m/s**; no tangential or angular initial velocity.
- Timestep **0.00025–0.0005 s**, duration **at most 0.2 s** (including zero steps).

Set timestep and step count explicitly for transitions; defaults retain the taut
release. The family is inferred from the two initial-condition fields; there is no
additional mode flag. These bounds intentionally exclude PR 0's 0.2 m drops and
1 m/s launches. They are not general slack-rope support.

Physical inputs must be finite real numbers; booleans are rejected. These are
conservative numerical reference bounds, not a claim about arbitrary crane loads.
Tests cover the baseline, gravity/mass/length extremes and the fastest and slowest
natural-frequency corners. They do not exhaust every combination. Wider ranges,
longer durations and other initial velocities need additional validation.

All quantities use SI units. The world frame is right-handed, with +Z up and the
fixed anchor at `(0, 0, 0)`. Positive angle runs from downward vertical towards +X.
Initial COM position is `(r*sin(angle), 0, -r*cos(angle))`, where
`r = nominal_length_m + initial_extension_m`. Initial COM velocity is
`initial_radial_velocity_m_s * (sin(angle), 0, -cos(angle))`: negative radial speed
is upward at zero angle. Angular velocity is zero and orientation is identity.
The default 0.4 mm geometric preload deliberately avoids the device-sensitive
nominal-radius activation boundary found in PR 0. It is neither an initial force
measurement nor an exact equilibrium assertion. There is no hidden settling phase.

The rigid payload has diagonal inertia `0.004 * mass_kg kg·m²` about its COM in
body axes, equivalent to a uniform sphere of radius 0.1 m. Both gravity and the
straight, massless two-site tendon act through the COM, so no suspension torque
couples orientation to translation. The point-pendulum reference is therefore
appropriate. The original procedural model contains no imported asset, collision
geometry, wind, drag, actuator or ground.

## Solver and compliance

The `newton` extra pins Newton 1.6.1, Warp 1.17.0, MuJoCo 3.12.0 and MuJoCo Warp
3.12.0. `SolverMuJoCo` explicitly selects **MuJoCo C on CPU** and **MuJoCo Warp on
CUDA**. These are distinct numerical paths through Newton's interface.

The named spatial tendon `line` has an upper length limit, range `[0, L]`, zero
margin, zero material stiffness, zero unconditional damping and zero friction loss.
Limit regularisation still introduces compliance and radial damping:
`solreflimit=(0.02, 1)` and `solimplimit=(0.9, 0.95, 0.001, 0.5, 2)`.
The integrator is `implicitfast`, the constraint solver is `newton`, with 100
iterations, tolerance `1e-8`, contacts disabled and `update_data_interval=1`.
The 20 ms limit time constant is at least five times the largest taut step and
40 times the largest transition step. Constraint damping is unilateral: the
native upper-limit row can unload even while geometrically extended. No
unconditional velocity-dependent force acts while slack; the complete free-flight
and momentum references check this on both devices. The library does not clamp a
spring/damper expression or replace native multipliers with inferred forces.
These are numerical assumptions, not measured rig parameters. In positive-format
`solref`, changing the time constant changes both restoring and damping gains;
changing its damping ratio also changes effective stiffness. The sensitivity study
therefore perturbs numerical regularisation, not an independently calibrated physical
damper.

For static extension `e > 0`, let `x = min(e / 0.001 m, 1)`. The declared impedance
is `d = 0.9 + 0.05*s(x)`, where `s(x)=2*x²` below 0.5 and
`s(x)=1-2*(1-x)²` otherwise. With `g = -gravity_z_m_s2`, equilibrium obeys

```text
d(e)² * e / (0.95 * 0.02 s)² = (1 - d(e)) * g
```

This follows from the scalar soft-constraint equation and positive-format gains in
[MuJoCo 3.12.0's solver parameter documentation](https://mujoco.readthedocs.io/en/3.12.0/modeling.html#solver-parameters).
The test solves that equation independently of scene construction. At 9.81 m/s²
it predicts approximately 0.367182 mm extension, independent of mass for this
mass-scaled regularisation. Settled tension should nevertheless be `mass_kg * g`.
This is an equilibrium reference for numerical compliance, not a Hookean rope law.

## Samples, force timing and failures

There are `steps + 1` samples, including time zero. Zero steps still constructs the
requested engine/device and returns only the initial state. Samples contain copied
Python floats, integers, strings and tuples; changing the list cannot alter engine state.

| Sample field | Meaning |
| --- | --- |
| `step_index`, `time_s` | Completed step count and endpoint time `step_index * time_step_s` |
| `position_world_m` | COM `(x, y, z)` position, m |
| `rotation_world_wxyz` | Dimensionless scalar-first `(w, x, y, z)` quaternion rotating body-local vectors into world coordinates; converted from Newton's xyzw |
| `velocity_world_m_s` | COM linear velocity `(x, y, z)`, m/s |
| `angular_velocity_world_rad_s` | World angular velocity `(x, y, z)`, rad/s |
| `line_length_m` | Endpoint anchor-to-COM distance, including numerical extension |
| `tension_n` | Actual native named-tendon limit multiplier, tensile-positive, N; `None` initially |
| `tension_time_s` | Preceding interval input-stage time `(step_index-1)*time_step_s`; `None` initially |
| `geometry_state` | At `time_s`: `slack` below `L−1 µm`, `extended` above `L+1 µm`, otherwise `boundary` |
| `loading_state` | At `tension_time_s`: `loaded` for positive native tension, `unloaded` for zero, `None` initially |

Native force extraction filters active constraint rows by tendon-limit type and the
ID resolved from the name `line`. It does not assume the first row, project
`qfrc_constraint`, substitute weight, infer force from extension or clip values.
The integration force and the returned endpoint pose describe different stages.
An independent vector momentum-balance test uses the preceding position to verify
this force interpretation.

The 1 µm geometry band exceeds float32 radius round-off at the supported lengths;
it changes labels only, never native activation or raw geometry. There is no
hysteresis and no positive force threshold. A small positive native multiplier
still means loaded. Every negative multiplier fails, with its raw value retained in
the error. A boundary label is deliberately inconclusive about limit activation.

Loading transitions are changes between consecutive **available** loading labels;
initial availability is not a loading event. Their brackets use the two
`tension_time_s` values, one step apart. Geometry crossings instead use consecutive
endpoint times and the 1 µm uncertainty band. Do not combine a row's endpoint
geometry and earlier force into a simultaneous state: during unloading, a sample
can already be geometrically slack while its preceding interval was loaded.
Raw length and native tension remain in every record so labels can be audited.

MuJoCo Warp accumulates its native clock in float32. Each completed native increment
is checked against the requested timestep, allowing a few float32 rounding units
(up to 6 µs at 6 s for taut runs, 1 µs for the short transition family). Public
timestamps use the step index, avoiding accumulated clock drift. The scene has no time-varying inputs.

Non-finite poses, velocities, lengths, forces or invalid native clock increments
raise `SimulationError`. A line at/below nominal length or non-positive tension
also fails explicitly in the original taut release family. Transition runs instead
reject negative native tension, non-zero native tension evaluated in demonstrable
slack (using the preceding geometry), radius outside `[0.9 L, L+0.01 m]`, COM speed
above 1 m/s, or polar angle above 0.1 rad. The latter are excursion guards, not
additional permitted initial conditions. Diagnostics include raw geometry/velocity
or force and its relevant time. These bounds and non-finite checks fail the whole
run, with no partial trajectory. Unexpected import or backend exceptions retain
their original traceback.

## CLI and records

Use a fresh output directory for each command:

```bash
uv run --no-sync brics pendulum --device cpu --output-dir outputs/pendulum-cpu
uv run --no-sync brics pendulum --device cuda:0 --output-dir outputs/pendulum-gpu
uv run --no-sync brics pendulum --device cpu --initial-angle-rad 0 --steps 1000 --output-dir outputs/pendulum-hang
# Initially slack, moving downwards; 0.2 s at 0.5 ms.
uv run --no-sync brics pendulum --device cpu --initial-angle-rad 0 --initial-extension-m -0.01 --initial-radial-velocity-m-s 0.08 --time-step-s 0.0005 --steps 400 --output-dir outputs/pendulum-retension
# Initially loaded motion towards the anchor, then slack and re-tension.
uv run --no-sync brics pendulum --device cuda:0 --initial-angle-rad 0 --initial-radial-velocity-m-s -0.08 --time-step-s 0.0005 --steps 400 --output-dir outputs/pendulum-unload
```

Installation commands belong in the [README](https://github.com/carlos-laguna/brics-simulator#native-installation-and-the-reference-clis).
`brics pendulum --help` lists unit-labelled flags. `python -m brics pendulum` is
equivalent. Invalid input exits 2 before creating output; expected runtime/output
failures exit 1; completed runs and help exit 0. Existing directories are never reused.

`trajectory.csv` flattens the sample fields, in this order:

```text
step_index,time_s,
position_x_world_m,position_y_world_m,position_z_world_m,
rotation_w_world,rotation_x_world,rotation_y_world,rotation_z_world,
velocity_x_world_m_s,velocity_y_world_m_s,velocity_z_world_m_s,
angular_velocity_x_world_rad_s,angular_velocity_y_world_rad_s,angular_velocity_z_world_rad_s,
line_length_m,tension_n,tension_time_s,geometry_state,loading_state
```

This is one header row, wrapped here for readability. The initial tension and
its evaluation time are **empty cells**, representing unavailable values, never
zero. Initial `loading_state` is also empty; `geometry_state` is available initially.
Later zero forces remain numeric zero. Later samples retain native force values
without intentional rounding.

Compatibility: original config positional arguments, defaults and sample fields retain
their meanings. The two new config fields are appended. The two classification
fields are appended to samples and CSV columns; older manually constructed samples
may omit them and receive `None`. Fixed-width CSV consumers must accept the new
columns. JSON retains schema version 1 and adds the initial inputs and scene-owned
classification definitions; existing field meanings and lifecycle are unchanged.

`run.json` uses the existing schema version 1 with scenario `pendulum`, parameters,
scene-owned backend metadata, imported-code SHA-256, dependency versions, Python,
device identity and declared container image. Successful records include the CSV
hash and sample count. The existing
[record lifecycle](free-fall.md#command-line-and-record-format) applies: `running`
until complete, `failed` with the original exception on a caught failure, atomic
file replacement, and no completed record for an output failure. Consumers must
require `completed` and verify the trajectory hash. Records are not checkpoints.

## Acceptance references and tolerances

These tolerances were set before running the supported scene. PR 0 screens informed
the choices but were not adopted as acceptance thresholds.

| Reference | Acceptance | Rationale |
| --- | --- | --- |
| Hang, 2 s, final 0.5 s | Each position/length within 2 µm of the implicit compliance solution; each tension within 0.1% of `m*g`; speed below 0.1 mm/s | Resolves the 0.368 mm baseline extension while allowing float32 transfers; force and settling bounds are ten times tighter than the spike screens |
| Initial state | Position within 0.1 µm; exact zero velocities and identity quaternion; initial force and its time unavailable | Tests preload, angle sign, world frame, quaternion conversion and absence of fabricated force |
| Swing, 0.05 rad, 6 s at 4/2/1 ms | Downward-crossing periods within 0.01% of the corrected reference | Separates finite-amplitude and static-compliance effects from integration error; allows the smaller dynamic radial-compliance correction |
| Refinement | Fine-to-medium period difference below 10 µs and below 60% of medium-to-coarse difference plus 2 µs | Requires shrinking timestep differences with a floor for float32 state transfers and crossing interpolation |
| Interval force balance | Each velocity-increment component within 2 µm/s of `(gravity + tension * inward_direction / mass) * dt` | Tests actual force scale, direction and input-stage timing during the preload transient and swing |
| Range corners, 6 s | Positive force and extension throughout; angle within `0.6*abs(angle)*omega*dt + 1e-5 rad` of corrected-frequency cosine | Allows the half-step phase error, omitted small waveform terms and preload relaxation at the fastest/slowest natural frequencies |

The period reference is

```text
T_ref = 2*pi*sqrt((L + e_static)/g) * (1 + angle²/16 + 11*angle⁴/3072)
```

It combines the small-angle period at the compliant equilibrium length with the
finite-amplitude expansion of the point pendulum. At 0.05 rad the leading amplitude
correction is 0.015625%; static compliance adds about 0.01836% at 1 m. This remains an
approximation because radial extension varies during swing. Refinement therefore
compares successive numerical periods rather than requiring decreasing error
against the unmodified inextensible, zero-amplitude ideal.

## Transition acceptance and scope decisions

Criteria were declared locally before each candidate investigation and before the
supported tests. The new `test_pendulum_transitions.py` runs the actual engine on
each device. Original taut, timing and failure references remain unchanged.

| Reference | Acceptance and rationale |
| --- | --- |
| Initially slack, upward/downward ±0.08 m/s and angles ±0.05 rad, first 0.02 s | Every sample within 2 µm and 2 µm/s of independent semi-implicit constant-gravity flight; exactly zero native force. Resolves motion while allowing float32 transfers. |
| Every demonstrably slack input interval | Exactly zero native multiplier, including with varied limit regularisation/damping; no compression anywhere. |
| Every transition interval | Each velocity component agrees within 2 µm/s with `(gravity + T * inward_direction / mass) * dt`, using the preceding position; same budget as PR 1. |
| Complete 0.2 s vector impulse | Native tension integral plus gravity impulse agrees with COM momentum change within `1e-5 N s/kg * mass`; independent direction, scale and timing check. |
| Activation boundary | Test −10, −0.5, 0, +0.5 and +10 µm offsets at 0 and 0.05 rad on both devices; zero force below the band, positive first force above it at rest, no activation equality promise within it. |
| First loading from slack | Independent discrete ballistic radius crosses nominal within one input-stage step and the 1 µm geometry band. No substep impact-time claim. |
| Unloading | Measured positive force, then zero force and geometric slack, then positive force again; loading brackets are one timestep wide. |
| Timestep refinement, 0.5/0.25 ms over 0.2 s | Peak model force changes ≤5%; fixed 0.1 s event-window impulse changes ≤2.5%; complete-run tension integral changes ≤0.5% of `m*g*0.2 s`. These bound resolution, not physical accuracy. |
| Regularisation sensitivity, 0.5 ms | Change time constant to 16/24 ms or damping ratio to 0.8/1.2 separately: reference loading sequence unchanged, peak within 30%, event-window impulse within 5%, total integral within 0.5% of `m*g*0.2 s`. Settings are diagnostic, not supported user options. |

For free flight, each component obeys `v=v0+g*t` and
`x=x0+v0*t+0.5*g*t*(t+dt)` under the chosen integrator. Only the Z component has
non-zero gravity. For vertical initially slack cases the fixed event window begins
at the continuous ballistic crossing
`(-v_radial + sqrt(v_radial² - 2*g*initial_extension_m))/g`, with positive `g=9.81`,
and ends 0.1 s later. For the preloaded unload case it is `[0, 0.1 s]`.
Intersect each native-force interval with these fixed windows, including fractional
boundary intervals. This avoids comparing different physical durations or confusing
force with impulse. Gravity contributes `mass * gravity_vector * duration` to net
momentum. No other applied forces are present.

The peak is a sampled **model force in N**. Its interval integral is a **tension
impulse in N s**; its direction can change during swing. Net COM momentum change
also includes gravity and is generally different from that integral. None is a
calibrated rope impact or damage prediction.

The first candidate (up to 0.1 m/s, 1 s, 1–2 ms) failed predeclared sensitivity
checks. In the 0.4 mm / −0.1 m/s unload case, 2-to-1 ms refinement changed peak
force by about 13%, above the 10% coarse-step screen. Altered regularisation also
introduced an initial unloaded interval. Reducing speed to 0.08 m/s preserved the
reference sequence, but 1-to-0.5 ms still changed its peak by about 6%, above the
5% fine-step criterion. These failures led to the shorter timestep bound.

Further 1 s runs at 0.25 ms failed the original 2 µm settled-compliance and
0.1 mm/s speed criteria: the slack-release cases reached about 6 µm bias and
0.196 mm/s residual speed; 0.125 ms worsened them to about 9 µm and 0.29 mm/s.
Both devices showed the same pattern. During settling, displacement per step can
fall below float32 coordinate resolution; Newton transfers reduced coordinates
back into the native solver every step. Reducing the timestep alone does not cure
that precision floor. Thus transition support stops at 0.2 s, retaining the pinned
baseline and all original taut settling criteria. The finer 0.125 ms runs are
out-of-envelope diagnostics, not extra supported settings. Longer transition runs,
other lengths/gravity and calibrated impact claims remain unverified.

## PR 4 separate actuation family

The [actuation guide](suspension-actuation.md) defines the finite-mass support,
native velocity servo, command limits, instantaneous lowering/force references
and extended checkpoint inventory. Its Euler integrator and two-mass compliance
reference apply only to that new scene. This fixed-anchor scene retains its
original solver, tolerances and taut/transition envelopes. PR 0's pose-driven
intermittent-loading evidence remains historical and distinguishable below.

## Verification record

### PR 3 checkpoints, 11 December 2026

The [checkpoint contract and verification record](suspension-checkpoints.md) records
CPU and GPU replay/restoration separately, the state inventory, capture/force timing,
fresh/divergent destinations and retained evidence. No PR 2 physical envelope,
solver setting or reference tolerance changed. Earlier findings remain below.

The PR 2 [repository audit](../distribution.md#repository-audit-10-december-2026) rechecks
these physical references through native and pinned-container wheels and records
packaging, input-contract and documentation improvements. The PR 0, PR 1 and PR 2
results below remain historical evidence with their original counts and tolerances.

### PR 2 verification, 10 December 2026

Verified from `feat/suspension-transitions`, based on updated `main` at `a2cf608`
(the merged PR 1, GitHub #20). The tree was clean before work. No dependency or
container baseline changed. Linux x86-64, AMD Ryzen 7 7700X, NVIDIA GeForce RTX
5070 Ti, driver 595.99.02; native Python 3.12.15/NumPy 2.5.5, pinned-container
Python 3.12.3/NumPy 2.5.1. Both environments retain Newton 1.6.1, Warp 1.17.0 and
MuJoCo/MuJoCo Warp 3.12.0. The Isaac image digest is the same as PR 1 below.

| Check | Outcome |
| --- | --- |
| Host pytest, including historical experiment tests | 195 passed, 145 environment/installed-wheel skips |
| Native configuration, original taut references, transition references and original runtime checks, both devices | 151 passed |
| Native recorder/CLI and all runtime failure checks, both devices | 57 passed |
| Fresh base wheel, outside checkout | 174 passed, 132 physics skips; optional engines absent |
| Fresh native CPU wheel | 240 passed, 66 GPU skips |
| Fresh native GPU wheel | 240 passed, 66 CPU skips |
| Pinned-container source suite, both devices | 335 passed, 5 installed-wheel-only skips |
| Pinned-container CPU wheel, inherited engine | 240 passed, 66 GPU skips |
| Pinned-container GPU wheel, inherited engine | 240 passed, 66 CPU skips |
| Ruff lint/format | Pass, 61 Python files |
| Compose configuration and development-image rebuild/installed CLI help | Pass |
| Strict MkDocs and desktop/mobile rendered guide inspection | Pass; section anchors/tables inspected, no browser errors |

The overlapping native selections are separate command outcomes, not additive
counts of unique tests. Enabled device cases never skip missing engines/devices.
The first sandbox attempts lacked GPU, Docker socket or cache access; authorised
reruns passed. Container wheel installation used `--inherit-engine --no-deps`
(the latter is applied internally), preserving the image's engine packages.

The following final recorded cases use 1 kg, 1 m, vertical motion, 0.5 ms steps
and 0.2 s duration. Up/down identify initial COM motion; radial speed is positive
outwards. Native tension is exactly zero in demonstrably slack input stages.

| Initial state | Peak N, CPU / GPU | Total tension impulse N s, CPU / GPU | Net vertical momentum change kg m/s, CPU / GPU |
| --- | --- | --- | --- |
| −10 mm, upward 0.08 m/s | 51.771681 / 51.771740 | 1.882087434 / 1.882088530 | −0.079912127 / −0.079912126 |
| −10 mm, downward 0.08 m/s | 52.481755 / 52.481899 | 2.041827250 / 2.041828437 | 0.079827742 / 0.079827742 |
| +0.4 mm, upward 0.08 m/s | 11.999609 / 11.999612 | 1.882023150 / 1.882023160 | −0.079976924 / −0.079976927 |

Gravity impulse is **−1.962 N s** in each row. The largest per-interval velocity
balance residual in these six records is 2.46e-8 m/s, below the 2e-6 m/s criterion.
Maximum extensions are respectively 3.319, 3.409 and 0.410 mm. Initial tension and
loading are unavailable in all records. First loading from slack is bracketed by
[53.5, 54.0] ms for the upward launch and [37.5, 38.0] ms for the downward launch.
The preloaded case has a measured first force about 2.202 N, unloads in
[7.0, 7.5] ms and reloads in [14.0, 14.5] ms. These brackets agree between the two
verified devices; this is not a cross-device exactness promise.

At 0.25 ms the CPU peaks are 51.559903, 51.635621 and 12.339973 N; GPU differs
by less than 0.00015 N. The largest coarse/fine relative peak difference is 2.76%,
below 5%. The fixed event-window and total impulses pass their separate criteria.
Changing the 20 ms regularisation time constant to 16 ms raises the downward-slack
peak from 52.48 to 63.54 N, about 21.1%, despite the small impulse variation.
This numerical-model sensitivity is material and explicitly rules out calibrated
physical peak-load claims. The rejected coarser/longer candidates are described
above, not counted as successful supported runs.

TDD evidence under `outputs/suspension-transitions/` includes the expected absent
initial-condition/sample-field failures and missing CLI/CSV field failures,
followed by passing implementations. One fault-injection test originally changed
only `body_q`; the reduced-coordinate solver consumed `joint_q`, so the intended
fault did not occur. The corrected test corrupts the actual input before a real
engine step and verifies rejection of force attributed to recorded slack geometry.
No mocked physics supplies a physical reference.

Exact verification commands (redirect stdout/stderr under `outputs/` as needed):

```bash
.venv/bin/python -m pytest -q
BRICS_RUN_CPU_TESTS=1 BRICS_RUN_GPU_TESTS=1 .venv/bin/python -m pytest tests/test_pendulum_inputs.py tests/test_pendulum_reference.py tests/test_pendulum_transitions.py tests/test_pendulum_runtime.py -q -s
BRICS_RUN_CPU_TESTS=1 BRICS_RUN_GPU_TESTS=1 .venv/bin/python -m pytest tests/test_cli_pendulum.py tests/test_pendulum_recording.py tests/test_pendulum_runtime.py -q
.venv/bin/ruff check .
.venv/bin/ruff format --check .
uv run --locked --extra newton --group docs mkdocs build --strict
.venv/bin/mkdocs serve --dev-addr 127.0.0.1:8768
uv run --no-sync python scripts/check_wheel.py
uv run --no-sync python scripts/check_wheel.py --device cpu
uv run --no-sync python scripts/check_wheel.py --device cuda:0
docker compose --profile isaac config --quiet
docker compose run --build --rm -T brics-dev
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 python -m pytest -q
uv build --wheel --out-dir dist/suspension-transitions
docker compose run --rm -T --no-deps brics-isaac-lab python scripts/check_wheel.py --wheel dist/suspension-transitions/brics-0.1.0-py3-none-any.whl --device cpu --inherit-engine
docker compose run --rm -T --no-deps brics-isaac-lab python scripts/check_wheel.py --wheel dist/suspension-transitions/brics-0.1.0-py3-none-any.whl --device cuda:0 --inherit-engine
```

The first native selection reported 151 before the five new fault cases per device
were added; rerunning that selection now includes those additional ten cases. The
57-case recorder/runtime selection and final container/wheel suites include them.
The last two commands exercise the same inherited-wheel workflow as
`scripts/test-gpu-wheel`, using the explicitly retained wheel.

Local predeclared protocols, exploratory sources/full trajectories, failed attempts,
final six CSV/JSON runs, summaries and rendered screenshots remain untracked under
`outputs/suspension-transitions/`. The reference records from functional implementation `2f9d9d5`, before
documentation-only edits, identify imported source SHA-256 `8cc6b88b76b07f3f7bb957668c936d39421f2686a37dacb1b4275ed0a6d08925`.
Representative trajectory hashes:

```text
slack-down-cpu/trajectory.csv a5f80e3899c3d86035b85517bf41ed6b2cb6948f870a38b397c302ad98a24f68
slack-down-gpu/trajectory.csv ffd8371db306866732fdc0298d440f95b5e46af6452da17c8fba7ef2ca191ec0
unload-cpu/trajectory.csv 0f5d3754babc0b855127603ccfadf96b8836d80bc6fb2d6cdb9bbbae2e3ed4ee
unload-gpu/trajectory.csv 45ef89cae9005a69de5a8be136fb877cf99c7062a277da9ad871f148b6c03cc8
```

### PR 1 historical verification, 10 December 2026

Verified on 10 December 2026 on Linux x86-64, AMD Ryzen 7 7700X and NVIDIA
GeForce RTX 5070 Ti, driver 595.99.02. Native wheels used Python 3.12.15 and locked
NumPy 2.5.5. The pinned Isaac image retains Python 3.12.3 and NumPy 2.5.1;
its packages were inherited without upgrades. Both use Newton 1.6.1, Warp 1.17.0
and MuJoCo/MuJoCo Warp 3.12.0. GPU metadata records CUDA toolkit 12.9 and driver
API 13.2. The image is
`nvcr.io/nvidia/isaac-lab@sha256:d47169952b55effb46dba8f79761d381532b521561ecba38a3019adc7648884b`.

| Check | Exact outcome |
| --- | --- |
| Host pytest, including experiment tests | 164 passed, 79 environment/installed-wheel skips |
| Native pendulum references and runtime failures, CPU and GPU enabled | 36 passed |
| Native pendulum CLI checks, both devices enabled | 12 passed |
| Fresh native base wheel | 143 passed, 66 physics skips; all four engine modules absent |
| Fresh native CPU wheel | 176 passed, 33 GPU skips |
| Fresh native GPU wheel | 176 passed, 33 CPU skips |
| Pinned-container source suite, CPU and GPU enabled | 238 passed, 5 installed-wheel-only skips |
| Pinned-container CPU wheel | 176 passed, 33 GPU skips |
| Pinned-container GPU wheel (`scripts/test-gpu-wheel`) | 176 passed, 33 CPU skips |
| Ruff lint and format | Pass; 60 Python files formatted |
| Compose configuration, development-image rebuild and installed CLI help | Pass; `pendulum` is listed |
| Strict MkDocs build and local browser inspection | Pass; desktop/mobile views, section anchors and tables inspected; no browser errors |

Native baseline measurements below use 1 kg, nominal 1 m, 9.81 m/s², the declared
preload and settings. Hang summaries include every sample from 1.5 to 2 s.

| Quantity | CPU (MuJoCo C) | GPU (MuJoCo Warp) |
| --- | ---: | ---: |
| Settled mean extension | 0.367403030 mm | 0.367403030 mm |
| Settled tension range | 9.810000419–9.810000420 N | 9.810000420–9.810001373 N |
| Maximum settled COM speed | 0.00728644 mm/s | 0.00728501 mm/s |
| Swing period, 4 ms | 2.006743015 s | 2.006742897 s |
| Swing period, 2 ms | 2.006753884 s | 2.006753854 s |
| Swing period, 1 ms | 2.006756672 s | 2.006756573 s |

The compliance/amplitude-corrected period is approximately 2.006748493 s. The finest
result differs by about 0.00041%; the remaining difference is not evidence that the
simulation should converge to the uncorrected 2.006066681 s ideal. Successive period
differences fall from about 10.9 µs to 2.8 µs. The measured extension is 0.221 µm above the independent 0.367182 mm
equilibrium prediction. That bias and residual speed fit the declared float32
transfer budget. These checks establish
numerical reference behaviour in this bounded scene, not calibration against a rig,
long-duration energy conservation, exact replay or complete checkpoint restoration.

TDD evidence is retained locally: the dependency declaration test failed because
MuJoCo was missing; scene tests failed with the absent module; recorder/CLI tests
failed with absent entry points; a negative-force diagnostic test failed before the
raw value was included. Each increment was implemented and verified before commit.
The first GPU refinement run also exposed an over-strict cumulative-clock check at
step 5969. The final check verifies each native increment and all refinement runs
pass. Sandbox cache/GPU restrictions were resolved by authorised execution; they
were not treated as skipped physics passes.

Reproduce using the README installation and fresh output directories:

```bash
uv run --no-sync pytest -q
BRICS_RUN_CPU_TESTS=1 BRICS_RUN_GPU_TESTS=1 uv run --no-sync pytest tests/test_pendulum_reference.py tests/test_pendulum_runtime.py -q -s
BRICS_RUN_CPU_TESTS=1 BRICS_RUN_GPU_TESTS=1 uv run --no-sync pytest tests/test_cli_pendulum.py -q
uv run --no-sync ruff check .
uv run --no-sync ruff format --check .
uv run --locked --extra newton --group docs mkdocs build --strict
uv run --no-sync python scripts/check_wheel.py
uv run --no-sync python scripts/check_wheel.py --device cpu
uv run --no-sync python scripts/check_wheel.py --device cuda:0
docker compose --profile isaac config --quiet
docker compose run --build --rm -T brics-dev
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 python -m pytest -q
uv build --wheel --out-dir dist/pendulum-reference
docker compose run --rm -T --no-deps brics-isaac-lab python scripts/check_wheel.py --wheel dist/pendulum-reference/brics-0.1.0-py3-none-any.whl --device cpu --inherit-engine
./scripts/test-gpu-wheel
```

The wheel check copies tests outside the checkout and checks module locations,
installed CLI execution and dependency isolation. Thus the wheel results include
this supported pendulum, unlike PR 0's experiment-only checks.

Local logs, screenshots, hang records and summaries are under
`outputs/pendulum-reference/` and remain untracked. The hang CSVs use imported-code
SHA-256 `de5d0d90164777e26bb74d3f53c218ab565edce9feaf617046faa879d69f1f4b`.
Their trajectory hashes are:

```text
hang-cpu/trajectory.csv a8987bd2cab634eecd67949497a6ed8fb61ae52b2ec6f76ce3cfd33bb9df1e2c
hang-gpu/trajectory.csv 5a27efa7c8caa0c0194111a5576d9e7cdda7cc2818438d9033e1d19b05196ccd
```

## PR 3 handoff (historical)

At the PR 2 handoff, checkpoint machinery and new determinism claims remained
unimplemented. The following requirements are retained as historical context;
the [PR 3 record](suspension-checkpoints.md) states what is now verified. Inventory the
selected solver's complete continuation state on CPU and GPU: Newton reduced
coordinates/velocities and force buffers, native MuJoCo/MJWarp warm starts and
integration/control state, applied forces, time, solver step/update counters and
any caches that affect continuation. Determine what is necessary by controlled
restoration tests; a copied Newton `State` or matching observed replay is insufficient.

Restore into a fresh destination and after a divergent branch. Compare full
continuations through swing, unloading and re-tension, including native force,
separate timestamps, classification and transition brackets. Preserve requested
settings and distinguish public step-index time from the native clock. Test
unavailable initial force deliberately when choosing checkpoint observation semantics.
Characterise float32 transfer effects before extending the short transition envelope.
Contact restoration stays a separate PR 6 gate; no actuation, wind or safety gate
is closed here.

## PR 1 handoff (historical)

This handoff describes the PR 1 state before the transition implementation above.

The supported scene intentionally rejects slack and re-tension. PR 2 must define
bounded initial states and transitions, activation/slack thresholds, conditional
damping semantics, timestep/regularisation sensitivity, force/impulse acceptance
and failure handling. Test the nominal-radius device boundary explicitly. PR 0's
short slack and impact runs are screening evidence, not a supported envelope.
Reopen the tendon choice if the bounded transition checks fail.

Moving support remains deferred: the PR 0 mocap construction produced intermittent
loading. PR 3 owns replay/probe reuse and solver-specific checkpoint completeness;
exact observed replay does not establish restoration. Keep the later contact,
actuation and safety gates open.

## PR 0 investigation (historical)

The following findings were recorded before the supported scene existed. Dependency
and implementation statements describe that earlier state. PR 0 was squash-merged
as `f036713` (#19), and PR 1 branches from that updated main.

### Recommendation

Provisionally use **Newton's MuJoCo upper-limit spatial tendon** for PR 1's fixed-anchor
scene. It passes the static, small-swing and slack screening cases on the tested CPU
and GPU paths, and supplies a unilateral constraint within the solver that will own
later contact. Keep the explicit spring as a comparison and fallback. The joint is
a useful taut reference, but cannot represent a tension-only line.

This is a scene implementation recommendation, not a new backend ADR. PR 2 retains
the decision gate for a bounded slack/re-tension envelope. In particular, do not
promote the kinematic-anchor construction or the re-tension peaks below into validated
capabilities. The simple GPU throughput also leaves a substantial performance question
for a future batched consumer.

Newton 1.6.1 exposes this through imported spatial tendons, not a separate sling API.
Its distance joint is not an alternative here: the MuJoCo conversion drops that
constraint. The [versioned Newton solver guide](https://newton-physics.github.io/newton/1.6.1/solvers/mujoco.html)
documents these mappings. The existing BRICS `newton` extra lacks `mujoco` and
`mujoco-warp`; the pinned Isaac container already contains both at 3.12.0. PR 1 must
add and lock the required dependencies and repeat fresh-install checks. No dependency
declarations changed in PR 0.

### Models and predeclared checks

The protocol and source live in `experiments/suspension_solver/` in the checkout.
They are unsupported experiment code, excluded from the installed package. The
protocol was written before the comparison runs. The investigation was bounded to
approximately one hour; checkpointing, batching, servo design and contact were excluded.

All candidates use a 1 kg rigid payload, nominal 1 m line and gravity 9.81 m/s²,
world +Z up, no contact and no drag. Tendon and spring attach at the COM, leaving
orientation dynamically irrelevant. The joint constrains planar motion and payload
orientation. Its bob inertia is 0.004 kg·m²: its reference period is
`2*pi*sqrt((m*L**2 + I)/(m*g*L))`, not the point-pendulum formula.

| Candidate | Realisation | Force channel in this spike |
| --- | --- | --- |
| Tendon | `SolverMuJoCo`; upper length limit 1 m; spring, unconditional damping and friction loss zero; `solreflimit=(0.02,1)`, `solimplimit=(0.9,0.95,0.001,0.5,2)`; implicitfast, Newton solver, 100 iterations, tolerance 1e-8 | Native `qfrc_constraint` projected towards the anchor; the tendon is the sole constraint. This is a net-force projection, not a direct per-tendon multiplier. |
| Joint control | `SolverFeatherstone`; revolute joint, no drive, damping or armature; mass matrix updated every step | Radial `body_parent_f`; equilibrium reaction, dynamic inverse-dynamics diagnostic |
| Unilateral spring | `SolverSemiImplicit`; 20,000 N/m, 100 N·s/m radial damping; angular damping zero | Actual force applied through `State.body_f` at the COM |

The spring's entire force law is gated by separation `r > L`, then clipped to
`max(0, k*(r-L) + c*radial_relative_speed)`. This excludes damping force while
slack and excludes compression. Its equilibrium extension is `m*g/k`; it cannot
be described as an inextensible line. Tendon regularisation also permits extension.
The [MuJoCo 3.12.0 tendon reference](https://mujoco.readthedocs.io/en/3.12.0/XMLreference.html#tendon-spatial)
is the applicable upstream reference, rather than documentation for a newer release.

The hang screen uses the final 0.5 s of a 2 s run: force within 1% of weight,
speed below 1 mm/s and extension below 1 mm. Swing starts at 0.05 rad and runs
6 s; its interpolated downward-crossing period must be within 0.25% of the
appropriate small-angle reference. These are numerical screening tolerances,
not measured rig tolerances. Hang, swing, unloading and re-tension run at 4, 2
and 1 ms. Slack tests start at 0.8 m with vertical velocity ±1 m/s for 0.05 s:
force must be exactly zero and position/velocity must agree with semi-implicit
free fall within 1e-5 in their respective SI units.

Endpoint poses and velocities have `time_s`. The recorded force describes the
last integration interval's input stage, identified by `force_time_s`; the initial
force is unavailable, not invented. Prescribed anchor poses have `anchor_time_s`:
the tendon holds the interval-start pose, while the spring evaluates its prescribed
anchor at the endpoint when reporting geometry. Experiment quaternions use Newton's
native local-to-world `x,y,z,w` order, explicitly distinct from the proposed public
scalar-first pose contract. PR 1 must make its own public conversion deliberate.

### Comparison results

Both devices completed 43 cases and explicitly rejected nine inapplicable joint
cases. No engine run failed. Completion is separate from screening acceptance:
the joint fails the compression screen and the moving GPU tendon has small negative
projected-force residuals, retained below rather than clipped.

The following are the 2 ms results. CPU/GPU values agree at the displayed precision
except where shown; they are not claimed to be identical across devices.

| Measurement | Tendon | Joint control | Unilateral spring |
| --- | --- | --- | --- |
| Settled vertical force | 9.810 N | 9.810 N | 9.810 N |
| Settled extension | 0.3676 mm | 0 mm | 0.4904 mm |
| Period error against the relevant small-angle reference | +0.0342% | +0.0155% | +0.0401% |
| Slack, both initial velocity signs | Zero force; free-fall checks pass | Initial state rejected: impossible at fixed radius | Zero force; free-fall checks pass |
| Reversed gravity | Unloads, zero force | −9.810 N: compression | Unloads, zero force |
| Fresh-model swing replay, CPU and GPU separately | Exact recorded values | Exact recorded values | Exact recorded values |
| Fresh-model re-tension replay, CPU and GPU separately | Exact recorded values | Unsupported | Exact recorded values |
| Suitable unilateral candidate? | Yes for further validation, with declared regularisation | No; taut reference only | Yes as an explicitly elastic model |

The new tendon hang measurement is about 0.37 mm, but that conclusion comes from
this Newton experiment, not reuse of the old MuJoCo result.

#### Timestep refinement

GPU periods in seconds are below; CPU differences are below 0.3 microseconds at
these displayed settings. Each successive timestep difference shrinks. The
small-angle ideal is not the exact limit for a finite swing or a compliant line.

| Candidate | 4 ms | 2 ms | 1 ms | Small-angle reference |
| --- | ---: | ---: | ---: | ---: |
| Tendon | 2.006742914 | 2.006753709 | 2.006756693 | 2.006066681 |
| Joint control | 2.010375666 | 2.010385482 | 2.010387751 | 2.010074810 |
| Spring | 2.006860115 | 2.006870698 | 2.006872920 | 2.006066681 |

At 0.05 rad, the leading finite-amplitude correction alone is approximately
`angle**2/16 = 0.015625%`. Compliance adds another source of period bias. Thus,
demanding monotonically decreasing error against the *unmodified* small-angle
formula would be an incorrect convergence test. At 2 ms, the late/early maximum
angle ratios are within 1.2e-5 of unity over this short run; that does not establish
long-duration energy conservation.

There is also a device-sensitive activation boundary: at the first swing interval
the CPU tendon projection is approximately 8.818 N while GPU reports zero. Rounding
the nominal-radius initial state changes limit activation. Later periods agree
closely. PR 1 must define its initial/preloaded state and initial force availability;
PR 2 must test the slack boundary explicitly. Exact replay within a device does not
remove this model/precision issue.

#### Re-tension and prescribed anchor motion

For release from rest at radius 0.8 m, the GPU peak model forces are:

| Candidate | 4 ms | 2 ms | 1 ms | Changed setting at 1 ms |
| --- | ---: | ---: | ---: | ---: |
| Tendon | 195.3 N | 212.8 N | 210.3 N | 417.0 N with time constant 0.01 s |
| Spring | 219.7 N | 255.3 N | 246.4 N | 336.5 N with stiffness 40,000 N/m |

At 1 ms the baseline maximum extension is 14.13 mm for the tendon and 8.88 mm
for the spring. The full 1 s integrated tensile force is approximately 9.81 N·s
for each vertical release, consistent with ending near rest after starting at
rest under gravity. This is an interval model-force integral, not a calibrated
impact impulse or damage measure. Finite trajectories and non-negative force in
these cases do not establish an adequate operating envelope. PR 2 still needs
bounded transitions and justified sensitivity limits.

The prescribed anchor descends at 50 mm/s. During the final 0.5 s:

- Tendon mean payload speed is about 50.041 mm/s downward, but instantaneous
  speed reaches 87.08 mm/s. Force ranges from approximately zero to 17.25 N;
  its mean is 9.7725 N. CPU has exactly zero projected force in 30% of samples;
  GPU in 26%. These are **zero-force fractions**, not geometric slack labels.
- The GPU projected-force channel also reaches approximately −0.954 micro-N,
  failing the predeclared strict no-compression screen. Preserve the residual;
  PR 1 needs a direct tendon-limit force channel and an independent force-balance
  check rather than silently clipping this projection.
- Spring mean payload speed is 49.982 mm/s downward, with force 9.8085–9.8121 N
  and no unloaded samples in that window. It receives the prescribed anchor
  velocity in its relative-speed law; the tendon mocap construction receives
  pose only. This is a construction comparison, not proof that one solver's
  actuated support is superior.

A follow-up diagnostic read the native tendon-limit constraint multipliers on both
devices. **None was negative.** All 26 negative GPU projections occurred with exactly
zero native multiplier. MJWarp 3.12.0 reconstructs `qfrc_constraint` by subtracting
smooth force and residual terms from its mass/acceleration product; cancellation
explains the small negative projection. The largest GPU projection/multiplier
difference was 5.04e-5 N. The native channel gives a settled zero-force fraction of
**30% on both devices**, confirming intermittent loading while resolving the apparent
compression. The original v2 screening failure is retained. PR 1 should identify the
named tendon and filter active constraint rows by type and tendon ID; assuming the
first row is tension will fail once other constraints or contact appear.

An earlier probe implementation changed only Newton `body_q`, which MuJoCo
discarded for its fixed root. An explicit requested-versus-realised regression
failed before the correction. The measured construction updates native mocap
input and the matching Newton fixed-joint transform; actual anchor positions
now track their stated input time within 4e-9 m. Its held final pose is −0.0999 m
at 1.998 s, rather than the next command of −0.1 m at 2 s. The failed construction
and first CPU run remain in local outputs and are not used in the tables.

#### Throughput ballpark

One world, sequential Python calls, no CUDA graph, fixed anchor, 2 ms timestep.
Rates are medians of three 500-step repeats after 50 warm-up steps; compilation
and model construction are excluded, CUDA is synchronised at timing boundaries,
and a finite state is checked outside each timed repeat. Observation includes
copying pose, velocity and force to Python. It excludes JSON writing and metric
analysis, so these are not complete recorder or training-pipeline rates.

| Candidate | CPU step/s | CPU step + observation/s | GPU step/s | GPU step + observation/s | Simulated s/wall s with observation, CPU / GPU |
| --- | ---: | ---: | ---: | ---: | ---: |
| Tendon | 5,598 | 5,020 | 580 | 538 | 10.04 / 1.08 |
| Joint control | 4,205 | 3,994 | 3,528 | 2,688 | 7.99 / 5.38 |
| Spring | 15,644 | 14,523 | 12,644 | 7,321 | 29.05 / 14.64 |

The tendon CPU result uses **MuJoCo C**, while GPU uses **MuJoCo Warp**, through
Newton's solver interface. They are distinct execution paths. These tiny worlds
expose GPU launch overhead; they do not rank batched simulation performance. The
spring's cost must also be judged at a timestep stable for the eventual stiffness,
not only by steps per second.

#### Determinism scope

Two fresh-model runs compare all recorded positions, quaternions, linear/angular
velocities, anchor data and force values with zero numerical tolerance. All five
applicable comparisons per device are exact: 3,001 samples for each swing and
501 for each unilateral re-tension. This is observed-trajectory numerical
equality, not a byte-level comparison of hidden state, a cross-device guarantee
or evidence of checkpoint completeness. No restore or batch-invariance test is
claimed in PR 0.

PR 3 must inventory the selected solver's state as well as Newton `State`.
MuJoCo owns warm-start buffers and other integration/control state separately;
Featherstone also owns caches and counters. Restore into a fresh destination and
after a divergent branch, then compare the continuation. Restore through swing
does not close the restore-through-contact gate in PR 6.

### Reproduction and verification record

Reference environment: Linux x86-64, AMD Ryzen 7 7700X, NVIDIA GeForce RTX 5070 Ti,
driver 595.99.02, Python 3.12.3, Newton 1.6.1, Warp 1.17.0, MuJoCo/MuJoCo Warp
3.12.0 and NumPy 2.5.1. CUDA toolkit 12.9 and driver API 13.2. The existing image is
`nvcr.io/nvidia/isaac-lab@sha256:d47169952b55effb46dba8f79761d381532b521561ecba38a3019adc7648884b`.
The per-device environment records include source hashes and GPU identity.

From the checkout, using new output directories:

```bash
python -m pytest experiments/suspension_solver/test_analysis.py experiments/suspension_solver/test_metrics.py
docker compose run --rm -T --no-deps brics-isaac-lab python -m pytest experiments/suspension_solver/mujoco_reference_cases.py -q
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 python -m pytest experiments/suspension_solver/test_spring.py -q
docker compose run --rm -T --no-deps brics-isaac-lab python -m experiments.suspension_solver.run --device cpu --output-dir outputs/suspension-spike/cpu-reproduction
docker compose run --rm -T --no-deps brics-isaac-lab python -m experiments.suspension_solver.run --device cuda:0 --output-dir outputs/suspension-spike/cuda-reproduction
docker compose run --rm -T --no-deps brics-isaac-lab python -m experiments.suspension_solver.force_diagnostic --output outputs/suspension-spike/force-diagnostic-reproduction.json
```

Canonical local evidence is `outputs/suspension-spike/cpu-v2/` and `cuda-v2/`:
each contains environment data, full trajectories, replay trajectories, per-case
metrics and `report.json`. Raw generated results remain untracked by repository
policy. Report hashes:

```text
cpu-v2/report.json  6d2ce9610ea7bc120abe97bcce2b555e685824104648b4057f5cececd503852e
cuda-v2/report.json ee4e2d66b3b70ca68e8173332813d81053ecc2a40f6cc3827684bc6ae093f35a
force-diagnostic-v2.json 42b7fa42a1ade4bd81b8a99d24a2ea22ca9ee36c907c073026074a98fa6fc0a5
```

TDD evidence: measurement and force-law tests first failed with absent
implementations, then passed. The moving-anchor test additionally caught an actual
backend mapping error. Three report regressions were reproduced before fixes:
unavailable impulse incorrectly becoming zero, a settled hang screen including
startup overshoot, and a stationary anchor lacking a failed tracking check.
The final analysis/report tests pass 14 cases and native force extraction passes
five; spring tests pass 15 with both
devices enabled; explicit tendon/joint references pass nine CPU/GPU cases.
The completed verification record is:

| Check | Result |
| --- | --- |
| Ruff lint and formatting | Pass |
| Host pytest | 105 passed; 43 environment/installed-wheel skips |
| Pinned-container source suite, CPU and GPU enabled | 145 passed; three installed-wheel-only skips; explicit tendon/joint references separately pass nine cases |
| Fresh native base wheel | 82 passed; 32 physics skips |
| Fresh native CPU wheel | 98 passed; 16 GPU skips |
| Fresh native GPU wheel | 98 passed; 16 CPU skips |
| Pinned-container GPU wheel | 98 passed; 16 CPU skips |
| Compose configuration; development-image build and installed CLI help | Pass |
| Strict MkDocs build and local served-page inspection | Pass |

Native wheel checks used Python 3.12.15 and locked NumPy 2.5.5; the pinned
container retains the versions above. Wheel checks exercise supported free fall,
not these uninstalled experiments. The initial sandbox-blocked wheel attempt is
retained in the local log; the subsequent authorised checks passed. No supported
package code or dependency versions changed.

### Changes to the proposed PR sequence

1. **PR 1:** say fixed *nominal* length with declared compliance. Keep the COM
   attachment and explicit force timing; a rigid joint would require the
   physical-pendulum reference. Add the solver dependencies and initial-state
   contract. Do not close the roadmap row before its later command/determinism
   requirements exist.
2. **PR 3:** require a solver-specific complete checkpoint, not simply a copy of
   Newton `State`. Separate the swing and contact continuation gates.
3. **PR 6:** include a minimal receiving fixture; a ground plane alone cannot
   supply PR 7's clean seating and rim strike. Contact timing, grazing, initial
   overlap and competing events are substantial remaining scientific work.
4. **PR 7:** include S0's forbidden-pair collision and phase-aware clearance,
   so permitted support contact is not automatically labelled unsafe.

The single-line-first scope and PR 4/5 parallelism remain sensible. No general
runner, universal backend adapter, safety schema or production pendulum code was
added by this spike.
