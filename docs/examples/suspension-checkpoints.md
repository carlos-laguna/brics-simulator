# Suspension replay and checkpoints

**PR 3, 11 December 2026.** The [fixed-anchor suspension](pendulum.md) supports
bounded, solver-specific in-memory continuation on CPU and GPU. This extends the
PR 2 scene without changing its physics, numerical settings or operating envelope.
Replay and restoration are separate checks. PR 3 does not establish actuation,
wind, contact, batching, persistence or portability. The later
[PR 4 actuated continuation](suspension-actuation.md) has a separate construction,
non-zero control inventory and reference matrix. The [PR 5 wind continuation](suspension-wind.md)
adds non-zero external force evidence; this guide retains the PR 3 record.

## Python and CLI contracts

```python
from brics.examples.pendulum import (
    PendulumConfig,
    capture_pendulum,
    continue_pendulum,
)

config = PendulumConfig(device="cpu")
checkpoint = capture_pendulum(config, step_index=1500)
continuation = continue_pendulum(checkpoint)
assert continuation[0] == checkpoint.sample
assert continuation[-1].step_index == config.steps
```

`capture_pendulum` constructs the original scene and advances to the requested
absolute index. It accepts every boundary from zero through `config.steps`.
`continue_pendulum` constructs a fresh compatible destination. Its optional
`steps` argument counts **additional** steps; omission uses the remaining original
budget, and zero returns just the checkpoint sample. Each call returns a new list
of immutable samples. A checkpoint can be reused after its source or a previous
destination has completed or been destroyed.

The original configuration, selected initial-condition family and total step budget
stay attached to the checkpoint. Continuation cannot restart the clock, extend the
6 s taut or 0.2 s transition envelope, or reinterpret a currently taut transition
as a new taut-release episode. Public indices and timestamps remain absolute;
there is no continuation-local clock. The boundary sample is included. When joining
to a prefix, drop either the prefix's last sample or the continuation's first sample.
Do not count that boundary twice in an impulse calculation.

```bash
brics determinism --scene pendulum --device cpu --output-dir outputs/checkpoint-cpu
brics determinism --scene pendulum --device cuda:0 --destination divergent --output-dir outputs/checkpoint-gpu
brics determinism --scene pendulum --device cpu --initial-angle-rad 0 --initial-radial-velocity-m-s -0.08 --time-step-s 0.0005 --steps 400 --snapshot-step 15 --output-dir outputs/checkpoint-unload
```

The existing `brics determinism` invocation still selects free fall with its original
defaults and tolerance semantics. `--scene pendulum` selects the suspension; its
physical defaults match `brics pendulum`, and its default capture is `steps // 2`.
Set transition timestep and duration explicitly, as for the original scene.
The probe requires at least one remaining step; the standalone checkpoint API also
accepts the final boundary. Suspension comparisons require zero tolerance. A
non-zero legacy `--tolerance` is rejected, rather than applying one dimensionless
number to metres, radians, forces and seconds.

`PendulumProbeConfig(scene, snapshot_step, destination)` and `run_pendulum_probe`
live in `brics.pendulum_probe`. Destination `fresh` restores an independently built
scene. `divergent` first adds 0.02 m/s to the diagnostic destination's initial world-X
velocity and advances `min(37, original steps)` actual engine steps. It then restores
the checkpoint and compares the original remaining episode. This is an explicitly
recorded test intervention, not a public actuation interface or physical reference.
Tests additionally reuse already-advanced destinations and contaminate control and
solver work buffers before restoration.

## Capture, ownership and compatibility

Capture follows this completed sequence:

1. Clear Newton's current applied-body-force buffer.
2. Transfer controls and current reduced coordinates to the selected native solver.
3. Evaluate native dynamics/constraints and integrate one configured step.
4. Transfer native output into the following Newton state and evaluate Newton FK.
5. Swap current/following buffers, validate the native clock increment and sample.
6. Synchronise the device and copy the checkpoint's host values.

At step zero, construction and initial FK/sampling have completed, with no dynamics
step and no available tension. Capture and observation perform no forward dynamics,
warm-up or integration. Restore copies native state and reconstructs Newton body
state with FK; it does not recompute the cached force observation. At non-zero step
`k`, that observation still describes input-stage time `(k-1)*dt`, while endpoint
geometry describes `k*dt`. Recomputing force at the restored endpoint would answer a
different question even if subsequent motion happened to agree.

Snapshots hold immutable tuples/scalars, not borrowed NumPy or Warp arrays. GPU
capture and restore use explicit device synchronisation. The source is not retained.
Compatibility requires the originating process, same explicit device/identity,
representation revision, exact original configuration and compiled procedural model,
solver settings and pinned engine versions: Newton 1.6.1, Warp 1.17.0 and
MuJoCo/MuJoCo Warp 3.12.0. The model/settings signature includes the compiled MuJoCo
model, scene-owned backend description and resolved Warp determinism settings.
Native CPU state is preserved as float64; GPU state as float32, without transferring
through the other backend. Newton reduced coordinates remain their original float32
values. Native accumulated time is copied; it is never replaced by `k*dt`.

Model data remains private and unchanged during supported execution. No application
API exposes native handles or permits model mutation; private native mutation is
outside this contract. The compiled model signature rejects a changed model at
restore. MuJoCo process-global callbacks and a MuJoCo Warp control callback are
rejected for checkpoint use. Execution is sequential; concurrent threads, external
callbacks, custom plugins and altered Warp kernels are outside the supported
environment. No cross-device, cross-process, hardware or version portability is
implied. Pickling is explicitly refused; the private representation is not a file
format or an API for constructing checkpoints.

Invalid types/configuration fail before output or engine work where detectable at
the plain boundary. Invalid, altered, incomplete or incompatible snapshots are
rejected before destination writes. Rejected restores leave that destination usable.
Non-finite native snapshot values fail capture. An unexpected native write/stepping
failure preserves the original exception and marks the internal destination unusable;
it cannot silently continue from a partial operation. Public continuation uses a fresh
destination, so the same valid checkpoint remains reusable after such a failure.

## State inventory and transfer evidence

The installed pinned sources were inspected, including Newton's
`SolverMuJoCo.step`, `_apply_mjc_control`, `_update_mjc_data`, `_update_newton_state`
and reset implementation; MuJoCo's installed headers and versioned C stepping source;
and MuJoCo Warp's `support`, `forward`, `solver`, `io` and state types.
Source hashes and measured dimensions are retained in the local evidence directory.

The [Newton 1.6.1 solver guide](https://newton-physics.github.io/newton/1.6.1/solvers/mujoco.html)
describes the reduced-coordinate transfer boundary. The
[MuJoCo 3.12.0 state API](https://mujoco.readthedocs.io/en/3.12.0/APIreference/APIfunctions.html#mj-getstate)
and [MuJoCo Warp 3.12.0 API](https://mujoco.readthedocs.io/en/3.12.0/mjwarp/api.html)
are separate implementations. Their integration-state flags are useful components
of this scene checkpoint, not proof of a complete generic checkpoint.

| Category | Treatment and evidence |
| --- | --- |
| Newton current `joint_q`, `joint_qd` | Captured independently of native qpos/qvel. Newton uploads these at every step (`update_data_interval=1`), including CPU float32 transfer. Reconstructing them from native double state could change the input rounding. |
| Newton current `body_q`, `body_qd` | Derived by the same Newton `eval_fk` used after every ordinary solver step. Restored full continuations and every public pose/velocity component agree exactly. |
| Following Newton state | Output workspace. Reduced/body state is overwritten by native transfer/FK before it becomes current. A contaminated following coordinate buffer does not alter the tested continuation. |
| Newton `body_f` | Cleared by the scene before every step. It is not an accumulated input in this scene. Contaminating it before restore does not introduce an impulse. Optional body acceleration/parent-force and particle buffers are absent. |
| Newton controls | Capture/restore `joint_f`, `joint_target_q`, `joint_target_qd`, including currently unused targets. Stale non-zero destination joint forces are replaced and the resulting engine continuation remains exact. `joint_act` is not read by this solver path; there are no actuators. |
| Native integration inputs | Capture both backends' `INTEGRATION` vector, using their own get/set APIs and precision: time, qpos, qvel, warm start, applied generalised/Cartesian forces and fixed-anchor mocap pose. There are 51 scalar entries in this model. |
| Native warm start | `qacc_warmstart` is read by the next native constraint solve and updated during integration. It is preserved without disabling warm starts. Perturbation to 100 changes actual continuation in 12/21 CPU and 21/21 GPU exploratory cases. Some CPU cases choose the smooth solution instead; those passes do not justify omission. |
| Native `qacc`, factorisations and solver workspace | Rebuilt by the next full native forward/integration pipeline. No forward evaluation is inserted during restore. Source inspection plus stale-buffer and divergent-destination tests establish this bounded use. Solver iterations/residuals and diagnostic timers are outputs, not future inputs here. |
| Native constraint rows | The selected named-tendon force, availability and original force-stage time are preserved in the immutable boundary sample. Raw row work is rebuilt on the next ordinary step; old endpoint rows are not queried to construct a new observation. Stale row forces cannot alter either the cached observation or tested continuation. |
| Native controls, activation, history, equalities, userdata, plugin state | Applied-force channels and mocap are included even when zero/fixed. This constructed model has `nu=na=nhistory=neq=nuserdata=npluginstate=0`. No activated actuator/history/plugin claim follows. MuJoCo Warp does not implement plugin state. |
| Native clock, solver counter | Capture native time, Newton `_step` and application `previous_native_time`; preserve all three on restore. `_step` selects update cadence (always every step here). Exact final accumulated clocks are checked in addition to public trajectories. |
| Application history | Captured immutable sample supplies absolute step/time, cached force and the preceding endpoint geometry used by the next slack-force guard. Classification has no hysteresis; no longer history is required. Original config retains family and elapsed-budget authority. |
| Immutable model | Topology, mass/inertia, anchor, tendon, gravity, regularisation, integration/solver settings, timestep and construction mappings. Compatibility binds the original config and compiled model/settings; supported code never mutates them. |
| Excluded mechanisms | No contact geometry, sensors, random input, actuator dynamics, sleep state, batching or CUDA graph replay. Sleeping was already disabled in PR 2. It was not disabled to obtain passing checkpoints. |
| Outside an instance | Engine versions, device identity and scoped Warp determinism are part of compatibility. Global MuJoCo callbacks are rejected. Compilation caches contain code, not a scene's dynamic state. No concurrent/global-input restoration is promised. |

The native model has seven position coordinates, six velocity coordinates, three
bodies (including world), one mocap anchor and one tendon. Native data and Newton
data are not interchangeable copies. The CPU solver evaluates forward dynamics and
then `implicitfast`; GPU likewise calls full forward before implicit integration.
The native state API does not preserve Newton's input buffer, its update counter,
the public clock or cached application observation. Those are captured separately.

## Comparison and acceptance

The target, declared before experiments, is **exact numerical equality** within one
environment. All finite scalar values and vector/quaternion components must compare
equal. This accepts signed-zero equality and is not a byte-level/bitwise test.
No restoration tolerance is currently supported or needed. Agreement within a future
tolerance would require a separately justified restoration-error investigation;
the broad physical-reference budgets cannot be substituted.

Comparisons cover every public sample field: world COM position in metres,
scalar-first local-to-world quaternion components (dimensionless and sign-sensitive),
linear velocity in m/s, angular velocity in rad/s, line length in metres, tension in
newtons, force availability, both timestamps in seconds, step index and both labels.
Quaternion sign changes remain visible even though `q` and `-q` describe one rotation.
Per-field maxima use the largest component difference. Availability/index/label
differences are counted separately and cannot disappear behind a small numeric error.

Loading brackets use consecutive available loading labels and their force times;
initial availability is not an event. Geometry brackets use endpoint labels/times.
They are compared at one-step resolution without interpolation. First-divergence
diagnostics include the field, values, both absolute steps and both endpoint and
force timestamps. Non-finite samples or subtraction overflow on either side raise
an execution failure before aggregation, including in later rows. The same finite
subtraction helper now protects free fall; its existing deliberate clock omission
and legacy tolerance are unchanged.

The actual-engine matrix includes 6 s taut swing; 0.2 s initially slack motion at
both radial velocity signs; loaded upward motion through unloading and re-tension;
and nominal extension with offsets −10, −0.5, 0, +0.5 and +10 µm. Every case uses
independent replay, source capture without trajectory changes, fresh restoration,
divergent restoration and reuse of an advanced destination. Captures include zero,
first/final interior steps, halfway, final, and both sides of geometry/loading
changes. The full original remainder is compared, not only its endpoints.
Additional 0.25 ms cases exercise mass/angle corners and transition continuation.
This is a reference matrix, not exhaustive sampling of the continuous envelope.

Independent interval momentum and total vector impulse checks run on restored
continuations, using the preceding position for force direction. Their original
budgets remain 2 µm/s per interval and `1e-5 * mass_kg` N s per continuation. These
check physics/force interpretation; restoration equality itself has zero budget.
Original equilibrium, weight, swing, ballistic, timing and sensitivity tests remain.

## Records and failures

`probe.json` follows the existing schema-version-1 running/completed/failed lifecycle.
It records full probe/scene configuration, scene-owned backend metadata, code and
environment provenance, capture index/time, remaining steps, destination history,
comparison semantics and checkpoint compatibility/representation facts. Replay and
restore have separate maxima, transition results and first-divergence diagnostics.
`reference.csv`, `replay.csv` and `restored.csv` use the existing suspension schema,
with hashes and counts in the JSON. They are raw observation evidence, not checkpoint
dumps. Initial force cells remain empty, and no timestamps are rebased.

A completed mismatch has `passed: false` and exit 1. Missing dependencies/devices,
unsupported state, incompatible snapshots, non-finite data or output errors fail
execution; original exceptions remain available. Invalid CLI configuration exits 2
before output; help and passed probes exit 0. Existing directories are never reused.
Interrupted running records are not results. Optional engine imports stay at runtime.

For a [failed probe](../commands.md#inspect-a-failed-probe), distinguish
the requested capture from a returned checkpoint. Check the role and
step range before interpreting any advertised file.

## PR 3 verification record

Evidence is retained untracked under `outputs/suspension-checkpoints/`, separately
from PR 0, PR 1, PR 2 and the repository audit. The predeclared protocol, exploratory
script/results, TDD failures, source hashes, full recorded trajectories and verification
logs live there. CPU and GPU observations are separate; equality on each device is
not cross-device compatibility. The pinned dependency baseline is unchanged.

The exploratory native-state matrix had 21 captures per device: every unperturbed
restore matched exactly. A deliberately changed warm start was detectable in real
continuations as described above. An additional forward call happened to preserve
future samples in those experiments; this does not preserve the meaning of cached
input-stage force and was not adopted. Supported restore has no forward call.

The baseline was fetched `main` at `b29a074` (GitHub #21), including the repository
audit. Verification uses Linux x86-64, native Python 3.12.15/NumPy 2.5.5 and pinned
Isaac-container Python 3.12.3/NumPy 2.5.1, with NVIDIA RTX 5070 Ti and driver
595.112.07. This driver differs from the historical PR 2/audit record (595.99.02);
the new provenance records the actual environment, without a portability claim.
Engines remain Newton 1.6.1, Warp 1.17.0 and MuJoCo/MuJoCo Warp 3.12.0.
The Isaac image digest remains
`sha256:d47169952b55effb46dba8f79761d381532b521561ecba38a3019adc7648884b`.
Tools are uv 0.13.4, pytest 9.1.1, Ruff 0.17.1, mypy 1.19.0 and MkDocs 1.6.1.

The nine-family matrix uses these absolute capture indices. Except for swing
(2 ms, 3,000 steps), cases use 0.5 ms and 400 steps; mass is 1 kg and angle 0.05 rad.
Each checkpoint is restored into a fresh destination, an independently divergent
destination, and the already-advanced first destination. The original source has
completed before any of those restores. Total captures are 64 CPU and 63 GPU.

| Case | CPU captures | GPU captures |
| --- | --- | --- |
| Taut swing | 0, 1, 1500, 2999, 3000 | Same |
| −10 mm, −0.08 m/s (upward) | 0, 1, 107, 108, 109, 200, 399, 400 | Same |
| −10 mm, +0.08 m/s (downward) | 0, 1, 75, 76, 77, 200, 399, 400 | Same |
| +0.4 mm, −0.08 m/s (unload/re-tension) | 0, 1, 14, 15, 16, 28, 29, 30, 200, 399, 400 | Same |
| −10 µm, at rest | 0, 1, 2, 3, 4, 200, 399, 400 | Same |
| −0.5 µm, at rest | 0, 1, 2, 200, 399, 400 | Same |
| Nominal, at rest | 0, 1, 2, 3, 200, 399, 400 | 0, 1, 2, 200, 399, 400 |
| +0.5 µm, at rest | 0, 1, 2, 200, 399, 400 | Same |
| +10 µm, at rest | 0, 1, 200, 399, 400 | Same |

The nominal case's device-dependent activation bracket is retained, not averaged
away. Each device matches its own reference. Test review also strengthened the
divergent fixture: it now establishes a new divergent history **at every capture**,
rather than letting earlier restores turn it into an ordinary advanced destination.
Targeted native CPU/GPU and pinned CPU checks, and the pinned GPU installed-wheel
run, exercise this stronger fixture. No runtime or acceptance rule changed.

| Verification | Result |
| --- | --- |
| CPU independent replay | Exact numerical equality, all nine families |
| CPU fresh/divergent/reused continuation | All 64 captures exact through the entire remaining episode; native final clocks equal |
| GPU independent replay | Exact numerical equality, all nine families |
| GPU fresh/divergent/reused continuation | All 63 captures exact through the entire remaining episode; native final clocks equal |
| Capture/read isolation and restored interval momentum/total impulse | Pass on each device; no duplicated or omitted intervals |
| Original physical regression selection | 187 passed on CPU/GPU |
| Additional stale-state, warm-start, model, persistence and fine-step references | 12 passed; native write-failure/non-finite capture references: 4 passed |
| Host suite, including historical experiments | 331 passed; 216 explicitly disabled device/archive/installed-package checks |
| Pinned-container source, both devices enabled | 533 passed; 10 archive/installed-package skips; subsequent diagnostics: 7 passed |
| Base wheel, fresh engine-free environment | 312 passed; 201 explicitly disabled device/archive checks |
| Native CPU and GPU wheels, separately | Each 411 passed; 102 other-device/archive skips |
| Pinned-container CPU and GPU wheels, separately | Each 411 passed; 102 other-device/archive skips; image engines inherited unchanged |
| Final wheel and source archive contents | 3 passed; strict Twine 6.2.0 metadata checks pass |
| Application typing | 11 modules pass with engines installed and in an isolated engine-free environment |
| Independent installed typing consumer | Checkpoint/probe interfaces typed; string `steps` correctly rejected with `arg-type` |
| Ruff lint/format, Compose configuration, development-image build/help | Pass |
| Strict documentation and rendered desktop/mobile inspection | Pass; links, tables and substantive sections inspected |

Every compared quantity has maximum absolute replay/restoration difference zero;
there are no availability, index, classification or transition-bracket mismatches.
Tests deliberately corrupt force availability, time and classification after real
execution: comparisons fail and recorded probes complete with `passed: false`.
Non-finite samples instead produce failed execution records. No enabled dependency
or device check is counted as a skip. Explicitly disabled checks above are not
verification of their device or artifact.

Twenty retained probes cover swing (capture 1500), upward slack (108), downward
slack (76), unloading (15) and nominal activation (1), each on CPU and GPU with
fresh and divergent destinations. Each reports separate exact replay and restore
success. An independent audit verifies every recorded CSV hash, full replay rows
and restored suffix rows against the reference. `recorded-summary.json` indexes
the records; `record-audit.json` retains their environment and audit results.

A diagnostic endpoint-forward evaluation at unloading step 15 (angle zero) gives
zero tension on both devices. The correctly cached observation is instead
5.296609187787063 N on CPU and 5.296609878540039 N on GPU, evaluated at 0.007 s;
the endpoint is 0.0075 s. `force-stage.json` retains this evidence. Supported
capture/restore never performs that additional evaluation.

```text
runtime code:     f68b82f01920e5b18d9fde85850c3b5f00e4356982410295eb329477a0f7ad2d
record manifest:  6388ad5bf406000bc6ea1224885f59ce2bf10459eec3024874e6853717048e76
state inventory:  720449723e1d91d19df6db22af2ab4739fee48bb398708f5325fa5f6850fa9b3
exploration:      1525c87f22503db3cee16b4b03363ceabf44ef7ffb59837019e0d20db6240ca5
```

The isolated type checker initially exposed the optional NumPy import introduced
by checkpoint transfer. Its import override now matches the other optional engines;
a clean engine-free check passes without adding a base dependency. TDD evidence
also retains the overflow regression where finite operands could produce an infinite
difference. Only the finite subtraction helper and existing recording helpers are
shared between scenes; no general runner or checkpoint schema was needed.

Commands below reproduce the main checks. `verification.json` and
`final-checks.json` retain the exact command arrays, flags, exit statuses and durations
for the installation and targeted follow-ups. `*-red.log` files retain the expected
TDD failures; successful runs are recorded separately. Sandbox/network and early
documentation-tool failures remain visible in their logs and are not counted as
passes.

```bash
.venv/bin/python -m pytest -q
.venv/bin/ruff check .
.venv/bin/ruff format --check .
.venv/bin/mypy
uv run --isolated --no-project --with mypy==1.19.0 mypy --no-incremental --config-file pyproject.toml
BRICS_RUN_CPU_TESTS=1 BRICS_RUN_GPU_TESTS=1 .venv/bin/python -m pytest tests/test_pendulum_checkpoints.py tests/test_pendulum_probe.py -q
BRICS_RUN_CPU_TESTS=1 .venv/bin/python -m pytest tests/test_pendulum_checkpoints.py -k replay_and_reused -q -s
BRICS_RUN_GPU_TESTS=1 .venv/bin/python -m pytest tests/test_pendulum_checkpoints.py -k replay_and_reused -q -s
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 python -m pytest -q
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 BRICS_RUN_GPU_TESTS=0 python -m pytest tests/test_pendulum_checkpoints.py -k replay_and_reused -q -s
uv build --out-dir dist/suspension-checkpoints
BRICS_DIST_DIR=dist/suspension-checkpoints .venv/bin/python -m pytest tests/test_distribution.py -q
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-checkpoints/brics-0.1.0-py3-none-any.whl
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-checkpoints/brics-0.1.0-py3-none-any.whl --device cpu
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-checkpoints/brics-0.1.0-py3-none-any.whl --device cuda:0
docker compose run --rm -T --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/suspension-checkpoints/brics-0.1.0-py3-none-any.whl --device cpu --inherit-engine
docker compose run --rm -T --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/suspension-checkpoints/brics-0.1.0-py3-none-any.whl --device cuda:0 --inherit-engine
docker compose --profile isaac config --quiet
docker compose run --build --rm -T brics-dev
uv build --out-dir dist/suspension-checkpoints/final
BRICS_DIST_DIR=dist/suspension-checkpoints/final .venv/bin/python -m pytest tests/test_distribution.py -q
uvx --from twine==6.2.0 twine check --strict dist/suspension-checkpoints/final/brics-0.1.0*
uv build dist/suspension-checkpoints/final/brics-0.1.0.tar.gz --wheel --out-dir dist/suspension-checkpoints/from-source
uv run --locked --extra newton --group docs mkdocs build --strict
.venv/bin/mkdocs serve --dev-addr 127.0.0.1:8768
```

After the optional-import typing correction, the final wheel is byte-identical to
the device-tested artifact. The source archive rebuild preserves every runtime file,
type marker, licence and project metadata; only the build-tool `WHEEL` generator and
its `RECORD` hash differ (uv build 0.13.4 versus backend 0.13.14).

```text
wheel:  94fe36a4ae187ceb15aef8be1d88972dca21a8b76e2274f067a885359f6f4b4a
source: cf121c3edd9610fd2048db899699e625bd9e2dcba754ba74554ef5c55345db22
```

These are local results; no remote CI, push or publication is implied. Per-step host
transfers and whole-trajectory memory remain deliberate limitations. Checkpoints
provide no cross-process, cross-device, cross-hardware or cross-version guarantee.

## PR 4/5 and PR 6 handoffs

PR 4 now provides a separate [jointed servo and commanded checkpoint](suspension-actuation.md).
Its direct native control and schedule state extend the inventory with actual
non-zero inputs. There is no moving-anchor mocap in that construction. The original
handoff below remains the requirement for any newly introduced mechanisms.

The [PR 5 inventory](suspension-wind.md#checkpoint-inventory) now verifies non-zero
payload `body_f` to native `xfrc_applied`, with cached force/application-point times,
immutable original wind profile and complete disturbed continuation. Body-force work
buffers are cleared before next ordinary use; native applied inputs are captured
but overwritten by the next transfer. The stateless gust needs no cursor or clock.
It adds no activation, delay, moving-anchor mocap or random state. Those absent
mechanisms still require their own inventory if introduced. Captured zero channels
in PR 3/4 alone were not evidence for non-zero wind completeness.

PR 6 must inventory contact manifolds/constraints, collision caches, friction and
contact warm starts, sleeping/islands if enabled, fixture state and contact-event
history. Restore before/during/after contact in fresh and divergent destinations,
including grazing, initial overlap, clean seating and rim strikes. Verify event
brackets, momentum/impulse and timestep/settings sensitivity. This PR's contact-free
result does not establish restore-through-contact. The full suspended-load milestone
and all later roadmap gates remain open.


## Bounded contact extension (PR 6)

The separate [receiving-tray contact guide](suspension-contact.md) adds one explicit
payload collision proxy and a shallow static fixture, native force/moment records,
partial load-sharing seating, rim strikes and continuation through contact. The
contact-free contracts and historical results in this guide remain unchanged.
The contact family retains taut tendon guards but adds rotation, penetration,
contact timing and event/dwell history. It has a separately declared collision path
and solver accuracy setting. Zero command still does not transfer all weight to a
fixture. Off-centre contact can rotate the payload; PR 5's zero-angular-response
COM-load reference does not apply to it. Contact checkpoints extend the inventory
with cached raw observations and event history, without forward evaluation on restore.
See the contact guide for PR 6 verification and PR 7 S0 prerequisites.

## PR 7 safety history inventory

The [S0 checkpoint inventory](suspension-safety.md#checkpoint-inventory-and-lifetime)
wraps PR 6 physical/contact state with causal phase, prior margins, native landing
history, open/closed events, extrema, cumulative/continuous exposure and per-hazard
assessment completeness. The completed observation is restored without processing
it again. Thresholds, proxy/zone geometry, provenance and policy/metric definitions
are immutable compatibility data. A differently configured re-analysis is not
restoration of the original assessment. Full native continuation, divergent
histories, snapshot reuse and deliberate history defects are checked independently
on each device. Same-process/device in-memory lifetime remains unchanged.
