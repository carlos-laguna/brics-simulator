# Jointed suspension actuation

PR 4 adds a separate bounded, contact-free velocity-servo scene. The
[fixed-anchor pendulum](pendulum.md) and its [PR 3 checkpoints](suspension-checkpoints.md)
retain their interfaces, integrator and physical envelopes. A moving, finite-mass
support has different dynamics and compliance, so it has its own configuration,
samples, references and checkpoint representation. No general runner or controller
framework is introduced.

## Construction and operating contract

All quantities use SI units in a right-handed world frame with +Z upwards.
The procedural support has mass **1 kg** and diagonal COM inertia
**(0.004, 0.004, 0.004) kg m²**, expressed in body axes. Its single slide joint
passes through the world origin along `(0, 0, 1)`. The joint removes the other
five rigid-body degrees of freedom. The support's COM, tendon attachment and
joint origin coincide: `q = anchor_z_world_m`, `qd = anchor_velocity_z_world_m_s`.
There is no transmission offset, armature, passive joint damping or friction loss.

The free payload also has mass **1 kg**, diagonal COM inertia **0.004 kg m²**,
identity orientation and a COM attachment. The named straight, massless spatial
tendon `line` has upper nominal length **1 m**, zero material stiffness,
unconditional damping, friction loss and margin. Tendon and slide limits both use
`solref=(0.02, 1)` and `solimp=(0.9, 0.95, 0.001, 0.5, 2)`.
These are declared numerical model choices, without hardware or rope calibration.

| Quantity | Supported value or bound |
| --- | --- |
| Solver/device | Newton 1.6.1 `SolverMuJoCo`; MuJoCo C 3.12.0 on CPU, MuJoCo Warp 3.12.0 on CUDA; Warp 1.17.0 |
| Gravity | World `(0, 0, -9.81)` m/s² |
| Initial support | `q=qd=0`, no hidden warm-up |
| Initial payload | Radius 1.0004 m; angle within ±0.05 rad from downward vertical towards +X; zero linear/angular velocity |
| Physics step | Exactly 1 or 2 ms; other timings rejected |
| Episode duration | At most 6 s, including all restored continuation |
| Native travel | Soft slide limits ±0.1 m; observed excursion beyond ±0.102 m fails execution |
| Applied velocity input | ±0.05 m/s, positive upwards |
| Native actuator effort | Symmetric bound, configurable from 22 through 25 N; default 25 N |
| Runtime excursion guards | Line length strictly above 1 m and below 1.005 m; slide speed ≤0.2 m/s; payload speed ≤0.3 m/s; polar excursion ≤0.1 rad |
| Loading | Strictly positive native tension throughout supported execution; unloading/slack fails explicitly |

The 0.4 mm preload is geometry, not an initial force measurement. No contact
geometry, wind, drag, actuator activation, artificial delay, noise or sensor
schedule exists. There is no batching. Optional imports and configuration validation
remain usable without an engine; missing enabled dependencies/devices fail.

### Suspension line angle

Actuation, wind, contact and placement safety use the same physical check.
Take the two attachment positions **at the same endpoint**. Both sites are at
their respective centres of mass. In the right-handed world frame, +Z is up.
For a valid line length, subtract the support position from the payload position
in metres and measure the unsigned angle from downward vertical.

```python
from math import atan2, hypot

px, py, pz = sample.position_world_m
ax, ay, az = sample.anchor_position_world_m
horizontal_m = hypot(px - ax, py - ay)
polar_angle_rad = atan2(horizontal_m, az - pz)
```

The support moves along Z. Using the world origin would change the angle.
The horizontal norm includes every azimuth. For example, a 0.11 rad tilt
towards (0.6, 0.8) projects to only 0.06617 rad in X–Z and 0.08813 rad in
Y–Z. It fails just as a 0.11 rad tilt towards either axis does. Downward
vertical gives zero even with lateral motion. A signed X–Z angle remains
useful for tracking the direction of a planar swing.

The guard admits a computed angle **at or below 0.1 rad**. It compares Python
floats from the copied Newton float32 poses, with no tolerance or rounding
band. A nominal 0.1 rad pose can transfer to either side of the boundary.
The public release limits remain ±0.05 rad for actuation and zero wind,
and ±0.01 rad for non-zero wind or a tray, with release from rest.
The [boundary checks](../validation.md#suspension-line-angle) distinguish
private initial states from a crossing reached with public commands.

Boundary zero precedes the first input, even for a zero-step run. At boundary
`i > 0`, the solver has advanced once from `i - 1`. Tension describes that
preceding interval's force stage. The angle uses the newly transferred positions
at `i * time_step_s`. No continuous crossing time is inferred.

On excessive inclination, `SimulationError.unsupported_excursion` is true.
The diagnostic includes the attempted endpoint time, line length, slide
position and velocity, measured `polar_angle_rad` and limit. A failure at
boundary zero leaves no valid sample. After a step, the native state remains
advanced and the previous validated sample stays cached. The failed scene
cannot advance, capture or restore. A rejected endpoint never reaches
contact observation or [placement assessment](suspension-safety.md#swing).
Ordinary safety recording can [recover the assessed prefix](suspension-safety.md#recovered-files-and-errors).
Other runs and failed probes have no such guarantee.

### One command mode

`VelocityCommand(step_index, velocity_z_world_m_s)` requests support world-Z velocity
at an **integer interval-start boundary**. Commands are immutable and strictly
increasing; duplicates, out-of-order events, negative indices and events at or after
the original episode end are rejected. A finite out-of-range velocity is valid and
saturates to ±0.05 m/s. Non-real, boolean or non-finite inputs are invalid.
There is no interpolation, target integration, acceleration bound or slew limiter.

The request is zero before the first event. A command remains held until the next
event, including after the final event. A zero command requests rest; this velocity
servo has no position feedback and does not restore an absolute position following
an excursion. Its hold reference measures residual motion and force, with the
resulting position retained in the record.

The imported native general affine actuator implements

```text
F_actuator = clip(19.62 N + 100 N s/m * (u_native - qd), -Fmax, +Fmax)
```

The constant feed-forward equals the declared combined weight. It is part of the
native actuator bias, inside its force limit; body gravity compensation is disabled.
The gain is fixed at 100 N s/m. Unit joint transmission gear makes actuator force
and generalised slide actuation numerically equal here. They remain separately
recorded: that equality must not be assumed for a future transmission. Neither is
the total support reaction, which also includes gravity, tendon and travel-limit
forces. A force-limited command need not be tracked.

The new scene uses native **Euler**, semi-implicit in position, with zero passive
joint damping, Newton constraint solver, 100 iterations, tolerance `1e-8`, disabled
contacts and `update_data_interval=1`. This gives a direct force-to-interval-momentum
reference for this bounded gain/timestep combination. The investigated
`implicitfast` path includes a velocity derivative correction; interpreting its
input-stage actuator force as the complete interval impulse produced a residual
about 0.891 mm/s. That is an integration-semantics finding, not a solver defect.
The fixed-anchor scene retains `implicitfast`.

## Native construction and transfer

The installed pinned importer `newton/_src/utils/import_mjcf.py::parse_actuators`
preserves `<general>` gain/bias, transmission and limit attributes as MuJoCo custom
attributes. `SolverMuJoCo._init_actuators` resolves the joint DOF and creates the
native actuator. The selected actuator maps `CTRL_DIRECT` index zero from
`control.mujoco.ctrl`. Its generated native actuator name is not assumed; the
scene resolves it through Newton's mapping. The native joint and named tendon are
resolved separately. The constructed model has `nq=8`, `nv=7`, `nu=1`,
`na=nhistory=nmocap=0`.

On **CPU**, `_apply_mjc_control` builds float32 transfer arrays and writes native
float64 controls and applied forces. `_update_mjc_data` independently uploads
Newton float32 joint positions and velocities; MuJoCo C integrates; Newton converts
native output back to float32 and performs FK. On **GPU**, the same mappings write
MuJoCo Warp float32 arrays, followed by its own forward/step and Newton FK. Both
paths transfer support velocity into native dynamics. No body pose is teleported,
no mocap trajectory supplies motion, and no model parameter changes during stepping.

Position/velocity target arrays do not override a `CTRL_DIRECT` actuator.
`control.joint_f` supplies separate applied generalised forces; `State.body_f`
supplies Cartesian forces and is cleared before each step. Direct edits to native
`ctrl` are overwritten by Newton transfer. Tests exercise these distinctions through
actual effort and motion for target/direct-control priority and support-velocity
transfer. Applied-force inputs remain zero in this scene; the separate
[PR 5 wind path](suspension-wind.md#native-force-path) establishes non-zero loading.
Public APIs expose no native mutation handles.

Native gain, bias and limit parameters pass through float32 construction. For
example, 19.62 N becomes 19.6200008392334 N and 0.05 m/s becomes
0.05000000074505806 m/s. Requested and application-limited values remain separate
from that native input. Saturation labels use the compiled native effort bound.
There are no process-global control callbacks in supported checkpoint execution.

Applicable upstream references are the [Newton 1.6.1 solver mappings](https://newton-physics.github.io/newton/1.6.1/solvers/mujoco.html),
[MuJoCo 3.12.0 actuator/joint definition](https://mujoco.readthedocs.io/en/3.12.0/XMLreference.html#actuator-general),
[integration semantics](https://mujoco.readthedocs.io/en/3.12.0/computation/index.html#numerical-integration)
and [MuJoCo Warp 3.12.0 state API](https://mujoco.readthedocs.io/en/3.12.0/mjwarp/api.html).
Installed source hashes and native construction inventories are retained locally.

## Timing and observations

For a step starting at absolute index `k`:

1. Select any event at `k`; otherwise retain the held request and cursor.
2. Saturate the requested velocity and write Newton's direct-control channel.
3. Clear body forces; transfer native controls and reduced coordinates/velocities.
4. Evaluate native actuator and constraint forces, then integrate once.
5. Transfer native state to Newton, evaluate FK, swap buffers and validate the clock.
6. Copy the endpoint and native force/input observations. Capture may now occur.

`ActuationSample.time_s` is `(k+1)*dt`; `command_time_s`, `actuator_time_s` and
`tension_time_s` are **`k*dt`** for that sample. `request_step_index` identifies
when the held request was selected; `schedule_index=-1` identifies the initial
implicit hold. The event at `k` first appears in sample `k+1`. At time zero, input,
force, saturation and loading observations are unavailable (`None`/empty CSV),
although the configured initial command is known to be zero.

Samples contain every payload pose/velocity component, realised support position
and velocity, slide coordinate/rate, requested velocity, application-limited
velocity, native input, native actuator effort, generalised actuation, signed slide
limit reaction and named-tendon tension. The row types distinguish joint limits
from tendon limits; tendon force is never projected from total generalised force.
A lower slide row has Jacobian +1 and an upper row −1. The recorded limit label
means an active native row, even if its multiplier is zero.

Geometry retains the 1 µm boundary band at endpoint time. Loading retains positive
native tension versus zero at force time, with no threshold, smoothing or clipping.
This PR's admitted reference family remains taut. Unexpected zero loading or slack
fails with its raw force, geometry and time; it is not silently removed from a
trajectory. The existing fixed-anchor transition envelope supplies no moving-support
transition claim. Native accumulated time is separately preserved in checkpoints.

## Independent physical references

For the vertical, unconstrained hold, `T=m*g=9.81 N` and actuator effort is
`(M+m)*g=19.62 N`. With feed-forward, the ideal equilibrium velocity error is zero.
Settled constant-speed lowering has the same zero acceleration and force balance:
the line must remain continuously loaded at `m*g`, despite downward motion.
There is no finite-gain **position** equilibrium error because position is not the
controlled quantity. Preload relaxation and float32 transfer leave small measured
motion and position offsets.

The tendon compliance reference also changes. Write
`d(e)=0.9+0.05*s(e/0.001 m)`, using the impedance sigmoid in the pendulum guide.
For two movable masses at rest, independently solve

```text
d(e)^2 * e / (0.95 * 0.02 s)^2 = (1-d(e)) * (1 + m/M) * g
```

Using the fixed-anchor extension would be incorrect. The reference is numerical
constraint equilibrium, not a material law. Every interval additionally checks

```text
m * delta(v_payload) = (m*g_vector + T*inward_unit_vector) * dt
M * delta(v_anchor_z) = (F_actuator - M*g - T*inward_z + F_limit) * dt
```

The direction uses the **preceding endpoint** geometry at the force evaluation
stage. Summing support and payload Z balances cancels the internal tendon force.
Interval and integrated references span starts, stops, reversal and limit recovery.
Restored suffixes include their boundary once and integrate only subsequent intervals.

| Reference | Predeclared acceptance |
| --- | --- |
| Hold for 2 s, last 0.5 s | Every force within 0.1% of weight/combined weight; both speeds <0.1 mm/s; compliance within 5 µm of the two-mass equation |
| Vertical lowering/return | Mean error <0.1 mm/s and every instantaneous error <0.5 mm/s for both support and payload; relative speed <0.5 mm/s; window displacement error <0.1 mm |
| Settled loading | Every tension positive and within 1% of weight; effort within 1% combined weight; extension variation <10 µm; zero-force count exactly zero |
| Stopping | Same settled speed/force bounds with zero command; retained stop displacement |
| Travel, both signs | Overshoot ≤2 mm; correctly signed native limit reaction; inward command releases limit and recovers |
| Effort saturation | Native effort reaches its bound; realised velocity error >1 mm/s during the untrackable change, with no fabricated tracking |
| Momentum | Each component residual <2 µm/s per interval; integrated residual <1e-5 N s per kg; combined system <2e-5 N s |
| Sensitivity | Halve dt; vary gain 80/120 N s/m or regularisation 16/24 ms independently; settled bounds unchanged, stopped position difference <0.5 mm, peak change ≤30%, integrated force/effort change <1% of combined weight × duration |
| Restoration | Exact numerical equality; separate from every physical budget above |

The motion reference holds `[0,0.5) s`, lowers at −0.05 m/s on `[0.5,2)`, stops
on `[2,2.5)`, raises at +0.05 m/s on `[2.5,4)`, then holds through 5 s. Settled
windows were fixed before runs: `[1.5,2)`, `[2.25,2.5)`, `[3.5,4)` and `[4.5,5)`.
Means and ranges select these endpoint rows; displacement uses the endpoints at
both bounds. Automated physical screens also include the upper endpoint. Input
and force values retain their preceding-stage clocks, one physics interval earlier
than the selected endpoint, including in window summaries.
Both travel references request ±0.08 m/s from zero, reverse at 3 s and stop at
3.75 s; their input saturates to ±0.05 m/s. A separate 22 N reference exposes
limited effort during stopping and upward acceleration.

Initial swing ±0.05 rad remains explicit off-axis dynamics. Its payload world-Z
velocity includes swing and need not satisfy the **vertical-case** tracking bound.
The oscillatory vertical contribution is approximately `L*angle²*sqrt(g/L)/2`,
about 3.9 mm/s. Those cases check actual off-axis motion, geometry, continuous
loading and all vector momentum components. Averages cannot conceal that motion.

An 18 N candidate could not support the combined weight and overshot the lower
travel boundary by about 3.13 mm, failing the 2 mm screen. Its raw evidence is
retained; it is outside the supported 22–25 N effort range. Neither force limits
nor physical thresholds were relaxed to admit it. The 50 mm/s candidate was retained
because its instantaneous motion and loading checks passed, not only its means.

## Checkpoint inventory and continuation

`capture_actuation(config, step_index)` and `continue_actuation(checkpoint, steps=None)`
follow the PR 3 lifetime: immutable copied host state, originating process, same
explicit device/identity, engine versions, original configuration and immutable
compiled construction. Capture follows the completed sample and precedes the next
command selection. No forward evaluation, warm-up or event consumption is inserted.
Continuation includes the captured boundary and retains the original absolute clock,
schedule and remaining budget. The public API has no alternate-future schedule.

| State category | Treatment |
| --- | --- |
| Native integration state | Captured via each backend's own `INTEGRATION` API and precision: qpos, qvel, warm start, native time and non-zero ctrl, plus zero applied-force channels |
| Native activation/history | `na=nhistory=0`; no activation, delay, integral controller or plugin state is introduced |
| Other native integration channels | No equality constraints, mocap, userdata or plugins (`neq=nmocap=nuserdata=nplugin=0`); zero applied-force channels are still included in native `INTEGRATION` |
| Newton reduced state | Current joint q/qd captured independently, including slide state; float32 input rounding is preserved |
| Newton controls | Capture joint_f, joint_target_q, joint_target_qd and the newly non-zero `control.mujoco.ctrl` |
| Newton body state | Reconstructed by FK, including realised support velocity; following state is overwritten output workspace |
| Applied body force | Cleared before every ordinary step; no accumulated force in this scene |
| Application controller | Capture held requested/applied speed, absolute selection step and schedule cursor; next boundary derives from immutable schedule |
| Cached observation | Capture every endpoint, command, actuator, tendon and limit value/label with its original time; native work rows rebuild on the next ordinary step |
| Clocks/counters | Capture native accumulated time, previous native time, solver update counter and absolute sample index |
| Compatibility | Original schedule/budget, physical/servo parameters, topology, mappings, compiled model signature, versions, device and scoped determinism |
| Outside scene | Global native control callbacks rejected for checkpoint use; no concurrent stepping or mutable external controller state |

GPU capture and restore explicitly synchronise the selected device. Snapshot reuse
is independent of later source/destination advancement. Invalid, incomplete,
non-finite or incompatible snapshots are rejected before writes. Unexpected native
write failures preserve the original exception and make the destination unusable;
the snapshot remains reusable. Persistence/pickling is refused. Same-device results
establish no cross-process, hardware, device or version portability.

Replay compares independently constructed complete episodes. Restoration compares
entire remaining episodes into fresh, command-divergent and already-advanced reused
destinations. Captures include zero, first/final interior and final steps, sustained
motion, both sides of command updates, stopping, effort saturation and travel-limit
entry/recovery. Repeated capture/reads preserve uninterrupted motion and command
consumption. Diagnostic omission of held-command/cursor/warm-start state is tested
through subsequent engine observations, not field copying. Held-command/cursor
omissions change realised motion. The CPU warm-start perturbation changes native
tension while body state rounds identically in the inspected captures; exact force
comparison still detects it. GPU also exposes changed continuation. This observation
does not justify omitting warm starts or applying a physical tracking tolerance.

`compare_actuation_trajectories` accepts two equally long, non-empty sequences
of `ActuationSample`. Each `step_index` advances by one from a non-negative
integer. A held `request_step_index` may predate the capture, and
`schedule_index` can stay at −1 during implicit hold. Use actual booleans
for available `speed_limited` and `effort_saturated` flags. Passing `1` for
`True` raises `TypeError`. Changing `True` to `False` gives a discrete difference.

The [comparison rules](../validation.md#trajectory-comparisons) cover invalid
inputs and numerical limits. Maxima group vector components by field. The
first difference retains both field values, absolute steps and endpoint,
command, actuator and tendon times. Event brackets use the clock of each stage.

## Python, CLI and records

```python
from brics.examples.actuation import (
    ActuationConfig,
    VelocityCommand,
    capture_actuation,
    continue_actuation,
)

config = ActuationConfig(
    device="cpu",
    commands=(
        VelocityCommand(250, -0.05),
        VelocityCommand(1000, 0),
        VelocityCommand(1250, 0.05),
        VelocityCommand(2000, 0),
    ),
)
checkpoint = capture_actuation(config, 999)
continuation = continue_actuation(checkpoint)
assert continuation[0] == checkpoint.sample
assert continuation[-1].step_index == config.steps
```

```bash
brics actuation --device cpu --output-dir outputs/servo-cpu
brics actuation --device cuda:0 --sequence upper-limit --output-dir outputs/servo-limit
brics actuation --device cpu --effort-limit-n 22 --output-dir outputs/servo-saturation
brics determinism --scene actuation --device cuda:0 --snapshot-step 1000 --destination divergent --output-dir outputs/servo-probe
```

CLI sequence choices are `hold`, `motion` (default), `lower-limit` and `upper-limit`.
Default duration is 5 s; `--steps` truncates the reference sequence at the original
horizon and records that exact schedule. The CLI also accepts `--time-step-s`,
`--initial-angle-rad` and `--effort-limit-n`; physical fields fixed by this scene are
rejected. Free-fall and fixed-anchor CLI defaults remain unchanged. Help needs no
engine. Actuation probe comparisons require zero tolerance.

`trajectory.csv` retains every sample at physics rate, including separate inputs,
effort and motion. Vectors flatten into unit/frame-labelled component columns;
initial unavailable cells are empty. `run.json` records the full schedule, model,
actuator, limits, timing and backend construction, code hash, actual package/device
provenance and running/completed/failed outcome. `probe.json` separately reports
replay and restore, capture/remaining budget, destination command history and
compatibility; three raw CSVs retain reference, replay and restored trajectories.

Existing output directories are refused. Invalid configuration fails before engine
or output effects. Unexpected exceptions retain their identity/traceback; output
failures cannot publish completion. A completed comparison mismatch has
`passed: false` and exit 1; failed execution also exits 1, invalid CLI arguments 2,
and completed runs/passing probes/help 0. Generated evidence and checkpoints are
not distribution assets. See [distribution](../distribution.md) for installed typing
and wheel/source-archive checks.

## Verification record

The predeclared protocol, audit/source hashes, rejected candidates, TDD failures,
raw experimental trajectories and verification logs are retained untracked under
`outputs/suspension-actuation/`. Supported execution does not depend on those files.
The baseline is fetched main `d3a099b` (PR 3 merged as GitHub #22), tree-identical to
the supplied local `85d3cb8`; the earlier branch is preserved.

PR 0/1/2, repository audit and PR 3 evidence retain their original meaning and are
not relabelled as PR 4 results. The PR 4 host used Python 3.12.15, NumPy 2.5.5,
RTX 5070 Ti and driver **595.112.07**. The pinned Isaac container used Python 3.12.3
and NumPy 2.5.1. Engine versions above are unchanged. The container digest remains
`sha256:d47169952b55effb46dba8f79761d381532b521561ecba38a3019adc7648884b`;
installed container checks inherit its engine packages rather than resolving them.

### Measured physical results

The following figures come from physics-rate recorded episodes, independently
reread from CSV and checked against their hashes. Values are rounded for display;
raw rows retain the separate clocks and full precision. Speeds in this table are
**mm/s**. Each pair is **support / payload**, except where stated.

| Reference and metric | CPU | GPU |
| --- | --- | --- |
| Hold, worst residual speed | <0.000001 / 0.01156 | 0.000011 / 0.01142 |
| Hold, extension | 0.564221 mm | 0.564224 mm |
| Hold, tension / actuator effort | 9.8100004 / 19.6200008 N | 9.8099995–9.8100014 / 19.6199989–19.6200028 N |
| Lowering, requested / applied / native input | −50 / −50 / −50.000000745 | −50 / −50 / −50.000000745 |
| Lowering, mean realised speed | −50.000017 / −49.979003 | −49.999990 / −49.979312 |
| Lowering, worst velocity error | 0.001082 / 0.021733 | 0.001387 / 0.021986 |
| Lowering, worst relative speed | 0.022725 | 0.023362 |
| Lowering, tension range | 9.809689–9.810190 N | 9.809738–9.810322 N |
| Lowering, effort range | 19.619902–19.620109 N | 19.619886–19.620140 N |
| Lowering, window displacement error | 0.000200 / 0.000096 mm | 0.000163 / 0.000096 mm |
| Lowering, extension variation | 0.224 µm | 0.235 µm |
| First stop, worst residual speed | 0.000010 / 0.008184 | 0.000026 / 0.015160 |
| Return, mean realised speed | 50.000002 / 49.978911 | 50.000007 / 49.979132 |
| Return, worst velocity error | 0.001242 / 0.021897 | 0.001430 / 0.021923 |
| Return, tension range | 9.809796–9.810326 N | 9.809716–9.810327 N |
| Final hold, worst residual speed | <0.000001 / 0.010278 | 0.000010 / 0.011404 |
| Final support position after return | −0.000145 mm | −0.000379 mm |
| Lower / upper travel overshoot | 0.381703 / 0.381889 mm | 0.381576 / 0.381636 mm |
| Position after lower / upper recovery | −62.710285 / 62.710278 mm | −62.710345 / 62.710345 mm |
| 22 N case, saturated intervals | 22 | 22 |
| 22 N case, maximum saturated velocity error | 47.455695 | 47.455680 |
| 22 N case, final support position | −0.611086 mm | −0.611342 mm |
| Zero-tension intervals, all six recorded cases | **0** | **0** |

The travel requests are ±80 mm/s, applied inputs ±50 mm/s and native inputs
±50.000000745 mm/s. Motion stops against a compliant limit despite the non-zero
input. Returning inwards releases it. The 22 N case reaches exactly 22 N of native
effort; its 0.611 mm residual position offset illustrates that zero velocity input
is not an absolute-position hold. Swing contributes about 3.92 mm/s peak vertical
payload motion; its vector balance and continuous loading pass without substituting
the vertical tracking criterion.

PR 0's approximately 30% zero-tension settled-lowering result is not reproduced in
these jointed-servo references: **every raw interval remains positively loaded**,
including starts, stops, reversal, saturation and limit recovery. The settled
instantaneous force ranges and velocity errors above, rather than their means alone,
establish the improvement. This does not extend to untested moving-support slack,
impact, arbitrary actuator settings or another device/version.

Across the six full recorded families, the maximum independent residuals are:

| Balance quantity | CPU | GPU | Predeclared bound |
| --- | --- | --- | --- |
| Payload interval velocity residual | 7.43e-9 m/s | 7.68e-9 m/s | 2e-6 m/s |
| Support interval velocity residual | 2.71e-9 m/s | 9.00e-9 m/s | 2e-6 m/s |
| Payload integrated impulse residual | 2.16e-6 N s | 2.63e-6 N s | 1e-5 N s |
| Support integrated impulse residual | 2.16e-6 N s | 2.88e-6 N s | 1e-5 N s |
| Combined integrated impulse residual | 4.31e-6 N s | 4.41e-6 N s | 2e-5 N s |

Halving the timestep, varying gain to 80/120 N s/m and regularisation to 16/24 ms
pass the separately defined sensitivity bounds on both devices. Additional lower
and upper travel references pass timestep/regularisation variation, ≤2 mm excursion,
positive loading, recovery, ≤30% peak-force variation and ≤4 ms refined limit-entry
change. These diagnostic variants do not make gains or regularisation public
configuration options. The 6 s maximum-duration reference also passes at 1 ms.

### Replay and restored continuation results

CPU and GPU **independent replay both pass exactly**. On each device, 82 capture
points across motion (16), lower limit (15), upper limit (15), effort saturation
(20) and swing (16) each continue into a fresh, command-divergent and reused
destination. Every remaining numeric sample difference is **zero**, every
availability/label/index and event bracket matches, and original future commands
are neither repeated nor skipped. Restored force/momentum references pass across
command changes. Native accumulated time also matches; it is not reconstructed
from the public step clock.

The 2 ms capture indices are identical on the two verified devices. Inclusive
integer ranges below enumerate every boundary, rather than interpolated times:

| Family | Absolute completed-step captures |
| --- | --- |
| Motion and swing, each | 0, 1, 249–251, 999–1001, 1249–1251, 1999–2001, 2499, 2500 |
| Lower and upper limit, each | 0, 1, 1000, 1009, 1010, 1499–1501, 1507, 1508, 1874–1876, 1999, 2000 |
| Saturation | Motion captures plus 1011, 1012, 1261, 1262 |

The command-divergent destination first runs up to 100 ordinary physics steps with
an opposite initial velocity request and a reversal at step 50 when applicable,
then restores the original snapshot and schedule. This is a private verification
fixture, not a public alternate-future API. An additional 24 complete recorded
probes cover six families × fresh/divergent × CPU/GPU; independent CSV/hash audits
confirm both replay and restore with zero discrepancy. Their summaries are
`recorded-cpu-summary.json` and `recorded-cuda-0-summary.json` under the evidence
root. Exact same-environment numerical equality is not a bitwise portability claim.

### Verification commands and retained failures

Final verification commands, counts and artifact identity are recorded in the
verification matrix below. Each named local log has a companion JSON command,
exit-code and elapsed-time record where run through `verify.py`.

| Check | Observed result | Local log |
| --- | --- | --- |
| Host suite | 456 passed, 315 skipped in 1.76s | `host-verified.log` |
| Fresh base wheel, engine absent | 438 passed, 299 skipped in 1.08s  | `wheel-base-verified.log` |
| Fresh CPU wheel | 586 passed, 151 skipped in 174.18s (0:02:54)  | `wheel-cpu-verified.log` |
| Fresh GPU wheel | 586 passed, 151 skipped in 1185.22s (0:19:45)  | `wheel-gpu-verified.log` |
| Pinned CPU wheel, inherited engine | 586 passed, 151 skipped in 211.64s (0:03:31)  | `container-wheel-cpu.log` |
| Pinned GPU wheel, inherited engine | 586 passed, 151 skipped in 1429.21s (0:23:49)  | `container-wheel-gpu.log` |
| Pinned source CPU + GPU, initial full run | 1 failed, 753 passed, 11 skipped in 1663.06s (0:27:43) | `source-container.log` |
| Pinned source corrected diagnostic and later physical references | 12 passed, 50 deselected in 122.13s (0:02:02) | `source-container-followup.log` |
| Pinned source unavailable-device references | 2 passed, 29 deselected in 2.97s | `source-container-device.log` |

The initial source run collected the earlier warm-start diagnostic before its
correction. All other collected cases, including both complete capture matrices,
passed. The later source runs explicitly verify the corrected diagnostic, both
travel-sensitivity signs, maximum duration and unavailable-device handling on both
devices. Their deselections are targeted follow-up scope, not missing-device skips.
The final installed CPU/GPU suites use the corrected tests. A host GPU wheel attempt
was terminated with exit 143 before completion; `wheel-gpu.log` is retained as
interrupted, and the complete passing rerun is `wheel-gpu-verified.log`.

Host/base runs intentionally disable physics. A device-specific wheel run enables
that device and skips the opposite device, archive-only and inapplicable isolation
checks. Pinned source runs enable **both** device flags. Missing enabled dependencies
or devices fail; none of these intentionally disabled checks is counted as physics
verification. Archive contents are separately verified with `BRICS_DIST_DIR`.

Ruff lint/format pass (81 Python files formatted); configured mypy passes all 13
application modules with and without the engine. The independent installed consumer
passes correctly typed commands/samples/checkpoints/reports and rejects the invalid
continuation call. Strict MkDocs, desktop/mobile guide/link/table inspection,
Compose configuration and the development image build/CLI check pass. Wheel/source
content tests pass **3 tests**, strict Twine metadata passes, and a wheel rebuilt
from the source archive has byte-identical runtime modules. Only build-generator
`WHEEL`/`RECORD` metadata differs. Final working-tree runtime modules, README metadata
and semantically normalised source-archive TOML match the tested artifacts.

Commands used, with exact individual invocations additionally retained in the named
JSON records:

```bash
.venv/bin/python -m pytest -q
.venv/bin/ruff check .
.venv/bin/ruff format --check .
.venv/bin/mypy
uv run --isolated --no-project --with mypy==1.19.0 mypy --config-file pyproject.toml
uv build --out-dir dist/suspension-actuation
BRICS_DIST_DIR=dist/suspension-actuation .venv/bin/python -m pytest tests/test_distribution.py -q
uvx --from twine==6.2.0 twine check --strict dist/suspension-actuation/brics-0.1.0-py3-none-any.whl dist/suspension-actuation/brics-0.1.0.tar.gz
uv build dist/suspension-actuation/brics-0.1.0.tar.gz --wheel --out-dir dist/suspension-actuation/from-source
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-actuation/brics-0.1.0-py3-none-any.whl
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-actuation/brics-0.1.0-py3-none-any.whl --device cpu
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-actuation/brics-0.1.0-py3-none-any.whl --device cuda:0
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 python -m pytest -q
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 python -m pytest -q tests/test_actuation_checkpoints.py tests/test_actuation_reference.py -k 'omitted_state or travel_refinement or maximum_episode'
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 python -m pytest -q tests/test_actuation_runtime.py -k unavailable_device
docker compose run --rm -T --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/suspension-actuation/brics-0.1.0-py3-none-any.whl --device cpu --inherit-engine
docker compose run --rm -T --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/suspension-actuation/brics-0.1.0-py3-none-any.whl --device cuda:0 --inherit-engine
docker compose --profile isaac config --quiet
docker compose run --build --rm -T brics-dev
.venv/bin/mkdocs build --strict
.venv/bin/mkdocs serve --dev-addr 127.0.0.1:8769
```

The independent installed type consumer runs outside the checkout with no engine,
using mypy 1.19.0 `--strict --ignore-missing-imports` and normal import following.
Its source and exact commands remain in `typing_consumer.py`, `check_typing.py` and
`installed-typing-corrected.json`; browser inspection and standalone figures likewise
remain local evidence rather than packaged dependencies.

Tested artifact SHA-256:

- `brics-0.1.0-py3-none-any.whl`:
  `e62c647ab76046f68ce9f0f02821db686476956fadf65c7f6ef2c0fc58db2f7a`.
- `brics-0.1.0.tar.gz`:
  `f784819b3926433bd50f50a49d85dd4b7fa7be1eb43400c61fbccbc2f69a3a06`.

The retained expected TDD failures precede implementation of command validation,
physics, checkpoints, comparison, recording, effort guards and malformed-index
rejection. Later failures were investigated rather than hidden: an installed-test
helper import was corrected; a CPU warm-start diagnostic wrongly demanded a body
change after float32 rounding although native force already differed; and a clock
test compared a decimal literal with the declared absolute-step multiplication.
Those tests now check the actual observable contracts. An initial independent
mypy consumer used `--follow-imports=skip`, which also skipped the installed public
types; the corrected consumer follows imports and rejects the intentionally invalid
string step count. Physical/restoration thresholds and engine pins were unchanged.

`PROTOCOL.md`, `audit.json`, `matrix-*.json`, expected-failure logs, complete raw
probe directories and final check logs remain under `outputs/suspension-actuation/`.
The wheel and source archive exclude that directory, `.local/`, experiments,
checkpoint dumps and generated documentation. Installed execution needs none of
the retained evidence.

## PR 5 and PR 6 handoffs

PR 5 now provides a separate [bounded wind guide](suspension-wind.md): a prescribed
world-X payload-COM force, constant baseline and one deterministic gust, applied after
the ordinary force clear and before the sole solver step. Requested/applied, Newton
and native inputs retain their separate meanings and force-stage timestamps. The
native wrench is an applied input, not an aerodynamic force sensor. Actual momentum,
offset-COM diagnostics and full disturbed continuation establish the path. PR 4's
zero external channels alone established no wind checkpoint completeness. Its
original zero-wind operating envelope and references remain unchanged.

The PR 5 handoff called for separate evidence on contact constraints, collision
caches, friction, warm starts, fixture state, event history and sleeping or islands
if enabled. Continuation through travel limits and wind boundaries alone could
only establish the contact-free case. The extensions below describe the subsequent
contact and safety work and its limits.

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

## PR 7 measurement-only continuation

The [bounded S0 guide](suspension-safety.md) adds evaluator history around the contact
family. The affine servo, saturation, effort and travel limits remain unchanged.
Landing speed comes from actual native point velocities, not requested or realised
support speed. Original commands and total budget remain immutable checkpoint
compatibility data. S0 cannot veto commands, change gains or select another future.
The PR 4 contact-free interface and verification retain their original scope.
