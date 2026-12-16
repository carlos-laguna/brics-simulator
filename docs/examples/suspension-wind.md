# Bounded suspension wind loading

PR 5 adds a **prescribed load in newtons**, with a constant baseline and one
optional deterministic rectangular gust. It is not air velocity, calibrated drag,
a pressure distribution, shielding, wakes or a resolved flow field. Only the payload
receives the load, at its centre of mass (COM). No new damping, settling phase,
warm-up, random generator or second physics authority is introduced.

The [PR 4 jointed servo](suspension-actuation.md) supplies the physical construction
and scene lifecycle. `WindConfig` contains its unchanged `ActuationConfig` and adds
one immutable load profile. A private after-clear/before-step force hook is the only
change to ordinary actuation stepping. `WindSample.actuation` retains every original
sample field. This narrow extension avoids duplicating the suspension or introducing
a general controller/force framework. Free fall, fixed-anchor suspension and zero-wind
actuation retain their interfaces, numerical settings and original envelopes.

## Supported contract

| Quantity | Wind contract |
| --- | --- |
| Solver/device | Newton 1.6.1 `SolverMuJoCo`; MuJoCo C 3.12.0 on CPU, MuJoCo Warp 3.12.0 on CUDA; Warp 1.17.0 |
| Model | 1 kg Z-slide support and 1 kg free payload, each diagonal COM inertia `(0.004, 0.004, 0.004)` kg m²; COM-to-COM upper-limit spatial tendon |
| Line and gravity | Nominal 1 m; numerical `solref=(0.02,1)`, `solimp=(0.9,0.95,0.001,0.5,2)`; zero material stiffness and unconditional damping; gravity `(0,0,-9.81)` m/s² |
| Initial state | Support position/velocity zero; payload radius 1.0004 m, identity orientation and zero velocities; no warm-up |
| Initial angle | Non-zero baseline or increment: within ±0.01 rad towards +X from downward vertical; entirely zero wind retains the PR 4 ±0.05 rad contract |
| Load | Signed world-X force, +N towards +X, −N towards −X; zero Y/Z components |
| Application point | Payload COM, also its body origin in this model, body-local `(0,0,0)` m; follows the interval-start pose; zero world moment about COM |
| Force bounds | Baseline, gust increment **and their sum** each within ±0.2 N; invalid configurations are rejected, never saturated |
| Time | Exactly 1 or 2 ms steps; original episode at most 6 s |
| Servo | Native affine velocity servo `clip(19.62 + 100*(u_native-qd), ±Fmax)` N; `Fmax` from 22 through 25 N; requests saturate to ±0.05 m/s |
| Travel | Native soft limits ±0.1 m; execution fails beyond ±0.102 m |
| Runtime guards | Native tendon tension strictly positive, line length in `(1,1.005)` m, support speed ≤0.2 m/s, payload speed ≤0.3 m/s, polar excursion ≤0.1 rad |
| Solver settings | Euler, Newton constraints, 100 iterations, tolerance `1e-8`, contacts disabled, `update_data_interval=1` |

The force bounds were investigated with a nontrivial 0.2 N candidate before adoption.
The finite reference matrix below justifies this bounded slice; it is not exhaustive
coverage of every combination of command events and gust times. Original PR 4 integer
command schedules remain admitted subject to runtime guards. A schedule that leaves
the supported state fails execution; configuration validation is not a proof that
arbitrary switching will stay inside the physical envelope. Wind-loaded slack,
unloading and re-tension are explicitly excluded. The fixed-anchor transition family
is not evidence for a moving, disturbed support.

Support velocity, not payload velocity or position, is the servo target. A zero
command requests rest and does not restore an absolute position. Wind-driven payload
swing is expected motion; the old vertical-case payload tracking criterion is not
applied to it. The [suspension line angle](suspension-actuation.md#suspension-line-angle)
uses both horizontal components relative to the moving support. Payload body
orientation and the direction of the prescribed force do not define that angle.

### One rectangular gust

`RectangularGust(start_step, duration_steps, increment_force_x_world_n)` is added to
the baseline on absolute interval indices `[start_step, start_step+duration_steps)`.
Before onset and at/after removal, the baseline applies. There is no rise/fall ramp.
The load is selected once per physics interval and held throughout that interval.
No cursor, elapsed gust clock, integral, delay or random state exists.

Onset must be a non-negative integer and duration a positive integer. Fractional
values and booleans are rejected rather than rounded; the end cannot exceed the
original episode. One gust object cannot encode duplicate/out-of-order events;
a list or multiple-gust script is unsupported. Servo events retain PR 4's strict
ordering, duplicate rejection and original-episode bounds. Zero amplitude still has
an observable timed phase. Zero wind follows the same path with zero force and has
exact original actuation observations. A zero-step episode returns only the initial
state and allows a baseline but no gust. A gust ending at the final boundary has
no extra removal interval: the final sample still describes its last active interval.

A coincident servo and gust boundary first selects the servo command, then the wind,
and both apply to the same interval. Neither input is advanced by capture or repeated
observation. Original future wind/command schedules and episode duration are immutable.

## Native force path

Pinned source inspection and actual-engine diagnostics establish these conventions:

| Path or field | Meaning and lifetime |
| --- | --- |
| Newton `State.body_f` | Six float32 components: world `(Fx,Fy,Fz)` N followed by world COM `(Tx,Ty,Tz)` N m; body pose is at the body origin, linear velocity at COM |
| Native `xfrc_applied` | Same linear-first world force and world COM-moment convention, indexed by native body ID; an applied wrench input, not an independent sensor or total force |
| CPU transfer | Newton's float32 temporary force array is assigned to MuJoCo C float64 `xfrc_applied`; subsequent float64 arithmetic does not recover lost input precision |
| GPU transfer | MuJoCo Warp float32 `xfrc_applied`, equivalent mapping and wrench semantics |
| `control.joint_f` | Free-joint inputs add to Cartesian body wrench; non-free slide input maps to `qfrc_applied`; both remain zero in public wind execution |
| Native direct writes | Overwritten by ordinary Newton transfer; not a supported application mutation path |
| Body mapping | Payload Newton index resolves through `mjc_body_to_newton`; body indices are not assumed equal |
| Force-stage COM | Native `xipos` after Euler step retains the preceding evaluation pose; read without post-processing or another forward call |
| Post-step wrench | Still the applied input for the completed interval; it is replaced by the next ordinary transfer |

The scene applies no support/line load and does not add gravity. Both bodies use
model gravity, so Newton's body-specific gravity correction is zero here. Applying
both Cartesian and free-joint force routes would double the load; the diagnostic
checks that addition, while the supported scene uses only `body_f`. All generalised
external inputs and other bodies' applied wrenches remain zero. No dynamic model
parameter, callback or process-global force state is required.

The actual ordinary step is:

1. Select held servo command and stateless wind at absolute interval index `k`.
2. Apply the declared servo saturation and already-validated wind bounds.
3. Clear the current Newton body-force buffer.
4. Assign the payload COM wrench once, then read the actual Newton input.
5. Transfer controls, forces and reduced state; step the authoritative solver once.
6. Transfer/FK and swap current/following buffers.
7. Validate endpoint state and cache input/force observations.
8. Permit capture at that completed boundary, before selecting the next inputs.

This prevents erased loads, accumulation ramps, duplicate channels and stale force
after gust removal. Force is in newtons, not impulse: the solver alone supplies the
integration timestep. Native wrench checks and independent momentum references detect
omission, doubling, wrong sign, timing errors and unintended torque.

### Application-point diagnostic

A private free-body diagnostic uses a 1 kg body at `(2,3,4)` m, a 90° world-Z rotation,
body-local COM offset `(0.1,0,0)` m and spherical COM inertia 0.004 kg m². The initial
world COM is `(2,3.1,4)` m. With world force `(0.2,0,0)` N, application through COM has
zero torque; application at the body origin has
`(point-COM) × F = (0,0,+0.02)` N m. Native torque and the first angular-momentum
increment establish the reference point and frame independently. Rotation does not
turn the public world-X load into a body-frame force.

CPU and GPU tests exercise body, free-joint and deliberately combined channels,
direct native overwrite, repeated COM loading and removal. First-interval linear
momentum tolerance is `2e-7` N s; angular momentum `2e-8` N m s; wrench transfer
`2e-8` N or N m. Public COM loading checks all ordinary intervals, identity quaternion
and zero angular velocity within `1e-7`. No public off-centre-load API is added.

A supplemental private diagnostic uses a 180° rotation about the XY diagonal,
with scalar-first quaternion `(0,sqrt(0.5),sqrt(0.5),0)`. It keeps the same world COM
but maps body Z to negative world Z, so the independently derived world +Z torque
would reverse if interpreted in body coordinates. All 12 CPU/GPU channel/point cases
pass the unchanged first-interval linear/angular momentum and transfer budgets.
This resolves torque-frame ambiguity that the original Z-axis rotation alone cannot
distinguish. Its protocol and automated diagnostic are retained locally in
`force_frame_diagnostic.py` and `torque-frame-followup.log`; it adds no public
off-centre feature.

For rotating offset COMs, Newton converts between native body-origin linear velocity
and COM velocity using the rotated offset. Repeated off-centre Euler integration
therefore has a discrete kinematic conversion term; the retained diagnostic failure
and bounded follow-up are described below. This does not affect the zero-offset
public model or justify treating requested force as measured dynamics.

Applicable sources are [Newton 1.6.1 conventions](https://newton-physics.github.io/newton/1.6.1/concepts/conventions.html),
[SolverMuJoCo mappings](https://newton-physics.github.io/newton/1.6.1/solvers/mujoco.html),
[MuJoCo 3.12.0 data definitions](https://mujoco.readthedocs.io/en/3.12.0/APIreference/APItypes.html)
and [MuJoCo Warp 3.12.0 API](https://mujoco.readthedocs.io/en/3.12.0/mjwarp/api.html).
Installed source hashes and actual versions are retained in the local audit.

## Observations and clocks

Wind request, applied load and Newton input use `wind_time_s`; native wrench uses
`native_wind_time_s`; both COM points use `application_point_time_s`. Each is the
absolute interval-start time `k*dt`. Within `actuation`, the separate input clocks
are `command_time_s`, `actuator_time_s` and `tension_time_s`; endpoint `time_s` is
`(k+1)*dt`. They remain separate fields even when their numerical values coincide.

| Observation | Meaning | Stage |
| --- | --- | --- |
| Requested wind | Configured baseline plus active increment | Input |
| Applied wind | Validated application load; no saturation | Input |
| Newton force/torque | Values read from actual float32 `body_f` after assignment | Input |
| Native force/torque | Actual `xfrc_applied` after transfer, input rather than sensor | Input |
| Application point | Prior Newton payload COM and native force-stage `xipos`, separately recorded | Input |
| Servo request/applied/native control | Original distinct PR 4 channels | Input |
| Actuator/generalised effort | Actual native affine-servo effort | Input |
| Tendon/slide-limit force | Active native rows filtered by type and named tendon/joint ID | Input |
| Pose, velocities, geometry | Completed endpoint, including rigid-body angular state | Endpoint |

All wind input/force/point observations and their clocks are unavailable (`None`,
empty CSV cells) initially. A configured force does not prove that an interval has
been applied. The initial pose and velocities are available. Native accumulated time
is captured separately; it is not reconstructed as `step_index*dt`.

The original 1 µm geometric boundary band and raw positive-versus-zero loading labels
remain unchanged. No tension threshold, smoothing or force clipping hides unloaded
intervals. Requested wind equals applied wind for valid configurations; Newton/native
rounding is still recorded separately. For example, 0.2 N becomes
0.20000000298023224 N on both transfer paths.

## Independent physical references

### Static balance and numerical compliance

For a stationary payload under signed horizontal load `Fx`, with `g=9.81 m/s²`,

```text
theta = atan(Fx/(m*g))
T = sqrt((m*g)^2 + Fx^2)
F_actuator = (M+m)*g
```

The realised line remains compliant; its nominal length is not exactly inextensible.
Let the outward line direction be `n=(sin(theta),0,-cos(theta))`. For the tendon
length coordinate, the translational Jacobian is `J=(-n_z,n_x,n_y,n_z)` over support
Z and payload XYZ. Thus `A=J M^-1 J^T=1/m+cos(theta)^2/M`. The support has no horizontal
degree of freedom. Its constraint must provide a horizontal reaction opposite to
the tendon pull; the actuator supplies only Z effort. The payload tendon vertical
component is `m*g`, so ideal stationary support effort remains 19.62 N.

MuJoCo regularisation uses **reference-state** `A0=tendon_invweight0`, not current
`A`. For the diagnostic model compiled at the ordinary vertical initial pose,
`A0=1/m+1/M=2 kg^-1`, while its deliberately tilted state has the different `A`
above. Both quantities are independently checked against native arrays. At rest,
constraint acceleration and velocity are zero. With extension `e=L-1 m`, impedance
`d(e)` and `k=1/(0.95*0.02)^2 s^-2`, the active soft-limit equation is

```text
R = A0*(1-d)/d
R*T = k*d*e
d(e)^2 * e/(0.95*0.02)^2 = (1-d(e))*A0*T
```

For `x=e/0.001 m` within `[0,1]`, `d=0.9+0.05*(2*x²)` below `x=0.5`, otherwise
`d=0.9+0.05*(1-2*(1-x)²)`. The root supplies an explicit equilibrium radius, with
angle from the force balance and zero initial velocities. It is a private reference
initialisation, not a public reset mode, warm-up or replacement for ordinary onset.
The same masses, slide, actuator, tendon and solver settings remain active.

This derivation follows the actual allowed support degrees of freedom and the
[pinned constraint regulariser](https://github.com/google-deepmind/mujoco/blob/3.12.0/src/engine/engine_core_constraint.c)
and [reference-weight construction](https://github.com/google-deepmind/mujoco/blob/3.12.0/src/engine/engine_setconst.c).
It does not reuse fixed-anchor compliance or substitute current tilted inverse mass
for the compiled regularisation weight.

A constant load applied to the ordinary at-rest, nearly vertical state instead
produces a transient and persistent/slowly decaying swing. No tangential damping was
added to make it settle within six seconds. The finite-mass vertically actuated
support is not automatically a fixed pendulum, so a fixed-support period or tilted
gravity approximation is not used as an exact acceptance reference.

### Interval momentum and gust impulse

Let `u=(anchor-payload)/L` use the **preceding interval-start geometry**, and `T` the
native named-tendon tension at that interval's input stage. Every ordinary interval
checks independently:

```text
m*delta(v_payload) = (m*gravity + native_wind + T*u)*dt
M*delta(v_support_z) = (native_actuator + M*gravity_z - T*u_z
                        + signed_native_joint_limit_force)*dt
combined_delta(p_z) = (native_actuator + (M+m)*gravity_z
                       + signed_native_joint_limit_force)*dt
```

Internal tendon terms cancel in combined Z. Combined horizontal momentum is not
claimed: it requires an independently verified horizontal slide-reaction channel,
which this slice does not expose. A reaction inferred from the same momentum balance
would not be an independent reference. No energy conservation law is imposed on an
actuated, compliant, dissipative Euler model.

For a gust, the independent requested increment impulse is
`increment_force_x_world_n * duration_steps * dt`. Native applied force is integrated
separately, including float32 transfer precision. Full payload momentum includes
gravity and tendon over the same intervals. Onset, interior, removal and post-gust
intervals are all checked, including restored futures. Pairing successive endpoint
samples counts the captured boundary once and excludes its already-completed force
interval. Removing the gust returns immediately to baseline; residual motion need
not vanish.

### Predeclared acceptance budgets

| Reference | Acceptance |
| --- | --- |
| Zero wind | Exact equality of every original actuation state, input, force, time and classification field, including initial ±0.05 rad cases |
| Wind transfer | Native equals actual Newton input numerically; each requested/native component differs by ≤`2e-8` N or N m; no unintended orthogonal force/torque |
| Application point | Native force-stage COM agrees with preceding Newton COM within `1e-7` m |
| Public angular state | Quaternion component change and angular speed ≤`1e-7` dimensionless/rad/s |
| Static reference | Every available sample: angle within `1e-5` rad, extension within `5e-6` m, tension/effort within 0.1%, support/payload speeds below `1e-4` m/s |
| Ordinary constant onset | Correct first signed acceleration and >0.03 m peak deflection at ±0.2 N; late horizontal speed >0.01 m/s establishes continuing motion rather than assumed settling |
| Momentum | Each payload component and support-Z interval residual ≤`2e-6` N s; entire-window residual ≤`1e-5` N s each; combined Z ≤`2e-5` N s |
| Gust | Exact integer interval brackets, independent commanded impulse and native impulse within `2e-8 N * active duration`; no stale tail |
| Support tracking | Windows `[1.5,2]`, `[2.25,2.5]`, `[3.5,4]`, `[4.5,5]` s: mean error <0.5 mm/s and maximum instantaneous error <1 mm/s; active limits/change transients excluded from these tracking windows |
| Sensitivity | 1 ms versus 2 ms; separate gain 80/120 N s/m and time constant 16/24 ms diagnostics: peak tension/effort within 30%, integrals within 1% of combined weight × duration, stop positions within 0.5 mm, peak X deflection within 2 mm and peak X speed within 0.01 m/s; same momentum/loading/impulse checks |
| Replay/restore | Exact numerical equality of every supported observation and event bracket; physical budgets are never restoration tolerances |

Means, ranges, peaks, integrals and late motion retain their declared windows and
units. Raw physics-rate samples remain the primary evidence; a mean cannot excuse
one zero-tension interval or a failed guard. Solver/gain sensitivity variants are
private diagnostics, not additional public settings.

The compact matrix includes signed constant hold, ordinary onset, deliberately
initialised static balance, zero wind, zero gust amplitude, zero-step episodes and
an episode-end gust. Motion commands lower from 0.5 s, stop at 2 s, return from
2.5 s and stop at 4 s. A +0.2 N gust on `[0.5,1.5)` s coincides with lowering onset;
an opposing −0.2 N increment over a +0.2 N baseline on `[1,2)` s has separated onset
and coincident stop/removal. Initial angles ±0.01 rad, 22 N saturation and both travel
limits are exercised. Limit references request ±0.08 m/s from zero, reverse at 3 s
and stop at 3.75 s; baseline ±0.1 N plus same-sign 0.1 N gust on `[2,3)` s. Limits
must recover below 0.07 m magnitude with zero final limit force. Test and recorded
run durations are stated in their individual configurations.

## Checkpoint inventory

The boundary is the completed validated sample after transfer/FK and buffer swap,
before next input selection. The same-process/device `WindCheckpoint` wraps the
original native servo snapshot with immutable wind configuration and cached wind
observations. It exposes no native handles or alternate-future API.

| Category | Treatment and continuation evidence |
| --- | --- |
| Native integration and warm start | Captured through each backend's `INTEGRATION` API, preserving its native precision, qpos/qvel, non-zero ctrl, time, warm starts and applied channels |
| Native `xfrc_applied` | Captured while non-zero; retained boundary observation is separate. Next ordinary Newton transfer overwrites it; captured wind is not applied twice |
| Native `qfrc_applied` | Included in integration state, zero for public wind; next transfer overwrites it from Newton inputs |
| Newton reduced state | Current joint q/qd independently copied, preserving float32 support/payload inputs; body pose/velocity reconstructed by FK without forward evaluation |
| Newton controls/controller | Original joint_f/targets/direct ctrl plus held requested/applied command, selection index and command cursor captured |
| Current/following body-force buffers | Workspace, not checkpoint state. At a boundary the following buffer may retain the completed interval's force; whichever buffer becomes current is cleared before force application and next use |
| Following state | Output workspace overwritten by integration/transfer/FK; not an additional authoritative body state |
| Wind profile/point | Baseline, single gust, COM/world-X semantics, original commands and episode budget are immutable compatibility data |
| Gust phase/history | Next phase reconstructed from immutable profile and absolute interval index; no cursor, random state, accumulated gust clock or hidden force history |
| Cached observations | Complete original servo sample plus requested/applied/Newton/native wrench, both COM points, phase, availability and separate clocks captured; repeated observation does not select the next interval |
| Application work variables | Selected force/point/phase and Newton wrench cache overwritten by ordinary selection/application before use; restored public boundary cache is retained |
| Native clock/counter | Native accumulated and previous time, solver update counter and absolute step retained independently |
| Validity/budget | Snapshot requires usable scene and finite validated state; original absolute index and total duration preserve remaining budget, including zero remaining steps |
| Absent state | No activation/delay, mocap, equality, userdata, plugins, RNG, contact, sleeping/island execution state or external force callbacks added |
| Outside scene | Mutable global native control callbacks remain rejected for checkpoint use; no supported concurrent mutation/stepping |

GPU capture/restore explicitly synchronises the selected device. Copied immutable host
snapshots retain independent ownership after source and destinations advance. Original
configuration, profile, application semantics, topology/settings, mappings, runtime,
representation, originating process and explicit device identity must match. Detected
invalid, incomplete, non-finite or incompatible state is rejected before mutation.
Unexpected native restore failures retain the original exception and poison only the
destination; the snapshot remains reusable. Pickling/persistence is refused.

Diagnostics change the private future gust boundary, held command or warm-start state
and detect wrong subsequent engine force/motion. Position discrepancy is not required:
float32 body state can round identically while native tension differs. Separate
contamination of Newton current/following force buffers and native applied arrays
has no future effect because the next ordinary clear/transfer overwrites it. This
establishes overwrite lifetime rather than inventing an unnecessary captured dependency.

Replay means an independently constructed full episode. Restore compares the entire
remaining original episode, including all future gust/servo changes and post-gust
motion, into fresh, force-divergent, command-divergent, combined-divergent and reused
destinations. Divergent histories use actual engine-driven motion and non-zero native
inputs; private test interventions do not weaken public compatibility. Repeated
capture/reads and snapshot reuse preserve uninterrupted dynamics and event consumption.

`compare_wind_trajectories` checks two non-empty, equally long sequences of
`WindSample`, including each nested `ActuationSample`. The absolute counter is
`actuation.step_index`. For example, steps 60, 61 and 62 form a valid suffix
even if the gust began before step 60. A duplicate step on both sides raises
`ValueError`. The [comparison rules](../validation.md#trajectory-comparisons)
also apply to nested flags, held commands and vector components.

All numeric fields have separate unit-labelled discrepancy maxima. Availability,
indices, saturation, limit, geometry/loading and wind-phase labels also compare.
First divergence contains both complete rows and all clocks. Phase/event brackets
use their own force/endpoint times at one-step resolution. Non-finite operands on
either side, later rows and subtraction overflow fail execution. Numerical equality
includes equal signed zeros; it is not a bitwise, cross-device, cross-process,
cross-hardware or cross-version guarantee. Batch-size invariance is inapplicable.

## Python, CLI and records

```python
from brics.examples.actuation import ActuationConfig, VelocityCommand
from brics.examples.wind import (
    RectangularGust,
    WindConfig,
    capture_wind,
    continue_wind,
)

config = WindConfig(
    ActuationConfig(
        device="cpu",
        steps=2500,
        commands=(
            VelocityCommand(250, -0.05),
            VelocityCommand(1000, 0.0),
            VelocityCommand(1250, 0.05),
            VelocityCommand(2000, 0.0),
        ),
    ),
    baseline_force_x_world_n=0.0,
    gust=RectangularGust(250, 500, 0.2),
)
checkpoint = capture_wind(config, step_index=500)
continuation = continue_wind(checkpoint)
assert continuation[0] == checkpoint.sample
```

`simulate_wind(config)` returns initial and endpoint `WindSample` objects. The sample
and configuration types contain only simulator-independent values. `capture_wind`
accepts zero through the final boundary; `continue_wind(..., steps=None)` uses the
entire original remainder, including zero remaining steps. Partial continuation
cannot reset the budget. `WindProbeConfig`/`run_wind_probe` compare separate replay
and restore; the probe requires at least one remaining interval, while the checkpoint
API and tests also cover final-boundary/zero-step continuation.

Installed commands, with new output directories:

```bash
brics wind --device cpu --force-x-world-n 0.2 --output-dir outputs/wind-constant
brics wind --device cuda:0 --force-x-world-n 0 --gust-start-step 250 --gust-duration-steps 500 --gust-increment-x-world-n 0.2 --sequence motion --effort-limit-n 22 --initial-angle-rad 0.01 --output-dir outputs/wind-gust
brics determinism --scene wind --device cpu --force-x-world-n 0 --gust-start-step 250 --gust-duration-steps 500 --gust-increment-x-world-n 0.2 --sequence motion --snapshot-step 500 --destination divergent --output-dir outputs/wind-probe
```

Python defaults to zero wind; the explicitly named `wind` CLI defaults to a +0.2 N
constant load and `hold`. The existing `actuation` CLI still defaults to `motion`.
`motion`, `lower-limit` and `upper-limit` reuse PR 4's small deterministic command
sequences, cut at the original episode end. All three gust flags are required
together. There is no disturbance scripting language or configuration file format.
Exact suspension probes require zero comparison tolerance. Existing CLI defaults
and free-fall's distinct tolerance/restricted reconstruction remain unchanged.

For entirely zero-wind episodes with initial angle outside ±0.01 rad, the probe's
private history uses command divergence alone and records `kind: command-only`.
It must not introduce non-zero wind into that wider zero-wind initial envelope.
Disturbed-envelope histories record `kind: force-and-command`; public profiles and
compatibility remain unchanged in both cases.

The recorder keeps schema version 1's new-directory, `running`/`completed`/`failed`
protocol. `run.json` records the full physical/servo and wind configuration,
approximation, bounds, point, timing, original profiles, actual versions/device and
runtime hashes. CSV columns flatten the original servo fields and append world XYZ
wind vectors, COM torque, both application points, their clocks and wind phase.
`probe.json` additionally records capture/remainder, representation/compatibility,
actual divergent destination history and separate replay/restore maxima and first
divergence. Reference, replay and restored trajectories are retained at physics rate.

Invalid configuration fails before engine/output work. Existing output directories
are refused. Expected runtime/output failures use exit 1; argument errors use exit 2.
Unexpected engine exceptions retain their identity/traceback. A completed mismatch
has `passed:false`, distinct from failed execution/non-finite comparison. Missing
enabled engines/devices fail; imports, validation and help need no optional engine.
An interrupted `running` record is not a pass. Checkpoints themselves are never dumped
or included in distribution artifacts.

## Verification record

PR 5 development began from fetched main `fb15d9053203ec8d895fd39c8bd9542873adf029`,
the merged PR 4 squash (#23), whose tree exactly matched the verified PR 4 tip
`44482bfb43fbe29517b4574f97deb75f2ec0757a`; its parent was `d3a099b`, including PR 3
(#22). The original feature branch was preserved. `feat/suspension-wind` is based on
updated main, not an unmerged feature-branch assumption. PR 0–4 evidence in the older
guides remains historical and is not counted as PR 5 verification.

The actual host was Linux x86-64, kernel 7.0.0-48, glibc 2.43, Python 3.12.15,
RTX 5070 Ti and driver 595.112.07. These were measured for this work. Newton 1.6.1,
Warp 1.17.0, MuJoCo/MuJoCo Warp 3.12.0 remained pinned. Host NumPy was 2.5.5,
pytest 9.1.1, Ruff 0.17.1, mypy 1.19.0 and MkDocs 1.6.1. The pinned Isaac image remains
`nvcr.io/nvidia/isaac-lab@sha256:d47169952b55effb46dba8f79761d381532b521561ecba38a3019adc7648884b`;
installed container checks inherit its existing engine packages without resolving
or upgrading them. The measured image runtime uses Python 3.12.3, NumPy 2.5.1,
pytest 9.1.1 and glibc 2.39, with the same pinned engine versions. Only Linux
x86-64/Python 3.12 is verified.

The protocol, source/version audit, exploratory failures, commands, exit codes,
source/test hashes, raw records and comparison results are retained under ignored
`outputs/suspension-wind/`. Supported execution never depends on these local files.
The public guide and committed tests define the reproducible contract.

### Measured physical results

The six recorded 2 ms cases per device include six-second signed constant hold,
six-second moving gust and opposing-load cases, and four-second lower/upper limit
references. Static diagnostics run for two seconds; sensitivity sequences for five.
Residual entries below are rounded upwards; full-precision values remain in the raw
metrics records.

| Measured quantity | CPU | GPU |
| --- | --- | --- |
| Constant ±0.2 N peak X deflection (mm) | 40.7799818 | 40.7799780 |
| Constant peak payload speed (m/s) | 0.063869111 | 0.063869100 |
| Gust/motion peak X deflection (mm) | 41.8888293 | 41.8888368 |
| Gust/motion peak payload speed (m/s) | 0.140337990 | 0.140338782 |
| Gust/motion late payload speed, last second (m/s) | 0.130754520 | 0.130754669 |
| Opposing profile peak polar excursion (rad) | 0.091516878 | 0.091516945 |
| Opposing profile peak payload speed (m/s) | 0.227259006 | 0.227259463 |
| Lower-limit maximum travel magnitude (mm) | 100.381762 | 100.381650 |
| Upper-limit maximum travel magnitude (mm) | 100.381680 | 100.381471 |
| Constant native tension range (N) | 9.450704–9.897366 | 9.450704–9.897483 |
| Gust/motion native tension range (N) | 7.483103–11.020005 | 7.483178–11.020242 |
| Lower-limit native tension range (N) | 7.161325–13.606344 | 7.161417–13.605762 |
| Upper-limit native tension range (N) | 6.015420–12.139515 | 6.016024–12.139413 |
| Worst payload interval residual (N s) | 7.442e-9 | 9.407e-9 |
| Worst support interval residual (N s) | 2.702e-9 | 1.140e-8 |
| Worst payload integrated residual component (N s) | 2.530e-6 | 3.406e-6 |
| Worst support integrated residual magnitude (N s) | 2.555e-6 | 1.926e-6 |
| Worst combined-Z integrated residual magnitude (N s) | 5.085e-6 | 5.029e-6 |

Requested and applied ±0.2 N transfer to native ±0.20000000298023224 N;
maximum transfer error is 2.98023223e-9 N on both devices. The one-second
+0.2 N gust has independently requested impulse 0.2 N s. Summing the native force
on the declared integer-step grid gives 0.20000000298023282 N s on both devices.
CPU uses the declared native timestep; GPU stores 2 ms as
0.0020000000949949026 s (and 1 ms as 0.0010000000474974513 s). Integrating the
same native force with that native timestep gives 0.20000001247972266 N s on GPU,
also within the original 2e-8 N s budget. The interval momentum references use the
declared step grid and their separate physical precision budgets; native accumulated
clock differences are not substituted for integration timesteps. The retained
`native-timestep` diagnostic reads actual solver values after normal stepping.
The onset/removal brackets are `[0.498,0.500]` and
`[1.498,1.500]` s at 2 ms; the first post-removal interval has exactly zero wind.
The opposing profile returns to +0.2 N at 2 s without a stale zero-force tail.

Rechecking the opposing profile CSVs with both horizontal components gives peaks of
0.091516878 rad on CPU and 0.091516946 rad on GPU at step 1501. The last
displayed GPU digit above differs from the recorded values. These runs start
at −0.01 rad with the motion sequence, a 25 N effort limit, +0.2 N baseline
and −0.2 N increment over steps `[500, 1000)`. A
[different public servo schedule](../validation.md#suspension-line-angle)
with the same wind crosses the physical limit.

All six recorded cases have **zero unloaded intervals** on each device. Public
applied torque is exactly zero. Maximum recorded angular speed is zero on CPU
and 2.606e-9 rad/s on GPU, below the independent 1e-7 screen. Constant-load
oscillation persists, with late speed about 0.063855 m/s; the static equilibrium
result does not imply settling from the ordinary initial state. Post-gust residual
motion likewise remains expected.

The 22 N gust/motion case has 22 effort-saturated intervals on each device.
Across gust/opposing motion tracking windows, worst mean support error is
0.335972 mm/s CPU and 0.336088 mm/s GPU; worst instantaneous error is
0.623702/0.623908 mm/s. Both limit cases have 491 active-limit intervals, recover
to about ±62.71 mm and finish with zero native limit force. A stop does not
restore the starting position; the 22 N motion case ends about 0.594 mm below it.
No payload vertical tracking criterion conceals wind-driven swing.

The explicit static reference uses signed angle ±0.0203845359102 rad, extension
0.564026028333 mm and ideal tension 9.81203852418 N. The diagnostic angle is
deliberately outside the ordinary ±0.01 rad initial contract and is not a public
initialisation option. Both force signs are checked without warm-up.

| Static maximum discrepancy/response | CPU | GPU |
| --- | --- | --- |
| Tension error (N) | 0.000100591 | 0.000159162 |
| Actuator error from 19.62 N (N) | 0.000051387 | 0.000084763 |
| Extension error (m) | 4.557e-8 | 4.534e-8 |
| Payload speed (m/s) | 1.419e-6 | 3.235e-6 |
| Support speed (m/s) | 5.055e-7 | 8.456e-7 |

The five sensitivity variants retain positive loading and the same native gust
impulse on the declared step grid. Across both devices, peak X deflection changes
by at most 7.410 µm, peak
X speed by 21.905 µm/s and sampled stop position by 21.782 µm. Peak tension changes
by at most 0.466 N and peak actuator effort by 1.001 N; tension/effort integrals
change by less than 7.51e-5 N s. These are separate physical sensitivity results,
not loosened restoration tolerances. Raw diagnostics retain every variant and
its original configuration, actual forces and endpoint state.

### Replay and restored continuation results

The principal matrix has **64 capture points per device** across constant load,
gust with motion/22 N effort, opposing baseline/increment and lower-limit recovery.
Each snapshot continues the entire original remainder into fresh, actual combined
force/command-divergent and already-used destinations. Replays and all comparisons
are exactly numerically equal, with zero per-quantity discrepancy and matching event
brackets. Original sources finish before snapshots are reused.

Capture indices at 2 ms are retained explicitly:

| Case | Absolute completed boundaries |
| --- | --- |
| Constant, 1000 steps | 0, 1, 500, 999, 1000 |
| Gust/motion, 2500 steps | 0, 1, 249, 250, 251, 749, 750, 751, 999, 1000, 1001, 1011, 1012, 1249, 1250, 1251, 1261, 1262, 1999, 2000, 2001, 2499, 2500 |
| Opposing, 2500 steps | 0, 1, 249, 250, 251, 499, 500, 501, 999, 1000, 1001, 1249, 1250, 1251, 1999, 2000, 2001, 2499, 2500 |
| Lower limit, 2000 steps | 0, 1, 999, 1000, 1001, 1009, 1010, 1499, 1500, 1501, 1507, 1508, 1874, 1875, 1876, 1999, 2000 |

Additional independent wind-only and command-only histories exercise boundaries
249, 250, 499, 500 and 501, with future zero/non-zero wind and later stop/return.
Public checkpoint tests also use boundaries 0, 7, 8, 19, 20, 21, 39 and 40 in a short
coincident-command gust. Native-clock equality, repeated capture/observation and
all interval/angular/impulse references are checked through restored futures.
Six separately recorded full reference/probe cases per device include both travel
limits and both constant-force signs. These records expose actual destination
histories and native force, rather than only snapshot field equality.
Four additional actual-engine zero-step cases cover both devices and baseline
0/+0.2 N: capture/restore returns exactly the initial cached row, all native force
observations remain unavailable and extending the original zero budget is rejected.

### Verification commands and retained failures

| Check | Outcome | Retained command/result |
| --- | --- | --- |
| Final host, engine checks disabled | 585 passed, 428 explicitly skipped | `host-verified` |
| Final host CPU | 793 passed, 220 skipped (GPU and artifact/installed-only checks) | `host-cpu-verified` |
| Host GPU full regression, before final zero-wind probe fix | 791 passed, 218 explicitly skipped; corrected cases covered separately below | `host-gpu` |
| Pinned source, CPU and GPU enabled, before final zero-wind probe fix | 997 passed, 12 installed/archive-only skips; corrected CLI/probe follow-up below | `source-container` |
| Corrected zero-wind probe regression, CPU/GPU | 4 passed | `zero-wind-probe-green` |
| Corrected pinned source CLI, both devices | 42 passed | `source-verified-cli` |
| Fresh final base wheel | 568 passed, 411 intentionally disabled checks | `wheel-base-verified` |
| Fresh final CPU wheel | 772 passed, 207 skipped (GPU and archive checks) | `wheel-cpu-verified` |
| Fresh final GPU wheel | 772 passed, 207 skipped (CPU and archive checks) | `wheel-gpu-verified` |
| Pinned final CPU wheel, inherited engine | 772 passed, 207 skipped | `container-wheel-cpu-verified` |
| Pinned final GPU wheel, inherited engine | 772 passed, 207 skipped | `container-wheel-gpu-verified` |
| Ruff lint and formatting | Passed; 90 formatted files | `lint-verified`, `format-verified` |
| Mypy, host and isolated engine-free | Passed, 15 application modules | `mypy-verified`, `mypy-engine-free-verified` |
| Independent installed typing | Incorrect `steps: str` rejected with `arg-type`; corrected call passes | `installed-typing-verified` |
| Wheel/source contents and strict metadata | 3 content checks and Twine strict check passed | `archives-verified`, `metadata-verified` |
| Source rebuild/runtime/README equivalence | Passed; only generated WHEEL/RECORD differ; final review matches current files | `artifact-verified-build`, `artifact-final-review` |
| Supplemental torque-frame diagnostic, CPU/GPU | 12 passed, unchanged force/angular budgets | `torque-frame-followup` |
| Zero-step native construction/capture/restore, CPU/GPU | 4 cases passed | `zero-episode` |
| Native timestep/impulse precision, CPU/GPU at 1/2 ms | 4 cases passed, unchanged impulse budget | `native-timestep` |
| Strict docs and rendered desktop/mobile review | Passed for contract, clocks, physics, inventory and final results | `docs-final`, `docs-browser-final` |
| Development image and Compose | Build/help and configuration passed | `development-image-verified`, `compose` |

A skipped opposite device is deliberately disabled, not verified by that run.
Enabled missing dependencies/devices fail. The final installed suites use the final
runtime and copied tests outside the checkout, including the wider zero-wind probe
regression. Earlier complete source runs and corrected follow-ups retain their
actual loaded-version scopes. No remote CI, push or PR publication is implied.

Reproduction commands (run each command to completion and retain its exit status):

```bash
.venv/bin/python -m pytest -q
BRICS_RUN_CPU_TESTS=1 .venv/bin/python -m pytest -q
BRICS_RUN_GPU_TESTS=1 .venv/bin/python -m pytest -q
.venv/bin/ruff check .
.venv/bin/ruff format --check .
.venv/bin/mypy
uv run --isolated --no-project --with mypy==1.19.0 mypy --config-file pyproject.toml
.venv/bin/mkdocs build --strict
uv build --out-dir dist/suspension-wind-verified
BRICS_DIST_DIR=dist/suspension-wind-verified .venv/bin/python -m pytest tests/test_distribution.py -q
uvx --from twine==6.2.0 twine check --strict dist/suspension-wind-verified/brics-0.1.0-py3-none-any.whl dist/suspension-wind-verified/brics-0.1.0.tar.gz
uv build dist/suspension-wind-verified/brics-0.1.0.tar.gz --wheel --out-dir dist/suspension-wind-verified/from-source
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-wind-verified/brics-0.1.0-py3-none-any.whl
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-wind-verified/brics-0.1.0-py3-none-any.whl --device cpu
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-wind-verified/brics-0.1.0-py3-none-any.whl --device cuda:0
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 python -m pytest -q
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 python -m pytest -q tests/test_wind_recording.py tests/test_cli.py
docker compose run --rm -T --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/suspension-wind-verified/brics-0.1.0-py3-none-any.whl --device cpu --inherit-engine
docker compose run --rm -T --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/suspension-wind-verified/brics-0.1.0-py3-none-any.whl --device cuda:0 --inherit-engine
docker compose run --build --rm -T brics-dev
docker compose config
```

The independent type consumer is outside the checkout, in a fresh engine-free venv:
`python -I -m mypy --strict --ignore-missing-imports consumer.py`, with ordinary import
following. It imports the installed wind configuration, sample, checkpoint and
comparison/report interfaces and deliberately calls `continue_wind(..., steps='incorrect')`.
Correcting only that argument to an integer changes the result from failure to pass.

Final artifact SHA-256 values:

```text
wheel:  32bf87b6c2cfca485df100ce4ad27169b36bc4a793bbbd4f30210ed541ca5603
source: 99cd43b559599f2c18d5a714b3e0bf0746c22cbaa1c22b00bd0ff07a140aa113
```

The source archive rebuild has identical runtime code, typing marker, licence and
metadata; README and normalised TOML match the final checkout. Documentation/evidence
are outside the distribution boundary. No private plan, experiment or checkpoint
state is packaged. Full source/installed checks retain the prior free-fall,
fixed-anchor and PR 3/4 physical, command, failure and continuation references.

The TDD record retains expected missing-API failures for configuration/runtime,
checkpoint, comparison and recording/CLI increments. Fault injection first exposed
missing native doubled-force/torque rejection, then explicit transfer validation
made those tests pass. A malformed wrapper with a missing servo snapshot initially
raised `AttributeError`; the regression now requires explicit pre-mutation rejection.

The first offset-body investigation failed a repeated off-centre, doubled-channel
linear-momentum screen (about `4e-7` versus `2e-7` N s) after rotation developed. Its
first interval, applied wrench and public COM reference passed. The follow-up retained
the failure, declared first-interval-from-rest momentum for off-centre semantics,
and retained repeated application/removal momentum for COM loading. No tolerance,
engine, constraint or public application point was changed to hide that result.

The initial proposed static-compliance equation used current tilted inverse mass
where pinned MuJoCo actually uses its reference-state weight. At 0.2 N the small
difference passed the broad physical tolerance, so source review corrected the
reference before publication and added independent native checks of both quantities.
The original proposal remains in the ignored protocol as history. This is a corrected
derivation, not a new solver setting or relaxed acceptance criterion.

The first exported-CSV audit used the wrong JSON key (`configuration` instead of
the existing schema's `parameters`) and stopped. The corrected follow-up verifies
all 12 recorded probes: CSV hashes/counts, every finite row, exact full replay and
restored suffix, actual divergent motion, profile timing, native force and COM point.
The failed audit remains retained and is not counted as passing evidence.

The first raw-record launcher attempts failed before engine work because a script
under `outputs/` could not import the repository test helper. Explicit `PYTHONPATH=.`
for those ignored diagnostic scripts fixed the launch; complete follow-up records
are separate. Supported installed CLI execution does not require that setting.

One final-wheel host GPU process ended with SIGTERM (exit 143) before a pytest
summary; its cause was not established and it is not counted as a pass. Superseded
pre-help-correction host/container GPU wheel runs were deliberately stopped. Their
logs remain separate from the complete final-wheel follow-up. The documentation
server also ended with SIGTERM after a successful browser inspection; it was restarted
for the final rendered check.

The first standalone GPU checkpoint run loaded 17 tests before later malformed-state
and independent-history tests were added. It passed its own 64-point matrix, but the
final installed runs own the expanded suite. A recording docstring was clarified
after initial host/source checks started; final wheel checks use that final source.
The final help review corrected the jointed default step count to 2500 (pendulum
remains 3000), so artifacts were rebuilt in `dist/suspension-wind-final` and all
fresh installed checks rerun against that wheel. A Ruff check caught formatting in
the new guide's Python example; formatting and the follow-up check passed. These
were documentation/help issues, not physical tolerance changes. No interrupted,
earlier-loaded or failed process is counted as a final passing check.

A final zero-wind regression exposed a private probe-history bug: ±0.05 rad
zero-wind configurations were valid, but the diagnostic attempted to introduce
non-zero wind outside its ±0.01 rad initial contract. The corrected history uses
command divergence alone for those cases. All four signed CPU/GPU regressions pass.
An overlapping CLI check loaded the pre-fix runtime and failed those four tests;
it is retained as an earlier-loaded failure. The final corrected artifacts are in
`dist/suspension-wind-verified`; complete installed runs use that build and the
expanded tests, with separate final CLI/source follow-ups. Earlier in-flight wheel
GPU checks were stopped as superseded rather than presented as final passes.

## PR 6 handoff and remaining gates

PR 6 must add a minimal receiving fixture that supports both **clean seating and
rim-strike** references; a ground plane alone is insufficient. Declare fixture and
payload collision geometry, transforms, material/friction/compliance parameters,
initial gaps/overlaps, approach direction/speed, allowable contact and seating/dwell
criteria. Retain successful and failed placement attempts, grazing and initial-overlap
cases. Do not reinterpret this prescribed wind load as calibrated aerodynamics.

Force records must distinguish wind/servo/tendon/slide reactions from actual native
contact constraints and any independently available contact force/impulse. Specify
body/geometry pair IDs, world/body frames, point and normal, normal/tangential signs,
force evaluation stages, aggregation over simultaneous contacts and whether a value
is force or impulse divided by timestep. Momentum windows must include contact,
gravity, actuation, wind and suspension consistently. Preserve peak loads and raw
zero/failed intervals; test timestep and contact-parameter sensitivity.

Event records need the last non-contact and first resolved contact samples, one-step
timing brackets, contact duration, points/normals, relative approach velocity, event
merging rules and seating/rim-strike outcomes. Endpoint state and contact-stage data
must retain separate clocks. Compatibility must bind fixture geometry/state, contact
and friction settings, solver configuration and any new event/controller history.

Contact constraints/manifolds/caches, friction state, contact warm starts, fixture
state and any sleeping/island state require their own captured/reconstructed/
overwritten/immutable inventory. Establish synchronisation and ownership, then exact
same-environment replay and full continuation **before, during and after contact**
into fresh, contact-divergent, command/wind-divergent and reused destinations. Recheck
force, impulse and event brackets across restored seating and rim strikes; do not
infer contact completeness from PR 5's non-zero external-force inventory.

Passing PR 5 does **not** implement contact or safety S0, establish
restore-through-contact, or complete the suspended-load, disturbance/contact,
placement or safety milestones. Batching, persistent checkpoints and portability
remain unsupported. Rope, actuator, aerodynamic and impact calibration remain
separate evidence requirements.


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

## PR 7 measured placement hazards

The [S0 extension](suspension-safety.md) preserves original prescribed wind profiles,
absolute gust selection and actual applied/native wrench observations through
contact and safety transitions. Its release reference combines a gust removal with
a servo change, and separates other boundaries. Safety measurements do not clamp
loads, select future inputs or enlarge this physical envelope. S0 snapshots bind the
original wind profile and add evaluator phase/events/exposure; this guide's PR 5
verification remains distinct from that later evidence.
