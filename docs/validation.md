# Validation and evaluation

The [reference guides](index.md#read-in-this-order) document checks from
free fall through tray contact and placement measurements. Integrated
construction tasks still need model validation and experimental evidence.

The aim is to establish what each model can support scientifically, detect numerical
artefacts, and compare learned methods fairly. A visually convincing rollout is useful
for inspection but is not validation.

## Separate three questions

1. **Software verification:** does the implementation follow its declared contract,
   including units, timestamps, resets, records, and failures?
2. **Model validation:** does the simulated behaviour agree with an appropriate
   reference for the intended operating range?
3. **Research evaluation:** does the proposed method improve the declared outcomes under
   a controlled comparison?

Passing one does not imply the others. An analytic pendulum test does not validate
insertion contact, and good insertion statistics do not establish calibrated impact
forces.

## Model assumptions and validity

Each supported scenario should declare its physical assumptions, permitted
configurations, and known omissions. Maintain this information beside the scenario and
its tests, not only in a global README.

| Model component | Initial limitation to document | Evidence required before a stronger claim |
| --- | --- | --- |
| Rigid bodies | No bending, fracture, crushing, or local surface deformation unless explicitly represented | Relevant deformation or failure measurements and an appropriate model |
| Suspension | Chosen links, joints, or tendons approximate a specific suspension; no automatic claim of rope twist, draping, reeling, or sheave behaviour | Reference cases for each included mechanism and parameter range |
| Contact | Geometry, friction, compliance, regularisation, and solver settings influence penetration and impact response | Timestep/settings sensitivity, contact references, and measurements for calibrated force claims |
| Wind | Applied forces and moments represent a stated field or load approximation | Force/torque references; measurements or appropriate flow modelling for shielding and wake claims |
| Actuation | Command semantics and any ideal motion source affect energy exchange and contact | Explicit limits, tracking dynamics, delay, and validation appropriate to the claimed robot behaviour |
| Sensing | Injected state noise/loss is not equivalent to rendered-camera perception error | Sensor calibration and tests appropriate to the actual observation pipeline |

For each approximation, record why it is adequate for the current experiment and which
conclusions it cannot support. Unknown parameters should remain identifiable as
assumptions. Parameter randomisation is not a substitute for establishing a plausible
range.

## Numerical verification ladder

Use small reference cases before complete placement scenes:

1. **Free fall:** check position, velocity, initial sampling, timestamps, and
   convergence against the analytic solution. The initial reference example has no
   ground contact.
2. **Suspended motion:** check static equilibrium and small-amplitude swing under the
   assumptions of the chosen reference. A fixed-length point pendulum formula is not a
   universal reference for a hoisting, distributed, multi-sling system.
3. **Disturbances:** check force direction, application point, torque, steady
   deflection, and a controlled time-varying input. Use a prescribed field before adding
   complicated turbulence.
4. **Contact:** isolate drop, sliding, fixture contact, and settling cases before
   combining them with suspension. Include intentional clean seating and rim-contact
   failures.
5. **Integrated placement:** test the declared operating range, including deliberately
   unsuccessful cases and imperfect sensing.

For numerical studies, reduce timestep and vary relevant solver settings while keeping
physical conditions and control/sensor scheduling comparable. Compare event time,
trajectory, approach speed, impulse, penetration, and task classification. A stable run
can still have a biased answer. If results change materially, narrow the claimed
operating range or improve the model before comparing policies.

Choose tolerances from reference accuracy, discretisation error, measurement
uncertainty, and the research decision being made. Record their rationale before using
the case to compare methods. There is no universal acceptable contact penetration, force
error, or timestep.

## Camera and perception reference cases

The planned perception milestones need checks alongside the mechanical references:

1. **Asset and camera geometry:** check dimensions, frames, calibration and known
   landmark projections. Inspect alignment between visual and collision geometry.
2. **Observation timing:** associate each frame with its simulation state, capture
   time and delivery time. Check reset behaviour and that rendering preserves the
   reference dynamics within stated tolerances under the same applied commands.
3. **Perception estimates:** measure task-relevant errors against separate ground
   truth across declared poses, lighting and occlusion cases. Record missing and
   invalid estimates. Keep evaluation cases separate from training and tuning data.
4. **Perception-driven control:** evaluate successful and unsuccessful placement
   runs under declared sensing variations. Identify any ground-truth reference
   controller explicitly and check the observation access of each controller.

Choose error and timing tolerances from the intended task before evaluating it.
Record camera settings, renderer and asset versions, image outputs and estimator
versions with the results. A photorealistic image does not establish sensor accuracy
or transfer to the physical rig; those claims need comparison with real observations
under documented conditions.

## Testing access to task information

For a future [engineering task](architecture.md#engineering-information-for-a-task),
start with one fixture, a dimensioned detail and a delayed survey result. Use
paired trials to check that the robot can use the material and that the interface
keeps evaluator data private.

| Change in the test | Expected evidence |
| --- | --- |
| Change a hidden fixture offset while holding all delivered inputs and policy state fixed | The same deterministic policy makes identical queries and requests until it can observe a difference. |
| Revise an issued opening dimension across a specified fit limit | A reference policy changes its decision only once it receives the revision. Record the element, revision, dimensions, units and calculation it used. |
| Delay, omit or contradict a required reading | The policy follows the specified wait or clarification rule. A reset discards stale replies. Restoration delivers a pending reply exactly once. |

Compare the original detail with an equivalent structured extract and a case
without that information. Keep tool access, timing and action limits matched.
Score interpretation and requests for clarification separately from placement,
contact, hazard measurements and execution failures.

## Define safety-related measurements precisely

| Measurement | Required definition |
| --- | --- |
| Landing approach speed | Signed relative velocity along the declared contact normal immediately before the resolved contact event; specify body/fixture pair and coordinate convention |
| Contact event | Named body or geometry pair, first resolved contact time, duration, locations, normals, and any event-merging rule |
| Impact impulse | Vector or normal component over a declared event window, with the backend quantity, frame, aggregation, and units identified |
| Contact force | Backend-reported quantity and sampling semantics; distinguish instantaneous model force from an impulse divided by a step duration |
| Swing and rotation | Defined angle, angular velocity, horizontal motion, and/or energy measure with the reference frame and geometric approximation stated |
| Cable loading | Per-element tension or an explicitly identified proxy; record slack definition and availability rather than inventing missing measurements |
| Placement outcome | Geometric seating condition, dwell time, allowable contacts, timeout, and early-termination rules |
| Safety-related violation | A predefined threshold or forbidden event, with severity and exposure time where meaningful |

Payload centre-of-mass speed is insufficient for a tilted or rotating load. A point's
velocity includes both translation and rotation:

`v_point = v_COM + cross(omega, r)`

Here, `v_COM` is the centre-of-mass velocity, `omega` is the angular
velocity, and `r` is the vector from the centre of mass to the point.
`cross` denotes the vector cross product. All vectors must be expressed
in the same coordinate frame. Approach speed uses the difference between payload and
fixture point velocities projected on the declared normal. Curved surfaces and multiple
contact points require an explicit aggregation rule.

The first contact resolved by a discrete solver is not necessarily the exact
continuous-time impact instant. Preserve the last non-contact sample and event sample,
and report the timing resolution or validated interpolation used. Contact geometry may
itself be an approximation. A post-step body pose and the solver's stored force/contact
data may describe different calculation times: timestamp their actual semantics rather
than assigning the endpoint time to every field.

Measure at physics resolution, including substeps when used, rather than only at the
control or rendering rate. Peaks can depend strongly on timestep and contact compliance.
Record impulse where meaningful and check consistency with momentum change while
accounting for gravity, suspension, actuation, and other external forces over the same
interval. Do not equate impulse with damage.

Store raw event quantities and the metric-definition version so later summaries can be
audited. Do not silently treat an unavailable quantity as zero. Keep failed or unstable
episodes in the results with an explicit reason.

## Reusable benchmark contracts

When BRICS maintains a benchmark, version its scenario definitions, observation
and action interfaces, disturbance schedules, termination conditions and
metric definitions. Record realised parameters as well as seeds; a shared
seed alone does not ensure identical conditions if consumers draw random
numbers in a different order. Separate disturbance and sensor randomness
from application randomness where needed.

Keep allowed observations distinct from evaluator truth. Document calibration
status and threshold rationale, and report invalid and unsuccessful runs.
Completion, elapsed simulation time and contact/swing measurements should
remain available together so consumers can examine trade-offs.

A published benchmark may own fixed splits and scoring rules if BRICS commits
to maintaining them. Individual research projects own their hypotheses,
method selection, training, ablations and statistical conclusions. Freezing
a benchmark protocol is separate from selecting a study that uses it.

## Automated checks and experiment records

Record the solver, device, dependency versions and, where relevant, the
container image and GPU driver. Compare [free fall](examples/free-fall.md#reference-calculation)
with the semi-implicit Euler trajectory and the analytic solution.
[Suspension](examples/pendulum.md#solver-and-compliance) uses Newton’s
MuJoCo solver with MuJoCo C on CPU and MuJoCo Warp on CUDA. Check each
path separately.

Pure unit tests cover configuration, transformations, metric logic, and input validation
without a renderer or GPU. Simulator integration tests exercise actual stepping and
physical reference cases. Renderer and ROS integration checks remain separate and
document their environments. Exploratory scripts are acceptable; supported behaviour
needs a contract and appropriate checks.

Every recorded experiment should identify code and dependency versions, model/assets and
their provenance, physical parameters, backend/solver settings, physics/control/sensor
timing, randomisation, policy checkpoint, observation/action definitions, and metric
versions. Include hardware and rendering settings when they affect results or
performance.

Use repeated runs to test repeatability on a declared environment with stated
tolerances. Do not promise bitwise identity across versions or hardware. Pose playback,
rerunning recorded actions, and restoring a complete simulator checkpoint have different
guarantees and must be named separately.

## Determinism and state restoration

Paired comparisons — two controllers on identical scenarios, or candidate
actions branched from one instant — are only as trustworthy as the solver's
determinism, which GPU execution does not guarantee by default. Before any
paired-comparison claim on a scene, run and record a determinism probe on the
selected solver, device and versions:

1. **Replay:** the same seed and commands twice; compare full trajectories,
   bitwise or within a declared, justified tolerance.
2. **Restore:** snapshot mid-episode, restore, and continue through a contact;
   compare against the uninterrupted run under the same comparison rule.
3. **Invariance:** results do not change with batch size or execution order
   where parallel execution is used.

A probe that only passes with a tolerance bounds what paired comparisons can
resolve; record that bound with the scene. If the selected solver cannot pass,
that is a platform decision point, not a detail to absorb silently.

[`brics determinism`](commands.md) checks replay and restoration for each
of the six scenes and records `probe.json`. [Free fall](examples/free-fall.md#determinism-probe)
reconstructs from a sample. The pendulum reference currently verifies equilibrium,
force, swing and bounded slack/unloading/re-tension; its solver-specific
checkpoint continuation is verified separately in the [checkpoint guide](examples/suspension-checkpoints.md).
Use `brics determinism --scene pendulum` for exact numerical replay/restoration,
including absolute endpoint/force clocks, availability, labels and transition
brackets. Fresh and deliberately divergent destinations, repeated reuse and restored
impulse references exercise the actual engine. The separate
[contact guide](examples/suspension-contact.md) covers continuation through its bounded
box/tray contacts; batch invariance starts only when batched execution exists.
Bitwise identity, exact numerical equality and tolerance agreement are distinct
claims. The current suspension probe requires exact numerical equality; its
physical-reference tolerances are not restoration tolerances.

## Bounded actuation references

The [jointed servo](examples/suspension-actuation.md) checks requested, limited and
native inputs separately from actual effort and realised motion. References include
hold, 50 mm/s lowering, stopping, return, both soft travel boundaries, effort
saturation and off-axis swing. Settled windows and instantaneous speed/force bounds
are predeclared; zero-tension intervals cannot disappear behind mean weight support.
Two-mass equilibrium, separate payload/support momentum and combined impulse provide
independent checks across command changes. Timestep and gain/regularisation
sensitivity remain distinct from exact replay/restoration acceptance.

Its command schedule is part of checkpoint compatibility. Full continuations cover
fresh, real command-divergent and reused destinations around command, saturation
and travel-limit boundaries. Wind, contact and measurement each require
separate verification. Batching, portable checkpoints and persistent storage
remain outside these checks.

## Bounded prescribed wind references

The [wind guide](examples/suspension-wind.md) defines a separate ±0.2 N world-X
force at the payload’s centre of mass with one optional rectangular gust.
A non-zero baseline or gust increment limits the initial angle to ±0.01 rad.
With both zero the limit is ±0.05 rad. Steps are 1 or 2 ms, for at most 6 s,
with the original tension, travel and speed limits. This is a
prescribed load approximation in newtons. It adds no tangential damping, warm-up,
aerodynamic calibration or settling claim. Static tilted equilibrium and the
ordinary load-onset transient are separate references; residual oscillation is
expected. The static derivation distinguishes the current tendon Jacobian from
MuJoCo's reference-state regularisation weight.

CPU/GPU references use actual native applied wrench, preceding force-stage geometry
and named tendon tension for every payload momentum interval. Support Z momentum
also includes actual servo and signed joint-limit force. Combined Z cancels the
internal tendon; combined horizontal momentum is not claimed without an independent
slide reaction. A rotated, offset-COM free-body diagnostic establishes world-frame
COM torque semantics. Public COM loading has zero moment and angular response.

Gust impulse is counted independently from the integer profile and integrated
separately from native inputs. Exact onset/removal and zero stale tail are checked
through command changes and restored futures. Support tracking windows are distinct
from wind-driven payload swing. Every raw tension remains positive; actuated wind
unloading/re-tension is excluded and fails execution. Physical and sensitivity
budgets are separate from exact numerical replay/restoration comparisons.

The extended inventory and complete remaining-episode checks cover fresh,
force-divergent, command-divergent and reused destinations. They do not establish
contact restoration, placement measurements, batching, persistence or portability.

<a id="bounded-receiving-fixture-references-pr-6"></a>

## Receiving-fixture references

The [contact guide](examples/suspension-contact.md) adds native box/tray construction,
normal/rotated/off-centre/simultaneous force diagnostics, load-sharing equilibrium,
interval linear/angular momentum and integrated impulse. Tests exercise both actual
engine paths. They retain initial-touch/overlap, near-rim, sensitivity and failed
candidate evidence. Friction is excluded by the declared dimension-1 model, not
removed after a continuation failure.

Replay/restore compares complete remaining contact and event histories exactly on
each device, including fresh, divergent and reused destinations. Physical tolerances
are not restoration tolerances. Initial force unavailability, zero-contact intervals,
short separations and open final events remain observable. Geometry alone is not a
contact-force reference. These checks establish neither calibrated
impact forces nor the accuracy of the separate hazard measurements.

## Gates for supported scenarios

A scenario is ready for baseline research when its contract and assumptions are
documented, software checks pass, applicable reference tests pass with justified
tolerances, numerical sensitivity is characterised, records permit reproduction, and
both successful and failed cases have been inspected. Mark uncalibrated quantities
clearly.

Real-rig evidence is a later gate for physical accuracy claims. Synchronised pose,
commands, wind, and suitable force measurements would strengthen validation; sensor
location and bandwidth limit what they establish. Until then, report improvements as
simulated outcomes within the evaluated conditions.

## Placement review

The December 2026 review of `b645e45` identified limits beyond the recorded
placement measurement cases. Keep those results tied to their tested inputs.

The [geometry correction](examples/suspension-safety.md#reading-a-near-contact-result)
addresses the initial static-zone failure. Check both operand orders against
rational face coordinates and exercise exact contact, adjacent centres and
non-zero buffers through the actual evaluator. Compare the applicable margin
before rounding the raw value. Keep the compiled geometry qualification separate
from the simulated boundary rule.

The [recording correction](examples/suspension-safety.md#when-recording-fails)
separates export errors from incomplete execution. On CPU and GPU compare each
recording with its own unrecorded history. Interrupt CSV publication and final
manifest replacement separately. Check every recovered row, file digest, task,
event, landing and assessment against a healthy control. Include zero intervals,
a known violation and unresolved zone coverage. Stop during the last interval
and immediately after assessment to verify which boundary survives. Inject a
second reporting error and check the original exception and diagnostics.

The [restoration probe](examples/suspension-contact.md#reading-restoration-evidence)
now measures the destination history before replacement. On CPU and GPU,
repeat 401 intervals at 2 ms with fixture X offset 0.110 m, gap 0.030 m,
zero initial angle, −0.02 m/s from step zero and capture at 400. The earlier
contact drive repeated a +0.05 N baseline exactly through all 401 matched
rows. The earlier safety drive repeated a +0.2 N full-episode gust with only
the phase label changed. Both passed replay and restoration. Keep these
as negative controls and use zero wind as a positive control. The revised
drive changed native force and motion on the first interval in all four
cases. Each replay matched 402 rows and each restoration matched the capture
and one future row. None exercised loading.

Check [evaluator history](examples/suspension-safety.md#evaluator-history-before-restore)
separately. Exercise positive load and open events in both directions,
different destination ages, closed hazards, command and gust transitions and
re-contact. Compare the complete original future even when the drive changes
nothing. Deliberately omit evaluator history and verify a completed mismatch
with unchanged physical rows.

### Command selection and failures

The [command guide](commands.md) describes how to select an experiment
and interpret its exit status. On `9d3e52f`, a zone probe without a scene
suggested contact, which rejected the same reference. Seven of twelve
recorder calls converted an injected, unmarked `ValueError` into an ordinary
diagnostic. The two safety paths already propagated it.

The checks used wheels built from `9d3e52f` and `8f9d374` on Linux
x86-64 with Python 3.12.15, Newton 1.6.1, Warp 1.17.0 and MuJoCo and
MuJoCo Warp 3.12.0. Intercepting the recorders without an engine gave the
same 307 accepted requests and 668 rejections across 975 cases. Recorder
choices and configurations matched. Checks included omitted and explicit
defaults, 1 and 2 ms grids, all six placement references, all four servo
sequences, partial gusts, shortened budgets and boundary captures.

For each run and probe, the revised CLI propagated the original injected
`ValueError`, `TypeError`, `KeyError` and `RuntimeError` with the raising
frame intact. It reported `SimulationError` and `OSError` on stderr. In
separate native tests, a copied safety observation with a missing native
step failed measurement validation. An unexpected error of the same type
and text at command selection retained its traceback. Both ordinary runs
retained assessments through boundary 1. The assessment statuses were
`invalid run` and `failed` respectively.

On each of CPU and `cuda:0` (GeForce RTX 5070 Ti), ten ordinary runs and
their ten probes covered all six scenes. The 57 trajectory files per device
matched byte for byte between builds. The manifests differed only in
recording times and package source digest. Replay and restored comparisons
passed, including the cached boundary and all remaining samples. At 2 ms,
zone capture at 457 compared 544 samples and safety release capture at
1100 compared 901. Both driven destinations showed different positions
at matched step 1 before restoration. The final safety capture in a separate
five-interval hold checked only one cached sample.

Editing one finite value or label in a copy of the restored observations
produced a completed difference in each probe. Separately, a non-finite
effort, an integer in place of a Boolean or a repeated step in the restored
actuation trajectory produced failed recordings without results. These
were deliberate edits. The unmodified runs establish agreement only for
the tested inputs within each device and environment.

### Failed probe records

The [inspection example](commands.md#inspect-a-failed-probe) uses
`brics determinism --scene safety --reference rim --steps 1500` with a fresh
destination and captures requested at 500 and 600. The ordinary control was
`brics safety --reference rim --steps 1500`. Each command used a separate
output directory. The wheels from `eee63a2` and `67304b3` ran on Linux
x86-64 with Python 3.12.15, Newton 1.6.1, Warp 1.17.0 and MuJoCo and
MuJoCo Warp 3.12.0. The devices were CPU and `cuda:0` (GeForce RTX 5070 Ti).

At 2 ms, the contact guard rejected endpoint 525. Rotation exceeded 0.5 rad
on each device. The ordinary run retained assessed steps 0 through 524.
The earlier probes recorded the request and error. The revised probes
retained the same JSONL and endpoint CSV bytes as the ordinary prefix on
the corresponding device. Separate observations of the calls confirmed
that capture returned at 500 and was never reached at 600. The normal
500-interval rim run completed with a rim strike.

Separate deliberate failures exercised the distinction between execution
and recording. For a four-interval seat probe at capture 1, interrupting
command selection at index 1 left two assessed reference rows. Interrupting
the same selection after driving a destination to step 4 and restoring
left one restored row at 1. Continuing one interval first gave rows 1 and 2.
The earlier drive remained separate. Rejecting a copied measurement before
assessment omitted that boundary. A failure after assessment retained it.

On both devices the five suspension probes distinguished errors in the
reference, replay, drive, restore and continuation. In separate actuation
tests, changing one copied effort by 0.001 N gave a completed difference.
NaN, a non-Boolean flag or a repeated step caused comparison failure.
These edits establish reporting behaviour only. Free fall tracks the
shorter simulation from local step zero and compares height and velocity
against the original tolerance.

In a safety probe, failing the second export left the first pair verifiable.
Failing only the final manifest replacement left both comparisons recorded
as returned and all three descriptors available without a published result.
An additional failure replacing the full failure report still allowed a
reduced report. Blocking both attempts left the running record. No test
establishes guaranteed recovery or cross-device equality.

### Zone motion bounds

At `91efd06`, the recorded `backend.safety.sweep` described the native step
alone. Both the endpoint displacement check and the reported sweep already
used the larger of the declared and native steps. At `4899baa` the field
names both inputs, the maximum, the payload corner radius and both
[motion bounds](examples/suspension-safety.md#between-sample-coverage).
The tested builds have `code_sha256` prefixes `ed1e4e647aa6` and
`be15d4ba74a3` respectively. Keep earlier files intact and check each
sweep against the full observations.

Constructed 1 and 2 ms intervals covered shorter, equal and longer native
steps. For a stationary vertical capsule at 2 ms, two rigging margins of
0.000600999985 m and a copied step of 0.0019999999 s give a lower margin
bound of about −1.5 × 10⁻¹¹ m. The evaluator reported `possible-crossing`.
The earlier wording predicts a positive lower bound and would incorrectly
suggest `clear`. This tests the formula at represented coordinates. It does
not establish physical accuracy at that scale or a missed native collision.

On both builds the full two-zone runs gave 4,000 sweeps at 2 ms and 8,000
at 1 ms per device. All matched reconstruction from the copied dimensions,
steps and endpoint margins. With Newton 1.6.1, Warp 1.17.0 and MuJoCo C or
MuJoCo Warp 3.12.0, the observed integration steps were as follows.

| Declared step (s) | CPU (s) | GPU (s) |
| ---: | ---: | ---: |
| 0.001 | 0.001 | 0.0010000000474974513 |
| 0.002 | 0.002 | 0.0020000000949949026 |

For example, at GPU step 457 on the 2 ms grid the native clocks advanced
from 0.9119953513145447 to 0.9139953255653381 s. Their difference,
0.001999974250793457 s, is shorter than the declared step. The integration
step in the table is longer. It gives a rigging bound of about
0.0006010000285 m over the nominal interval [0.912, 0.914] s.

The zone, release, short hold, zero-step and undeclared-zone controls
retained byte-identical JSONL and CSV files across these builds on each
device. Replay and the complete restored suffix matched, including 544 rows
from zone exit 457 and 901 from release capture 1100. These results apply
to the checked inputs on each device separately.

The description contributes to `checkpoint.compatibility_sha256` in a safety
probe, even without a completed interval or a declared zone. Changing only
that string in the compatibility inputs reproduced the new digest. The
physical contribution was unchanged. The record schema, metric, geometry,
exposure, checkpoint and restoration evidence versions still apply. Their
identifiers do not confer [checkpoint portability](examples/suspension-safety.md#checkpoint-inventory-and-lifetime).

### Trajectory comparisons

The public `compare_*_trajectories` functions for
[actuation](examples/suspension-actuation.md#checkpoint-inventory-and-continuation),
[wind](examples/suspension-wind.md#checkpoint-inventory),
[contact](examples/suspension-contact.md#reading-restoration-evidence) and
[safety](examples/suspension-safety.md#checkpoint-inventory-and-lifetime)
compare rows in the order supplied. Each side needs at least one sample and
both lengths must agree. Read the absolute `step_index` from the actuation
sample, however deeply nested. Check each sequence independently.

| Reference steps | Candidate steps | Result when all other values agree |
| --- | --- | --- |
| 457, 458, 459 | 457, 458, 459 | Identical, including the capture at 457 |
| 457 | 457 | Identical at this boundary only |
| 457, 458 | 458, 459 | Different at the first absolute step |
| 457, 457 | 457, 457 | Invalid on both sides, raises `ValueError` |

A negative start, gap or reversal also raises `ValueError`. There is no sorting,
alignment or renumbering. A probe with budget `M` checks `M + 1` rows from
zero and `M - k + 1` rows from capture `k`. Two supplied sequences alone
cannot establish that budget, the preceding history or the origin of a row.
Held commands, contact IDs and saved witness steps can repeat. Finite endpoint,
input, force and native times are observations. A changed clock produces
a mismatch. Even identical clocks cannot establish correct timing without
the schedule, timestep and native clock convention.

Use the exact declared sample and nested record classes. Use built-in types
for their fields, including `tuple` with the declared shape, `str` for labels,
`bool` for flags and `int` for steps, indices, IDs and counts. Only optional
fields accept `None`. Although Python
evaluates `True == 1` as true, substituting one for the other raises
`TypeError`, even in two copies of the same record. The same applies to
other wrong types and fixed tuple lengths. These checks cover records present
on only one side. They do not establish whether a label, ID, event, force
or phase is physically possible.

Measurements accept built-in `int` or `float` values in the finite float range,
excluding booleans. Compare exactly, with equal signed zeros and no tolerance.
Non-finite operands or an overflowing difference raise `ValueError`, including
after an earlier mismatch. Maxima use absolute differences over paired values.
For example, `9007199254740993` and `9007199254740992.0` differ by one.
Actuation and wind report the largest component difference per field, with
zero-initialised maxima. Contact and safety use indexed paths for paired
measurements. Discrete counts include changes in availability, flags, labels,
indices, tuple lengths and missing leaves. For nested records the first
difference follows reference declaration and tuple order, then extra candidate
paths. Check the first differing values and clocks as well as the maxima.
Actuation, wind and contact also report transition bracket agreement.

An identical pair or a valid mismatch returns a comparison. A probe that
completes with a mismatch records `passed: false`. Invalid data raises and
prevents a completed comparison. Execution and recording can also fail.
Check for a completed manifest before interpreting results. A CLI mismatch
and an execution or output error both exit 1. Invalid arguments exit 2.

#### Verification on 16 December 2026

At `0cb8c8f`, a shared duplicate or a numeric substitute for a Boolean
could pass all four comparisons. At `c5f8e4c`, 832 constructed cases gave
80 identical pairs, 132 mismatches, 414 type errors and 206 value errors.
Cases included both operand orders, late errors, earlier witnesses and
valid Boolean changes. Treat older reports as evidence for their tested
build and inputs. A prior pass alone cannot certify these input checks.

With Newton 1.6.1, Warp 1.17.0 and MuJoCo C (CPU) or MuJoCo Warp (GPU)
3.12.0, eleven run and probe pairs per device retained byte-identical
trajectory files across the two builds on that device. At 2 ms, zone replay
covered 1,001 rows and restoration covered 544 from step 457. The cached
exit retained 0.390 s of current exposure and the next row reset it. Release
replay covered 2,001 rows and restoration covered 901 from step 1,100,
including renewed load. These checks make no cross-device equality claim.

The record schema is unchanged. Contact and safety maxima now include paths
where both measurements were integers, such as a zero joint-limit force.
An unequal pair there contributes a numerical difference instead of a
discrete count. Safety maxima can serialise zero as `0.0` where the earlier
report used `0`. The zone replay had 1,060 maxima, up from 944, all zero.
These report changes leave the recorded measurements intact.

### Sampled exposure

The [interval reconstruction](examples/suspension-safety.md#reconstructing-sampled-runs)
corrects a premature reset of the current run. With constructed forbidden
rim observations at 2 ms, geometry alone covered interval 0 and a zero-load
native candidate alone covered interval 1. The earlier evaluator retained
4 ms total but only 2 ms for the longest run. The corrected evaluator gives
4 ms for total, current and longest. At the intervening checkpoint all
forbidden channels were clear and the current run was 2 ms.

An independent check grouped active interval indices for every endpoint and
native indicator sequence through three intervals at both 1 and 2 ms.
All 1,252 prefix observations agreed after correction. Separate checks covered
longer runs, overlapping channels, different rims, gaps and final boundaries.
On CPU and GPU, controlled tests substituted a copied rim position and contact
candidates around a real held scene. Each restored suffix matched both the
uninterrupted history and the interval counts. These inputs establish evaluator
behaviour only.

**Ordinary episodes.** On each device, the 1,000-step, 2 ms `zone` reference
changed only `continuous_s` in the following assessments. The earlier value
was zero in every case. The next interval was inactive for that hazard.

| Report step | Hazard | Corrected current run (s) |
| ---: | --- | ---: |
| 394 | Swing rate | 0.570 |
| 457 | Rigging lane | 0.390 |
| 716 | Swing angle and payload lane, separately | 0.858 |
| 741 | Rigging lane | 0.390 |
| 896 | Swing rate | 0.572 |

Independent full-box and capsule checks reproduced both zone histories.
Sampled totals, longest runs and [occupancy bounds](examples/suspension-safety.md#actual-engine-results)
were unchanged. Restoration at 457 matched all 544 rows. The cached exit
retained 0.390 s and the next row showed zero. The first matched differences in the
diagnostic drive's swing rate and angle exposure moved from steps 391 and
643 to 392 and 644 respectively. The corrected durations still agreed at
the earlier exits. Physical rows and replay stayed exact on each device.

Across 28 public configurations per device, including stopped prefixes,
the search found no shortened longest run. It included the six references,
tray offsets near the rim, wind in both directions, lifting and re-contact.
With a 20 mm tray X offset, 11 mm initial floor gap and descent at 0.02 m/s,
the GPU showed both stages active on intervals 31–56 and native evidence
alone on 57–68 at 2 ms. The native observation reported at 57 still
covered interval 56, so the earlier implementation kept the run. CPU did
not show the same native-only intervals. Public reachability of the
constructed failure remains open.

For these comparisons, the earlier `code_sha256` was
`fab02efbb4744d379aeb3e66e43e333b82d49de58fd128998540473d4034ec18`
and the corrected value was
`eb95df01ab7beea397abf9662183477ef0924bd83075b4da742718bed6183c69`.
Other builds can have different hashes. Use the
[record guidance](examples/suspension-safety.md#reading-earlier-exposure-records)
when checking an older history.

### Suspension line angle

The earlier guard projected the line onto X–Z. Check older results from both
recorded attachment positions using the [full inclination](examples/suspension-actuation.md#suspension-line-angle).
An accepted run or an exact replay alone cannot establish this bound.

**Private initial states.** On CPU and GPU, set the payload free joint at a
radius of 1.0004 m and run Newton forward kinematics. Use both signs of X and Y and
oblique directions such as (0.6, 0.8) and (−0.8, 0.6). The two devices agree
to the precision shown. The independent check uses the
angle to the downward unit vector. For rejected steps, read the advanced body
buffer without refreshing dynamics.

| Initial state | Time | Angle (rad) | Result |
| --- | --- | ---: | --- |
| 0.11 rad at rest | 0 ms | 0.110000 | Reject |
| 0.0999 rad, 0.1 m/s tangentially outwards | One 1 ms step | 0.099999 | Admit |
| Same outward start | One 2 ms step | 0.100096 | Reject |
| Same start, velocity reversed | One 2 ms step | 0.099696 | Admit |

The earlier check missed both rejections along Y and the oblique directions.
All inward controls passed. These releases exceed the public initial bounds.
With a nominal 0.1 rad tilt along Y, float32 transfer gave 0.100000000024 rad.
The adjacent Y coordinate towards vertical gave 0.099999992614 rad. Separately,
small changes in support Z produced the three consecutive compared angles
`0.09999999999999999`, `0.1` and `0.10000000000000002` rad. Only the last
failed. The angle comparison uses no tolerance.

**Public inputs.** A 3,000-interval, 2 ms wind episode crossed the limit
along X. Start at −0.01 rad with 25 N effort, +0.2 N baseline and −0.2 N
gust increment on `[500, 1000)`. Request −0.05 m/s at step 0, +0.05 m/s at
125 and reverse every 250 intervals thereafter. Both versions first rejected
step 2484 at 4.968 s, with 0.10006573 rad on CPU and 0.10006592 rad on GPU.
With a centred tray and 0.03 m floor gap, ordinary safety recording retained
the 2,484 assessed rows through step 2483. The earlier angle and rate
violations survived with incomplete coverage and a pending task.

The search used public inputs for five wind schedules and six tray offsets
in addition to the reference episodes. It found no missed public rejection.
The search is finite. It cannot establish that a missed direction was
unreachable, or that the line stays within bounds between samples.
On each device the signed swings, opposing wind, moving gust, seat, rim and
placement safety histories retained identical trajectory files across the
change. Code hashes and recording times distinguish the runs.

<a id="bounded-safety-measurement-references-pr-7"></a>

## Placement safety measurement references

The [measurement contract](examples/suspension-safety.md) freezes illustrative thresholds and
metric definitions before judging physical references. Analytic tests establish
Euclidean box separation, overlap translation depth, full capsule coverage, swing
kinematics, equality, causal permission, event brackets and exposure. A known
between-sample capsule grazing example demonstrates why clear endpoints cannot
establish continuous clearance. Conservative motion bounds retain unresolved
intervals and continuous exposure bounds; they do not invent crossing times.

Actual CPU/GPU references separately establish clean seating, rim strike, zone
entry/exit and over-speed seating without relaxing any contact guard. Additional cases
separate angle/rate hazards, task failure without violation, near misses, independent
zone violations during legal seating, release/re-contact and combined gust/servo
boundaries. Failed/invalid execution and unsupported excursions retain last valid
assessment and earlier violations. Complete trajectories with and without measurement, and
with changed measurement thresholds/zones, must have exactly identical physics.
Independent native force/point-velocity and linear/angular momentum checks remain
required; geometry cannot replace native contact response.

Replay and restore compare every physical/evaluator field, including prefix-derived
phase, open events, extrema and exposure, at zero tolerance. The capture boundary
is counted once. Fresh, genuinely divergent and reused destinations continue the
entire original future. Deliberate missing evaluator history must change later
assessment even when body motion agrees. A valid unmatched record gives a
mismatch. Non-finite data on either side raises an error, including in an
unmatched record. Stale overwritten solver work is tested through
actual continuation. The guide's final verification ledger distinguishes earlier
loaded tests, corrected runs and final source/wheel/container evidence. Earlier
results are preserved with their original claims.
