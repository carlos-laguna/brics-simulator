# Receiving-fixture contact

PR 6 adds a bounded receiving-tray reference to the scene-owned suspension,
velocity-servo and prescribed-wind lifecycle. This guide records its physical
contract, native observations, event definitions and continuation gate. The verification section distinguishes passing references
from retained failed candidates. No result here implements safety S0.

## Physical construction and scope

The payload remains a free rigid body. The 1 kg payload and 1 kg support retain
explicit diagonal COM inertias `(0.004, 0.004, 0.004)` kg m². The payload collision
proxy is a box with half extents `(0.05, 0.05, 0.05)` m, centred on its COM with an
identity local transform. These explicit inertias are **not** the inertias of a
uniform 0.1 m cube. Native float32 import and inertial diagonalisation precede even
CPU MuJoCo C's float64 dynamics; adding geometry preserves the original inertial
arrays exactly. The intended diagonal agrees within 2e-9 kg m². The initial
investigation used 1e-9 kg m²; inspecting the unchanged PR 5 baseline found an
imported eigenvalue of 0.003999998327 kg m². The construction check therefore
requires exact old/new native arrays plus a four-float32-ULP (2e-9 kg m²) bound
on the intended inertia. This corrects the construction-precision assumption;
linear/angular physical acceptance budgets remain unchanged.

The static fixture comprises five boxes. Let `x` be `fixture_offset_x_m` and
`z = -1.0504 - initial_floor_gap_m`. All rotations are identity; coordinates below
are world XYZ. The default `x=0`, `z=-1.0704` m gives a 20 mm initial floor gap
and 10 mm vertical gap above the rim tops.

| Surface | Centre (m) | Half extents (m) |
| --- | --- | --- |
| `seat` | `(x, 0, z-0.01)` | `(0.09, 0.09, 0.01)` |
| `rim_x_neg` | `(x-0.08, 0, z+0.005)` | `(0.01, 0.09, 0.005)` |
| `rim_x_pos` | `(x+0.08, 0, z+0.005)` | `(0.01, 0.09, 0.005)` |
| `rim_y_neg` | `(x, -0.08, z+0.005)` | `(0.07, 0.01, 0.005)` |
| `rim_y_pos` | `(x, 0.08, z+0.005)` | `(0.07, 0.01, 0.005)` |

The interior is 0.14 m square, the outer floor 0.18 m square, rim width 20 mm,
rim height 10 mm and floor thickness 20 mm. Centred descent reaches the seat;
a fixture offset of +0.11 m puts the payload over the negative-X rim, producing
an off-centre moment. The negative offset mirrors that response.

```text
             payload, 0.10 m wide
               +----------+
               |    COM   |       world Z up
               +----------+           ^
        rim   initial floor gap       |
       +--+                        +--+ +--> world X
       |  +------------------------+  |  seat top z
       +------------------------------+
             interior 0.14 m
```

Payload collision masks are `contype=1, conaffinity=2`; fixture masks are
`contype=2, conaffinity=1`. Only payload/fixture pairs collide. There is no support,
line or ground collider, no frozen rotation, planar constraint, kinematic payload,
latch, added damping or hidden warm-up. The original spatial upper-limit tendon
connects the two COMs, with nominal length 1 m, zero material stiffness and
zero unconditional tendon damping; its declared numerical regularisation remains.
Gravity remains `(0, 0, -9.81)` m/s².

The public configuration contains the original `WindConfig`/`ActuationConfig`,
fixture X offset within ±0.12 m and floor gap 0.011–0.03 m. Initial payload angle
is within ±0.01 rad even for entirely zero wind; angular velocity and orientation
start at zero/identity. Initial support position and all velocities are zero.
The payload COM radius is 1.0004 m. Timesteps are exactly 1 or 2 ms and the
original episode budget is at most 6 s. Finite servo requests use the existing
±0.05 m/s saturation and 22–25 N effort bounds. Baseline wind, gust increment
and their sum each stay within ±0.2 N; one absolute rectangular gust and the
original command schedule remain immutable. These admitted inputs are screened
by the runtime motion/force guards; not every admitted schedule achieves seating.
Actual initial separating-axis gaps are recorded.
Initial touching and overlap are excluded from public execution; private actual-engine
diagnostics exercise touching, shallow overlap and rejected excessive penetration.

The original taut-only guards remain: positive named tendon tension, line length
strictly between 1 and 1.005 m, support speed ≤0.2 m/s, payload speed ≤0.3 m/s,
polar excursion ≤0.1 rad and support travel within ±0.102 m. Additional contact
guards require payload orientation angle ≤0.5 rad, angular speed ≤5 rad/s,
penetration ≤2 mm and simultaneous aggregate normal force ≤100 N. These are
execution bounds, not damage or safety thresholds. A three-second rim attempt
exceeded the rotation bound and is retained as unsupported; the rim reference has
a one-second budget. Fixed-anchor, contact-free actuation and wind envelopes are
unchanged. Unloaded tendon, slack and re-tension are excluded in this family.

The [line angle](suspension-actuation.md#suspension-line-angle) uses the two
attachment positions. The rotation check uses the payload quaternion after
the line check passes. In the three-second rim attempt at 2 ms, the line was
only about 0.00681 rad from vertical when the body passed 0.5 rad at step 525.
The last validated contact sample was step 524.

## Contact model and native construction

One frictionless contact law is selected before interpreting results: dimension 1,
zero sliding/torsional/rolling friction, zero margin and gap, pyramidal cone
(degenerate to one normal row for dimension 1), `solref=(0.02, 1)` and
`solimp=(0.9, 0.95, 0.001, 0.5, 2)`. These are assumed numerical regularisation
settings, not calibrated material properties. There is no sticking state or claim
of frictional seating stability. Tangential point slip is observed; tangential
force and native contact moment are zero under this law.

Newton imports the MJCF primitives into its model and exports them to the native
MuJoCo model, preserving explicit inertial bodies. Named native geoms receive
stable import suffixes; records include both application surface names and actual
native names/IDs. The recorder copies native COMs, principal inertias, inertia
frames, geometry transforms, masks and contact parameters. The world body is the
static fixture's body, not a simulated additional mass.

The fixed contact-family solver uses Euler, Newton constraints, 100 iterations,
tolerance **1e-12**, and `update_data_interval=1`. The tighter convergence setting
was required by predeclared native momentum checks; contact-free PR 0–5 retain
1e-8. CPU uses its native `mjc_BoxBox` primitive. GPU explicitly selects native
`collision_primitive_core.box_box` using the `NATIVECCD` disable bit. The initial
GPU generic convex path was rejected after missing shallow contacts at 1 ms.
This selects a native collider; it does not disable pairs or compute response in
application code. Geometry, friction, forces and acceptance thresholds were unchanged.
The fixed flag and accuracy setting are included in native provenance and checkpoint
compatibility. There is no public menu of collision/solver laws.

Native collision is authoritative. Newton contact buffers are not supplied to
solve fixture response. CPU uses MuJoCo C; GPU uses MuJoCo Warp, one world on an
explicit device. There is one ordinary solver step per interval. Native capacities
are 64 contacts and 128 constraint rows. CPU uses its dynamic contact arena plus
the application's explicit bound; GPU checks `nacon`, `nefc`, overflow flags,
world IDs and valid constraint masks. Capacity failures are execution failures,
not empty successful contact observations.

Equal-priority geoms combine to the maximum contact dimension/friction and weighted
regularisation parameters. Higher priority selects that geom's parameters; negative
`solref` uses its separate native combination rule. All public colliding geoms
have the same settings, so no material-mixing interpretation is needed. Native
contact construction floors stored friction coefficients at `mjMINMU`/`MJ_MINMU`;
those unused coefficients create no tangential rows or forces with dimension 1.
In pinned
3.12, collision candidates use margin plus gap, while active constraints use margin.
The public values are both zero; a candidate still does not prove positive loading.
GPU broadphase is native NXN with the five filtered payload/fixture pairs (filter
bitmask 11). Each ordinary collision pass resets counts and rebuilds its context;
there is no retained primitive manifold cache. CPU constructs contacts and constraint
rows in its ordinary position stage. Sleeping is disabled and there are no flex,
mesh or imported-asset collision paths in this model.

The versioned source basis is Newton 1.6.1 `solver_mujoco.py` and MJCF importer,
MuJoCo 3.12.0 `engine_forward.c`, `engine_core_constraint.c`,
`engine_collision_driver.c`, `engine_collision_box.c` and `engine_solver.c`, and
MuJoCo Warp 3.12.0 `forward.py`, `collision_driver.py`, `collision_core.py`, `collision_convex.py`,
`collision_primitive_core.py`, `constraint.py`, `solver.py`, `support.py`, `io.py`
and `types.py`. See the versioned [MuJoCo computation reference](https://mujoco.readthedocs.io/en/3.12.0/computation/index.html),
[model documentation](https://mujoco.readthedocs.io/en/3.12.0/modeling.html) and
[Newton solver documentation](https://newton-physics.github.io/newton/1.6.1/solvers/mujoco.html).

## Load-sharing seating and the unchanged servo

Zero command requests rest; it neither restores support position nor transfers
all payload weight to the tray. The original affine velocity servo remains

```text
F = clip(19.62 + 100*(u_native - support_velocity_z), ±effort_limit) N
```

Commands saturate at ±0.05 m/s; the effort limit is 22–25 N. For a stationary
support/payload away from a slide stop, with vertical tendon component `Tz`,
normal fixture load `Cz` and no vertical wind:

```text
support: 0 = F - 9.81 - Tz
payload: 0 = -9.81 + Tz + Cz
therefore: Tz = 9.81 + 100*u; Cz = -100*u
```

The default `u=-0.02` m/s gives `F=17.62 N`, `Tz=7.81 N`, `Cz=2 N`: approximately
79.61% tendon and 20.39% fixture weight support. Minimum stationary admitted effort
is 14.62 N, requiring `Tz≥4.81 N`. Complete unloading at rest would require
`F=9.81 N`, or `u=-0.0981 m/s`, outside the command bounds. A signed joint-limit
reaction enters the support equation separately. Seating explicitly excludes an
active slide-limit row. Motion while supported, transient touch, rebound/re-lift,
full unloading and holding at a travel limit are distinct physical cases.

The compliant equilibrium also differs from the contact-free wind derivation.
At zero velocity/acceleration each active regularised row satisfies `R*f=aref`.
For the positive time-constant settings here, let `e` be row penetration/extension,
`d(e)` the native impedance and `A0` the native reference inverse weight:

```text
d(e)^2 * e / (dmax*time_constant)^2 = (1-d(e)) * A0 * f
```

The tendon has `A0=2 kg^-1`, force 7.81 N; four symmetric normal contacts each
have `A0=1 kg^-1`, force 0.5 N. Their lever-arm moments cancel. The coupled current
Jacobian still includes the rotational terms: it is not replaced by those scalar
reference weights. An actual-engine diagnostic initialises this analytically
computed equilibrium and verifies forces and motion without a settling warm-up.

A clean seat requires continuous 0.5 s positive seat loading, no rim load anywhere
in the history, payload footprint inside the interior, angle ≤0.02 rad, angular
speed ≤0.01 rad/s, payload/support speeds ≤0.001 m/s, penetration ≤1 mm, and no
slide-limit row. The footprint uses a conservative radius
`0.05*(1+2*abs(sin(angle)))` in both world horizontal axes. Each failed interval
resets dwell to zero. This is a bounded **load-sharing seat**, not full load transfer.
Contact may block a lowering velocity request while actual native effort remains
healthy; zero realised speed is not itself actuator failure.

## Timing, forces and events

For absolute interval `k`, the scene selects servo and wind, applies the existing
input bounds, clears Newton's current body-force buffer, and applies wind once
at the moving payload COM. SolverMuJoCo transfers current state/controls and
executes the backend's forward dynamics, including native collision in the
position stage, velocity evaluation, actuation and constraints, followed by Euler
integration. Transfer/FK and buffer swap complete the endpoint. The scene then
copies native force-stage observations, validates endpoint motion and updates
events/dwell once. Capture is permitted at that completed boundary.

| Observation | Time/stage | Meaning |
| --- | --- | --- |
| Geometry gaps | completed endpoint `(k+1)*dt` | Box separating-axis gap; not Euclidean closest distance |
| Contact distance, point, frame | position evaluation at `k*dt` | Signed penetration, native midpoint, frame rows |
| Point velocity | pre-resolution velocity stage at `k*dt` | Includes translation and rotation of both bodies |
| Contact, tendon and servo forces | preceding native constraint stage | Solver estimates in N, not impulses |
| Interval contact impulse | force multiplied by declared `dt` | N s; native integration `dt` also recorded |
| Pose and velocity | completed endpoint | Includes that interval's response |
| Event report | completed endpoint | Brackets earlier force-stage observations; no substep timestamp |

The native accumulated clock is recorded separately from the integer-grid clock.
GPU integration `dt` has float32 precision; it is not reconstructed from step
indices. No continuous collision detection or continuous-time impact instant is
claimed. The native option name `NATIVECCD` refers to the convex collision path,
not a guarantee of temporal continuous collision detection.

Native frame rows are `(normal, tangent1, tangent2)` from geom0 towards geom1.
`point_world_m` is the midpoint of the surface witnesses. Dimension 1 has one
normal constraint row; type and contact association are checked before reading
its multiplier. Force on geom1 is `frame.T @ (normal_force,0,0)`; force on geom0
has the opposite sign. The copied payload normal/force uses that sign regardless
of native geom ordering. Tendon-limit and slide-limit rows remain separate. The
scene never sums unidentified rows or treats total-body native force as contact-only.
No postconstraint/forward call is needed to decode these rows.

```text
v_point = v_com + omega_world × (point_world - com_world)
v_relative = v_payload_point - v_fixture_point
moment_about_COM = (point_world - payload_COM) × force_on_payload
```

Native `cvel` is angular-first and referenced to the subtree COM; the reader first
translates it to each body's COM. Both bodies' point velocities are included even
though this fixture is static. Tests compare with the preceding endpoint's COM
velocity and angular velocity, rather than substituting post-impact velocity.
An inclined-plane diagnostic with a rotated body independently checks native
force APIs, world/local frame signs, off-centre torque and frictionless slip.

`contacts=None` at the initial boundary means unavailable: no ordinary episode
interval has completed. SolverMuJoCo performs a CPU `mj_forward` during native
construction, including before GPU model/data conversion; this initialises native
work and does not integrate or advance time. Those construction-stage force arrays
are not published as episode observations. The first ordinary step evaluates the
selected contact settings and actual interval inputs. Fresh destination construction
also precedes snapshot copying; restore itself performs no forward evaluation.
Later `contacts=()` means available and empty. Every candidate remains in raw
records, including zero force. Geometry closure, native candidate, active row,
positive normal loading, tangential slip and endpoint motion are distinct fields.
`constraint_active` means a constructed native constraint row, independently of
whether its multiplier is positive; it is not a claim of positive loading.
The initial geometry is available without running contact resolution.

Events are per payload/surface pair, not persistent native contact-point IDs.
First resolved contact means an active native row with strictly positive normal
force. Changing multiplicity keeps the same pair event open. Any unloaded interval
closes it; re-contact creates a new event. No smoothing or short-gap merging occurs.
Simultaneous surfaces are processed in `seat, rim_x_neg, rim_x_pos, rim_y_neg,
rim_y_pos` order. Raw native indices/row addresses have only interval-local meaning.
Initial contact has no invented predecessor. Final open events remain open.

Onset/removal brackets retain consecutive force-stage times; temporal resolution
is one declared step. Events retain first points/approach velocities, loaded
interval duration, vector and normal impulse, maximum simultaneous aggregate load
and maximum individual-point load. Peaks from different times are never added.
The complete preceding row remains in the raw trajectory. Final outcomes are
`seated`, `rim-strike` or `unsuccessful`; earlier samples are `pending`. A rim strike
can be a completed, physically valid unsuccessful attempt. Unsupported motion or
native failure raises an execution error; comparison mismatch is separately a
completed report with `passed: false`.

## Independent physical references

Every interval uses actual native wind, tendon and contact forces:

```text
m*delta(v_payload) = (m*g + wind + tendon + sum(contact))*dt
M*delta(v_support_z) = (actuator - M*g_magnitude - tendon_z + joint_limit)*dt
I*delta(omega) = sum((point-COM) × contact_force + contact_moment)*dt
```

The declared spherical inertia is world-rotation invariant; its native float32
principal-inertia discrepancy is bounded independently. A separate rim reference
forms the actual native tensor from its principal values and inertia-frame
quaternion, rotates it using each endpoint orientation, and checks the change
in `I_world * omega_world` against the force-stage moment. This checks the
Euler integration and world angular-velocity convention within the same budgets.
The moment calculation
uses force-stage points/COM, not endpoint lever arms. Combined vertical momentum
cancels only the internal tendon. A complete combined horizontal balance would
also need the support's horizontal constraint reaction; no such reference is
claimed. No exact energy-conservation or hard-restitution law is imposed on soft,
dissipative contact.

Predeclared tolerances are 2e-6 N s linear and 2e-7 N m s angular per interval,
1e-5 N s per-body full-episode linear, 2e-5 N s combined vertical and 2e-6 N m s
full-episode angular. Settled force checks use 0.02 N over [2,3] s. Sensitivity
screens compare 1/2 ms and contact time constants 0.016/0.020/0.024 s: onset/removal
brackets within 0.01 s, aggregate peak within 30%, total impulse within 5%, penetration
below 2 mm and unchanged reference outcome/continuous dwell. These physical and
sensitivity tolerances are never used as replay/restoration tolerances.

## Measured physical results

These are final selected-model host measurements; the rejected generic-convex and
looser-solver candidates below are distinct. Normal impulse integrates all ordinary
intervals [0,3] s for seat/release and [0,1] s for rim, including empty intervals.
Mean fixture load includes the same complete window; instantaneous forces remain
in JSONL. Peaks are simultaneous normal sums, not sums of individual peaks.

| Reference / metric | CPU | GPU |
| --- | ---: | ---: |
| seat: Outcome | seated | seated |
| seat: Peak simultaneous normal force (N) | 3.76156033 | 3.76171517 |
| seat: Peak individual point force (N) | 0.940390082 | 0.940428793 |
| seat: Normal impulse (N s) | 4.00742228 | 4.00744099 |
| seat: Maximum native penetration (mm) | 0.1264196 | 0.1266561 |
| seat: Final dwell (s) | 1.92 | 1.92 |
| seat: Final payload speed (m/s) | 1.884754e-05 | 1.877783e-05 |
| seat: Maximum rotation (rad) | 0 | 0 |
| seat: Final angular speed (rad/s) | 1.495826e-21 | 1.277165e-10 |
| rim: Outcome | rim-strike | rim-strike |
| rim: Peak simultaneous normal force (N) | 3.06507061 | 3.06501842 |
| rim: Peak individual point force (N) | 1.53253531 | 1.53250921 |
| rim: Normal impulse (N s) | 0.309738026 | 0.30973417 |
| rim: Maximum native penetration (mm) | 0.1320735 | 0.1320685 |
| rim: Final dwell (s) | 0 | 0 |
| rim: Final payload speed (m/s) | 0.03180891 | 0.03180918 |
| rim: Maximum rotation (rad) | 0.4410232 | 0.4410309 |
| rim: Final angular speed (rad/s) | 1.202799 | 1.202849 |
| release: Outcome | unsuccessful | unsuccessful |
| release: Peak simultaneous normal force (N) | 3.76156033 | 3.76171517 |
| release: Peak individual point force (N) | 0.940390082 | 0.940428793 |
| release: Normal impulse (N s) | 1.99722056 | 1.99722525 |
| release: Maximum native penetration (mm) | 0.1264196 | 0.1266561 |
| release: Final dwell (s) | 0 | 0 |
| release: Final payload speed (m/s) | 0.04113307 | 0.04113331 |
| release: Maximum rotation (rad) | 0 | 0 |
| release: Final angular speed (rad/s) | 3.227695e-17 | 1.738434e-10 |

Both selected paths bracket seat onset at [1.008,1.010] s and rim onset at
[0.508,0.510] s (force-stage times). Initial loading is reported at the following
endpoint. The first positively loaded points have approaching normal velocities
about -0.0199971 m/s (CPU) and -0.0199975 m/s (GPU) for the seat, and
-0.0199971 / -0.0199980 m/s for the rim. These are actual pre-resolution
point velocities, not command values or post-impact velocities. Clean seats retain four contacts and a single open event; rims change
from four points to two within the same pair event. The release record uses a
+0.1 N gust on steps [700,1000), then reverses the servo at step 1000. Both devices
bracket removal at [1.998,2.000] s; its final label is `unsuccessful` because the
payload has deliberately lifted away, not because execution or comparison failed.
No free rebound occurs in the centred seat: loading remains continuous. Residual
seat speed is approximately 1.88e-5 m/s. Rim motion continues at the final boundary;
there is no settling or full weight-transfer claim.

The settled [2,3] s mean fixture/tendon/actuator loads are respectively
`1.999993648 / 7.810006772 / 17.620007191 N` on CPU and
`2.000006841 / 7.809993685 / 17.619994663 N` on GPU. Maximum static payload force
imbalance is 4.20e-7 N / 1.27e-5 N; support imbalance 4.20e-7 N / 4.03e-4 N.
Maximum COM moment is zero / 6.33e-9 N m. Slide-limit force is zero. Final seat
penetration is 0.0230651 / 0.0230633 mm and support Z is approximately -0.01993 m,
well inside the travel limits. Whole-episode
mean fixture-force magnitudes for seat are 1.335807426 / 1.335813664 N, and for rim
0.309738026 / 0.309734177 N. These means include the initial flight interval and are
not the settled load share.

Across the six retained episodes, maximum per-interval payload momentum residual
is 1.87e-9 N s on CPU and 8.64e-9 N s on GPU. Maximum per-interval angular residual
is 1.18e-9 / 3.99e-9 N m s. Full-episode per-body linear residual stays below
1.42e-6 N s, combined vertical below 2.70e-6 N s, and angular below 2.79e-7 N m s.
The independent gravity reference is the declared -9.81 m/s²; native float32
construction gives native gravity -9.8100004196167 m/s², which contributes to
accumulated residuals even on CPU. These are
physical discrepancies, not replay differences: all replay/restore differences in
these recorded episodes are exactly zero within each device.

Private touching and 0.1 mm overlap diagnostics resolve with positive native load
on both devices; float32 construction gives touching a small signed uncertainty.
A 3 mm initial overlap fails the penetration guard. None of these initial states
is a public setup option. Offsets ±0.021 m strike the rim and can later load seat
and rim simultaneously; offset 0.019 m clears the rim. Raw intervals retain both
surfaces and multiplicity changes. At +0.021 m both devices bracket rim unloading
at [0.776,0.778] s and reloading at [0.778,0.780] s while the seat becomes loaded.
These are separate pair loading events; the intervening zero-load interval is
retained rather than merged. The 1/2 ms and 0.016/0.024 s
contact-time sensitivity matrix passes its original outcome, dwell, impulse, force,
penetration and bracket thresholds on both devices after fixed path/accuracy
selection. Halving the timestep changes peak normal force by at most 0.041%,
normal impulse by at most 0.015%, and onset upper bounds by 1 ms; removal upper
bounds remain at 2 s. The 0.016/0.024 s numerical time constants change seat peaks
by approximately +25.16%/-16.74%, but impulse by at most 0.026%. Sensitivity peak
penetration stays below 0.158 mm and clean dwell remains at least 1.904 s. These
force sensitivities are a reason not to treat solver forces as calibrated impact. An effort-limited +0.05 m/s release reaches the actual 22 N effort limit,
then separates under a coincident gust removal, with no slide-stop assistance.

At the execution velocity bounds, a 2 ms endpoint translation is at most 0.6 mm;
a 5 rad/s box rotation moves a corner by at most about 0.87 mm. Their sum is below
the 10 mm rim thickness. Native approach/grazing references show no tunnelling.
This displacement argument is a geometric screen, not a replacement for the
native response tests or a continuous-time collision-detection guarantee.

## Contact checkpoint inventory

The contact checkpoint wraps the existing solver-specific wind checkpoint and adds
an immutable completed contact sample with complete event/dwell history. It has the
same-process, same explicit device, in-memory lifetime; persistence and cross-process
restart are rejected. It is distinct from free fall's restricted reconstruction.

| State category | Treatment and reason |
| --- | --- |
| Newton current joint state and controls | Independently copied by the existing checkpoint; float32 transfer state is not reconstructed from native float64 |
| Following state and body external-force buffers | Overwritten by the next ordinary solver/force-clear stage; stale-buffer diagnostics required |
| Native integration state | Captured with native state API: qpos/qvel, controls, applied channels, integration time, warm-start state and selected native integration inventory |
| Contact points/counts/frames, constraints/row addresses/forces | Next position/constraint stages rebuild before use; cached completed observation is separately preserved |
| Collision broad/narrow-phase work | Rebuilt by native collision; stale destination contact history must not alter continuation |
| Friction/stick-slip history | Absent under selected dimension-1 zero-friction law |
| Fixture dynamic state | Absent: static geometry/transform is immutable compatibility data |
| Sleeping/islands | Sleeping disabled; native constraint/island ordering rebuilt, no sleeping history captured |
| Solver counters, absolute indices, native clock | Existing checkpoint captures the declared counters/clocks; remaining budget stays original |
| Contact availability and force-stage cache | Captured, including initial unavailable semantics and native clocks |
| Open/closed events, onset brackets, impulses, peaks, dwell | Captured; never recomputed by capture/restore or counted twice |
| Servo and wind profiles/bookkeeping | Original immutable profiles plus existing cached observations/cursor; no alternate public future |
| Process/global mutable inputs | Native callbacks rejected; no external controller/random state admitted |
| Compatibility | Geometry/transforms, masses/COM/inertias, filters, law/settings/capacities, event/representation versions, original profiles/budget, runtime/process/device identity |

The measured integration signature has 49 values: time, eight qpos components,
seven qvel, seven acceleration warm-start components, one control, seven generalised
applied forces and three bodies' six-component applied wrenches. Native activation,
history, equality-active, mocap and user-data lengths are all zero in this family.
A named tendon limit is a unilateral constraint, not an equality-active state.
CPU warnings/GPU overflow must remain clear in valid scenes; a failed scene cannot
be used as a restore destination. Solver iteration counts/work arrays are overwritten
at the next solve; the Newton wrapper's step counter is captured separately.

Capture synchronises GPU copies through the established native snapshot path and
owns independent arrays. Observation/capture does not advance dynamics, solve
contacts, select the next input, consume events or accumulate impulse/dwell. Restore
copies state and the cache without forward evaluation or warm-up. Incompatible,
incomplete, non-finite or corrupt snapshots are rejected before mutation where
detectable; an unexpected native restore failure invalidates the destination.

Tests compare every nested public quantity through the entire remaining original
future, including variable contact counts, event first-points, clocks and final
outcomes. They include independent replay, fresh destinations, genuine valid
contact/command/wind-divergent histories, stale active versus contact-free states,
reused snapshots and repeated observation/capture. Omitting event history produces
future event discrepancies even when body motion agrees. Stale native contact-force
workspace is tested as overwritten, not promoted to a captured dependency. Count
the captured boundary once when joining a prefix and restored suffix.

The compact continuation matrix uses 2 ms and captures every observed change in
contact multiplicity/phase plus input boundaries and episode endpoints. On both
devices the final selected-model capture steps are:

| Reference | Completed capture steps | Whole remaining future |
| --- | --- | --- |
| Seat | 0, 1, 505, 506, 540, 541, 750, 1499, 1500 | Formation, continuous loading, full dwell, open final event |
| Rim | 0, 1, 250, 255, 256, 271, 272, 499, 500 | Off-centre impact, multiplicity change, continued rotation |
| Release with gust [700,1000) | 0, 1, 505, 506, 540, 541, 700, 701, 704, 705, 750, 1000, 1001, 1004, 1005, 1499, 1500 | Active-contact wind, servo reversal, removal, subsequent flight |

Each capture in this matrix is restored into fresh, engine-driven and reused
destinations, with exact full-suffix comparisons and independent momentum checks.
A separate offset +0.021 m case captures simultaneous seat/rim pair and point-count
changes through 600 steps, including rim removal. The physics/sensitivity matrix
uses both 1 and 2 ms; it is not an exhaustive Cartesian product of every admitted
input, capture, timestep and fixture offset.

## Python and installed CLI

```python
from brics.examples.contact import (
    contact_reference,
    simulate_contact,
    capture_contact,
    continue_contact,
)
from brics.contact_probe import ContactProbeConfig, run_contact_probe

config = contact_reference("seat", device="cpu")
samples = simulate_contact(config)
checkpoint = capture_contact(config, 550)
remainder = continue_contact(checkpoint)
report = run_contact_probe(ContactProbeConfig(config, 550, "divergent"))
```

```bash
brics contact --reference seat --device cpu --output-dir outputs/contact-seat
brics contact --reference rim --device cuda:0 --output-dir outputs/contact-rim
brics determinism --scene contact --reference release --snapshot-step 1100 \
  --destination divergent --device cuda:0 --output-dir outputs/contact-release-probe
```

The reference profiles are: `seat`, -0.02 m/s from zero for 3 s; `rim`, the same
command with fixture X=0.11 m for 1 s; `release`, -0.02 then +0.02 m/s at 2 s,
ending at 3 s. Here release means commanded lift-away from the fixture; it never
releases the tendon or changes the constraint graph. Budgets may be truncated, including zero-step runs, within the
original bounded duration. CLI wind defaults to zero for contact; the existing
signed baseline and one absolute rectangular gust flags apply. Coincident inputs
are both selected at the interval boundary before collision/force resolution.
There is no general scripting/controller framework.

`trajectory.jsonl` contains one full `ContactSample` per physics boundary; the
parallel CSV preserves the existing flat wind/servo endpoint format. Probe records
contain reference/replay/restored JSONL and CSV, separate comparison reports,
capture/remaining-budget details and actual destination history. Configuration,
parameter provenance, native construction, device/runtime and original profiles
are recorded. Existing output directories are refused. Running/completed/failed
records, original exceptions and CLI exit codes retain their existing meanings.
For a [failed probe](../commands.md#inspect-a-failed-probe), verify each
advertised JSONL and CSV pair before using the observations.
Ordinary imports, validation and help require no optional engine.

`compare_contact_trajectories` takes two equally long, non-empty sequences of
`ContactSample`. Each `wind.actuation.step_index` must advance by one from
any non-negative integer. Check the [comparison rules](../validation.md#trajectory-comparisons)
before building rows by hand. A point needs an actual Boolean
`constraint_active` and integer IDs, even when only one row contains that
point. An unavailable contact stage (`None`), an empty stage (`()`) and a
point carrying zero normal force are three different observations. A valid
change in point count produces a mismatch. The report keeps tuple indices
and can count several discrete differences for one missing point.

## Reading restoration evidence

For both contact and [placement safety measurements](suspension-safety.md#evaluator-history-before-restore),
read **what changed before restore** separately from **what matched afterwards**.
`checkpoint.destination` records the request. To check that a test actually
replaced a loaded seat with an unloaded state, for example, inspect the force and
event witnesses at the boundary. A change in wind alone cannot establish that.

```python
evidence = report.restoration_evidence
if evidence is not None:
    print(evidence.physical_divergence)
    if evidence.matched is not None:
        pairs = evidence.matched.quantities
        key = "native_wind_force_world_n"
        print(pairs[key].compared_rows)
        print(pairs[key].first_difference)
    prior = evidence.before_restore.quantities
    loads = prior["normal_loads_n"]
    events = prior["open_contact_events"]
    print(loads.first_difference)
    print(events.first_difference)
print(report.replay.identical)
print(report.restore.identical)
```

The same fields appear under `restoration_evidence` (version 1) in a completed
`probe.json`. This addition keeps manifest schema 1, the three trajectory pairs
and the checkpoint formats. Treat an absent field in an older record or `None`
in a manually constructed report as **unknown** coverage.

### Which steps are compared

Let `N` be the episode length in intervals, `k` the capture step and `h` the
number of intervals actually run on the destination before restore.

- `matched` compares source and driven destination at equal steps from 0 through
  `h`, even when `h` falls before or after `k`. An early change counts even if
  the endpoints later coincide. A fresh destination has no matched drive.
- `before_restore` compares the captured sample at `k` with the live destination
  sample about to be replaced at `h` (0 for fresh). These states may have
  different ages. Only the matched comparison can establish physical divergence.
- Replay compares 0 through `N`. Restoration compares `k` through `N`, including
  the cached boundary once and every remaining interval under the original
  profiles. A final safety capture checks only the cached boundary.

Each comparison in the evidence gives both start steps, `sample_count` and
`identical_rows` for full records, including labels. Each quantity counts rows
with two available values in `compared_rows`. `first_difference` gives both
values and absolute steps for the first unequal pair. A change between missing
and present has its own `first_availability_difference`. Check the count before
interpreting a null witness. For example, initial force data are unavailable.
An empty contact list is an observation. At step `i > 0`, input and force data
describe interval `i - 1`, alongside the resulting endpoint motion.

### What counts as physical divergence

- `observed` requires a paired difference in native wind or servo input, measured
  payload, anchor or joint motion, actuator effort, tension, joint limit force
  or positive normal load by surface. Orientation treats opposite signs of the
  same quaternion as equivalent here. Raw rotations remain sign-sensitive in
  the record and both exact comparisons.
- `unexercised` means the driven history showed no such difference. Requests
  can clip or round to the same input. A phase label, clock, contact candidate,
  event or evaluator history alone cannot establish physical divergence.
- `not-requested` identifies a fresh destination.

Inspect `contacts` for the native candidates and `active_surfaces` for active
constraints. `loaded_surfaces` and `normal_loads_n` use only active points
with positive normal force. `open_contact_events` identifies surface, event
index and onset bracket. `contact_events` also retains closed history. Dwell,
contact phase and task outcome are separate observations.

The private drive holds if the capture contains any candidate and otherwise
requests −0.02 m/s from step zero. It applies a constant X force of magnitude
0.05 N for contact or 0.2 N for safety. Its sign opposes the first nonzero
native source X force over the matched intervals, including gusts. With no
such force it uses positive X. Later forces can coincide. Duration is capped
by the episode and by 0.8 s for absolute fixture X offsets above 0.09 m or
1.5 s otherwise. The original profiles are reinstated before restoration.

`checkpoint.divergent_history` retains the actual drive parameters and endpoint
or is null for fresh. The evidence summarises copied observations. It cannot
reconstruct every intermediate destination row or identify changes in hidden
solver state. It adds no simulation or evaluation steps.

The CLI prints physical coverage, replay and restoration separately.
`results.passed` and exit 0 require both exact comparisons, including labels,
even when physical divergence was unexercised. A completed mismatch retains
the first difference and exits 1. Execution or output failure also exits 1.
Check for a completed record before using results. Failed records may lack
evidence and there is no guaranteed partial probe trajectory. Invalid arguments
exit 2.

## Verification record and retained failures

The repository audit started from fetched `main` at
`97dc99e27f8fe1febbb3061ff383a72f09f3b436` (PR 5 squash #24). Its complete tree
matched verified `feat/suspension-wind` tip
`f5978f075c820e11b4a57d7ddb62cd5f7694dd76`. `feat/suspension-contact` was created
from that updated main; the PR 5 branch was preserved, with no stacking dependency.

Measured host: Linux x86-64, Python 3.12.15, Newton 1.6.1, Warp 1.17.0,
MuJoCo/MuJoCo Warp 3.12.0, RTX 5070 Ti, driver 595.112.07. These are measurements
of this checkout, not a portability claim or copied PR 5 result. The pinned image
uses Python 3.12.3 with the same four engine pins. Its digest is
`nvcr.io/nvidia/isaac-lab@sha256:d47169952b55effb46dba8f79761d381532b521561ecba38a3019adc7648884b`;
wheel checks inherit its engines with `--no-deps`, without re-resolution. Generated protocols,
source hashes, raw runs and test logs are under ignored `outputs/suspension-contact/`.
They are not required to execute the package and are excluded from distributions.

The following commands identify the checks; the ignored verification records add
start/end hashes, exact arguments, exit status and wall time. Enabled device checks
fail for missing engines/devices; other-device skips are deliberately disabled
checks, not passing physics evidence.

```bash
.venv/bin/python -m pytest -q
BRICS_RUN_CPU_TESTS=1 .venv/bin/python -m pytest -q -m cpu
BRICS_RUN_GPU_TESTS=1 .venv/bin/python -m pytest -q -m gpu
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 python -m pytest -q -m cpu
docker compose run --rm -T --no-deps brics-isaac-lab python -m pytest -q -m gpu
uv build --out-dir dist/suspension-contact-release
BRICS_DIST_DIR=dist/suspension-contact-release .venv/bin/python -m pytest -q tests/test_distribution.py
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-contact-verified/brics-0.1.0-py3-none-any.whl --device cpu
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-contact-verified/brics-0.1.0-py3-none-any.whl --device cuda:0
docker compose run --rm -T --no-deps --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/suspension-contact-verified/brics-0.1.0-py3-none-any.whl --device cpu --inherit-engine
docker compose run --rm -T --no-deps --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/suspension-contact-verified/brics-0.1.0-py3-none-any.whl --device cuda:0 --inherit-engine
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-contact-release/brics-0.1.0-py3-none-any.whl
uv run --no-sync ruff check .
uv run --no-sync ruff format --check .
uv run --no-sync mypy
uv run --no-sync mkdocs build --strict
docker compose --profile isaac config --quiet
docker compose run --build --rm -T brics-dev
uvx --from twine==6.2.0 twine check --strict dist/suspension-contact-release/brics-0.1.0*
```

| Check | Final recorded result |
| --- | --- |
| Host without enabled physics | 649 passed; 504 disabled/special-environment skips |
| Source CPU, host and pinned image separately | Each 244 passed, 907 deselected; final actual-inertia follow-up also passes |
| Source GPU, host and pinned image separately | Each 245 passed, 906 deselected; final actual-inertia follow-up also passes |
| Full installed CPU wheel, host and pinned image separately | Each 873 passed; 244 other-device skips |
| Full installed GPU wheel, host and pinned image separately | Each 874 passed; 243 other-device skips |
| Fresh base wheel, final README metadata | 633 passed; 486 disabled-physics skips |
| Final release installed metadata/imports and actual-inertia reference | 11 passed per device/environment, one other-device skip and 14 deselected |
| Final-runtime installed CLI/recording follow-up | 60 passed per device/environment; 14 other-device skips |
| Selected-model contact matrix | 127 passed; later simultaneous-pair continuation 2 passed and failure-record checks 8 passed |
| Final archive contents and external README links | 3 passed |
| Ruff lint/format, configured mypy | Passed; 17 application modules |
| Isolated installed typing and engine-free mypy | Passed; two deliberately wrong calls rejected with `arg-type`, corrected consumer accepted |
| Strict documentation and rendered guide inspection | Passed; geometry, timing, results, inventory and related-guide links inspected on desktop/mobile |
| Metadata, Compose and development image | Passed |

All final runs above completed with exit status zero. Full GPU source runs took
3256.82 s on the host and 3635.55 s in the image; full GPU wheel tests took
2901.21 s and 3187.91 s respectively. CPU wheel tests took 448.22 s / 512.95 s.
These are verification wall times, not simulation performance benchmarks. CPU
replay and restore reports are independently exact; GPU replay and restore reports
are independently exact. No cross-device equality or portability is claimed.

The final actual-inertia test was added after the full suites loaded their test
modules. It was run separately on both source devices and against fresh final
wheel installations on both host and pinned-image devices. Later CLI help corrections
were tested in the installed CLI/recording follow-up. Full wheel regressions use
`dist/suspension-contact-verified/`; the final README capability correction changes
only `METADATA` and its `RECORD` digest in `dist/suspension-contact-release/`.
Every installed `brics/` file is byte-identical to the full-device-tested runtime
and current checkout. Final base, typing, metadata, archive and native-inertia
follow-ups use the release wheel. Rebuilding the final source archive produced
an identical wheel in this measured build environment:

```text
full-device runtime wheel: 33c3d444c9b87dd097069e24d1a0bdbde4862236de9054c1a2d09b743becdc85
final release wheel:      35b508e6091ea0e2716835dbf3eff58e183c0bc88684729116659c5eb92826b4
final source archive:     ad66b2ad0f030d0ed6f80ccfb0f928e359a6c0d7d4f4bc7f52eb51dad1728120
```

Retained failures include the exploratory wrapper keyword error, the three-second
rim rotation-bound failure, GPU generic-convex contact gaps at 1 ms, and near-edge
native force/acceleration residuals exceeding the original momentum budget.
Selecting primitives alone left two near-edge failures; the declared contact-family
1e-12 accuracy candidate passed those existing tests before promotion. An initial
intended-inertia assertion was corrected using the unchanged baseline, as explained
above. Early test-harness failures (a sample-field spelling, selected-test import
path and a fixed onset assumption) retain their corrected follow-ups. A first
artifact-comparison helper attempted to read a ZIP directory as a file; its corrected
file-only comparison passes. None is silently counted as successful verification.

An obsolete installed GPU host run was intentionally stopped after the CLI-help
correction. The obsolete container-wheel supervisor exited with SIGTERM while its
container remained alive; that owned container was stopped. Both are explicitly
interrupted, not passing runs, and replaced by the complete final-runtime checks.
Earlier loaded tests, exploratory candidates and corrected follow-ups remain
separate in the evidence. No force clipping, contact-row omission or physical
acceptance relaxation was used.

Retained evidence includes `PROTOCOL.md`, `audit.json`, native source hashes and
construction inventory; `cpu-*-probe/` and `cuda-0-*-probe/` raw JSONL/CSV and separate
replay/restore reports; `physical-residuals.json`, `sensitivity-summary.json` and
`capture-matrix.json`; `final-verification-index.json`, command/status logs, artifact manifests and
rendered screenshots. These ignored files are useful local evidence, not supported
execution dependencies. The GitHub workflow was inspected but has not been run
remotely: this work is local, unpushed and unpublished.

## PR 7 safety S0 handoff

PR 6 supplies evaluator truth prerequisites, not S0 or controller observations.
PR 7 must separately establish all documented S0 criteria:

- Landing speed at actual force-stage contact points, including rotational point
  velocity and both bodies, with discrete onset brackets and no post-impact substitute.
- Phase-aware clearance that permits declared seat contact while retaining rim and
  forbidden-pair collisions. The SAT gap is not a general signed-distance sensor.
- Swing angle/rate alongside payload orientation/angular velocity; these are different
  quantities after off-centre contact.
- Static exclusion-zone geometry, margins, occupancy/exposure duration and zone-entry
  references. PR 6 has no zones or zone-entry evaluator.
- Versioned thresholds, margins, event definitions and outcome taxonomy, including
  clean seat, rim strike, zone entry and over-speed landing references. Current
  numerical guards and task labels are not hazard thresholds.
- Separation of evaluator truth from any future controller observations, with honest
  observation availability, clocks and missing-data policy.
- Contact-metric sensitivity and retained failing episodes, including collision-path
  effects, force-stage errors, short removals and unsupported rotation.
- Restore preservation of future safety history: previous margin samples, phase,
  first-entry/onset brackets, continuous and cumulative exposure, maxima/impulses,
  open hazard events, threshold/version identity and any evaluator filtering state.

Passing the bounded clean-seat/rim references does **not** implement safety S0,
establish real-world safety or calibrated impact behaviour, or automatically
complete reusable placement, camera/perception, safety or other roadmap milestones.

## PR 7 evaluator extension

The [bounded safety S0 guide](suspension-safety.md) now specifies declarations,
compiled endpoint geometry, phase-aware permission, native landing-point speed,
forbidden collision, swing, static zones, exposure and evaluator-history checkpoints.
It preserves this physical model and its task/force/event conventions. In particular,
load-sharing seating is not full unloading; candidate/constraint/loading are distinct;
SAT gap is not Euclidean distance; and contact data precede the endpoint. S0 calls
no native forward refresh and adds no forces or enforcement. PR 6 evidence remains
physical/contact evidence only; PR 7 has its own verification ledger.
