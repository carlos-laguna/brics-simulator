# Bounded placement safety S0

PR 7 adds **measurement**, without enforcement, to the
[PR 6 receiving-tray world](suspension-contact.md). The public contract is
`placement-s0-v1`: explicit hazards, phase-aware margins, native landing-point
measurements, reproducible events, per-hazard exposure and continuation of evaluator
history. It is a bounded application of [ADR 006](../adr/006-safety-as-measured-platform-capability.md),
not a general hazard language or a reusable placement benchmark.

Passing these checks establishes only this simulated measurement capability. It
does not establish real-world safety, calibrated injury or impact behaviour,
regulatory compliance, a safety controller or a certified risk bound.

## Physical and application boundary

The physical model, guards and task outcome are unchanged. Newton 1.6.1 with Warp
1.17.0 uses MuJoCo C 3.12.0 on CPU and MuJoCo Warp 3.12.0 on an explicit CUDA device.
Linux x86-64/Python 3.12 is the verified platform; other platforms are unverified.
No optional engine is needed to import configurations, inspect records, validate
inputs or request CLI help.

The family retains two 1 kg bodies with diagonal COM inertias
(0.004, 0.004, 0.004) kg m², one world-Z support slide and one COM-to-COM upper-limit
1 m tendon. Gravity is (0,0,-9.81) m/s². The affine servo remains
`clip(19.62 + 100*(u_native - qd), ±Fmax)`, with requests limited to ±0.05 m/s,
22–25 N effort limits, ±0.1 m soft travel and rejection beyond ±0.102 m. Steps are
exactly 1 or 2 ms and the original episode budget is at most 6 s. Initial swing is
within ±0.01 rad; fixture X offset is within ±0.12 m and initial gap is 11–30 mm.

The frictionless native box/tray contact law, normal-only constraints, zero margin
and gap, compliance, Euler integration, capacities and solver settings are exactly
those in the contact guide. Only payload/fixture pairs collide. The support,
tendon and ground have no collision geometry. No zones become physical obstacles.

Physical validity still requires positive native tendon tension, line length
strictly between 1 and 1.005 m, support speed ≤0.2 m/s, payload COM speed ≤0.3 m/s,
polar excursion ≤0.1 rad, body orientation ≤0.5 rad, angular speed ≤5 rad/s,
penetration ≤2 mm and aggregate normal load ≤100 N. These are execution guards,
**not** safety thresholds or equipment ratings. Contact-free PR 0–5 retain their
original settings and interfaces.

Clean seating remains partial load sharing. Away from a slide limit, stationary
balance is `Tz = 9.81 + 100*u`, `Cz = -100*u`. The default -0.02 m/s command gives
about 7.81 N tendon support and 2 N fixture support. Full stationary unloading is
outside the command envelope. S0 neither changes nor reinterprets this task.

## Installed interfaces

```bash
brics safety --reference seat --device cpu --output-dir outputs/safety-seat
brics safety --reference rim --device cuda:0 --output-dir outputs/safety-rim
brics safety --reference zone --device cpu --output-dir outputs/safety-zone
brics safety --reference overspeed --device cuda:0 --output-dir outputs/safety-fast
brics determinism --scene safety --reference release --snapshot-step 1100 --destination divergent --device cuda:0 --output-dir outputs/safety-release-probe
```

`--time-step-s` accepts 0.001 or 0.002; `--steps` fixes the **original** budget,
including zero. A shorter reference truncates its original profile at that budget;
restoration never changes that budget or selects another future. Probe capture may
be zero, interior or final. Non-zero comparison tolerance is rejected. The S0 CLI
accepts only the small deterministic reference set, without arbitrary control or
wind overrides. Python exposes `SafetyConfig`, `SafetyThresholds`, `RiggingProxy`,
`ExclusionZone`, `BoxGeometry`, plain samples/events/assessments and opaque
`SafetyCheckpoint` values. There are no public native mutation handles.

| Reference | Original servo request | Prescribed world-X load | Original duration |
| --- | --- | --- | --- |
| `seat` | -0.02 m/s | 0 N | 3 s |
| `rim` | -0.02 m/s; fixture X=0.11 m | 0 N | 1 s |
| `overspeed` | -0.05 m/s | 0 N | 3 s |
| `zone` | Hold, 0 m/s | +0.2 N | 2 s |
| `hold` | Hold, 0 m/s | 0 N | 2 s |
| `release` | -0.02; +0.02 at 2 s; -0.02 at 2.2 s | +0.05 N on [1.4,2) s | 4 s |

Default thresholds were frozen before evaluating these references. Additional
Python verification profiles isolate angle/rate violations, a near miss and
simultaneous surfaces; they do not enlarge the physical operating envelope.

## Declarations, thresholds and coverage

All values below are **assumed illustrative placement parameters**, not calibrated,
certified or taken from a standard. Provenance is part of compatibility. Thresholds
are independent of task tolerances and physical runtime guards. Changing them or a
zone changes assessment, never physics.

| Stable hazard ID | Channels and units | Default threshold / sign rule |
| --- | --- | --- |
| `landing-normal` | First resolved pair points, m/s | 0.03 minus maximum approaching normal speed; violation <0 |
| `landing-tangent` | Same points, m/s | 0.08 minus maximum tangential speed; violation <0 |
| `clearance` | `payload:<surface>`, `rigging:<surface>`, m | Free-space distance minus 0.001; permitted seat distance plus 0.0005; violation <0 |
| `forbidden-contact` | `geometry:<surface>`, `native:<surface>`, m | Forbidden closure/overlap, distance ≤0; positive loading is a separate observation |
| `swing-angle` | `polar`, rad | 0.025 minus polar line angle; violation <0 |
| `swing-rate` | `direction`, rad/s | 0.04 minus total line-direction angular speed; violation <0 |
| `zone:<name>` | `payload`, `rigging`, m | Signed distance minus zone buffer; boundary ≤0 is inside |

Each declaration records its type, stable ID, coverage, provenance, boundary rule
and metric version. Equality is allowed for speed, swing and clearance thresholds;
closed zone and forbidden-collision boundaries include equality. No tolerance moves
a threshold. Native geometry reconstruction is qualified to 2e-7 m; pure analytic
query tests use 1e-10 m. These are distinct from physical integration tolerances
and from exact replay/restore comparisons.

| Geometry | Shape and coverage |
| --- | --- |
| Payload | Full COM-centred native box; nominal half extents (0.05, 0.05, 0.05) m; actual compiled dimensions and full pose copied. Its explicit inertia is not a uniform cube's. |
| Fixture | Actual compiled seat and four named rim boxes. All five retain clearance and collision measurement; only the declared seat top can be permitted. |
| Rigging | Closed straight capsule, assumed radius 0.002 m, between both moving COM attachments. End caps included, with no exclusions at attachments against fixture/zones. No physical cable contact, bending, slack or cable dynamics. |
| Support | Attachment position/velocity for line geometry and swing. Body clearance and occupancy are uncovered. |
| Zones | Always-active static oriented boxes in world coordinates. Evaluator geometry only; no dynamics, perception or obstacle response. |

Payload/support self-distance is not a hazard channel. Undeclared geometry, ground,
people, attachment hardware beyond the proxy, multiple cables and slack/re-tension
are uncovered. A clear payload COM alone never establishes full-body or rigging
clearance.

The default `side` zone has centre (0.2,0,-0.5) m and half extents
(0.025,0.1,0.5) m. The `zone` reference instead declares:

| Name | Centre, world m | Half extents, m |
| --- | --- | --- |
| `payload-lane` | (0.08, 0, -1) | (0.005, 0.1, 0.1) |
| `rigging-lane` | (0.015, 0, -0.5) | (0.001, 0.1, 0.05) |

Both reference zones use zero buffer.

Up to four uniquely named boxes are supported; an empty tuple explicitly declares
no zones. Centres lie within ±2 m; half extents are 1 micrometre–2 m and buffers
0–0.1 m. Every zone is independently assessed; simultaneous zone exposure is not
summed into a risk score.

## Geometric query meaning

The evaluator uses **copied endpoint body poses and actual compiled geometry**.
Native construction already rounds through float32, including CPU models whose
subsequent dynamics use float64. Nominal dimensions are insufficient for strict
boundary comparisons. Scalar-first local-to-world quaternions within 1e-5 of unit
norm are normalised on the copied value; `q` and `-q` are equivalent. Malformed or
non-finite geometry is rejected. This operation does not modify native state.

For disjoint boxes, the result is the true minimum Euclidean separation of the
reconstructed boxes. The finite feature search considers vertex/box and edge/edge
closest pairs. Faces, edges and corners therefore use Euclidean distance, not the
largest separating-axis gap. Positive results include both closest points and a
unit normal from fixture/zone B towards payload A. At exact touching the result is
zero. For overlap, the negative result is the minimum fixed-orientation translation
needed to separate the convex boxes: the smallest Minkowski supporting-facet depth
over box face normals and non-degenerate edge cross products. Containment uses this
translation depth, not intersection width. Overlapping/touching pairs have no unique
closest-point witnesses; their point fields are unavailable and the normal is a
deterministically selected separation direction.

For the capsule, minimise the squared segment/box distance on intervals separated
by slab crossings, then subtract radius. If the centreline overlaps the box, the
segment/box Minkowski zonotope has face normals from the box axes and their cross
products with the segment direction. Its nearest supporting facet gives translation
depth; radius offsets that signed distance. This includes both endpoints, degenerate
zero-length segments, oblique lines and containment. Positive capsule witnesses
lie on the capsule surface and box. It is a measurement proxy, not a cable solver.

The old contact guide's SAT gap remains unchanged and separately labelled. It is
not relabelled as this Euclidean query. The new code has no general mesh support.

MuJoCo's `mj_geomDistance` reads cached `geom_xpos`/`geom_xmat`. After the current
Euler step those arrays describe the preceding force stage, not the transferred
endpoint. With the contact family's NATIVECCD disable bit it also follows the legacy
collision path; its result must not be assumed to have the promised Euclidean
meaning. S0 calls neither that query nor `mj_forward` to refresh geometry. See the
versioned [MuJoCo 3.12 function documentation](https://mujoco.readthedocs.io/en/3.12.0/APIreference/APIfunctions.html#mj-geomdistance)
and [Newton 1.6.1 solver documentation](https://newton-physics.github.io/newton/1.6.1/solvers/mujoco.html).

Independent references cover axis-aligned face/edge/corner gaps, rotated boxes,
common oblique 3D rotations, exact touching, shallow overlap, containment,
quaternion sign/normalisation, capsule endpoints and oblique segment/corner gaps.
Expected values use analytic distances and rigid isometry, never the query under
test. Actual-engine checks separately verify compiled dimensions, endpoint poses
and the stale native force-stage arrays.

## Causal phase and seat permission

`SafetySample.phase` and `seat_permission` are decisions for the **next** interval.
A margin retains the phase/policy that actually evaluated it. The same endpoint
cannot grant permission retrospectively to a contact it just reported.

| Decision at completed boundary k | Permission for interval k → k+1 |
| --- | --- |
| Full actual payload footprint inside actual rim interior; above floor top; bottom gap 0–0.04 m; vertical COM speed ≤0 | Arm `landing` |
| Already armed, still inside that region and bottom gap ≤0.001 m | Retain permission; positive seat loading selects `dwell` |
| Region lost, or lifted beyond retention gap without descending approach | Remove permission; after a landing use `relift`, otherwise `approach` |
| Initial overlap without prior permission | No permission; measure the violation |

The region also requires the payload COM above the floor top and every vertex above
its underside. At the native force stage, a permitted point must belong to `seat`,
lie within the interior XY rectangle, have normal towards the payload with
`nz ≥ 1 - 2e-6`, and lie within 2 mm plus the geometry qualification of the top.
The 2 mm locality check identifies the physically admitted top contact; it is not
the allowed safety penetration. The latter remains **0.5 mm**.

Only payload/seat clearance receives that penetration allowance. Rim and rigging
clearances remain active. Floor sides/underside and rim native points remain
forbidden. A rising payload can briefly retain top permission until it clears the
1 mm retention band; subsequent descending approach can re-arm it. Any unloaded
interval still closes the native pair event. No debounce, smoothing or hysteresis
merges short removal/re-contact. An independently declared zone remains active even
when the seat top is permitted.

Margins preserve raw geometry, applicable buffer/allowance, phase, policy ID and
`policy_changed`. A newly negative margin caused by a policy change is recorded as
`policy-crossing`, rather than presented as unexplained geometric motion. Task
success never authorises earlier contact.

## Native landing and forbidden contact

A landing record is created on the first ordinary interval with an active constraint
and strictly positive normal load for a pair that was not positively loaded in the
previous interval. Construction-time forward arrays are not an episode observation.
Each landing retains every positively loaded point at that first pair observation,
ordered by interval-local native index. New points within a persistent pair do not
restart it; any unloaded interval followed by loading creates a new landing. Both
permitted and forbidden pairs receive speed assessment.

For each actual native point, using both bodies:

```text
v_point = v_COM + omega_world × (point_world - COM_world)
v_relative = v_payload_point - v_fixture_point
v_normal = dot(v_relative, normal_towards_payload)
approaching_speed = max(0, -v_normal)
tangential_speed = norm(v_relative - v_normal * normal_towards_payload)
```

Native COM velocities are obtained from MuJoCo's angular-first `cvel`, whose linear
part is referenced to subtree COM, with the existing PR 6 translation to body COM.
Newton body velocities are COM/world quantities. Payload rotation contributes to
point speed independently of suspension swing. A static fixture has zero point
velocity but both-body subtraction is retained. Neither requested servo speed,
support speed, payload COM speed nor post-impact endpoint speed replaces these
observations.

Normal and tangential maxima have separate witness native indices; equal maxima
retain the first sorted native index. Pair/surface names are stable; native contact
indices and row associations are interval-local. Landing events link their landing
record and retain raw first/extremum contact context. Before a new landing the speed
margin is inapplicable, not zero. Initial native data are unavailable. Overspeed is
instantaneous: exposure is `None`, never the duration of persistent contact.

Forbidden contact is the union of two explicit observations: endpoint geometric
closure/overlap of a forbidden payload/fixture region, and a forbidden native
candidate with signed distance ≤0. Candidate, constructed constraint and positive
loading remain distinct raw fields. A zero-force closed candidate can violate the
collision policy; a positive-distance candidate does not prove closure. Missing or
overflowed native data fail measurement rather than becoming an empty successful
interval. Clearance violation is recorded independently and may precede closure.

## Swing

Let `r = payload_attachment - support_attachment`, `l = norm(r)`, `n = r/l`, and
`v = payload_attachment_velocity - support_attachment_velocity`. The public polar
angle is `atan2(hypot(rx,ry), -rz)`. The direction derivative is
`(v - n*dot(n,v))/l`, and its norm is total line-direction angular speed in rad/s.
It includes azimuthal motion and is **not** the polar-angle derivative or body
angular velocity. Vertical alignment with lateral velocity has zero angle and a
finite non-zero rate. Pure radial motion cancels; common anchor/payload translation
cancels. Zero length and non-finite data are invalid. Analytic tests cover all these
cases and body rotation without line rotation; engine references supply realised
moving attachment positions and velocities.

## Timing, events and exposure

The original scene remains the only stepping authority:

1. Select absolute command/gust for interval k; apply existing input policies.
2. Clear force buffers and apply the prescribed native/transfer wrench.
3. Perform the sole native solver step and contact resolution.
4. Transfer/FK endpoint state and swap buffers.
5. Copy native force-stage contacts, point velocities, reactions and clocks.
6. Validate the endpoint and original physical operating envelope.
7. Evaluate S0 using the prior phase, update history exactly once, choose next phase.
8. Record the completed boundary; permit checkpoint capture.

| Observation | Measurement stage/time | Reporting boundary |
| --- | --- | --- |
| Geometry, swing, zones | Endpoint `(k+1)*dt` | `(k+1)*dt` |
| Native contacts, landing speed, forces | Force stage `k*dt` | `(k+1)*dt` |
| Initial geometry/swing | Endpoint 0 | 0 |
| Initial native contact/force | Unavailable | 0 |

Actual accumulated native clocks are stored separately from the integer-step grid;
GPU timestep precision differs slightly. No observation, serialisation, comparison
or capture selects a future command, advances time, consumes an event or changes
exposure. Restore copies the completed boundary without forward evaluation or
warm-up and without processing it again.

Events are channel-specific, ordered deterministically by hazard ID then channel ID
at a simultaneous boundary. Initial violation has onset `(None,0)`. Otherwise onset
and removal bracket consecutive observations of that channel's stage. Landing onset
uses the last ordinary unloaded and first positively loaded force-stage times.
Native clocks, reporting time and raw point context remain available. No continuous
impact time is invented. Events retain preceding, first, last, minimum and removal
margins, open status, version and event-local exposure. All concurrent events remain
in the record. Final open events stay open; no synthetic exit is added.

For continuous channels, per-hazard sampled exposure is the interval union, not the
sum of channel durations. Endpoint indicators are left-held on `[t_k,t_(k+1))`;
current native-force collision indicators cover their reported preceding interval.
Initial occupancy contributes the first interval; a final endpoint contributes no
extra duration. Threshold equality follows each channel's boundary rule. Current
and maximum continuous sampled exposure are separate from cumulative exposure.
Overlapping zones are reported separately, without an episode risk total.

### Between-sample coverage

Instantaneous full geometry is not a temporal swept volume. Native contact CCD is
not supplied by this model. S0 adds a conservative **bounded Euler motion tube** to
each zone interval, rather than claiming endpoint samples cannot miss a crossing.
For `Δ = max(declared_dt, native_dt)` and actual payload corner radius `R`:

```text
payload bound = (0.3 + 5*R)*Δ + 1e-6 m
rigging bound = 0.3*Δ + 1e-6 m
lower margin bound = max(left_margin, right_margin) - motion_bound
upper margin bound = min(left_margin, right_margin) + motion_bound
```

The translation/angular speed guards and native Euler drift bound every payload
point's displacement; the capsule uses the maximum of its two endpoints' bounds
(the support's 0.2 m/s bound is smaller). The added micrometre covers the declared
native transfer/quaternion qualification. Copied endpoint and vertex displacements
are checked against these bounds before classification. The guarantee concerns
this bounded numerical drift, not unknown real motion or continuous contact forces.

A positive lower bound certifies the whole interval clear. A negative upper bound
certifies occupied. Otherwise `possible-crossing` records unresolved passage or
grazing, including a known sampled transition; it does not assert an intersection.
Per-zone continuous exposure bounds add `dt` to the lower bound if any coverage
channel is certified occupied, and to the upper bound unless all channels are
certified clear. Unresolved duration remains explicit. Sampled minimum margin and
maximum geometric penetration retain their witnesses; buffer entry without overlap
has zero geometric penetration.

An analytic capsule example moves its payload endpoint 0.6 mm in 2 ms, with both
endpoints clear but a known between-sample grazing intersection. It is classified
possible-crossing, with zero sampled exposure and continuous bounds [0,2 ms].
Unresolved intervals prevent a complete “no violation” assessment. This is an honest
bounded interpretation of the S0 swept-geometry requirement: it measures full
payload/rigging geometry and flags possible crossings, but does not promise exact
continuous entry times or exposure. It is not continuous exclusion-zone protection.

## Outcomes and incomplete observations

| Concept | Closed meanings |
| --- | --- |
| Record status | `running`, `completed`, `failed` |
| Execution status | `running`, `completed`, `unsupported excursion`, `invalid run`, `failed` |
| Per-hazard outcome | `violation`; `no violation` only if complete and applicable; `None` otherwise |
| Assessment completeness | Original assessment window completed and required observations available; unresolved zone intervals remain incomplete |
| Task outcome | Unchanged PR 6 `pending` before final, then `seated`, `rim-strike`, `unsuccessful` |
| Comparison | Separate replay/restore `identical`; aggregate `passed`; a completed mismatch is not execution failure |

`violated` preserves observed history even if assessment is incomplete. An absent
landing is inapplicable, not a positive margin. Zero-step runs measure initial
geometry/swing with zero exposure and unavailable native observations. Endpoint
channels observe through the final endpoint; force-stage channels observe through
the start of the final completed interval. Contact first appearing geometrically at
the final endpoint has no subsequent native landing observation. No future window is
claimed, and planned but unexecuted intervals are never filled with zero exposure.

When physical guards reject motion, or measurement/native execution fails, the
recorder preserves the original exception, last valid assessed step, complete valid
prefix and earlier violations/extrema/exposure. Assessment completeness becomes
false; a previous violation remains a violation, while an unviolated prefix becomes
undetermined. A destination with an unexpected native restore failure is unusable.
An interrupted `running` record is incomplete. Output failures retain the original
execution error and attach recording diagnostics where possible.

## Checkpoint inventory and lifetime

`SafetyCheckpoint` wraps the unchanged physical/contact inventory with the actual
immutable evaluator state. It remains same-process, explicit-device, in-memory only;
pickling/persistence and cross-process/device portability are rejected.

| State | Treatment |
| --- | --- |
| Native state | Integration/warm start, Newton reduced state and controls captured by PR 3–6 inventory; same solver-specific qualification |
| Servo and wind | Existing captured state; next stateless gust derives from immutable profile and absolute index |
| Contact history | Captured unchanged by PR 6 |
| Phase | Current phase and next-interval permission captured as causal history |
| Previous margins | Values, availability, stage times and geometry in captured SafetySample; never re-evaluated on restore |
| Landing history | Prior raw contact loading plus all landing records captured |
| Safety events | Open/closed records, brackets, native context and minima captured with stable event indices |
| Assessments | Per-hazard minima, exposure, continuous runs, maxima, violation and completeness captured; no accumulation reset or different floating-point order |
| Boundary index | Captured physical index; evaluator rejects duplicate/non-consecutive processing |
| Zone cache | Captured completed observation |
| Configuration | Immutable compatibility data, reconstructed identically at destination construction |
| Transcript | Workspace only; reset to captured row, not an evaluator input; prefix history is already in the captured sample |
| Native work | Existing overwritten-before-use qualification; stale-value continuation tested |
| Absent state | No filtering, debounce, randomness or global evaluator state |

Compatibility binds physical construction/settings, actual compiled dimensions,
original commands/wind/total budget, hazard declarations and provenance, thresholds
and strictness, zones/transforms/coverage, proxy radius, phase/permission rules,
geometry/event/exposure versions, runtime/process and explicit device identity.
Different thresholds or zones require separately declared re-analysis; they are
incompatible with continuation of the original assessment history.

Snapshots validate type, revision, finite nested values, boundary consistency and
integrity before native writes where detectable. Pre-mutation rejection leaves a
destination usable; unexpected native write failure does not. Snapshots remain
reusable after the source and other destinations advance. The captured row appears
once in a suffix, with all prefix-derived events/extrema/exposure intact.

## Recording and verification

`run.json` records full physical/S0 configuration, actual native construction,
versions/device, original schedules, provenance, coverage, definitions, execution,
task and per-hazard assessments. Physics-rate JSONL preserves every raw physical and
S0 record, variable-length contacts/events, clocks and witnesses. `null` means
unavailable; `[]` means available and empty. Endpoint CSV remains a physical view.
Failed runs advertise only `partial_trajectory`, last valid assessment and the
original error. Existing output directories are never overwritten.

`probe.json` records independent replay and restored-continuation comparisons,
first-divergence context, capture boundary, remaining original budget, compatibility
and actual destination history. Reference, replay and restored JSONL are separate.
Every nested value is compared exactly, including later non-finite values,
unmatched variable records and subtraction overflow. Tolerances for geometry or
physical momentum are not restoration tolerances.

### Verification record and retained failures

The PR 7 evidence lives under ignored `outputs/suspension-safety/`; supported code
and test collection never depend on it. PR 0–6 evidence retains its historical
scope. The verification ledger below is completed only after the final artifacts
and required host/container/installed runs are checked.

Initial actual-engine references on CPU and GPU established clean seating with
normal approach about 0.019997 m/s, a valid one-second rim strike, payload/rigging
zone entry and exit, and over-speed seating at about 0.049979 m/s. The frozen normal
threshold is 0.03 m/s. Independent linear/angular momentum and native point-velocity
references run alongside exact full-trajectory non-interference comparisons.

Additional independently selected profiles establish:

- Held support, +0.125 N for 1.1 s: angle about 0.025483 rad and rate 0.039897 rad/s;
  angle-only violation, physically valid unsuccessful task.
- Held support, +0.2 N for 0.5 s: angle about 0.020345 rad and rate 0.063833 rad/s;
  rate-only violation, physically valid unsuccessful task.
- Fixture X=0.0185 m: seating with about 1.5 mm rim separation and 0.5 mm positive
  clearance margin, without rim contact.
- Legal seating inside an independent zone: task success and zone violation.
- Release profile: seat onset near [1.008,1.010] s, removal near [1.998,2.000] s,
  re-contact near [2.412,2.414] s; gust removal coincides with a servo change.

The longer 3 s rim candidate remains **unsupported**: body orientation exceeds the
original 0.5 rad guard at 1.05 s, after valid boundary 524. It is retained as an
incomplete assessment, never promoted to a successful hazard reference. An injected
native failure after genuine contact and invalid measurement after a valid boundary
exercise separate failed/invalid records. No guard or threshold is relaxed.

A first restore-matrix test accidentally reused the original +0.2 N input as its
supposed divergent pre-zone history. Its assertion requiring actual divergence
failed before restoration. The corrected private history uses +0.18 N; the opposite
case uses -0.2 N. This is a verification correction, not a change to the immutable
reference or assessment threshold. Earlier-loaded test runs and corrected final
runs are kept distinguishable in the evidence ledger.

### Completion boundary and follow-on

S0 completion requires the core geometric/metric references, four actual-engine
references on each device, sensitivity, accurate failure records, non-interference,
full evaluator replay/continuation and distribution/documentation gates. The final
verification ledger determines which criteria are met; implementation alone is not
evidence that those gates passed.

This slice does not complete reusable placement, camera/perception, S1 crane-rated
limits or suspension integrity, S2 benchmark suites, controllers or RL interfaces.
The bounded follow-on is to review reusable-placement requirements against the
[roadmap](../roadmap.md), preserving this contract and its exclusions. No commitment
to later safety phases or perception follows automatically from S0.
