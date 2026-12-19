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

The [placement review](../validation.md#placement-review) identified limits on
motion checks, exposure and the interpretation of divergent restore probes.
See [near contact](#reading-a-near-contact-result),
[sampled runs](#reconstructing-sampled-runs),
[recording failures](#when-recording-fails) and
[evaluator history before restore](#evaluator-history-before-restore) when
interpreting earlier results.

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
be zero, interior or final. A zero-budget probe supports a fresh destination;
requesting divergent history without any physics interval is rejected before output
or engine construction. Non-zero comparison tolerance is rejected. The S0 CLI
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

### Inspect one completed recording offline

On a machine with the BRICS wheel and its `newton` extra installed, record
the one-second rim reference in a new directory.

```bash
brics safety --reference rim --device cpu --output-dir rim
```

Copy `rim/run.json`, `rim/trajectory.jsonl` and `rim/trajectory.csv` together.
On the receiving machine install the base wheel in Python 3.12. From the
parent of `rim`, run this without Newton or a GPU.

```python
from pathlib import Path

from brics.safety_record import inspect_safety_record

run = inspect_safety_record(Path("rim"))
print(run.task_outcome, len(run.landings))
for event in run.events:
    print(event.channel_id, event.onset_bracket_s, event.reporting_time_s)
```

The CPU reference gives `rim-strike` and one landing. The times are seconds.

| Channel | Onset bracket | First report |
| --- | --- | --- |
| `payload:rim_x_neg` (clearance) | 0.458–0.460 | 0.460 |
| `geometry:rim_x_neg` (forbidden contact) | 0.508–0.510 | 0.510 |
| `native:rim_x_neg` (forbidden contact) | 0.508–0.510 | 0.512 |

The last two channels describe the same interval. The native force stage
measured at 0.510 s appears at the next endpoint. Neither its report nor
the bracket establishes the instant of impact or any sensor delay.
`event.time_s` is the nominal measurement time, `native_time_s` the accumulated
clock at that stage. An unknown preceding time stays `None`. Geometry at the
final endpoint may have no subsequent force observation.

The immutable result includes each channel event and landing once. Read
`event.phase` and `policy_id` from the evaluating margin. Each landing keeps
its own surface, phase, permission, pre-response speed maxima in m/s and
separate witness indices into that force stage's contacts. Match by
`native_index` within the reporting row. Multiple loaded points can belong to
one landing. Unloading and reloading can produce another.

Check `run.hazards` even for a seated task. The over-speed reference seats
with a `landing-normal` violation. Without a landing that hazard is inapplicable.
A zone can be violated and still have unresolved intervals. Inspect `complete`,
`applicable`, `violated`, `observation_end_s` and any `exposure` bounds.
Durations are recorded values. Keep `run.code_sha256` when interpreting
[earlier exposure records](#reading-earlier-exposure-records).

**Scope and errors.** Only ordinary schema 1 `safety` runs with completed export
and execution, `placement-s0-v1`, geometry revision 2 and
`endpoint-left-hold/native-interval-union-v1` are supported. A zero-step run
has one initial observation. Missing or inaccessible files raise `OSError`.
Unsupported records or inconsistent evidence raise `ValueError`. Probes,
interrupted runs and [failed exports](#when-recording-fails) cannot supply
this summary, even if the simulation completed.

Use stable local files without links. Inspection checks both hashes and row
counts, the budget, endpoint and force clocks, channel availability, first
reports and their retained identities, loaded point witnesses and agreement
between the final row and the manifest assessment. The CSV supplies only
the endpoint index and time check. Other physical columns, unused metadata,
intermediate assessment values and changes to extrema are outside the check.
The reader does not authenticate the producer, reconstruct geometry or
velocities, recompute exposure, replay physics or establish real-world safety.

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

S0 measures the copied endpoint poses and the **compiled** half extents. Even on
CPU, construction rounds through float32 before the dynamics run. The evaluator
treats the stored binary64 centres, lengths and quaternion components as the
inputs. `BoxGeometry` normalises a copied scalar-first local-to-world quaternion
within the existing 1e-5 norm limit. The query uses its component ratios, dividing
the quadratic rotation formula by the stored squared norm. This gives orthogonal
axes even if the stored norm differs slightly from one. Reversing all four signs
leaves the rotation unchanged. Invalid and non-finite inputs fail validation.

### Reading a near-contact result

Consider the initial seat reference and a static zone at
`(0.06000000074505806, 0, -1)` m with half extents `(0.01, 0.1, 0.1)` m.
The compiled payload half-width is 0.05000000074505806 m. With zero buffer,
let `u = 2^-59` m (about 1.735e-18 m). Adjacent binary64 centres here differ
by exactly `4u`.

| Zone centre X | Signed gap | Initial payload event |
| --- | ---: | --- |
| Next smaller float | −3u | Entry |
| As given | +u | None |
| Next larger float | +5u | None |

In the middle case both world X witnesses round to the same coordinate.
Subtracting rounded witnesses loses the gap.
Changing the centre to 0.06562500074505806 m and half-width to 0.015625 m gives
exact contact, zero distance and entry on the closed boundary.

For positive separation the points represent one closest pair. Use the recorded
distance and unit normal from B (fixture or zone) towards A (payload or rigging).
The evaluator derives both from the unrounded displacement. Coordinates and
normal components have finite precision. Box queries in reverse order swap the
same separated witnesses and reverse the normal. At touch and overlap the point
fields are unavailable. The normal selects a supporting direction for translating
A. Tied directions, including at coincident centres, have no unique physical
orientation. Selection is deterministic. A common rigid motion preserves the
distance mathematically, but rounding the transformed inputs can change a tiny
gap or select a different tied feature.

The evaluator rounds the raw distance and the applicable margin **separately**.
It applies the radius, buffer or allowance before rounding the corresponding
quantity. A rounded raw value can equal the buffer while the recorded margin
is non-zero. Use `value` and `violating` for threshold decisions. Events and
sampled exposure consume that decision. The seat footprint and bottom gap also
use unrounded box spans. A non-zero distance or applicable margin too small to
survive binary64 rounding fails measurement explicitly.

These signs describe the represented geometry only. A nominal decimal design
can differ from the compiled geometry by much more than the gap. The recorded
2e-7 m reconstruction qualification leaves physical clearance at this scale
unestablished. It does not dilate a zone, grant an allowance or erase a sampled
event. [Between-sample uncertainty](#between-sample-coverage) remains separate.

### Distance and translation depth

For each box, write its points as the centre plus three rotated half-edges
multiplied by coefficients in [−1, 1]. A segment uses one half-edge. All these
vectors are rational for the stored inputs. A common denominator permits integer
feature tests, including cross products of nearly parallel edges.

The set of differences `D = A − B` has centre equal to the centre difference
and contains the half-edge contributions of both shapes. The sign of a B
coefficient can be reversed because the coefficient range is symmetric.
Each facet has a normal perpendicular to two independent half-edges.

- **Touch or overlap.** If the origin satisfies every supporting half-space,
  the distance to the nearest supporting plane gives the fixed-orientation
  translation depth. Report its negative, or zero at touch. This also covers
  containment. Compare squared depths by cross multiplication.
- **Separation.** The closest difference lies on a facet visible from the
  origin. Otherwise a small step towards the origin would remain in the set.
  The supporting ends fix all non-tangent coefficients. Among tangent
  half-edges, a linear dependence lets us move coefficients without moving
  the point until another coefficient reaches an end. Repeating leaves at
  most two independent free coefficients. Enumerate these parallelograms,
  testing the perpendicular projection and, when outside, the closest points
  on the four closed sides.
- **Verification of a candidate.** Accept a difference `x` only when the
  minimum of `x · y` over all `y` in D equals `x · x`. This checks that moving
  towards any feasible point cannot decrease squared length. The minimum is
  the centre projection minus the sum of absolute half-edge projections.
  The length of the accepted vector is the Euclidean separation. A positive
  separating-axis gap alone can underestimate an edge or corner distance.

For the rigging, expanding the centreline by a ball subtracts the radius from
the signed segment/box distance. This includes both end caps, a point segment,
centreline intersection and containment. A separated capsule witness is offset
from the centreline towards the box along the computed normal.

The remaining length involves a square root. Every binary64 rounding midpoint
is a multiple of `2^-1075`. Integer square root and a remainder test locate the
length either on that grid or strictly between neighbours. Any binary64 offset
shifts it by whole cells, so the same information suffices for nearest-even
rounding of the signed margin. Only the final values enter the public records.

### Geometry revision and checks

Run and probe metadata identify `backend.safety.geometry_revision = 2`.
This also changes the checkpoint compatibility hash. Earlier records lack this
field and retain their original results. The S0 v1 quantities, threshold rules,
record fields on samples and in-memory checkpoint representation are unchanged.
Rounded values, tied witnesses and boundary classifications may differ across
revisions. Pin the code and compare within one revision for exact replay.

The [PR 6 axis gaps](suspension-contact.md#timing-forces-and-events) and native
collision response remain separate. MuJoCo's `mj_geomDistance` reads cached
`geom_xpos`/`geom_xmat`. After the Euler step those arrays describe the preceding
force stage. With the contact family's NATIVECCD disable bit it also follows the
legacy collision path. S0 calls neither that query nor `mj_forward` to refresh
geometry. See the [MuJoCo 3.12 function documentation](https://mujoco.readthedocs.io/en/3.12.0/APIreference/APIfunctions.html#mj-geomdistance)
and [Newton 1.6.1 solver documentation](https://newton-physics.github.io/newton/1.6.1/solvers/mujoco.html).
The pure evaluator writes no native state and adds no device synchronisation.

The December 2026 correction reproduced the initial exception on CPU and GPU.
Among 64 nominal face contacts in both orders, nine queries raised and 19 other
results disagreed in sign with rational projections of the represented inputs.
All 384 controls at ±1 nm, ±1 µm and ±1 mm retained the expected sign. Revision 2
matched the rounded rational distance in all 448 queries. An independent local
110-digit check covered another 256 relatively rotated box pairs and 128
capsules, using vertex and edge distances, projected intervals and piecewise
segment minimisation. The rounded distances agreed. These finite samples
complement the analytic regressions for faces, crossing edges, corners,
containment, common rotations, quaternion sign and degenerate segments.

Both devices measured the initial cases above. With a held support and +0.2 N
world-X force for five 2 ms steps, the middle case and a buffered control both
entered in [0, 0.002] s. Each recorded 0.008 s sampled exposure and continuous
bounds [0, 0.010] s. All six physical rows matched the contact-only scene.
Same-device replay matched all six rows. After a different wind history with
opposite X displacement and no entry, restoration at step two matched all four
remaining rows, including the capture. This checks one actual divergent history.
It does not establish divergence for every requested probe destination.

The same zero-buffer zone illustrates the limit of cross-device comparisons.
In a 550-step seat run, CPU retained the initial positive gap. On GPU, a small
change in the copied orientation during loading gave entry in [1.010, 1.012] s,
a minimum gap of about −2e-12 m and 0.088 s of sampled exposure. Independent
projection onto world X agreed at every endpoint on each device. The entire
1.1 s remained unresolved between samples on both devices. Neither trace
establishes physical clearance at this scale. On each device all 551 physical
rows matched contact alone, replay was exact, and restoration at step 510
into a previously unloaded destination reproduced all 41 remaining rows.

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

`relift` names the post-contact state without seat permission, including an
unpermitted rim response. It does not assert upward motion: the recorded realised
velocity and geometry determine whether a new descending approach can arm landing.

Margins preserve raw geometry, applicable buffer/allowance, phase, policy ID and
`policy_changed`. A newly negative margin caused by a policy change is recorded as
`policy-crossing`, rather than presented as unexplained geometric motion. Task
success never authorises earlier contact.

## Native landing and forbidden contact

A landing record is created on the first ordinary interval with an active constraint
and strictly positive normal load for a pair that was not positively loaded in the
previous interval. Construction-time forward arrays are not an episode observation.
Each landing retains every positively loaded point at that first pair observation,
ordered by interval-local native index. Simultaneous pair records use the fixed
order seat, negative X rim, positive X rim, negative Y rim, positive Y rim. New points within a persistent pair do not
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

The [physical line check](suspension-actuation.md#suspension-line-angle)
runs before assessment. A line angle above the default 0.025 rad swing
threshold can still be physically valid through 0.1 rad. For example, a
held support with +0.125 N for 1.1 s at 2 ms reached about 0.02548 rad.
The angle hazard was violated, the direction rate stayed below 0.04 rad/s
and the episode completed with task outcome `unsuccessful`. The separate
0.5 rad contact limit concerns rotation of the payload body.

## Timing, events and exposure

The original scene remains the only stepping authority:

1. Select absolute command/gust for interval k; apply existing input policies.
2. Clear force buffers and apply the prescribed native/transfer wrench.
3. Perform the sole native solver step and contact resolution.
4. Transfer/FK endpoint state and swap buffers.
5. Validate servo and tendon observations, endpoint motion and line angle.
6. Check wind transfer, copy force-stage contacts and validate the contact state.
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
in the record. Event counts count channel events: geometric and native views of
one pair can both create records, so this count is not a count of physical impacts.
The original PR 6 positively loaded pair events remain separate. Final open events
stay open; no synthetic exit is added.

### Reconstructing sampled runs

Read the complete `SafetySample` rows in order, starting at zero. Work separately
for each hazard, including each named zone. Landing speeds have no exposure.
At report `i`, only intervals `0` through `i - 1` have been assessed. For each
interval `k`, check the available, applicable margins with `violating=true`.

- Hold the `endpoint` margin from row `k` over `[t_k, t_(k+1))`.
- A `native-force` margin in row `k + 1` describes that same interval. Its
  measurement time is `t_k`.

Mark the interval active **once** if either stage supplies a violation.
Group consecutive active indices. Multiply the counts below by the declared
step in seconds. The evaluator adds one step at a time, so a count multiplied
by the step can differ in the last few digits. Use the original accumulation
order for exact replay.

| Field on `SafetyExposure` | Count at report `i` |
| --- | --- |
| `sampled_s` | All distinct active intervals |
| `continuous_s` | Length of the group ending at `i - 1`, zero if none |
| `maximum_continuous_s` | Longest group so far, zero if none |
| `observed_duration_s` | All `i` assessed intervals |

Consider these **constructed** observations of one forbidden rim at 2 ms.
A closed native candidate with zero load suffices for forbidden contact
and produces no landing. Durations are in milliseconds.

| Report | Geometry now | Native observation reported now | Active interval | Total / current / longest |
| --- | --- | --- | --- | --- |
| 0 ms | Overlap | Unavailable | None yet | 0 / 0 / 0 |
| 2 ms | Clear | Empty at 0 ms | [0, 2) from geometry | 2 / 2 / 2 |
| 4 ms | Clear | Closed at 2 ms | [2, 4) from native contact | 4 / 4 / 4 |
| 6 ms, if continued | Clear | Empty at 4 ms | None on [4, 6) | 4 / 0 / 4 |

At 2 ms the geometric event has closed and no forbidden event is open.
The completed interval was active. A checkpoint here carries that 2 ms run
in its cached assessment. On restoration the next native observation extends
it to 4 ms, even though the two events have different IDs. Only the assessed
inactive interval in the last row breaks the run. If assessment stops at
4 ms, keep that row's durations. A missing required observation cannot supply
the extra clear interval.

Boundary zero can open an event with zero duration. The final endpoint can
also open or close an event, but contributes no extra interval. The final
native observation still counts. Sampled runs describe these observations
only. See [between-sample coverage](#between-sample-coverage) for the separate
zone bounds.

### Reading earlier exposure records

Earlier code reset `continuous_s` when the newest report had no violating
channel. In the example it gave 2 / 0 / 2 at 2 ms and 4 / 2 / 2 at 4 ms.
This could shorten `maximum_continuous_s` across stages. Even an endpoint-only
exit could show zero current duration one interval early. Cumulative exposure,
channel events, zone bounds and physical observations are unchanged by this
correction.

The definitions `placement-s0-v1` and `endpoint-left-hold/native-interval-union-v1`,
schema version 1 and checkpoint representation still apply. Check the
recorded `code_sha256` against the tested source. The
[validation example](../validation.md#sampled-exposure) identifies the builds.
Keep older files intact and audit their full JSONL histories using the rule
above. An endpoint CSV, terminal summary or exact replay of the older build
alone cannot establish a correct run. A changed assessment can affect a JSONL
digest, a final or recovered summary and the first difference reported in
[restoration evidence](#evaluator-history-before-restore).

### Between-sample coverage

Two clear endpoints can hide a crossing. For each declared zone, S0 bounds
the motion of the payload and rigging over each completed Euler interval.
The string `backend.safety.sweep` in both `run.json` and `probe.json` describes
the rule before the scene exists. To check a particular interval, use the
original configuration and the full observations.

1. Read the declared timestep `d` in seconds from
   `contact.wind.actuation.time_step_s` under `parameters` in a run or
   `parameters.scene` in a probe.
2. For absolute step `i > 0`, take rows `i - 1` and `i` from `trajectory.jsonl`
   or the probe's `reference.jsonl`. Read the native integration step `n` in
   seconds from `contact.native_time_step_s` in row `i`, **ending** the interval.
3. Take the compiled payload half extents `(hx, hy, hz)` in metres from
   `payload_geometry.half_extents_m` in that row. The manifest also records
   `payload_half_extents_m` under `construction.measurement_geometry` after
   construction.
4. Match `margins[].value` by `hazard_id` and `channel_id` to obtain the left
   and right margins `L` and `U`, including the zone buffer. Compare the results
   with the same pair in row `i` under `sweeps`.

Calculate each channel's `motion_bound_m` (`B`). Lengths are in metres, speeds in
m/s and angular speed in rad/s.

```text
h = max(d, n)
R = sqrt(hx*hx + hy*hy + hz*hz)
payload B = (0.3 + 5*R)*h + 1e-6
rigging B = 0.3*h + 1e-6
lower_margin_bound_m = max(L, U) - B
upper_margin_bound_m = min(L, U) + B
```

The evaluator checks the displacement of the support and payload centres
against the translation bound `0.3*h + 1e-6`. The payload speed limit covers
the support's smaller 0.2 m/s limit. Each point on the straight centreline
moves by a weighted average of the endpoint displacements. The fixed capsule
radius affects distance queries only. Corresponding payload vertices also
have a rotational contribution from the 5 rad/s body speed limit and corner
radius `R`. The evaluator rejects excessive displacement before classification.
Each bound includes one micrometre for transfer and quaternion normalisation,
separate from the geometry qualification and zone clearance.

For example, take **constructed** observations with `d = 0.002 s` and three
0.05 m half extents. Then `R = sqrt(3 × 0.05²) m`. With `n = 0.0019999999 s`,
use `h = 0.002 s`. The payload bound is about 0.001467025404 m and the rigging
bound is 0.000601 m. With `n = 0.0020000001 s`, use that longer native step.
The bounds become about 0.001467025477 m and 0.00060100003 m respectively.

In both cases `interval_s` remains `[(i-1)*d, i*d]`. Exposure counts `d` once
per qualifying interval. The larger step protects the displacement estimate
without extending the measurement window. Subtracting accumulated native
clocks or rounded nominal endpoints can give a different number from either
input. See the [record checks and earlier wording](../validation.md#zone-motion-bounds).

A positive lower bound certifies the whole interval clear. A negative upper bound
certifies occupied. Otherwise `possible-crossing` records unresolved passage or
grazing, including a known sampled transition. It does not establish that a
crossing occurred. A zero lower or upper margin bound remains
unresolved even though an endpoint margin of zero violates the closed zone.
Per-zone continuous exposure bounds add `d` to the lower bound if any coverage
channel is certified occupied, and to the upper bound unless all channels are
certified clear. Only an interval counted towards the upper bound alone adds
unresolved time. An observed violation survives later uncertainty.
Sampled minimum margin and maximum geometric penetration retain their witnesses.
Buffer entry without overlap has zero geometric penetration.

An analytic capsule example moves its payload endpoint 0.6 mm in 2 ms, with both
endpoints clear but a known between-sample grazing intersection. It is classified
possible-crossing, with zero sampled exposure and continuous bounds [0,2 ms].
Unresolved intervals prevent a complete “no violation” assessment. The bound
applies only to the admitted Euler motion. It supplies neither continuous
collision detection nor exact entry times, exposure or real-world protection.

Boundary zero has geometry but no preceding sweep or integration step. With
no zones there are no sweeps. A non-zero capture in `restored.jsonl` retains
the sweep ending there. Use the preceding reference row to check it and
count the capture once. Neither the endpoint CSV nor an assessment summary
supplies the two margins and integration step. For a
[recovered prefix](#recovered-files-and-errors), check only available pairs.
A reduced failure record can lack the backend definition or construction.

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

The scene keeps a boundary as soon as the evaluator returns its validated sample.
An error after native integration but before that return leaves the previous
assessment in force. An error after the final assessment leaves execution
completed. The recorder copies this history without stepping, refreshing native
state or evaluating any boundary again.

### When recording fails

Read `run.json` in two stages. First check `status` for the recording. Only
`completed` advertises a successful export. Then read `assessment` for the
episode. The requested interval count is `parameters.contact.wind.actuation.steps`.
Compare that budget with `last_valid_step` and `last_valid_time_s`.

Consider the seat reference with two 2 ms intervals. Both failures below raise
and leave a failed recording when the failure report can be written.

| Failure | Last assessment | Task |
| --- | --- | --- |
| Export after assessment | 2 at 4 ms | `unsuccessful` |
| Measurement of boundary 2 | 1 at 2 ms | `pending` |

In the first case `execution_status` is `completed` and `unobserved_remainder`
is false. All seven hazards have complete assessments. Five report no violation
and the two landing channels are inapplicable. In the second case a rejected
measurement gives `invalid run`. Only boundaries 0 and 1 were assessed.
The remaining interval is unobserved, even if the solver advanced. The hazards
are incomplete. An earlier violation, open event, minimum or exposure survives.

A physical envelope guard gives `unsupported excursion`. The guard sets
`SimulationError.unsupported_excursion` to true. An excessive line angle is
reported at the rejected endpoint with its measured value and limit. The last
assessed row still precedes that endpoint. An unexpected backend exception gives
`failed`, even for a `ValueError`. A failed initial manifest prevents construction. If
construction or initial assessment fails, there is no valid step or hazard
history. Once the initial observation exists, the recorder checks copied
construction and device details for strict JSON before stepping.
If either copy fails, boundary zero is still available. For a zero-step budget
that boundary already completes execution.

Unresolved zone intervals lie **within** observed history. A completed budget
can retain incomplete zone coverage, a known violation and distinct lower and
upper exposure bounds. An unobserved suffix contributes no measurements.
Neither case establishes clearance.

#### Recovered files and errors

On failure, look for `partial_trajectory` instead of `trajectory`. It describes
a recovered pair of files, which can include the entire assessed episode.
If only the final manifest failed, the pair already written and hashed is
reused. Otherwise the recorder tries to export the valid prefix separately.
Follow the recorded paths and verify both SHA-256 digests and row counts,
including boundary zero once. A lone JSONL, temporary file or unlisted pair
has no such guarantee.

Python re-raises the primary exception with its traceback. Further failures
appear as exception notes. The shared writer makes one reduced report attempt
if the full failure report fails. It omits optional provenance and retains
parameters, assessment and file descriptors only where available and
serialisable. JSON always rejects NaN and infinity. A storage or process failure
can leave no report or a `running` manifest. Neither establishes a result.
Atomic manifest replacement provides no power-loss guarantee.

Invalid CLI arguments exit 2 before output. Expected simulation, measurement
and I/O errors exit 1 with diagnostics on standard error, including recovery
notes. Unexpected backend faults propagate with a traceback. Completed runs
exit 0 even with violations. A completed probe mismatch exits 1 with
`results.passed=false`. The assessment and `partial_trajectory` described here apply
to ordinary S0 runs. A [failed probe](../commands.md#inspect-a-failed-probe)
can retain one assessed transcript under `partial_trajectories` with its
own role and absolute steps. Restore replaces the destination transcript
with the cached boundary, including its inherited evaluator history.

Schema version 1 and healthy file formats are unchanged. Older failed summaries
can incorrectly describe completed execution as interrupted after an export
error. Check the recorded code revision, budget and verified terminal row
before interpreting one. Keep the original record and treat conflicting or
missing evidence as inconclusive.

## Checkpoint inventory and lifetime

`SafetyCheckpoint` wraps the unchanged physical/contact inventory with the actual
immutable evaluator state. It remains same-process, explicit-device, in-memory only;
pickling/persistence and cross-process/device portability are rejected.

| State | Treatment |
| --- | --- |
| Native state | Integration/warm start, Newton reduced state and controls captured by PR 3–6 inventory; same solver-specific qualification |
| Servo and wind | Captured servo cursor, commands, clocks and wind observations; next stateless gust derives from immutable profile and absolute index |
| Contact history | Raw contact sample/events, dwell and task outcome captured unchanged by PR 6 |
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
Existing output directories are refused. See
[recovered files and errors](#recovered-files-and-errors) for the limits of
failure records.

`probe.json` records independent replay and restored-continuation comparisons,
first-divergence context, capture boundary, remaining original budget, compatibility
and actual destination history. Reference, replay and restored JSONL are separate.

`compare_safety_trajectories` accepts equally long, non-empty sequences of
`SafetySample`. Each `contact.wind.actuation.step_index` advances by one from
a non-negative integer. Compare a restored suffix starting with the cached
capture once. Events, minima and exposure may retain earlier observations.
The comparison reads that history without evaluating the capture again.

The [comparison rules](../validation.md#trajectory-comparisons) apply through
every nested witness. For example, `seat_permission` requires a Boolean
and an assessment's `event_count` requires an integer. A missing event can
give a completed mismatch. A malformed event, a later non-finite value or
subtraction overflow raises an exception even after an earlier difference.
Physical reference tolerances do not enter the comparison.

### Evaluator history before restore

Use the [shared restoration evidence](suspension-contact.md#reading-restoration-evidence)
to distinguish physical changes at matching steps from the state about to be
replaced. For safety, both `matched` and `before_restore` also compare phase,
seat permission, landings and quantities keyed by hazard ID.

- `swing-angle.margins`, for example, lists the current available, applicable
  channels with values, units and violation decisions. A missing observation
  can mean that no channel applies. Check applicability and the paired count.
- `swing-angle.minimum` retains the running minimum with its witness. The
  current margin can change without setting a new minimum. Maximum penetration,
  completion, applicability and cumulative violation have their own entries.
- `open_events` for each hazard identifies channel, event index and onset
  bracket. The full `events` history includes closed events. Compare
  `exposure` for the recorded durations and bounds, including unresolved time
  where available. These are comparisons of cached evaluator outputs. They
  do not independently establish the accuracy of the exposure calculation.

On CPU and GPU, a 401-interval descent with a +0.2 N gust throughout and a
constant +0.2 N diagnostic drive differed only in the phase label. Both
histories violated the swing angle and rate limits. The current selector
uses −0.2 N in this case. Native force, position and velocity differ at step 1,
yet the swing margins, minima, events and exposure still match through step
400. Only the physical change was demonstrated for those channels.

In a separate five-interval zone test, the source accumulated 8 ms of sampled
exposure and 10 ms of unresolved time for each of two zones. The destination
had neither violation. Restoration at step 2 matched all four rows through
step 5. A release test restored step 1100 over a destination at 750 and
matched 901 rows, including renewed loading reported at step 1208. Check the
specific hazard and contact witnesses before claiming coverage of a given
history. A fresh zero-interval run has only an initial row.

### Recording verification

On CPU and GPU the two-interval seat example above retained the same three
assessed rows after either of two injected errors. One interrupted CSV
replacement after JSONL export. The other interrupted replacement of the
completed manifest. On each device both recovered files matched the healthy
files byte for byte. The same checks passed at zero intervals, after an
over-speed landing and with 10 ms of unresolved zone coverage.

In a separate rim run the physical rotation guard stopped execution at
1.050 s. Both devices retained 525 assessed rows through 1.048 s, including
earlier clearance and forbidden-contact violations. No output fault was
injected in that run.

For the zone, over-speed and loaded seat checks, recorded motion matched
contact-only motion. Replay matched the full history. Before restoring, the
destination had a different position and event history from the source.
Continuation then matched every sample from the captured boundary to the end
on the same device. These observations concern the tested histories only.

### Actual-engine results

The recorded 2 ms references give the following values. CPU and GPU are independent
device runs, not a cross-device equality claim. Speeds are maxima over the actual
first positively loaded native points; clearance values are metres.

| Quantity | CPU | GPU |
| --- | --- | --- |
| Seat approach, m/s | 0.0199971441 | 0.0199975297 |
| Rim approach, m/s | 0.0199971087 | 0.0199979842 |
| Over-speed approach, m/s | 0.0499785505 | 0.0499788746 |
| Seat minimum margin, m | 0.0003735804 | 0.0003733420 |
| Rim minimum margin, m | -0.0011320735 | -0.0011320725 |
| Over-speed minimum margin, m | 0.0001451754 | 0.0001452946 |

Both devices complete clean seating with every applicable hazard assessed without
violation. The one-second rim reference completes as `rim-strike`, with clearance
and forbidden-contact violations; it is a valid simulation. The over-speed reference
still completes as `seated`, with a normal landing-speed violation and no assigned
persistent-contact speed exposure. The held, unloaded placement reference completes
as `unsuccessful`, without unrelated hazard violations and with landing inapplicable.

The over-speed landing has four positively loaded first-stage points. CPU's tied
maximum witness is native index 0 at approximately (0.0500000007,0.0500000007,
-1.0704323249) m, with normal (0,0,1), signed normal velocity -0.0499785505 m/s
and positive normal force 2.41143 N. GPU's index 0 selects the opposite XY corner,
with signed velocity -0.0499788746 m/s and force 2.41139 N. Native ordering is
device-local. Endpoint COM vertical speeds are already -0.0396675356 and
-0.0396683961 m/s respectively. The negative landing margins therefore come from
the actual preceding force-stage points, not from requested motion or post-impact
endpoint speed. Raw points, both-body velocities and separate normal/tangent
witness indices remain recorded.

Seat onset is bracketed by force-stage observations [1.008,1.010] s and reported at
1.012 s. Rim onset is [0.508,0.510] s, reported at 0.512 s. Over-speed onset is
[0.414,0.416] s, reported at 0.418 s. Both devices have these same declared-grid
brackets; their separate native accumulated clocks remain in the records. The rim
clearance event begins earlier, at [0.458,0.460] s. It remains open at the final
boundary, with 0.540 s sampled exposure. Forbidden geometric/native events remain
open with 0.490 s per-hazard union exposure, not twice that duration.

The zone reference completes physically as `unsuccessful`, with separate swing
angle, swing rate, payload-zone and rigging-zone violations. Independent full-box
intersection and segment/capsule slab calculations check the geometry and event
brackets. The payload zone enters at [0.572,0.574] s and exits at [1.430,1.432] s.
The rigging zone enters at [0.522,0.524] s and [1.090,1.092] s, with exits at
[0.912,0.914] s and [1.480,1.482] s. Both devices give:

| Zone | Sampled exposure, s | Continuous bounds, s |
| --- | --- | --- |
| Payload lane | 0.858 | [0.812, 0.904] |
| Rigging lane | 0.780 | [0.634, 0.992] |

Unresolved durations are respectively 0.092 and 0.358 s. Maximum continuous sampled
rigging exposure is 0.390 s. Maximum sampled penetration is approximately 15.780 mm
for the payload zone and 4.482 mm for the rigging zone. These known violations have
`complete=false` because continuous occupancy remains uncertain on some intervals;
execution itself is completed. No point estimate is presented as exact continuous
exposure.

Additional independently selected profiles establish:

- Held support, +0.125 N for 1.1 s: angle about 0.025483 rad and rate 0.039897 rad/s;
  angle-only violation, physically valid unsuccessful task.
- Held support, +0.2 N for 0.5 s: angle about 0.020345 rad and rate 0.063833 rad/s;
  rate-only violation, physically valid unsuccessful task.
- Fixture X=0.0185 m: seating with about 1.5 mm rim separation and 0.5 mm positive
  clearance margin, without rim contact.
- Legal seating inside an independent zone: task success and zone violation.
- Release profile: seat onset [1.008,1.010] s, removal [1.998,2.000] s, re-contact
  [2.412,2.414] s. The 1.4 s gust onset is separate; gust removal and the first servo
  change coincide at 2 s, followed by the second servo change at 2.2 s. The final
  task is unsuccessful without a safety violation. Re-contact normal maxima are
  0.0201223027 m/s on CPU and 0.0201226138 m/s on GPU.

The tests compare complete physical/contact trajectories against the unchanged
PR 6 scene, including commands/effort, wind and native wrenches, tendon/slide
reactions, poses/velocities, contacts/forces/moments/clocks, events/dwell and task
outcome. Separate changed-threshold/zone runs require exact physical equality.
Independent linear/angular momentum and contact impulse checks also run through
the transitions and restored suffixes. Geometry never supplies contact response.

### Numerical sensitivity

The predeclared sensitivity limits are 0.002 m/s for first normal approach,
0.01 s for first contact time, 0.001 m for minimum clearance, 0.002 rad for maximum
polar angle and 0.005 rad/s for maximum line-direction rate. They qualify numerical
sensitivity; none changes a hazard threshold or exact restoration comparison.

Separate 1 ms seat/rim/over-speed references are compared with their 2 ms originals,
on both devices. Across these six comparisons the largest changes are
3.052e-5 m/s, 0.001 s, 1.455e-5 m, 2.936e-5 rad and 4.457e-6 rad/s respectively.
All stay within those limits and preserve the task and hazard labels. For the
over-speed reference, private numerical diagnostics vary the contact time constant
from its supported 0.020 s to 0.016 and 0.024 s. These four runs preserve first
approach/time and task/hazard labels; the largest clearance-margin change is
7.535e-5 m. Peak native normal load changes from about 9.65 N to 12.15 N and 8.00 N,
showing sensitivity of force response even when the assessment label is unchanged.
The diagnostics do not expand the supported contact settings or calibrate impact.

Independent geometric references include the retained 1 nm near-parallel edge gap,
analytic face/edge/corner distances and rigid-rotation invariance to 1e-10 m.
Compiled float32 dimensions and quaternion reconstruction have the separate 2e-7 m
qualification. Below/equal/above threshold tests retain strict boundary semantics;
point-level normal/tangent witnesses can differ. The known sub-step capsule grazing
case remains unresolved under the conservative tube. No geometric tolerance is
used to erase a crossing or to make restoration pass.

### Replay and continuation matrix

The complete matrix independently reconstructs each original episode, then restores
every selected snapshot into fresh, deliberately driven and reused destinations.
Each destination runs the entire original remaining budget. Captures include zero,
early and final interior boundaries, the final episode boundary, and both sides of
every phase, margin-violation or native contact-count change, plus original servo
and gust boundaries. The observed capture indices at 2 ms are:

- Seat: 0, 1, 505, 506, 507, 750, 1499, 1500.
- Rim: 0, 1, 229, 230, 250, 254, 255, 256, 257, 271, 272, 499, 500.
- Over-speed: 0, 1, 208, 209, 210, 750, 1499, 1500.
- Zone: 0, 1, 51, 52, 53, 108, 109, 261, 262, 286, 287, 393, 394, 456, 457,
  500, 545, 546, 609, 610, 715, 716, 740, 741, 755, 756, 757, 895, 896, 999, 1000.
- Release: 0, 1, 505, 506, 507, 700, 701, 1000, 1001, 1004, 1005, 1035, 1036,
  1037, 1100, 1101, 1107, 1108, 1109, 1207, 1208, 1209, 1999, 2000.

These are 84 captures per device, each continued three times, with the captured
boundary counted once. Separate cases cover simultaneous seat/rim contacts and
short removal, opposite open-zone histories at boundaries 500 and 900, and
zero-budget fresh replay/restoration. Snapshots are reused after their source and
previous destinations have advanced. Repeated capture/observation has no effect.

The matrix uses private command and wind profiles before restoration. Public
compatibility and the restored future remain original. Zone histories use +0.18 N
or -0.2 N to obtain different prior extrema, exposure and open/closed events.
Other histories use 0.05 N with held or descending commands, including differing
contact history. For the separate public probe, see the
[drive selection and measured coverage](suspension-contact.md#what-counts-as-physical-divergence).
Recorded CLI probes separately exercise zone capture 500 and
release capture 1100, with replay and restore reports kept separate on each device.

A compact 1 ms probe complements that 2 ms matrix on CPU and GPU. It captures the
over-speed reference at boundary 418, after the first resolved landing, restores
after a genuinely different valid history and compares all 2582 remaining intervals.
Replay and restoration are exact separately on each device. The captured sample
already contains the landing-normal violation: first approach speeds are
0.0500078276 m/s on CPU and 0.0500080884 m/s on GPU, with onset bracket
[0.415, 0.416] s and reporting boundary 0.417 s. Restoration preserves that history.
The original 3 s budget, command and thresholds are unchanged. The commands are:

```bash
brics determinism --scene safety --reference overspeed --time-step-s 0.001 --snapshot-step 418 --destination divergent --device cpu --output-dir outputs/suspension-safety/one-ms-cpu
brics determinism --scene safety --reference overspeed --time-step-s 0.001 --snapshot-step 418 --destination divergent --device cuda:0 --output-dir outputs/suspension-safety/one-ms-gpu
```

Deliberately omitting events, exposure, minima or phase history changes later
assessment while the physical trajectory still agrees. Stale overwritten native
work and stale transcript values must permit exact continuation. Incompatible
thresholds/zones, missing/non-finite snapshots and representation changes reject
before mutation; an injected native restoration failure makes the destination
unusable. Comparison tests reject non-finite later rows on either side, unmatched
variable records and subtraction overflow. No tolerance substitutes for equality.

### Verification record and retained failures

The original PR 7 evidence predates [geometry revision 2](#geometry-revision-and-checks).
It lives under ignored `outputs/suspension-safety/`; supported code
and test collection never depend on it. PR 0–6 evidence retains its historical
scope. The final ledger below records completed native, artifact and documentation
checks, with the interrupted outer launcher distinguished from its completed
container test run.

The branch starts at updated main `3c03d00`, the PR 6 squash merge #25. Its tree
exactly matches the verified `feat/suspension-contact` tip `d8a3a94`; no stacked
dependency remains. That feature branch and all earlier branches are preserved.
The final runtime change is `3df5d77` (zero-budget probe validation); subsequent
documentation commits do not change artifact inputs.

Measured on 14 December 2026: Linux x86-64, kernel 7.0.0-48, host Python 3.12.15,
glibc 2.43, an NVIDIA GeForce RTX 5070 Ti and driver 595.112.07. The GPU UUID is
`GPU-5b74da99-e284-47f2-6cbf-8178fe9b65dc`. Newton 1.6.1, Warp 1.17.0 and
MuJoCo/MuJoCo Warp 3.12.0 remain unchanged. Host NumPy is 2.5.5; the pinned image has
Python 3.12.3, glibc 2.39 and NumPy 2.5.1. Both use pytest 9.1.1. Host tools are
Ruff 0.17.1, mypy 1.19.0 and MkDocs 1.6.1. These are current observations, not copied
PR 6 environment claims. The unchanged image is:

```text
nvcr.io/nvidia/isaac-lab@sha256:d47169952b55effb46dba8f79761d381532b521561ecba38a3019adc7648884b
```

Pinned-wheel checks install only BRICS with `--no-deps` and inherit that image's
engine packages. No dependency or image pin changes. The final artifacts under
`dist/suspension-safety-candidate/` have SHA-256 hashes:

```text
wheel: 5d00170baa2b7d8df39acc2cd05d732578676dac44ad3d3f0685208cb6654184
sdist: 226b84538422e248f39fa0ace011b229f154081ba7deb9aabd61b58c188c385e
```

Rebuilding the wheel from that source archive gives the identical wheel hash.
All 22 runtime modules match source bytes, and wheel metadata contains the exact
final README. Artifact-content checks exclude tests, detailed guides, `.local/`,
generated outputs, checkpoint dumps and exploratory scripts. The independent
engine-free installed typing consumer follows imports normally: valid hazard,
margin/event, exposure, assessment and checkpoint use passes; seven intentionally
incorrect arguments fail with `arg-type`. Configured engine-free mypy also passes.

The full broad runs use the corrected-geometry `release` wheel, whose SHA-256 is
`47c3e222031421fb1f3892b97d79b16e3476b23e775730e1358a14eb2b0b2d72`.
The final candidate differs only in `brics/safety_probe.py` and the wheel's `RECORD`;
21 other runtime modules are byte-identical. The final follow-up runs all probe and
recording tests, installed-package checks and the added actual zero-budget test
against that candidate. This distinction prevents earlier-loaded validation tests
from being described as tests of the later correction.
The eight complete core-reference JSONL trajectories also match byte-for-byte
between the corrected-geometry source CLI and final installed host wheel,
separately for CPU and GPU. This is same-environment evidence, not portability.

The repository commands for the broad source and installed checks are:

```bash
.venv/bin/python -m pytest -q
BRICS_RUN_CPU_TESTS=1 .venv/bin/python -m pytest -v -m cpu --tb=short
BRICS_RUN_GPU_TESTS=1 .venv/bin/python -m pytest -v -m gpu --tb=short
docker compose run --rm -T -e BRICS_RUN_CPU_TESTS=1 --entrypoint python brics-isaac-lab -m pytest -v -m cpu --tb=short
./scripts/test-gpu -v --tb=short
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-safety-release/brics-0.1.0-py3-none-any.whl --device cpu
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-safety-release/brics-0.1.0-py3-none-any.whl --device cuda:0
docker compose run --rm -T --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/suspension-safety-release/brics-0.1.0-py3-none-any.whl --device cpu --inherit-engine
docker compose run --rm -T --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/suspension-safety-release/brics-0.1.0-py3-none-any.whl --device cuda:0 --inherit-engine
```

Final artifact and host checks use:

```bash
uv build --out-dir dist/suspension-safety-candidate
BRICS_DIST_DIR=dist/suspension-safety-candidate .venv/bin/python -m pytest -q tests/test_distribution.py
.venv/bin/python scripts/check_wheel.py --wheel dist/suspension-safety-candidate/brics-0.1.0-py3-none-any.whl
BRICS_RUN_CPU_TESTS=1 BRICS_RUN_GPU_TESTS=1 .venv/bin/python -m pytest -q tests/test_safety_probe.py tests/test_safety_recording.py tests/test_safety_checkpoints.py::test_actual_zero_budget_fresh_probe_preserves_initial_unavailable_observations
.venv/bin/ruff check .
.venv/bin/ruff format --check .
.venv/bin/mypy
.venv/bin/mkdocs build --strict
docker compose run --build --rm -T brics-dev
uv run --no-project --python 3.12 --with twine==6.2.0 twine check --strict dist/suspension-safety-candidate/*
```

The ignored `candidate-*` supervisors retain the exact commands, start/end times
and source/test/README hashes for fresh installed follow-ups and CLI records.
Each final installed CPU/GPU check uses a new environment outside the checkout;
the pinned variants inherit engine packages. The CLI matrix records seat, rim,
zone, over-speed, divergent zone/release probes, fresh zero-budget continuation,
unsupported rim execution and invalid zero-budget divergence. Their expected exits
are respectively 0 for completed runs/probes, 1 for unsupported execution and 2
for invalid configuration. A valid safety violation still exits 0. These diagnostic
scripts and raw records are retained evidence, not supported execution dependencies.

| Check | Recorded result |
| --- | --- |
| Final host, physics disabled | 769 passed; 589 disabled/special-environment skips |
| Full source CPU, host and pinned image | Each 286 passed; 1068 deselected |
| Full source GPU, host and pinned image | Each 287 passed; 1067 deselected; pinned launcher qualification below |
| Full CPU wheel, host and pinned image | Each 1034 passed; 286 other-device skips |
| Full GPU wheel, host and pinned image | Each 1035 passed; 285 other-device skips |
| Final base wheel | 754 passed; 570 disabled-physics skips |
| Final source follow-up, host and pinned image | Each 46 passed, with both devices enabled |
| Final installed follow-up, each device/environment | Each 52 passed; five other-device skips |
| Final installed CLI, each device/environment | Nine cases with the expected exits; replay and restore separate and exact |
| Additional 1 ms continuation, CPU and GPU | Exact replay and divergent restoration through all 2582 remaining intervals |
| Retained actual failed/invalid runs | Four expected failures; valid prefixes and original exceptions preserved |
| Retained restored-exposure defect | CPU/GPU completed mismatches; unchanged physical suffix, later assessment differences |
| Artifact contents | Three checks passed; source-archive reconstruction byte-identical |
| Ruff lint/format and configured mypy | Passed; 114 Python files formatted, 22 application modules checked |
| Installed typing and engine-free mypy | Passed; seven incorrect arguments rejected, corrected consumer accepted |
| Strict docs and rendered links | Passed; 26 pages and 1115 local links/fragments checked |
| Metadata and development image | Passed; engine pins unchanged |

Other-device and engine-disabled skips are not passing physics evidence. Enabled
checks require their dependencies/device and fail when unavailable. CPU source wall
times were 2623.64 s on the host and 3244.08 s in the image; full CPU wheel tests
took 2609.84 s and 3180.86 s. GPU source times were 6578.27 s and 7478.17 s;
GPU wheel tests took 6734.15 s and 7531.42 s. Checks ran concurrently; these are
verification wall times, not simulation performance benchmarks. The final provenance
ledger records 27 completed checks and no pending native/artifact gate, including
the explicit container-completion qualification below.

The longer 3 s rim candidate remains **unsupported**: body orientation exceeds the
original 0.5 rad guard at 1.05 s, after valid boundary 524. It is retained as an
incomplete assessment, never promoted to a successful hazard reference. An injected
execution failure after genuine contact retains 351 samples through boundary 350
and both earlier clearance/collision violations. Injected invalid measurement
retains two samples through boundary 1, with incomplete, undetermined assessments.
Both cases preserve their original exceptions on CPU and GPU. A separately retained
restoration defect resets only payload-zone exposure: replay and physical suffixes
remain exact, but later assessments differ and the completed probe records
`passed=false`, with CLI exit 1. No guard or threshold is relaxed.

A first restore-matrix test accidentally reused the original +0.2 N input as its
supposed divergent pre-zone history. Its assertion requiring actual divergence
failed before restoration. The corrected private history uses +0.18 N; the opposite
case uses -0.2 N. This is a verification correction, not a change to the immutable
reference or assessment threshold.

A later analytic check found cancellation in the edge/edge Gram determinant for
almost parallel support edges: an exact 1 nm gap was reported as about 7.78 nm.
The corrected cross-product calculation preserves the interior closest pair and
passes the 1e-10 m distance reference. This changes neither physics nor thresholds.
The eight broad checks loaded before that fix were interrupted and retained. The
`release-*` checks use the corrected geometry artifact and expanded tests. A final
validation-only correction rejects impossible zero-budget divergent probes before
construction. Its red/green regression and actual fresh zero-budget continuation
are retained separately. `candidate-*` checks use the final artifact for the corrected
probe/recording paths, installed metadata/types and zero-budget native case. All
physics, geometry, evaluator and checkpoint modules are byte-identical between
those two artifacts. Earlier-loaded tests, corrected follow-ups and complete broad
runs are distinguished in the ledger; interrupted checks do not count as passes.

One final pinned-CPU CLI launcher returned 143 after recording all nine expected
individual case exits. Its supervisor had no completion record, so that launcher
is retained as interrupted. A separate `candidate-cli-pinned-cpu-complete` run used
new output directories and completed with exit zero; individual successful
records do not turn an interrupted launcher into a passing aggregate check.

The full pinned source GPU test process completed with all 287 selected tests
passing, but its outer launcher returned 143 before writing a supervisor completion
record. Unlike the earlier CLI interruption, independent Docker events establish
completion: container `54c95dcd2a32`, named
`brics-simulator-brics-isaac-lab-run-18cb25a6d881` in the test log, emitted a `die`
event with exit code zero at 20:25:42 UTC. Its create/start/die/destroy events are
retained in `release-pinned-source-gpu-docker-events.jsonl`. The ledger counts the
complete native pytest run, not a successful outer launcher. The signal source is
unestablished. The full pinned GPU wheel supervisor completed normally with exit
zero and 1035 passing tests. No interrupted test run is substituted for completed
native verification.

### Completion boundary and follow-on

The documented S0 completion criteria are met for this bounded family:

- Declared hazard, margin, event, exposure and outcome contracts have independent
  geometry/metric references, including equality, missing data and between-sample
  passage/grazing qualifications.
- Clean seating, rim strike, zone entry and over-speed landing complete on CPU and
  GPU with the expected distinct task and hazard outcomes. Successful, violating,
  unsuccessful, unsupported and failed records have been inspected.
- Contact/timestep/geometric sensitivity is recorded against predeclared budgets;
  exact non-interference and independent physical references pass on both devices.
- Complete same-environment replay and evaluator continuation pass across the
  documented fresh, divergent and reused destinations. Deliberate history defects
  are detected despite identical body motion.
- Typed installed interfaces, CLI records, engine-free checks, host/pinned source
  and wheel checks, artifact reconstruction, metadata and rendered documentation
  satisfy the final verification ledger and its stated provenance qualifications.

No gate remains open for that contract. Exact continuous zone crossing times and
exposure remain unestablished: conservative possible crossings and exposure bounds
are supported results, and affected zone assessments remain explicitly incomplete.
This qualification does not convert those intervals into no-violation findings.

This slice does not complete reusable placement, camera/perception, S1 crane-rated
limits or suspension integrity, S2 benchmark suites, controllers or RL interfaces.
The bounded follow-on is to review reusable-placement requirements against the
[roadmap](../roadmap.md), preserving this contract and its exclusions. No commitment
to later safety phases or perception follows automatically from S0.
