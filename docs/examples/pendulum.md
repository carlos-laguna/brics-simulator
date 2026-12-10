# Pendulum: solver investigation and scene handoff

**Status: PR 0 findings, 10 December 2026.** There is no supported pendulum API
or CLI yet. This investigation prepares PR 1; it does not complete the suspended-load
roadmap milestone or validate placement, contact or physical rope impacts.

## Recommendation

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

## Models and predeclared checks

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

## Comparison results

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

### Timestep refinement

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

### Re-tension and prescribed anchor motion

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

### Throughput ballpark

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

### Determinism scope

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

## Reproduction and verification record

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

## Changes to the proposed PR sequence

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
