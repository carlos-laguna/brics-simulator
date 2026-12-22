# Suspension solver spike protocol

Declared on 10 December 2026 before solver runs. Time budget: approximately one
hour of investigation, with unresolved work recorded rather than promoted to a
supported feature. TDD covers the measurement code and force law first; engine
reference expectations below are evaluated as findings, including failures.

All cases use SI units, right-handed world +Z up, 1 kg payload, nominal length
1 m, anchor initially at the origin and gravity -9.81 m/s². Tendon and spring
attach at the COM. The joint control declares its finite body inertia and uses
the corresponding physical-pendulum period. No ground, wind, actuation or
collision. Newton 1.6.1 / Warp 1.17.0 in the existing pinned Isaac container;
MuJoCo and MuJoCo Warp 3.12.0 where needed. The CPU MuJoCo path and CUDA MJWarp
path must be identified separately. No dependency upgrades.

| Case | Inputs and duration | Measurement / screening criterion |
| --- | --- | --- |
| Hang | Rest at (0,0,-1), 2 s; last 0.5 s measured | Mean force within 1% of weight; residual speed <1 mm/s; extension <1 mm (numerical screening, not calibrated rig tolerance) |
| Swing | 0.05 rad in XZ, zero velocity, 6 s | Downward zero-crossing interpolation; period within 0.25% of suitable analytic reference; report refinement, length and amplitude drift |
| Slack, both directions | (0,0,-0.8), vertical velocity ±1 m/s, 0.05 s | Exactly zero force and velocity within 1e-5 m/s of free fall; positions compared to semi-implicit discretisation within 1e-5 m |
| Re-tension | (0,0,-0.8), at rest, 1 s | Finite state, no negative tensile force; report peak force, impulse and maximum extension without a calibrated impact claim |
| Unload | (0,0,-1), upward 1 m/s, 1 s | Same as re-tension; inspect zero-force interval |
| Reversed gravity | (0,0,-1), gravity +9.81 m/s², 0.1 s | Unilateral constructions must unload; joint control should expose compression |
| Moving anchor | Anchor descends at 0.05 m/s, load initially at rest, 2 s | Last 0.5 s: realised load speed, zero-force fraction, force range; kinematic diagnostic only, without an actuator |

Hang, swing, re-tension and unload use 4, 2 and 1 ms timesteps; other cases use
2 ms. Spring: k=20,000 N/m, c=100 N·s/m. A second stiffness of 40,000 N/m at
1 ms examines model sensitivity. Tendon: no unconditional spring/damping;
explicit upper-limit regularisation, plus a second limit time constant for
sensitivity. The spring must gate the entire law on length > nominal length,
then clamp tensile force at zero. An unavailable quantity is null, never zero.

Replay swing and re-tension twice at 2 ms with fresh models on each device.
Compare every recorded pose, velocity and line-force field with zero numerical
tolerance. This is a quick observed-trajectory replay check, **not** complete
checkpoint verification, batch invariance or cross-device equality. The later
[checkpoint checks](../../docs/examples/suspension-checkpoints.md) cover
solver-specific state outside Newton State.

Throughput uses one world, sequential Python stepping, no CUDA graphs: warm the
solver, synchronise the device at timed boundaries, measure stepping and
stepping plus physics-rate observation separately. Report steps/s and simulated
seconds/wall second at 2 ms, exclude construction/JIT and record repetitions.
These numbers do not predict batched training performance.

Retain configuration, source hashes, dependency/device metadata, trajectories,
summary metrics, errors and timings under outputs/. The checked-in report
contains findings and links the reproduction command. Do not change supported
package APIs, dependency declarations or roadmap completion claims in this spike.
