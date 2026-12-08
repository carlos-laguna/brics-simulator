# Free-fall reference example

BRICS simulates a rigid sphere under uniform gravity using Newton's semi-implicit
Euler solver. The example checks the connection between physical inputs, the solver
and recorded results. The current verified workflow runs from a source checkout in
the pinned kit-less Isaac Lab container. The repository README owns the setup commands.

## Python interface

Import `simulate_free_fall` from `brics.examples.free_fall`. It creates a fresh model
and state for each call and accepts these arguments.

| Argument | Meaning |
| --- | --- |
| `initial_height_m` | Initial height of the sphere's centre in metres |
| `initial_velocity_z_m_s` | Signed initial vertical velocity in metres per second |
| `gravity_z_m_s2` | Constant signed vertical acceleration in metres per second squared |
| `time_step_s` | Positive, finite duration of each physics step in seconds |
| `steps` | Non-negative integer number of physics steps |
| `device` | Warp device, defaulting to `cuda:0`; the recorded checks use this GPU device |

Device selection is separate from dependency installation. CPU execution would
still require Newton and Warp, and remains unverified for this example. The planned
`newton` extra is not yet implemented; see the
[dependency and device policy](../architecture.md#dependencies-and-execution-devices).

Positive Z points upwards. A positive initial velocity launches the sphere upwards.
Gravity is normally negative. The sphere has radius 0.1 m, with its centre of mass
at its geometric centre. The experiment omits ground, contacts and drag. Its height
can therefore become negative as it falls through the world origin.

The result is a list of immutable `FreeFallSample` objects. Each contains `time_s`,
`height_m` and `velocity_z_m_s` as ordinary Python floats. The list has `steps + 1`
entries, beginning with the initial state at time zero. Each later entry records
the state after one completed step, with time calculated from the step index.
Zero steps returns one initial sample.

A non-finite timestamp, height or vertical velocity raises `RuntimeError`. This
includes solver overflow from finite inputs. Numerical accuracy is verified for
the cases below; finite output alone gives no accuracy guarantee for other inputs.

Newton writes each step into a second state buffer. BRICS swaps the buffers so the
completed state becomes the next input. Recording copies scalars into each sample,
allowing the solver to reuse its buffers while earlier samples retain their values.
Reading these arrays back to the host each step is suitable for this small diagnostic.
Batched training will need a recording strategy that reduces device transfers.

## Reference calculation

The test uses three initial velocities, 0, +2 and -2 m/s, at two step sizes. Every
trajectory starts at 1 m with gravity -9.81 m/s² and ends at 0.40 s.

| Step size | Number of steps | Number of samples |
| --- | --- | --- |
| 0.010 s | 40 | 41 |
| 0.005 s | 80 | 81 |

For elapsed time `t`, initial height `z0`, initial velocity `v0`, acceleration `g`
and step size `dt`, the independent reference equations are

```text
velocity = v0 + g * t
continuous_height = z0 + v0 * t + 0.5 * g * t**2
solver_height = continuous_height + 0.5 * g * t * dt
```

Semi-implicit Euler updates velocity before position. It uses the end velocity to
advance position for the whole step. Under constant gravity, this differs from the
average velocity by `0.5 * g * dt`. After `t / dt` steps, the accumulated height
difference is `0.5 * g * t * dt`.

For release from rest at 0.40 s, the continuous height is 0.21520 m. The expected
solver heights are 0.19558 m at 10 ms and 0.20539 m at 5 ms. Halving the step size
halves this integration error. The test checks every recorded sample against the
solver equations, including the initial sample.

The absolute tolerance is 0.000001 s for timestamps, 0.00001 m for height and
0.00001 m/s for velocity, with relative tolerance disabled. These allow float32
round-off over up to 80 steps and resolve the millimetre-scale integration error.
Review these tolerances when changing the solver or extending the run duration.

## Test coverage

- The 19 host cases check non-integer and negative step counts, non-positive time
  steps, and NaN or infinity in the physical inputs and time step. A boolean step
  count is rejected even though Python treats booleans as integer subclasses.
- Six GPU cases cover all three initial velocities and both time steps. Starting
  with a non-zero velocity detects an initialisation that accidentally ignores it.
- One GPU case requests zero steps with height 2.5 m and velocity -1.5 m/s. These
  values are exactly representable in float32, so the initial sample is checked
  with exact equality.
- One GPU case uses a finite time step of `1e20` s to overflow the solver's position
  calculation. It checks that the function raises an error for the invalid state.

Input validation happens before Newton is imported, allowing the host cases to run
in the development environment. Ordinary `pytest` skips the GPU cases and explains
how to run them. The Isaac Compose service sets `BRICS_RUN_GPU_TESTS=1`, and the
GPU launcher selects tests carrying the `gpu` marker. Dependency and device errors
then fail the run.

CI also builds a wheel, installs it in a fresh environment outside the checkout and
imports both `brics` and `brics.examples.free_fall`. Python's `-I` mode excludes
`PYTHONPATH` and user packages, and the check verifies that both module paths belong
to the fresh environment. This verifies packaging and importability. GPU execution
is verified separately through the launcher on a GPU workstation.

## Verification record

Checked on 5 December 2026 against the following environment. The image tag identifies
the upstream release image. Python distribution versions were read from that image.

| Component | Observed value |
| --- | --- |
| Image tag | `nvcr.io/nvidia/isaac-lab:3.0.0-kitless` |
| Pinned image digest | `sha256:d47169952b55effb46dba8f79761d381532b521561ecba38a3019adc7648884b` |
| Container Python | 3.12.3 |
| Installed `isaaclab` distribution | 28.0.0 |
| Newton | 1.6.1 |
| Warp | 1.17.0 |
| Container pytest | 9.1.1 |
| GPU | NVIDIA GeForce RTX 5070 Ti |
| Driver | 595.99.02 |

The host run passed 19 cases and skipped eight GPU cases. The GPU launcher passed
all eight GPU cases and deselected the 19 host cases. The extended installed-wheel
check passed in a clean Python 3.12.15 environment. These results establish the
example's numerical behaviour under the stated conditions. Construction contact,
suspension and sensor models need their own reference cases as they are introduced.

Native installation and an installed command-line interface are the next packaging
milestone. See the [roadmap](../roadmap.md) and [validation policy](../validation.md).
