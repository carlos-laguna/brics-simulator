# A block on one line

What happens when the lifting eye sits above the centre of mass? Release the
block to one side and it pitches as it swings. In a separate run, give it
an upward velocity and watch the line unload, go slack and take the weight
again.

From the checkout root on Linux x86-64 with uv and Python 3.12, run

```bash
uv run --locked --python 3.12 --extra newton -m experiments.block_suspension
```

Expect two summaries after engine startup. Each ends with **Exact replay
after reset for all three cases**. Each reset rebuilds the model, solver
and state on CPU. The comparison covers every sample after an intervening
case in the same process. It says nothing about mid-run restoration or
agreement across machines.

## What to look for

| Release | Coarse step | Half step | CPU observations |
| --- | ---: | ---: | --- |
| Hang from rest for 1 s | 2 ms | 1 ms | First step 118.988 N, settled 117.720 N. Extension 0.3672 and 0.3673 mm. |
| Release at 0.03 rad towards +X for 0.8 s | 2 ms | 1 ms | Centre moves from +22.51 to about −14.8 mm relative to the support. Minimum pitch −0.03541 rad. |
| Start upwards at 0.08 m/s for 0.2 s | 0.5 ms | 0.25 ms | Maximum slack 0.061 and 0.068 mm. Reload peaks 144.00 and 148.08 N. Total line impulses 22.5841 and 22.5842 N s. |

The finer grid brackets unloading at 7.00–7.25 ms and reloading at
14.50–14.75 ms. Each bracket joins adjacent **input** times. The first
positive force after slack acts over the step starting at the right edge.
A sample contains the endpoint pose and the force from the preceding step.
The initial sample has no force. The peak is sensitive to step size even
when the impulse changes little.

## Model and limits

This synthetic design (`brics.suspension.centred`, revision 1) uses
Newton 1.6.1 and its CPU SolverMuJoCo with MuJoCo 3.12.0. In right-handed
world axes, +Z is up and gravity is −9.81 m/s² along Z. Dimensions below
are metres. The block is a free rigid body with the mass properties of a
uniform 12 kg box, local sides (0.48, 0.72, 0.30), initially yawed +π/2.
A single line leaves yaw free. These releases exercise pitch in the X–Z plane.

```text
             fixed site  (0.43, 0, 1.75)
                  |
                  | 0.750 nominal
                  |
                 eye     (0.43, 0, 1.00)
          +-------|-------+
          |       +       |  centre (0.43, 0, 0.80)
          +---------------+
```

The eye is fixed at (0, 0, 0.20) in body axes. Start with 0.4 mm extra
span, so the vertical centre starts at Z = 0.7996. For swing, rotate the
line about the support while keeping the box upright. The massless spatial
tendon has a soft upper limit, zero margin and no spring, friction or
passive damping. The active limit itself damps radial motion.
Its zero lower bound cannot push the pins apart.
The [pendulum compliance calculation](../../docs/examples/pendulum.md#solver-and-compliance)
predicts 0.367182 mm of settled extension. This is a numerical model.
There is no contact, hoist, asset import or calibration to equipment.
The [inclined static design](../hook_load/README.md#design) is separate.
This experiment runs only from source.

## Check the measurements

```bash
BRICS_RUN_CPU_TESTS=1 uv run --locked --python 3.12 --extra newton --group dev \
  -m pytest -q experiments/block_suspension
```

The [tests](test_motion.py) check the compiled pins, free joint, inertia
and active upper limit. For a failing control, change the eye site in
[motion.py](motion.py) to `pos="0.001 0 0.2"` in a disposable copy. Rerun
the example command. Expect `Unexpected local pins` before the first step.
The initial vertical span changes by less than 1 µm.

- Settled tension must stay within 0.1% of the weight over the last
  quarter second. Vertical drift was below 2 µm on both grids.
- The small-angle reference couples line swing and box pitch. The largest
  observed horizontal and pitch errors were below 0.065 mm and 0.25 mrad.
  Each step checks linear and angular impulse using the rotating inertia
  and the pull from the rotated eye towards the support.
- During slack, check zero force and discrete free fall up to the reloading
  input. Allow 1 µm for span comparisons. Compare trajectories at common
  times, event brackets within one coarse step, peaks within 5% and
  total impulse within 0.5% of weight times duration.
