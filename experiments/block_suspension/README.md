# A block on one line

What happens when the lifting eye sits above the centre of mass? Release the
block to one side and it pitches as it swings. In a separate run, give it
an upward velocity and watch the line unload, go slack and take the weight
again.

To move the upper pin, [drive the support](#move-the-support), then
[measure seat transfer](#measure-seat-transfer) with a receiver or
[measure a guide strike](#measure-a-guide-strike) on a shorter descent.
[Locate the loads](#locate-the-loads) in a drawing of both approaches.
To look underneath and step through time, [replay all three trials in 3D](#replay-in-3d).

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
These releases have no contact, hoist, asset import or equipment calibration.
The [inclined static design](../hook_load/README.md#design) is separate.
This experiment runs only from source.

## Move the support

How far does the block move when the support descends by half a metre?
From the same checkout, run this separate CPU case.

```bash
uv run --locked --python 3.12 --extra newton -m experiments.block_suspension.travel
```

Read the **Hold** line first. The vertical drive carries 235.44 N, twice
the tension, because the support itself weighs as much as the block. On
both grids the support peaks at +30.15 mm in X. The block swings as far as
17.82 mm relative to it and pitches to −23.36 mrad. Each summary ends
with **Exact replay from reset with recorded inputs**.

| Measured during the approach | 2 ms step | 1 ms step |
| --- | ---: | ---: |
| Peak vertical tracking error at command boundaries | 1.46 mm | 1.77 mm |
| Peak upward effort | 243.14 N | 243.77 N |
| First bracket around centre Z = 300 mm | 7.354–7.356 s | 7.356–7.357 s |
| Support descent from the loaded hold | 500.00 mm | 500.00 mm |
| Final centre Z | 299.436 mm | 299.436 mm |

The [static bay](../hook_load/README.md#where-the-parts-meet) gives a
reference height of 147 mm plus 153 mm from the band underside to the centre.
**There is no receiver, band or contact here.** The block passes that height.
It starts 0.4 mm low and settles 0.564 mm low before travel. With both masses
free along Z the [compliance calculation](../../docs/examples/suspension-actuation.md#independent-physical-references)
uses twice the fixed support's relative acceleration. At any endpoint subtract
the vertical projections of the pin-to-pin vector and the rotated eye offset
from the upper pin height. The solver reports span at the input to each
step. The endpoint span comes from the two poses. Over the final 0.5 s
the centre stays within 0.50 mm of X = 430 mm. Some swing remains.

### Drive and checks

The synthetic support in [travel.py](travel.py) models a uniform 12 kg,
200 mm cube. Its centre starts at the fixed site shown above. Slides allow
±60 mm in X and −550 to +50 mm in Z. The free box, eye and 750 mm upper
limit are unchanged. Only the support is driven. These are numerical
choices without equipment calibration or line payout.

- Compare 8.5 s at zero command with the same duration in motion. After
  0.5 s, add two smooth 15 mm strokes 434 ms apart. Reverse each 2.022 s
  after it begins. The delays approximate half the fast period and one slow
  period of the coupled motion to limit residual swing.
  From 4.5 to 7.5 s request −500 mm in Z, then hold.
- Each lateral stroke lasts 1 s. Each stroke and the descent use the
  fraction `10u³ − 15u⁴ + 6u⁵` at elapsed fraction u. Apply mean velocity
  for the next 2 ms on both grids. The native drives add 3,600 N per m/s
  of velocity error to biases of 0 and 235.44 N. Speed inputs are bounded
  at ±0.08 and ±0.35 m/s, forces at ±40 and ±300 N in X and Z respectively.
  Peak descent speed is 0.3125 m/s by design. Braking at 0.321 m/s² would
  require about 243 N for both masses moving together. Neither drive clips.
- [Tests](test_travel.py) check Euler steps against the previous input
  forces, including the opposite pull on the support. The combined mass
  divided by the gain gives a lag estimate of 6.7 ms, about 2.1 mm at
  peak descent speed. Allow 4 mm vertically and 1 mm laterally, then
  require 500 mm descent within 0.1 mm. Compare positions at common
  times within 0.75 mm, just over one maximum coarse increment.
  The smaller step need not reduce the tracking error.
- For a failing control, change `range="-0.55 0.05"` to `range="-0.1 0.05"`
  in a disposable copy of `travel.py`. Rerun the command and expect
  `Unexpected travel` before motion. The test command below covers both
  the moving support and the original releases.

## Measure seat transfer

A block can touch the seat and leave nearly all its weight on the line.
Run the same approach with two different final requests, then stop short
as a control. From the checkout root on Linux x86-64 with uv and Python 3.12, run

```bash
uv run --locked --python 3.12 --extra newton -m experiments.block_suspension.seat
```

Read the **last 0.5 s** of each 8.5 s trial. These are mean upward
components on CPU at 2 ms. The line acts on the block and the drive acts
on the support. Each weighs 117.72 N.

| Case | Request after 7.5 s | Seat | Line | Drive | Result |
| --- | --- | ---: | ---: | ---: | --- |
| `stop` | Zero | 0.04 N | 117.68 N | 235.40 N | Touch only |
| `seat` | −0.010 m/s | 35.98 N | 81.74 N | 199.46 N | Partial transfer |
| `short` | Zero after a 480 mm descent | 0 N | 117.72 N | 235.44 N | Clear by at least 19 mm |

At rest the drive carries the support plus the downward pull of the line.
A zero request biases the drive to carry both weights. Requesting −0.010 m/s
reduces the drive force by 36 N at zero actual speed. The support barely moves
during the final half-second. Both bands carry load throughout this window,
about 18.09 N on Band0 and 17.89 N on Band1. At 1 ms the seat carries
35.95 N in total. The line stays taut and attached in all three cases.
These three approaches have no hoist, release or guide contact.

### Where contact starts

The [collision model](receiver.py) uses the [static bay](../hook_load/README.md#where-the-parts-meet)
with five fixed boxes. Compare with the [approach poses](../hook_load/README.md#check-clearance-at-the-guide-tops)
by translating everything down 500 mm. The seat top is at (430, 0, 147) mm
and the guides reach 567 mm. Seven convex meshes reproduce the bevelled
casting, two bands and four rivet caps. They add no mass to the driven
example. The other details stay clear at the checked poses and sampled
endpoints. No USD files or bindings are needed.

The plain box would miss the bottom 3 mm and clear the front guide at
both ±0.020 rad turns where a lower rivet overlaps by 1.590 mm.
[Tests](test_seat.py) check the compiled surfaces at finite heights and
both turns. These are static checks. The moving block keeps its original
centred eye and enters without guide contact.

In both full descents Band1 reaches the seat first. The minimum band
height above the seat plane changes sign between 7.340 and 7.342 s
at 2 ms. The first loaded input at 7.342 s has an approach speed of
about 13 mm/s. The [reader](seat.py) projects the point velocity
`v + ω × (point − centre)` onto the normal towards the block before
response. Closing is negative. The resulting force acts over the step
ending at 7.344 s. A candidate can carry zero force. The zero stop has
six breaks in positive load at 2 ms and none at 1 ms. Those small forces
do not establish a repeatable rebound or sustained support.

### What the command checks

- Each reset rebuilds the model. Repeat the same 2 ms inputs at 1 ms and
  replay the realised inputs exactly on each grid. No mid-run restoration.
- Only band-to-seat reactions are allowed. Require a separate line row and
  account for every frictionless normal row. Check block momentum and
  moment about its centre, plus the opposite pull on both slides. Reject
  a guide hit, active slide limit, penetration over 1 mm or aggregate
  normal force over 200 N. These bounds limit the numerical example.
- Partial transfer requires both bands loaded at every step in the last
  half-second. Require the seat, line and drive within 1 N of 36, 81.72
  and 199.44 N, with both vertical balances within 0.5 N. Require centre
  speeds below 5 mm/s, support vertical speed below 0.25 mm/s and block
  angular speed below 0.01 rad/s.
- Like the [tray reference](../../docs/examples/suspension-contact.md), use
  soft contact with zero margin and solver tolerance 1e−12. The tests vary
  the contact time constant from 20 to 16 and 24 ms. Allow a 10 ms shift
  in closure, 5 mm/s in approach speed, 30% in peak reaction and 5% in
  seat impulse. These are sensitivity checks on a synthetic model.
  Peak penetration at 20 ms is 0.122 mm on the coarse grid and 0.136 mm
  on the fine grid.

## Measure a guide strike

A block can pass below the guide tops without touching them. Compare a
centred descent with one where the support returns 16 mm after moving
30 mm to the right. From the checkout root on Linux x86-64 with uv
and Python 3.12, run

```bash
uv run --locked --python 3.12 --extra newton -m experiments.block_suspension.strike
```

Both runs request the same 88 mm descent from 4.50 to 6.35 s and a 30 mm
rise over the next 0.60 s. The block swings freely. In the **centred**
run the casting passes 5.80 mm below the guide top with about 10.25 mm
of clearance on the right and no contact. In the **offset** run the centre
is 19.80 mm right of home at first load despite a requested 14 mm offset.
At a pitch of −7.66 mrad the casting underside hits the **inner top edge
of the right guide**.

| CPU step | First loaded input | Reported | Incoming point speed | Peak normal load | Normal impulse | Peak penetration |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 2 ms | 6.056 s | 6.058 s | −19.50 mm/s | 7.81 N | 0.144 N s | 0.118 mm |
| 1 ms | 6.057 s | 6.058 s | −19.44 mm/s | 7.82 N | 0.142 N s | 0.131 mm |

The [geometry check](guide.py) clips the pitched casting to the guide’s
800–820 mm X span after checking transverse coverage. The lower bands
miss the guide. At 2 ms the clipped gap changes sign between 6.054 and
6.056 s. The first candidate already carries load, though its depth is
only about 5 µm, inside the 10 µm geometry comparison budget. The
[reader](strike.py) checks both witnesses, including the casting bevel,
and measures closing velocity before the response. It sums compressive
forces at each input and integrates over all steps. The printed intervals
include the start and exclude the end. Loading stops and resumes. The
number of brief interruptions depends on the grid. Both runs finish with
the casting more than 5 mm above the top for 0.5 s.

A strike requires a closing point faster than 2 mm/s at sampled closure,
over 0.5 mm of projected overlap, penetration beyond 10 µm, a peak
above 1 N and impulse above 0.01 N s. These distinguish a resolved
encounter from numerical noise in this model. The command replays
each case from reset with the same drives, fixed line and frictionless
receiver as [seat transfer](#measure-seat-transfer). Here only the
casting and right guide may touch. The [tests](test_strike.py) also try
a 13 mm offset and 16 and 24 ms contact time constants on each grid.
Against each offset’s 2 ms, 20 ms reference, impulse stays within 5%
and peak load within 30%. These sampled forces give no exact impact time,
damage estimate or safe operating limit.

## Locate the loads

Which part carries the first load, and which parts still carry it at the end?
From the checkout root on Linux x86-64 with uv and Python 3.12, run

```bash
work=$(mktemp -d)
uv run --locked --python 3.12 --extra newton -m experiments.block_suspension.view \
  "$work/placement.svg"
```

Open `$work/placement.svg` in a browser. Use a new filename for each run.
Add `--refined` for 1 ms steps. The command prints the contact locations
and forces and includes that text in the SVG.

Read each row at the **first loaded input**. The block pose and contact
points belong to that input. The next frame reports the completed step.
The reset frame has no force report. On the default 2 ms grid, look for

- **Partial seating** at 7.342 s, reported at 7.344 s. Band1 on the
  left takes 6.88 N upwards. The line supplies 116.34 N. Both bands
  share the load throughout the final half-second. The means over that
  interval are 35.98 N on the seat and 81.74 N on the line.
- **A miss** at 6.056 s, reported at 6.058 s. The two points on the
  right guide's inner top edge coincide in front view. In plan they
  lie at X 800.00 mm and Y ±230.94 mm. The guide supplies 7.81 N
  upwards at this input. The hollow marker at 6.416 s is an unloaded
  candidate. The casting then clears the guide.
- **A clear control** with the full return stroke. At the lowest casting
  position the right gap is 10.39 mm. This is the gap at one input.
  The strike command above reports the minimum during entry.

The views are orthographic projections of the collision solids. The
front view omits the front and rear guides. Plan shows hidden points.
Rings mark the receiver and centres mark the block. Several points can
share one symbol. Read the signed vertical gap over the relevant surface
and use the **solved reaction** to identify load. A negative gap means
penetration. Even the sign can depend on rounding close to zero.
Magnification applies equally on both axes. The pin symbols show the
moving support and centred eye. The line label gives the 3D span.
The [static hook](../hook_load/README.md#design) belongs to another assembly.

[Selection](snapshots.py) checks the three records against the compiled
geometry, input schedule and momentum balances. [Drawing](view.py) uses
only those snapshots. It never advances time. The [tests](test_view.py)
read the saved SVG against the design vertices, pin positions and both
contact points on each pair of surfaces. For a failing control, repeat
the command with the same path. It refuses to overwrite the drawing.

## Replay in 3D

From the checkout root on Linux x86-64 with uv and Python 3.12, choose
a new HTML file in an existing directory. For example, use a temporary
directory and run

```bash
work=$(mktemp -d)
uv run --locked --python 3.12 --extra newton -m experiments.block_suspension.replay \
  "$work/placement.html"
```

Open the printed path in a browser with JavaScript enabled. The command
runs the three CPU trials from reset on both grids. It writes one file
of about 31 MB and refuses to overwrite it. Playback works offline with
no server. For a static comparison and a text summary, use the
[drawing command](#locate-the-loads).

Why do the two guide points look like one? Start at the first loaded
input in **Right guide strike**. Switch from **Front** to **Below**.
The marks separate at Y ±230.94 mm. Drag the scene to orbit, or focus
it and use the arrow keys. **Fit block** follows the block and can crop
the upper pin. The dashed lines show the X and Z slide ranges.

Use **Play** and **Pause** to follow the descent. Playback can skip
ticks. To inspect one step, use **−1** or **+1**, drag the slider or
enter a **Tick** and press Enter. **Reset** returns to tick zero of the
current trial. Changing trial or step pauses playback at the same time,
rounding down if the coarser grid has no sample there.

1. Choose **First load** on the 2 ms grid. Tick 3028 shows the input
   at 6.056 s. Its report is at 6.058 s. Switch to 1 ms. The same
   6.056 s input is clear. Advance one tick to see the first load at
   6.057 s, also reported at 6.058 s. Both fine ticks use command slot
   3028. Each of the 4,250 slots lasts 2 ms.
2. Choose **Last point**. The two hollow marks at 6.419 s (6.416 s on
   the coarser grid) have zero solved force. Switch to **Centred descent**.
   The marks and rows disappear. **Lowest pose** shows the casting at its
   lowest height.
3. Choose **Partial seating** and **First load**. Band1 takes load at
   7.342 s. Choose **At 8 s** to see both bands carrying load. The line
   stays taut. The trial means and the forces on this step can differ.

Read the points through the translucent solids. Each row pairs a fixed
ring with a moving centre. Expand the readings below the scene for both
world positions, the midpoint, signed distance, normal and approach speed.
The pose and points belong to the input. The next frame reports the
applied command, effort and tension. The upward line component uses the
input pins. Reset has no incoming report. The final pose at 8.500 s has
no outgoing step. A sampled first load does not give an exact impact time.

[Capture](replay.py) shares the drawing's checks. It retains the frozen
measurements after each run and copies the receiver in world axes and
the seven moving hulls in block axes. The [viewer](replay.html) projects
them from the recorded positions and orientations. It never steps the
simulation or interpolates between samples.

The [replay tests](test_replay.py) read back every record and compare
the file with a fresh run. To check the controls in a browser, repeat
the steps above, return to **Right guide strike** on the 2 ms grid
and choose **First load**. Check that the original points and the
6.058 s report return.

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
