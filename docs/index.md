# BRICS documentation

BRICS (Building Robotics Intelligence & Construction Simulator) is a Python
package for headless construction robotics experiments. You can simulate a
suspended box approaching a tray and measure a rim strike. The examples run
on CPU and GPU. Cameras, an integrated crane and a reusable placement task
remain [planned](roadmap.md).

## Try free fall on CPU

From the [checkout](https://github.com/carlos-laguna/brics-simulator) root
on Linux x86-64 with Python 3.12 and uv, install the engine once and
run the example. Use a new output directory for each run.

```bash
uv sync --locked --python 3.12 \
  --extra newton
uv run --no-sync brics free-fall \
  --device cpu \
  --output-dir outputs/first-fall
```

Check `outputs/first-fall/run.json` for status `completed`. The 41 samples
in `trajectory.csv` start at 1 m and end near 0.196 m at 0.4 s.
[Free fall](examples/free-fall.md#reference-calculation) has no ground.
See the [README](https://github.com/carlos-laguna/brics-simulator#getting-started)
for other setups. Simulation requires engine packages even on CPU.
Specify `--device cpu` to override the default `cuda:0`.

## Read in this order

1. [Choose a command](commands.md) and learn how to recognise a completed
   run, a difference on replay or a failed probe.
2. Start with [free fall](examples/free-fall.md) or a
   [fixed-anchor pendulum](examples/pendulum.md). Check
   [replay and restoration](examples/suspension-checkpoints.md) in memory
   on the same device and in the same process.
3. Add [vertical support motion](examples/suspension-actuation.md) or
   [prescribed wind](examples/suspension-wind.md). Wind is a force in
   newtons at the load’s centre of mass.
4. Compare [tray contact](examples/suspension-contact.md) with
   [placement safety measurements](examples/suspension-safety.md).
   The line still carries part of the seated load. The evaluator
   records hazards without changing the motion.

**Already have a recording?** The [base package](distribution.md) can
[inspect a completed `brics safety` run](examples/suspension-safety.md#inspect-one-completed-recording-offline)
without Newton. A successful seat can still have a speed violation.
A possible zone crossing can remain unresolved between samples.

## Experiments and plans

From a checkout, try the [block suspension](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md)
on CPU. Release the box sideways and measure its pitch, then give it an
upward velocity and check when the line takes the load again. In a
[second run](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#move-the-support),
drive the support sideways and down. Compare its motion with the free block.
Then [measure seat transfer](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#measure-seat-transfer)
and see why touching the seat can leave the line carrying almost all the weight.
For a deliberate miss, [compare a guide strike with a clear descent](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#measure-a-guide-strike).
[Draw the contact points](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#locate-the-loads)
to see which surfaces carry load and when.
[Replay the three trials in 3D](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/block_suspension/README.md#replay-in-3d)
to look underneath and step through the measured contacts offline.

The checkout also includes a
[solver comparison](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/suspension_solver/PROTOCOL.md)
and [hook, sling and block](https://github.com/carlos-laguna/brics-simulator/blob/main/experiments/hook_load/README.md).
All three experiments stay outside the package. The hook example checks
static geometry only.
The articulation list omitted the hook and CPU import stopped at the fixed
support before simulation.

See the [scope](project-scope.md), [architecture](architecture.md) and
[decisions](adr/README.md) for the distinction between Newton execution,
the pinned Isaac Lab image and planned task integration. The
[validation guide](validation.md) and [safety framework](safety.md) explain
what the results can support. See also the [exploratory interpretability
proposal](interpretability.md), [references](references.md) and
[contribution guide](https://github.com/carlos-laguna/brics-simulator/blob/main/CONTRIBUTING.md).

## How to interpret these pages

- **Implemented** requires code and relevant checks. Documentation alone is not
  evidence that a capability exists.
- **Planned** describes the current intended implementation, subject to review.
- **Proposed** is the status of a decision awaiting the team's agreement.
- **Accepted** records an agreed technical direction, even if some implementation
  work is still planned.
- **Rejected** records a proposal that was not selected. Check the stated reason;
  related principles may still apply.
- **Superseded** records a formerly accepted decision replaced by another ADR.
- **Deferred** means deliberately outside the immediate implementation scope.

Accepting an ADR records agreement with a direction; it does not change the
implementation status of that direction. Update status statements when the
corresponding implementation is merged and verified.
