# Reference commands and probe results

Use `brics --help` to list commands. For one run, choose `brics free-fall`,
`brics pendulum`, `brics actuation`, `brics wind`, `brics contact` or `brics safety`.
For a replay and restoration check, use `brics determinism --scene NAME`.
Omitting `--scene` selects `free-fall`. The same commands work with
`python -m brics` in the [installed environment](distribution.md).

Every experiment needs a **new** `--output-dir`. Choose `--device cpu` or
an explicit CUDA device such as the default `cuda:0`. An unavailable device
fails at execution without switching to another device. Help and argument
checks work without the optional engine.

## Choose a scene

For example, `brics determinism --reference zone --output-dir zone-check`
exits 2 and leaves the directory unused. The error identifies
`--reference zone` as requiring `--scene safety`.
Use this command for a short CPU check.

```bash
brics determinism --scene safety \
  --reference zone --steps 4 \
  --device cpu --output-dir zone-check
```

This captures boundary 2 and writes `zone-check/probe.json`. Four intervals
check command selection and recording. Omit `--steps 4` and choose another
directory to run the full 2 s [zone reference](examples/suspension-safety.md#installed-interfaces).

The probe parser lists the union of scene options. Check the combination
before running. Ordinary commands list their own inputs in `brics NAME --help`.

| Probe input | Accepted scenes |
| --- | --- |
| `--time-step-s`, `--steps`, `--snapshot-step`, `--device`, `--output-dir` | All six, within the scene limits below |
| `--nominal-length-m`, `--mass-kg`, `--gravity-z-m-s2`, `--initial-extension-m`, `--initial-radial-velocity-m-s` | [Pendulum](examples/pendulum.md) |
| `--initial-angle-rad` | Pendulum, actuation, wind |
| `--sequence`, `--effort-limit-n` | [Actuation](examples/suspension-actuation.md) and wind |
| `--force-x-world-n`, `--gust-start-step`, `--gust-duration-steps`, `--gust-increment-x-world-n` | [Wind](examples/suspension-wind.md) and contact |
| `--reference seat` (placement default), `rim`, `release` | [Contact](examples/suspension-contact.md) and safety |
| `--reference zone`, `overspeed`, `hold` | [Safety](examples/suspension-safety.md) only |

Advice applies to the named option. Resolve one conflict at a time.
For example, remove `--force-x-world-n 0` from a safety zone probe to keep
its prescribed +0.2 N load. No scene accepts both options. Contact accepts
a load override with `--reference release`, but its release profile differs
from safety's. Switching scenes changes the experiment.

- `--sequence hold` is a servo request. Wind defaults to `hold` and actuation
  to `motion`. Both accept an effort limit from 22 to 25 N. The safety
  reference named `hold` has its own fixed profile.
- Wind defaults to +0.2 N and contact to zero. Supply all three gust inputs
  together. The pulse starts at the given interval and excludes its end.
  Baseline, increment and total must each lie within ±0.2 N. Non-zero wind
  restricts the initial angle to ±0.01 rad.
- Ordinary `free-fall` accepts initial height, vertical velocity and gravity.
  The [free-fall probe](examples/free-fall.md#determinism-probe) fixes those
  inputs. Ordinary commands take no scene, capture, destination or tolerance.

## Set the budget and capture

`--steps` counts original physics intervals. `--snapshot-step` selects an
absolute boundary. The restored comparison includes that boundary once.

- Free fall defaults to 40 intervals of 0.01 s. The default capture stays
  at 20 even if you shorten the run. Choose an interior step explicitly,
  for example `--steps 7 --snapshot-step 3`.
- Suspension defaults to a 0.002 s step and captures at `steps // 2`.
  Zero is valid. Only safety accepts a final capture. A final capture
  checks the cached boundary alone and exercises no subsequent motion.
- Pendulum defaults to 3000 intervals. Respect the 6 s limit and the
  [shorter transition limits](examples/pendulum.md#python-interface-and-operating-envelope)
  when changing its grid or initial conditions.
- The remaining scenes accept 0.001 or 0.002 s. Actuation and wind default
  to 5 s. Contact and safety use 3 s for seat and 1 s for rim. Release lasts
  3 s for contact and 4 s for safety. Safety uses 2 s for zone and hold, and
  3 s for overspeed. Halving the step doubles these default interval counts.
  Shorter budgets truncate the schedule.

The default `--destination fresh` selects a new suspension destination.
Free fall accepts this spelling and reconstructs from a sample without a
destination setting. `--destination divergent` drives a suspension destination
before restore and needs a positive budget. Check
[measured divergence](examples/suspension-contact.md#reading-restoration-evidence)
separately from the requested drive and the restored comparison.

The default `--tolerance 0` requires exact comparison. Only free fall accepts
a positive finite tolerance, applied separately to height in metres and
velocity in m/s. A difference within tolerance can pass.

## Read the outcome

Both entry points use the return value of `brics.cli.main(argv)` as the
process status. Argument parsing can raise `SystemExit` directly. Engine
startup messages may also appear on stdout.

| Outcome | What to expect |
| --- | --- |
| Help | `SystemExit(0)`, help on stdout, no recording |
| Invalid arguments | `SystemExit(2)`, error on stderr, no recording |
| Completed run or passing probe | Returns 0. The location of the completed `run.json` or `probe.json` is on stdout. |
| Completed difference | Returns 1. The path to the completed `probe.json` is on stderr. Look for `results.passed` set to false. |
| Expected simulation, measurement or output failure | Returns 1. Check stderr for the error and recovery notes. A failed record may be available. |
| Unexpected exception | Propagates unchanged. The process normally exits 1 with a traceback on stderr. Check what was saved. |

For a difference, inspect `results.replay` and `results.restore` separately.
Contact and safety also print a comparison summary on stdout. A safety
violation can occur during a completed run or an exactly replayed experiment.
A malformed comparison sample raises an execution error and cannot establish
a completed difference. An error displaying a returned report can occur
after publication.

Never infer completion from a directory or a trajectory alone. Check
`status`, the advertised files, counts and hashes. Existing directories are
refused even when empty. An interruption or write failure may leave no
manifest, a `running` record or a reduced failure report. An ordinary
[safety run can retain an assessed prefix](examples/suspension-safety.md#when-recording-fails).
A failed probe can lack trajectories, construction details and results.
Keep the original traceback when reporting an unexpected failure.
