# Distribution and repository checks

BRICS is an early-stage Python library with an installed command-line interface.
The base package has no runtime dependencies. The optional `newton` extra supplies
the pinned engine stack; selecting CPU or GPU is a separate runtime decision.
Interfaces can still change. Install a recorded wheel or pin a commit for research.

Suspension checkpoints are an in-memory runtime capability, not a new distribution
format. Wheels include their typed Python API and probe/CLI code; neither artifact
contains checkpoint dumps, experiments or generated probe results. The
[checkpoint guide](examples/suspension-checkpoints.md) defines their same-process,
same-device lifetime and separate replay/restoration verification. Installed-wheel
checks exercise these interfaces and the original free-fall reconstruction.

The [actuation slice](examples/suspension-actuation.md) adds typed configuration,
velocity commands, full samples, same-process/device checkpoints and its probe.
`brics actuation` and `brics determinism --scene actuation` use the same optional
extra, installed workflows and record lifecycle. There are no new dependencies,
packaged assets or persistent checkpoint formats. Tests copied outside the checkout
exercise actuation on each enabled device; engine-free imports/help and independent
installed typing remain separate checks.

The [PR 4 verification record](examples/suspension-actuation.md#verification-record)
records the tested artifacts, host/container device checks, independent installed
type consumer and runtime/source-archive equivalence. Historical verification
entries below retain their original scope and counts.

The [PR 5 wind slice](examples/suspension-wind.md) adds typed `WindConfig`,
`RectangularGust`, `WindSample`, `WindCheckpoint` and exact comparison/report APIs.
`brics wind` and `brics determinism --scene wind` use the existing installed optional
engine boundary. No asset, experiment, local plan, checkpoint dump or generated
verification result enters either artifact. The wind guide records final wheel/source
checks, fresh base/CPU/GPU installations, pinned-container runs and an independent
engine-free consumer whose incorrect continuation call must produce a type error.
Its mypy invocation follows installed imports normally; the application checker’s
`follow_imports=skip` setting is not used for that consumer.

The [PR 6 contact slice](examples/suspension-contact.md) adds installed typed
configuration, raw contact/event samples, in-memory checkpoints and exact reports.
`brics contact --reference seat|rim|release` and `brics determinism --scene contact`
use the same optional runtime and installed-wheel checks. JSONL records preserve
variable contact counts without erasing empty intervals. No assets, generated
records or diagnostic scripts are packaged. Independent typing must follow installed
`ContactConfig`, `ContactPoint`, `ContactEvent`, `ContactCheckpoint` and report types,
and reject an intentionally incorrect continuation argument.

## Verified boundary

The verified platform is **Linux x86-64 with Python 3.12**. Metadata restricts the
interpreter to that minor version. Windows, macOS, other architectures and other
Python versions are unverified; a pure-Python wheel does not establish support for
every platform on which it can be installed.

Native and pinned-container checks exercise CPU and GPU separately. The
[free-fall guide](examples/free-fall.md#verification-record) and
[pendulum guide](examples/pendulum.md#verification-record) retain their physical
references, environments, tolerances and operating limits. Distribution checks do
not expand those limits or establish physical calibration.

The package includes `py.typed` so consumers can use its inline annotations, following
the [Python typing specification](https://typing.python.org/en/latest/spec/distributing.html).
`uv run --no-sync mypy` checks BRICS application modules and requires annotated
functions. Imported implementations are not recursively checked, and missing or
untyped optional engine imports are allowed. These checks do not prove native API
correctness, unit consistency or physical validity. Real-engine references remain
required on each supported device.

## Artifact contents

The wheel contains application code, the type marker, package metadata, the console
entry point and the BRICS licence. Its metadata links to the repository, documentation
and issue tracker. README links use absolute repository URLs so they remain useful
outside the checkout.

The source archive contains the same application source and type marker, the build
configuration, README and licence. It is deliberately a minimal build input, not a
full repository snapshot. Contributor tests, `uv.lock`, documentation sources and
container launchers remain in the repository. Use a checkout at the recorded commit
for the complete verification workflow. Private plans, generated results, experiments,
environments and caches belong in neither artifact.

The Isaac Compose service mounts the checkout read-only and the output directory
read-write. Files excluded from the package and image can still be visible there.
Use a separate, restricted workspace for a future robot that reads documents or
tool outputs. Expose only the issued inputs for that trial. Keep local assets,
plans and evaluation records outside its view.

The [uv build backend](https://docs.astral.sh/uv/concepts/build-backend/) selects these
inputs. The distribution tests check each archive independently against the
checkout. Every Python file under `src/brics/` outside `__pycache__` and the
`py.typed` marker must appear exactly once, with the same bytes. The wheel
uses `brics/` and the source archive keeps `src/brics/` under its versioned
root. The tests also check the expected metadata and build input filenames.
The backend may include `pyproject.toml.orig` when it normalises the build file.

Local edits and untracked Python files in the package count as inputs. Use a
clean checkout to check a particular revision. When a supported scene needs
packaged assets, explicitly extend this boundary and document their provenance
and redistribution conditions.

## Repeatable checks

Follow the README to set up Python 3.12, uv and the development dependencies.
From the checkout root, build into a fresh directory. The distribution checks
require exactly one wheel and one source archive for the current project version.

```bash
uv build --out-dir dist/release-check
BRICS_DIST_DIR=dist/release-check uv run --no-sync pytest -v tests/test_distribution.py
uv run --no-sync python scripts/check_wheel.py --wheel dist/release-check/brics-0.1.0-py3-none-any.whl
uv run --no-sync python scripts/check_wheel.py --wheel dist/release-check/brics-0.1.0-py3-none-any.whl --device cpu
uv run --no-sync python scripts/check_wheel.py --wheel dist/release-check/brics-0.1.0-py3-none-any.whl --device cuda:0
```

Look for the wheel, source archive and README checks to pass. Without
`BRICS_DIST_DIR`, pytest reports `Built-distribution check only` and skips them.
For example, if the source archive omits `src/brics/_probe_progress.py`, the
inventory failure lists the missing path even if the wheel installs. Rebuild
after changing the source. Matching runtime files alone cannot establish the
contents of generated metadata or byte-identical rebuilds.

Adjust the wheel filename when the version changes. The wheel checker installs into a
fresh temporary environment, copies tests outside the checkout and verifies import
locations and the installed CLI. The base check requires the engines to be absent.
Enabled CPU/GPU checks must fail on missing dependencies or devices. Native checks
use locked dependencies; installing an extra without lock constraints can resolve
different transitive versions.

Inside the pinned Isaac image, `--inherit-engine` installs only BRICS and inherits
the image's engine packages. It must not re-resolve or upgrade those packages. The
installed tests verify their versions. The development image separately checks the
engine-free CLI and rebuilds when contributor dependencies change.

CI runs Ruff, application type checks, host tests, strict documentation builds,
archive checks, base and CPU wheel installations, and the development container.
GPU and pinned Isaac-container checks remain explicit workstation workflows.
Independent installed type checks and source-archive rebuild comparisons are
also separate verification steps. Record the selected build backend version.
For a byte comparison use the same version on both builds and check runtime
files and metadata independently.
`BRICS_DIST_DIR` and `BRICS_EXPECT_INSTALLED` enable different checks; ordinary host
runs skip them with reasons. The wheel launcher clears the archive-check flag so
its isolated tests cannot accidentally inspect a build directory in the checkout.

Passing these checks establishes tested artifacts, not publication. There is no
package-index publishing workflow or public release established by this audit.
Index naming, access and release approval remain separate from local packaging.

## Verification record

### PR 6 receiving contact, 11 December 2026

The [contact verification record](examples/suspension-contact.md#verification-record-and-retained-failures)
records source and isolated wheel checks on each device, pinned-image engine
inheritance, installed public contact/checkpoint typing, final metadata and
source-archive reconstruction. The runtime remains code-only; the new procedural
fixture needs no packaged asset. Local plans, experiments, checkpoint dumps and
generated JSONL evidence remain outside both artifacts. Historical PR 0–5 results
below and in their guides retain their original scope.

### PR 3 checkpoints, 11 December 2026

The [suspension checkpoint record](examples/suspension-checkpoints.md#pr-3-verification-record)
extends the audit below with native and pinned-container replay/restore checks,
fresh base/CPU/GPU wheel installations, installed checkpoint typing and rebuilt
artifacts. The optional NumPy import used for native state transfer follows the
same engine-free mypy boundary as Newton, Warp and MuJoCo. Runtime dependencies,
engine pins, artifact contents and supported platforms are unchanged.

### Repository audit, 10 December 2026

The audit found and corrected a trajectory-comparison failure: a NaN in a later
sample could be ignored by `max()` and produce a false identical result. Comparisons
now reject non-finite physical states. Free-fall and probe entry points reject wrong
configuration types before loading engines or creating output directories.

Physical scalar inputs are converted to ordinary floats consistently for engines,
timestamps and JSON records. Booleans are rejected, including in the free-fall inputs
and probe tolerance where they previously passed validation. This is a deliberate
input-contract tightening; supported numeric scenarios and physical tolerances are
unchanged. Inputs follow `numbers.Real`; types that merely implement a float
conversion, such as `decimal.Decimal`, are no longer accepted by free fall.
Tests first demonstrated the comparison, input, metadata and archive
failures, then passed after the fixes.

The audit also clarified the distinction between observed free-fall reconstruction
and complete engine checkpoints. At that handoff, suspension checkpoint completeness
remained PR 3 work; the audit itself completed no later roadmap requirement.

Verified on Linux x86-64, native Python 3.12.15 and pinned-container Python 3.12.3,
using the same NVIDIA RTX 5070 Ti and driver 595.99.02 as the suspension record.
Both retain Newton 1.6.1, Warp 1.17.0 and MuJoCo/MuJoCo Warp 3.12.0. Native NumPy
is 2.5.5; the pinned image retains 2.5.1. Tools: uv 0.13.4, pytest 9.1.1, Ruff
0.17.1, mypy 1.19.0 and MkDocs 1.6.1. The new development tools do not alter
the engine pins. The Isaac digest remains
`sha256:d47169952b55effb46dba8f79761d381532b521561ecba38a3019adc7648884b`.

| Check | Result |
| --- | --- |
| Host suite, including historical experiments | 236 passed; 152 explicit device, installed-package and archive-check skips |
| Real CPU/GPU input conversion, free-fall and determinism selection | 52 passed |
| Base wheel in a fresh environment | 217 passed; 137 device/archive skips; engines absent |
| Native CPU and GPU wheels, separately | Each 284 passed; 70 other-device/archive skips |
| Pinned-container source, both devices enabled | 378 passed; 10 installed-package/archive skips |
| Pinned-container CPU and GPU wheels, separately | Each 284 passed; 70 other-device/archive skips; image engines inherited |
| Actual source archive and wheel contents | 3 passed, including the final README update |
| Application typing | Pass with engines installed and in an isolated engine-free environment; 9 modules |
| Separate installed-wheel typing consumer | Invalid string mass correctly rejected with `arg-type` |
| Ruff lint and format, Compose configuration, development-image build/help | Pass |
| Strict documentation build and desktop/mobile inspection | Pass; changed sections and navigation inspected, no browser errors |
| Twine 6.2.0 strict metadata/README checks | Both artifacts pass |
| Independent wheel rebuild from the source archive | Runtime source, type marker, licence and project metadata match |

Commands used from the checkout (logs retained locally under
`outputs/repository-audit/`; generated files are not committed):

```bash
.venv/bin/python -m pytest -q
.venv/bin/ruff check .
.venv/bin/ruff format --check .
.venv/bin/mypy
uv run --isolated --no-project --with mypy==1.19.0 mypy --config-file pyproject.toml
BRICS_RUN_CPU_TESTS=1 BRICS_RUN_GPU_TESTS=1 .venv/bin/python -m pytest tests/test_numeric_inputs.py tests/test_free_fall_trajectory.py tests/test_determinism_probe.py -q
uv build --out-dir dist/repository-audit
BRICS_DIST_DIR=dist/repository-audit .venv/bin/python -m pytest tests/test_distribution.py -q
BRICS_DIST_DIR=dist/repository-audit uv run --no-sync python scripts/check_wheel.py --wheel dist/repository-audit/brics-0.1.0-py3-none-any.whl
uv run --no-sync python scripts/check_wheel.py --wheel dist/repository-audit/brics-0.1.0-py3-none-any.whl --device cpu
uv run --no-sync python scripts/check_wheel.py --wheel dist/repository-audit/brics-0.1.0-py3-none-any.whl --device cuda:0
docker compose run --rm -T --no-deps brics-isaac-lab env BRICS_RUN_CPU_TESTS=1 python -m pytest -q
docker compose run --rm -T --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/repository-audit/brics-0.1.0-py3-none-any.whl --device cpu --inherit-engine
docker compose run --rm -T --entrypoint python brics-isaac-lab scripts/check_wheel.py --wheel dist/repository-audit/brics-0.1.0-py3-none-any.whl --device cuda:0 --inherit-engine
docker compose --profile isaac config --quiet
docker compose run --build --rm -T brics-dev
uvx --from twine==6.2.0 twine check --strict dist/repository-audit/brics-0.1.0*
uv build dist/repository-audit/brics-0.1.0.tar.gz --wheel --out-dir dist/repository-audit/from-source
uv run --locked --extra newton --group docs mkdocs build --strict
.venv/bin/mkdocs serve --dev-addr 127.0.0.1:8768
```

The source-archive rebuild selected uv build backend 0.13.14 within the declared
range; the direct build used uv 0.13.4. Only the `WHEEL` generator field and its
`RECORD` digest differ. This verifies a self-contained build, not byte-identical
artifacts across build-tool versions. After a final README heading correction,
`uv build --out-dir dist/repository-audit/final` and the archive tests were repeated.
All installed `brics/` files are byte-identical to the device-tested wheel; only
the README metadata and its digest changed. Wheel SHA-256 values:

```text
device-tested: b2f6a4bcb05979ba0986d1a9dfa3f9d4e66fefe4f6b1e1e3fceb85830b7ec5f7
final README:  44d2ec4001ea3774cf094ac7172af66e502b4e2a2fb69256a34a246ebc6dcec3
```

No physical acceptance tolerance was relaxed. Enabled device checks did not skip
missing dependencies or hardware. Whole-trajectory memory use, per-step host
transfers and unverified platforms remain explicit limitations. The audit did not
establish suspension checkpoints; the bounded PR 3 result is recorded above.
These are local results. The updated GitHub Actions workflow has not run remotely:
the work has not been pushed or published.

### PR 7 bounded S0 interface and artifacts

The [safety guide](examples/suspension-safety.md) adds installed typed declarations,
geometry/proxy configuration, margins, native landing records, events, exposure,
assessments and opaque in-memory checkpoints. `brics safety --reference ...` and
`brics determinism --scene safety` use the same optional engine and device rules.
Ordinary imports, validation and CLI help remain engine-free. The independent
installed consumer follows public types normally and checks both accepted use and
intentional type errors; configured application mypy alone is insufficient.

The wheel contains runtime code, inline types, licence and metadata; the source
archive contains only its build inputs, including README. Tests, detailed docs,
`.local/`, generated evidence, native dumps and exploratory scripts remain outside
both artifacts. S0 does
not add physical assets, persistent snapshots, a safety controller or a benchmark
framework. Fresh wheel checks copy tests outside the checkout. Pinned-image wheel
checks inherit the image's engine packages and install only BRICS with `--no-deps`;
they must not re-resolve or upgrade the pinned engine. The PR 7 verification ledger
is separate from the historical PR 6 platform record above.
