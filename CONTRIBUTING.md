# Contributing to BRICS

Follow the [Getting started instructions](README.md#getting-started) to set up
your environment. Keep contributions focused and discuss substantial changes
in an issue before implementation.

## Branches and pull requests

Create short-lived branches from an up-to-date `main`. Use lowercase names
with hyphen-separated words:

| Prefix | Purpose | Example |
|---|---|---|
| `feat/` | New functionality | `feat/free-fall-example` |
| `fix/` | Bug fixes | `fix/incorrect-gravity-direction` |
| `docs/` | Documentation changes | `docs/simulation-setup` |
| `chore/` | Tooling and maintenance | `chore/editor-setup` |
| `refactor/` | Restructuring without changing behaviour | `refactor/result-recording` |
| `experiment/` | Time-limited feasibility investigations | `experiment/rigid-body-backend` |

Keep each pull request focused on one purpose. Explain the change, why it is
needed and how it was verified. Include relevant documentation updates and
link associated issues or architecture decision records.

All required checks must pass before merging.

Squash-merge completed pull requests and delete their branches.
Commit messages should describe the change clearly; Conventional Commits
are not required.

## Coding standards

Keep conventions close to the code they describe. Use the rules below and document
shared quantities beside their API or data type. A register of every variable would
duplicate the code. Add a small glossary or schema when several components share
domain terms, observation fields or metrics that need a common definition.

### Names and physical quantities

Follow [PEP 8 naming conventions](https://peps.python.org/pep-0008/#naming-conventions).

| Kind | Convention | Example |
| --- | --- | --- |
| Modules, functions, parameters and variables | `snake_case` | `free_fall`, `simulate_free_fall` |
| Classes | `CapWords` | `FreeFallSample` |
| Constants | `UPPER_SNAKE_CASE` | `DEFAULT_TIME_STEP_S` |
| Internal helpers | Leading underscore | `_build_model` |
| Booleans | A clear condition or choice | `has_contact`, `is_valid`, `should_record` |

Prefer descriptive names and consistent domain terms. Use plural names for collections,
such as `samples`, and distinguish counts from indices, such as `steps` and
`step_index`. Keep external library names unchanged at their API boundary.

Use SI units internally and radians for angles. Include unit suffixes in public
parameters, result fields and numeric configuration fields that represent physical
quantities. Use the same names in exported records where practical.

| Quantity | Examples |
| --- | --- |
| Time | `time_s`, `time_step_s` |
| Length or position | `height_m`, `position_world_m` |
| Linear motion | `velocity_z_m_s`, `gravity_z_m_s2` |
| Rotation | `angle_rad`, `angular_velocity_rad_s` |
| Mass, force and torque | `mass_kg`, `force_world_n`, `torque_body_n_m` |
| Counts or dimensionless values | `steps`, `step_index`, `friction_coefficient` |

These are identifier suffixes: `_m_s` means metres per second, `_m_s2` means metres
per second squared, and `_n_m` means newton metres. Counts and dimensionless values
need no unit suffix; document whether a value is a fraction, percentage or ratio.

Place an optional axis and frame before the unit: `velocity_z_world_m_s` is the
world-Z component. A shared frame can instead be stated once in the containing
type's docstring, as for `FreeFallSample`. Document sign conventions, origins and
the point a velocity or torque refers to. For arrays, also document shape, component
order and any required dtype or device. Follow the
[coordinate contract](docs/architecture.md#coordinates-and-assets) for poses.

Short local names are acceptable in a small calculation when the quantities and
units are already clear. The existing test's `expected_height` is such a case.
Convert external units explicitly at input/output boundaries and test conversions.
Names and `float` annotations do not enforce units or physical validity.

### Types, interfaces and failures

Annotate function parameters, returns and data fields, including tests and fixtures.
Use `-> None` for functions that return no value. Let inference handle obvious local
variables. Keep type suppressions narrow and explain intentional exceptions, such
as passing an invalid type in a validation test.

Keep simulator objects inside the implementation and return documented application
data. Group modules by purpose and extract shared helpers when working uses establish
what should be shared. Load optional simulator dependencies at the runtime boundary
so ordinary package imports and host checks remain usable.

Validate inputs at public boundaries. Report invalid values and numerical failures
with useful exceptions; preserve unexpected backend failures. Use runtime checks for
these contracts and assertions for test expectations. State whether returned data is
copied or shared, and whether callers may modify it.

### Docstrings and comments

Give modules and public classes, functions and methods concise docstrings following
[PEP 257](https://peps.python.org/pep-0257/). Start with a summary, then explain the
contract where needed: units and frames, initial state, output meaning, side effects
and expected errors. A caller should be able to understand the public contract
without reading the implementation.

Use an `Args:` section by default for public functions and methods with parameters.
Document each parameter except `self` and `cls`: explain its meaning and relevant
units, coordinate frames, sign conventions, constraints and special values such as
`None`. Explain the behaviour of defaults when it is not obvious. Avoid repeating
types and default values already clear from the signature.

Functions without parameters need no `Args:` section. A short docstring may replace
the section when it fully explains a simple function's inputs. Dataclasses may use
`Attributes:` to document their fields, including any construction constraints,
instead of repeating the same descriptions under `Args:`. State shared units and
frame conventions once in the containing docstring where practical.

Add `Returns:` when the result's meaning, ownership or mutability needs explanation.
Add `Raises:` for errors callers are expected to handle, describing the conditions
that cause them. These sections should clarify the contract rather than repeat the
return annotation or catalogue every incidental internal exception.

Private helpers can use shorter docstrings when their behaviour is straightforward.
Keep detailed derivations and usage guides in the documentation and link them where
useful.

Test functions need descriptive behaviour names, such as
`test_free_fall_with_zero_steps_returns_initial_state`. A separate docstring is
optional. Add comments or a docstring for non-obvious assumptions, reference equations,
regressions and tolerance choices. Avoid repeating the test name or narrating each
statement. Parametrise variations of the same behaviour with meaningful case IDs;
use fixtures for reusable setup or cleanup when that improves clarity.

### Formatting and automated checks

Use Ruff for Python formatting, with its current 88-character target, and write
comments and documentation in UK English. CI runs `ruff format --check`, `ruff check`
and host pytest. Ruff checks its enabled lint rules; it does not verify physical units
or replace a static type checker. See the
[Ruff rule-selection guide](https://docs.astral.sh/ruff/linter/#rule-selection).

Run `uv run --no-sync mypy` to check application modules under `src/brics`; CI runs
the same command. It requires annotated functions and checks their use within BRICS.
Optional engine imports may remain untyped, and imported implementations are not
recursively checked. This does not verify native solver interfaces, units or physics;
the integration references remain required. VS Code also enables basic type analysis.

## Testing and development

Use test-driven development for well-defined application behaviour:

1. Define the expected behaviour and relevant edge cases.
2. Write a small test and confirm that it fails for the expected reason.
3. Implement the simplest maintainable solution that passes.
4. Refactor while keeping the tests passing.

Test observable behaviour rather than private implementation details.
For bug fixes, add a regression test that demonstrates the defect where
practical.

Short exploratory scripts are acceptable when investigating unfamiliar
simulator APIs or uncertain physical behaviour. Before incorporating the
result into supported functionality, define its contract and add appropriate
automated checks.

Keep unit tests for simulator-independent logic free of simulator and GPU
requirements. Separate simulator integration tests and document their
environment requirements. Tests of simulated physics should exercise the
actual physics engine.

Use `pytest` in the activated project environment, or `uv run --no-sync pytest`.
From the repository root, automatic discovery includes the source experiments
and skips the top-level `outputs/` directory where runs write generated files.
The default host run skips GPU tests with a reason in the summary. Use the
[GPU workflow](README.md#run-physics-checks-on-an-nvidia-gpu) to execute them.
Keep simulator imports inside integration test functions or fixtures so collection
works on the host. CPU tests opt in through `BRICS_RUN_CPU_TESTS=1`; GPU tests use
`BRICS_RUN_GPU_TESTS=1`, also set by the Isaac Compose service. Once enabled,
dependency and device errors must fail the test run.

For packaging changes, run `uv run --no-sync python scripts/check_wheel.py` and
the same command with `--device cpu`. They install a wheel into fresh environments,
copy the tests outside the checkout and verify imports, the console script and
dependency isolation. Use `--device cuda:0` on a configured GPU host and
`./scripts/test-gpu-wheel` for the pinned container. The README owns installation
commands and the example guide records which environments have actually passed.
Also run `uv build` followed by
`BRICS_DIST_DIR=dist uv run --no-sync pytest tests/test_distribution.py` to check
the actual wheel and source archive. Use a clean build directory with one version
of each artifact. The [distribution guide](docs/distribution.md) defines their
contents, supported environments and release boundaries.

For numerical and physics checks, document the reference result, physical
assumptions, units and tolerance. Use analytic solutions, conservation laws
or independently established reference cases where appropriate.
Do not treat visually plausible output as sufficient validation.

Run relevant checks locally before opening a pull request. Submit tests
and implementation together with passing checks.

Use proportionate checks for tooling and documentation changes.
Do not add placeholder tests just to make an empty test suite pass.

Wrap Markdown prose at 88 characters where practical. Keep links, tables and commands
readable, and preserve upstream licence texts verbatim.

## Dependencies and development environment

Use uv to manage dependencies. Commit `pyproject.toml` and `uv.lock`
together when dependencies change, and do not edit the lockfile manually.

The reference development environment uses Python 3.12. Keep
`.python-version`, Docker configuration and CI consistent with the
interpreter versions the project tests.

The `dev` group contains development tools and `docs` contains documentation tools.
The optional `newton` extra supplies the simulation engine. Extras are published
package metadata; contributor groups are not. Runtime device selection is separate.
Use the [GPU test launcher](README.md#run-physics-checks-on-an-nvidia-gpu)
for the current GPU simulator tests. Mark tests that require a GPU with
`pytest.mark.gpu` so the launcher can select them. CPU reference cases use
`pytest.mark.cpu`. The `simulation_device` fixture marks each device case separately;
simulator-independent host tests alone do not verify either physics configuration.

Keep the [setup instructions](README.md#getting-started) up to date when
changing these groups or the development workflow.

For Docker changes, check the Compose configuration, build the image and
run its installed CLI help check:

```bash
docker compose --profile isaac config --quiet
docker compose build brics-dev
docker compose run --rm -T brics-dev
```

The configuration check explicitly includes the optional Isaac service without
starting it. A successful build alone does not verify the image's runtime command.
Keep both build and runtime checks in CI.

Base-image updates should be deliberate. For recorded research baselines,
pin the tested image digest and record relevant environment versions.

Keep generated outputs, virtual environments, caches and local environment
files out of version control. Store generated experiment results under
`outputs/`.

Shared editor settings may be committed in `.vscode/`; keep machine-specific
paths and personal preferences out of those shared files.

## Architecture decision records

Record significant technical decisions in `docs/adr/`, using the
[ADR template](docs/adr/template.md). Routine implementation details
do not need an ADR.

Use the [ADR register](docs/adr/README.md) to find related proposals before
adding a new one. Significant changes to physics ownership, required runtimes,
backend portability promises or research language belong in an ADR. Keep
branch names, formatting conventions and ordinary tooling instructions here.

Name records `NNN-short-title.md`, using the next unused number from `001`.
Keep them concise: name the specific choice, explain why, and link detailed design
and evidence. Follow the [ADR lifecycle](docs/adr/README.md#lifecycle) for agreement,
status changes and historical records. Link relevant ADRs from implementation PRs.

Update the [architecture guide](docs/architecture.md) when an agreed design changes.
Acceptance records a decision; update capability claims only when the corresponding
implementation and checks exist.

## Documentation

The README explains project status and setup. Detailed research scope,
architecture and limitations belong in `docs/`. ADRs explain why significant
directions were chosen; avoid copying entire design guides into each record.

For a new physical model or supported scenario, document:

- Model assumptions, operating range, missing mechanisms and parameter sources.
- Units, frames, command semantics, observation access and simulation timing.
- Reference cases, tolerance rationale and relevant numerical sensitivity.
- Metrics, success/failure definitions and any uncalibrated quantities.
- Asset provenance, modifications and redistribution conditions.

Label future work as planned. Document a deliberate approximation explicitly;
do not imply that a capability exists because an upstream engine supports it.

Install the `docs` group as described in the README, then run:

```bash
uv run --locked --group docs mkdocs build --strict
```

Preview substantive edits with `uv run --locked --group docs mkdocs serve`.
Check links, tables and diagrams. Keep generated `site/` output untracked.
The site displays committed SVG diagrams; their editable Graphviz source is
stored beside them. Diagram editing instructions are in the architecture guide.

## Research comparisons

Follow the [validation and evaluation policy](docs/validation.md). Keep a clear
separation between policy observations, privileged training targets and evaluator
truth. Compare methods under declared observation and action authority, with
explicit train/validation/test splits and scenario provenance.

Record numerical failures and unsuccessful episodes. Do not present simulated
improvements as demonstrated real-world safety. Distinguish reproduction of
SwingRL from extensions to its task, model or available actions.

## Contribution rights and external material

You must have the right to submit your work. Original contributions are submitted
under Apache-2.0. For third-party material, identify its source, applicable licence,
required notices and any modifications, and ensure that its terms permit the
intended use and redistribution.

Keep original source assets distinguishable from derived simulation assets,
and document relevant unit and coordinate-system conversions.
