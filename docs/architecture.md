# Architecture

> **Status:** accepted platform, physics ownership and Python decisions; proposed
> component interfaces and integrations. The [ADR register](adr/README.md) records
> the decisions. The [implemented scenes](#component-boundaries) cover free fall
> through bounded placement measurement. The general task runner and sensors
> remain planned.

## Design objective

BRICS should support reusable construction robotics simulation, beginning with
suspended-load manipulation. The platform supplies physical models, scenario execution,
observations and measurements for different controllers and learning systems.

The design should let a researcher change a payload, suspension configuration,
controller or evaluation method without rewriting the experiment. Backend
independence is useful where it protects those experiments. It does not mean that
every physical model can run unchanged in every simulator, or that equivalent
parameter names produce equivalent dynamics.

Python is the application language, as confirmed in
[ADR 004](adr/004-python-application-layer.md). The six [reference commands](commands.md) call
Newton directly, either natively or inside the pinned kit-less Isaac Lab
image. Each scene owns its stepping loop. The [platform decision](adr/005-isaac-lab-and-newton.md)
also calls for a future Isaac Lab task layer.

## Dependencies and execution devices

The base package supports ordinary imports, configuration checks and
[offline inspection](examples/suspension-safety.md#inspect-one-completed-recording-offline)
of completed `brics safety` runs. Simulation needs the optional `newton`
extra or the engine packages in the pinned image.
Development and documentation tools remain in their respective dependency groups.
The extra is declared and has a clean native installation check. Installed-wheel
tests separately check the base package and actual CPU and GPU physics execution.

An extra selects Python dependencies. Choose the execution device separately at
runtime, and verify support for each scenario, solver and device combination.
CPU simulation still needs its engine dependencies. A requested device that is
unavailable must produce a useful failure rather than silently change the
experiment. Renderer requirements are also separate from physics device selection.

The current free-fall API accepts a `device` argument and defaults to `cuda:0`.
The [recorded checks](examples/free-fall.md#verification-record) cover the GPU
source baseline and the native CPU and GPU wheel checks, including the exact
determinism probe on both devices. The
[pendulum guide](examples/pendulum.md#verification-record) separately records
MuJoCo C CPU and MuJoCo Warp GPU checks for its taut and bounded transition
families. Geometry labels use endpoint time; native loading labels retain their
separate force evaluation time. Keep engine imports at the runtime boundary so the
base package remains usable; device selection never silently falls back.

## Component boundaries

The current implementation has a small set of working boundaries:

| Module | Current responsibility |
| --- | --- |
| `examples.free_fall`, `examples.pendulum`, `examples.actuation`, `examples.wind`, `examples.contact` | Validated configuration, model construction, scene-owned stepping, backend provenance and plain samples |
| `examples.safety` | Observation and checkpoint integration with the existing contact scene |
| `safety`, `_placement_geometry`, `_placement_safety` | Plain declarations and records, geometry queries and measurement on copied data |
| `cli` | Argument parsing, configuration construction and process exit behaviour |
| `recording` | New output directories, trajectory files and explicit run outcomes |
| `safety_record` | Check and summarise one completed `brics safety` recording |
| `determinism`, `pendulum_probe`, `actuation_probe`, `wind_probe`, `contact_probe`, `safety_probe` | Scene-specific replay and continuation comparisons and plain reports |
| `restoration` | Compare copied contact and safety observations at matching steps and immediately before restore |
| `_comparison` | Finite scalar subtraction shared by the scene probes |
| `_trajectory` | Checks sample types and absolute step order for actuation, wind, contact and safety, and compares nested placement observations |
| `_validation` | Internal real-scalar conversion shared by the supported configurations |

Engine imports remain inside simulation calls. Samples contain copied scalar values
and tuples, with units and timing documented at the public types. The package carries
inline type information; [distribution checks](distribution.md) verify installed
imports, metadata and artifact contents.

These are diagnostic reference implementations: each call constructs a fresh model,
each physics step copies observations to the host, and recording retains a complete
trajectory in memory. There is no batched execution or throughput benchmark yet.
The first batched workload will need profiling and a device-transfer and recording
strategy that preserves the current timing and failure contracts.

![Planned component boundaries: the episode runner coordinates one physics backend,
observations, rendering and evaluation.](assets/architecture-components.svg)

[Open full-size diagram](assets/architecture-components.svg).

| Component | Owns | Must not own |
| --- | --- | --- |
| Scenario definition | Initial conditions, asset references, randomisation ranges, named entities and task requirements | Solver stepping or policy decisions |
| Episode runner | Reset, command scheduling, advancement requests, termination and simulation-time coordination | Backend-specific contact equations |
| Physics adapter | Native model construction/loading, dynamics execution and extraction of supported physical quantities | Experiment-level success criteria |
| Observation pipeline | Sampling, coordinate conversion, noise, delay, dropout and delivery | Undeclared access to future or privileged state |
| External policy/controller | Decisions based on its declared observations and action interface | Direct mutation or stepping of the physics backend |
| Renderer adapter | Visual scene updates and declared camera/sensor outputs | Authoritative dynamics or contact response |
| Evaluator/recorder | Metrics, privileged reference data, event records and experiment metadata | Changing the policy's observations without an explicit experiment setting |

These are responsibilities, not a requirement to create seven packages or a
plugin framework immediately. A few well-separated functions are sufficient for
the first example. Extract an interface when two concrete uses demonstrate what
must be shared.

## Platform and application boundary

A perception model, policy or world model is a consumer of BRICS. The planned
camera workflow delivers images and calibration to an estimator, which supplies
task-relevant quantities to a controller. The controller submits commands through
the declared action interface. Record the timing and meaning of both observations
and estimates, including missing or invalid estimates.

BRICS owns the observation contracts, integration interfaces, labels and evaluation
facilities. Research-specific training, model architectures, optimisation and
study-specific evaluation remain outside the platform core. Reusable example
estimators and controllers may demonstrate the interfaces without becoming core
runtime dependencies. Ground truth is available for declared training targets,
evaluation and reference controllers; access by a perception-driven controller
must match its declared observations.

BRICS supplies the physical measurements and task outcomes that applications
can use. Research code should import a pinned release or recorded commit of
BRICS; BRICS must not import research code. Share capabilities upstream when
they acquire a reusable contract, tests, documentation and a maintenance owner.
Benchmark-specific configuration belongs with a versioned scenario or suite,
rather than being hard-coded into the simulation runner.

## Bounded backend independence

Separate three kinds of information:

1. **Experiment intent:** task, initial conditions, seeds, observation channels,
   action limits, termination conditions and evaluation definitions.
2. **Physical intent:** dimensions, mass, inertia, attachment locations, materials,
   collision surfaces, suspension topology and actuator capabilities.
3. **Backend realisation:** native model files, solver settings, contact laws,
   numerical regularisation and approximations used to represent the intent.

The first two should remain understandable without importing an engine's Python
objects. The third remains explicitly backend-specific. Each scene module
declares its own backend realisation for run records (the free-fall example's
`backend_description()`); recorders require that declaration as an input
rather than assuming any scene's defaults.

An eventual adapter should expose only capabilities needed by implemented
experiments: loading, resetting, applying named commands, advancing a specified
number of steps and reading supported state/events. Return plain data with
documented units and frames. Do not leak native object handles into policies or
evaluation code.

Named robot parts and attachment frames make scenarios readable, but the native
backend model must still define how a joint, tendon or cable behaves. URDF can
describe useful robot structure; it is not the complete representation of the
planned suspension, contact, sensing and experiment semantics. MuJoCo's own
[modeling documentation](https://mujoco.readthedocs.io/en/stable/modeling.html)
explains the differences between its MJCF representation and URDF support.

Backend interchangeability must be demonstrated with an explicit supported
subset and conformance checks. It does not imply interchangeable trained
policies, identical contact forces, or numerical equivalence across engines.

## Coordinates and assets

Propose SI units and a right-handed world frame with positive z upward for the
BRICS-facing data contract. Specify each robot, attachment and sensor frame;
do not assume its axes match the world frame. A field should identify its unit
and frame, and pose documentation must state transform direction and quaternion
ordering. For a first shared pose representation, use scalar-first `w, x, y, z`
and a local-to-world rotation; validate adapters against known transforms before
making that representation a public contract.

Mass properties need a centre of mass and an inertia tensor about a stated
point, expressed in a stated frame. A visual mesh is not evidence of material
density or mass. Do not infer authoritative physical properties from imported
BIM or point-cloud geometry without a documented estimation process.

Keep source assets, collision geometry and render geometry distinguishable.
Record their source, licence, revision or content hash, scale, origin,
transformations and intended use. Attach stable entity names to the physical
and visual representations so that a rendered object can be traced to its
physics state. Unit, handedness and camera-axis conversions belong in adapters,
with round-trip and known-pose checks.

Backend-native model files remain the initial executable description. Rich BIM,
point-cloud and generic robot import pipelines are deferred. A simple native
model with known dimensions is preferable to an imported model with unknown
collision, inertia or coordinate semantics.

## One owner of dynamics

[ADR 002](adr/002-single-physics-authority.md) establishes that **one backend owns
all mechanically interacting entities in a world for the entire episode**. For a
construction task, this includes the robot, suspension, payload, guides and receiving
structure. Static fixtures also belong to that backend's collision world.

A controller or wind model may calculate forces that the backend applies. This
does not create a second dynamics authority. Different physical representations
inside one engine are acceptable when that engine supports their coupling.

The following are unsupported:

- A cable in one engine pulling a payload whose contacts are solved by another.
- Switching the payload between engines when it touches a guide or lands.
- Enabling Unreal's rigid-body physics on the load or its interacting fixtures.
- Calling the backend's step function from rendering, policy or middleware code.

Independent worlds may use different backends in separate experiments. Coupling
engines within one mechanical system requires an explicit numerical coupling
method, state-transfer rules and validation of energy and momentum behaviour.
It is outside the initial project scope.

### Attachment and release events

A real latch, hook or twistlock can eventually be represented by a discrete
state change within the owning backend. Define engagement conditions, alignment,
command authority, timing and release rules. Record the event and any constraint
creation or removal so its effects can be tested and replayed.

An insertion pin touching a socket is not automatically a latch. Preserve the
physical contacts that can produce rim strikes, sliding, wedging and rebound;
do not make placement succeed by snapping the payload into a constraint. If a
backend cannot support a required attachment transition with defined semantics,
reject that scenario. Changing the constraint graph does not permit changing
physics engines midway through an episode.

## Time, commands and observations

The episode runner is the only component authorised to request physics
advancement. The backend advances with a fixed configured physics timestep and
reports completed simulation time. A slow renderer or host machine changes wall
time; it must not silently change simulated time or introduce sensor latency.

Physics, controller and sensor rates are distinct. Initially prefer control and
sensor periods that are integer multiples of the physics timestep, and document
the scheduling order.
Use a step index as well as simulation timestamps. Check returned backend time
against the expected timeline rather than allowing independent clocks to drift.

![Planned control interval: deliver observations, schedule a command, step physics,
record and capture; repeat until the next control tick.](assets/architecture-timing.svg)

[Open full-size diagram](assets/architecture-timing.svg).

The diagram is a proposed logical order, not a frozen API. At reset, capture the
initial observation and apply the configured delivery delay. Define how the
controller behaves before its first valid observation: for example, a declared
hold command or a separately recorded warm-up. Do not silently bypass delay at
startup. At a tick shared by several
activities, define capture, delivery and control ordering explicitly. A policy
must not consume an observation before its configured delivery time.

Every sensor sample needs at least an episode identity, channel identity,
simulation capture time and delivery time. If a sample becomes available between
control ticks, distinguish its availability from the time the policy consumes it.
Record frame/sequence identifiers
where needed. Delay and dropout are deliberate experiment settings. Record the
commands actually applied after clipping, rate limits and delay, as well as
requested commands when useful.

Renderer-generated observations must identify the physics state they depict. If
RGB images are required for the next action, the runner needs a completion
barrier or another explicit observation-delivery rule. A wall-clock screenshot
of whichever frame happens to be visible is not sufficient.

Contact evaluation uses physics-step data, not only controller-rate samples.
Record pre/post-event state and supported contact quantities with their precise
semantics. An endpoint pose and solver contact data returned by the same stepping
call need not describe the same instant. Each field must identify whether it
describes the interval just integrated, an internal evaluation time or the
endpoint state; do not relabel all fields with the endpoint timestamp. Backend
force estimates, impulses, contact identifiers and peak loads
are not automatically comparable; see [validation and limitations](validation.md).

### Engineering information for a task

A planned placement experiment could issue a work note, a dimensioned drawing
or an extract from a building information model (BIM) to a controller. Start
with a small, fixed set of documents. Identify the element, revision, source,
units, datum and coordinate frame. Specify which revision governs the task and
how to resolve a conflict. Design dimensions describe the intended assembly.
Observing the installed fixture requires a separately declared measurement.

Give the controller only the issued material and authorised tool results.
Record the content or an immutable reference and hash, the query and tool
version, the result or failure, and when it was requested, available and used.
Apply the same timing rules as for sensors. Keep pending replies and decision
state through restoration and clear them on reset. Keep simulator state,
unreleased revisions, future trajectories and scoring records outside that
interface. [Paired tests](validation.md#testing-access-to-task-information)
can verify the difference. This experiment needs no general BIM importer.

## Reset and reproducibility

A reset must clear more than body poses. It must reset relevant actuator and
solver state, command queues, sensor histories, delayed observations, controller
memory, model recurrent state and scheduled events. Start a new episode identity
so late messages from the previous episode can be rejected.

Record configuration, backend and package versions, model/asset identifiers,
random seeds, solver settings, timestep and relevant platform information. Define
repeatability using stated tolerances; a fixed seed alone is not a promise of
bitwise equality across hardware or backend versions.

Distinguish three uses of recorded data:

- **Visual replay:** rendering recorded states without rerunning dynamics.
- **Experiment rerun:** resetting and executing the recorded configuration and
  applied commands again.
- **Checkpoint continuation:** restoring enough hidden state to continue exactly.

The first does not establish the second, and neither establishes complete
checkpoint support. The suspension now has a bounded [solver-specific in-memory
checkpoint](examples/suspension-checkpoints.md), owned by its internal scene lifecycle.
Capture preserves native integration state, Newton inputs, clocks/counter and the
cached observation. Restore preserves the original family and episode budget.
Free fall retains its restricted height/vertical-speed reconstruction. The scenes
share validation, comparison and recording helpers. Each scene remains responsible
for its native state and backend provenance.

The separate [actuation scene](examples/suspension-actuation.md) owns a native
world-Z slide/velocity servo, bounded step-index command schedule and its extended
checkpoint. Its mutable direct controls, schedule cursor and cached command/effort
observations are captured alongside native integration state. It has one control
mode, no position-target integration, callback or controller framework. Its finite
support mass and Euler integration have separate force/momentum references.

The [wind scene](examples/suspension-wind.md) composes the original servo
configuration with a bounded baseline and one stateless integer-step gust. At
each physics step it selects the gust alongside the servo request and applies
the load after force clearing, before the solver step. Models, body mapping,
native force observations and checkpoint transfer remain scene-owned.
There is no general disturbance framework or second
step authority. Its plain sample contains the unchanged servo sample plus requested,
applied, Newton and native wind inputs and force-stage COM coordinates. The native
wrench is an applied input; interval momentum independently checks its dynamic effect.

Wind checkpoints bind the original force/command schedules and budget, capture
cached observations and non-zero native integration inputs, and reconstruct the
next gust value from the absolute boundary. Current/following force workspace is
cleared before next use; restored cached observations are not cleared or reapplied.
Persistent or portable checkpoints remain unverified. The separate
[receiving-tray family](examples/suspension-contact.md) extends same-environment
continuation to its bounded native contact contract.

### Receiving-tray contact ownership

`_ContactScene` extends the existing wind/servo scene at two narrow construction
hooks and at completed-boundary observation. It does not duplicate stepping or
introduce a controller/backend registry. Geometry, native collision selection,
force-row decoding, capacity checks and checkpoints remain scene-owned. Plain
`ContactConfig`, `ContactSample`, `ContactEvent` and `ContactCheckpoint` separate
application records from native handles. JSONL preserves variable contact counts
and unavailable-versus-empty semantics; endpoint CSV remains compatible with the
wind fields. The [contact guide](examples/suspension-contact.md) defines the fixed
law, separate contact envelope, timing, history and safety limitations.

<a id="bounded-s0-ownership-and-data-flow"></a>

### Placement safety measurements and data flow

`_SafetyScene` adds one completed-boundary evaluator call after inherited contact
extraction and physical validity checks. `_ActuationScene.advance` remains the sole
native stepping authority. The pure evaluator receives copied endpoint poses,
compiled box dimensions and cached native force-stage observations; it cannot write
forces, select inputs or call the solver. It never refreshes stale native geometry
with forward evaluation. There is no new scene language or episode-runner layer.

`SafetyConfig` holds immutable physical inputs and explicit hazard declarations;
`SafetySample` holds margins, phase, raw landing points, events, exposure and
per-hazard assessments. `SafetyCheckpoint` wraps the contact checkpoint
with that actual evaluator history. Compatibility includes thresholds, geometry,
provenance and metric/phase/exposure versions. Recorded task outcome, execution and
assessment completeness remain separate. Pure measurement geometry does not create
a second physics authority. The [measurement guide](examples/suspension-safety.md) specifies
causal permission, stages, conservative temporal coverage and exact continuation.

## Cameras and rendering

The planned camera reference scene uses one inspected construction asset,
component and receiving fixture. It supports photorealistic observations for
perception and placement experiments. Start with known poses and camera
projections, then evaluate image-derived estimates before closing the control loop.
See the [camera and perception checks](validation.md#camera-and-perception-reference-cases).

Rendering remains optional for state-based experiments. Camera-based tasks require
their declared image outputs even when running headlessly without a viewer window.
Keep a direct Python execution path. Evaluate kit-less Newton Warp cameras for
lightweight observations and OVRTX for photorealistic RTX images under its separate
terms. Verify the selected renderer, assets and runtime versions together.

Record camera calibration, axes, frame timestamps and the relation between collision
and visual geometry. Check observation age before closing a control loop around
images. The renderer displays the authoritative physics state; it never advances
an independent dynamics model for interacting objects.

## ROS 2 and other integrations

The core experiment should run through direct Python calls. The optional Isaac Sim
ROS 2 bridge can translate commands and observations, publish transforms and simulated
time, and expose reset/episode information. ROS callbacks enqueue requests; they never
advance physics themselves.

ROS 2's
[`/clock` and `use_sim_time`](https://design.ros2.org/articles/clock_and_time.html)
support a shared simulation-time reference. They do not establish a barrier
ensuring that every controller has finished a step. A synchronous experiment
needs an explicit scheduler or acknowledgement protocol, plus policies for stale,
late and missing commands. Middleware delivery timing must be distinguished from
intentional simulated delay.

Other integrations should use the same command and observation meanings rather
than making their message formats the core representation. There is no need to
implement multiple transports before one is required.

## Capability checks and failure policy

Reject a scenario before running when it requests an unsupported required
capability, has invalid physical parameters or undefined frames, assigns duplicate
physics ownership, or selects an unsupported actuator mode. An adapter must not
silently discard a suspension feature or replace a required sensor.

An approximation is acceptable only when explicitly selected, documented and
recorded with the run: for example, a segmented suspension representation or
simplified collision mesh. Warn when a selected approximation affects an
experiment's interpretation. Numerical divergence, non-finite state or missing
required output must produce an invalid-run outcome, not a successful episode.

## Implementation limits

The initial system does not promise a universal scene format, live backend
switching, mixed-engine dynamics, distributed execution, general checkpointing,
large-scale photorealistic training, full ROS integration or real-world safety.
Physical fidelity and sensor realism must be assessed for the specific
experiments in which they are used.

Implement the smallest vertical example first. Add architecture only when the
next experiment needs it, while preserving the ownership and data boundaries
above.

## Editing the diagrams

The diagrams are committed SVG files so they render in GitHub and standard
MkDocs without JavaScript plugins or external services. Their editable source
is [architecture-components.dot](assets/architecture-components.dot) and
[architecture-timing.dot](assets/architecture-timing.dot).

Only diagram authors need Graphviz. After editing a source, regenerate its SVG
from the repository root:

```bash
dot -Tsvg docs/assets/architecture-components.dot -o docs/assets/architecture-components.svg
dot -Tsvg docs/assets/architecture-timing.dot -o docs/assets/architecture-timing.svg
```

Inspect the images and commit source and SVG together. Building or reading the
site does not require Graphviz.
