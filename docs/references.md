# References and evidence

External documentation supports specific API or product facts. The architecture
and platform roadmap describe BRICS decisions and plans, not recommendations endorsed
by the projects linked below. The original reference list dates from
**5 November 2026**.
The Newton and container references below were checked on **5 December 2026**.
Moving documentation URLs may change. Record exact installed versions in each
experiment, and consult the matching documentation when implementing a feature.

## SwingRL

Guangming Wang and colleagues, **SwingRL: Adaptive Observation Reinforcement
Learning with World-Model Prediction for Cable-Suspended Hoisting Control**,
labelled arXiv:2609.33053v1, 27 September 2026.

The paper informs the first reference use case and its physical
rig requirements. Section IV describes the simulation and real-rig evaluation.
Its learning method is a possible consumer of the simulator, rather than an
architectural requirement of BRICS.

The paper is not a complete executable specification. Obtain and record the
group's model, implementation revision and experiment settings. Resolve missing
or inconsistent geometry, contact and timing details before claiming a faithful
reproduction of a reference setup. Do not redistribute the manuscript or assets without
establishing the applicable permissions.

## Platform selection

The [decision brief](adr/platform-decision-brief.md) links the Isaac Lab, Newton and
Isaac Sim sources alongside the alternatives reviewed.

## Newton and the container workflow

- [Newton 1.6.1 state reference](https://newton-physics.github.io/newton/1.6.1/api/_generated/newton.State.html)
  describes rigid-body transforms, velocity ordering and state buffers.
- [Isaac Lab installation](https://docs.nvidia.com/isaaclab/3.0/isaac-lab/installation)
  describes the native and container environments and the kit-less image.
- [Docker Compose profiles](https://docs.docker.com/compose/how-tos/profiles/)
  explains why explicitly targeting the Isaac service activates its profile.

The [free-fall reference](examples/free-fall.md) records the versions and numerical
checks used by BRICS. The current example calls Newton directly.

## MuJoCo

These references support the historical proposal and later backend comparisons.

- [Modeling](https://mujoco.readthedocs.io/en/stable/modeling.html): native MJCF,
  model structure and supported import formats. Support for URDF does not make
  it a complete description of every BRICS suspension/contact model.
- [Python bindings](https://mujoco.readthedocs.io/en/stable/python.html): native
  bindings, mutable state arrays and simulation calls.
- [Computation](https://mujoco.readthedocs.io/en/stable/computation/index.html):
  model semantics, numerical integration and the computation pipeline.

## Rendering and robotics integration

- [Epic: Scripting the Unreal Editor Using Python](https://dev.epicgames.com/documentation/en-us/unreal-engine/scripting-the-unreal-editor-using-python):
  editor Python is distinct from runtime integration.
- [ROS 2 clock and time design](https://design.ros2.org/articles/clock_and_time.html):
  simulated time, `/clock` and handling changes in the time source. BRICS must
  separately define experiment scheduling and command-completion semantics.

## Lessons from CARLA

[CARLA: Synchrony and time-step](https://carla.readthedocs.io/en/latest/adv_synchrony_timestep/)
is useful precedent for explicit simulation time, fixed stepping and coordinated
sensor collection. BRICS should learn those design principles without adopting
CARLA's road-specific abstractions or assuming its physics integrations meet
suspended-load requirements or others. This is an architectural analogy, not an engine
comparison or a plan to fork CARLA.

## Safety evaluation ecosystems

Checked by targeted search on 10 December 2026, at abstract depth; verify
before implementation. These support the
[planned ecosystem interfaces](safety.md#planned-research-ecosystem-interfaces). None of
the surveyed suites covers construction hazards.

- [Safety Gym](https://cdn.openai.com/safexp-short.pdf) (Ray et al., 2019):
  origin of the constrained-RL evaluation triple — task performance, constraint
  satisfaction and safety regret during training.
- [Safety-Gymnasium](https://arxiv.org/abs/2310.12567): the current standard
  SafeRL benchmark and its per-step cost API convention.
- [OmniSafe](https://arxiv.org/abs/2305.09304): constrained-RL algorithm
  infrastructure and tuned baselines over that convention.
- [safe-control-gym](https://github.com/utiasDSL/safe-control-gym): constraint
  and disturbance specifications for safe learning-based control.
- [HASARD](https://arxiv.org/abs/2503.08241): vision-based safe-RL benchmark
  with staged difficulty.
- [OopsieVerse](https://arxiv.org/abs/2606.31993): damage-aware outcome
  labelling for manipulation safety.
- [Hazardous human worker behaviour in simulation](https://arxiv.org/abs/2111.14433)
  and [simulation-based early safety validation](https://arxiv.org/abs/2011.10294):
  methodology for probing robot safety with deliberately unsafe human
  behaviour; relevant only if the candidate human-proxy hazard is adopted.
- [NIST SSM testbed](https://tsapps.nist.gov/publication/get_pdf.cfm?pub_id=910293):
  measurement protocol for speed-and-separation monitoring experiments; same
  conditional relevance.
- Suspended-load control baselines:
  [sampling-based MPC for shipboard crane sway suppression](https://arxiv.org/abs/2603.16407)
  and [residual RL for large-crane container lifting](https://arxiv.org/abs/2602.05895).
- [rerun](https://rerun.io): time-aligned multimodal logging and replay,
  candidate substrate for the [interpretability bridge](interpretability.md).

## Safety thresholds and standards

The [safety framework](safety.md) records the source of every configured
threshold. For the core catalogue the primary sources are the rig's own rated
limits and declared assumptions. If candidate hazards are adopted later,
external sources become relevant: crane operation rules near power lines (for
example, the minimum clearance distances tabulated in OSHA 29 CFR 1926
Subpart CC for cranes and derricks in construction) and separation principles
from collaborative-robotics guidance (for example, speed and separation
monitoring in ISO/TS 15066). Consult
and record the exact edition when configuring a scenario. Encoding a value from
such a source supports reproducibility of the scenario; it is not a compliance
claim and BRICS redistributes no standard text.

## Development tooling

- [uv dependency management](https://docs.astral.sh/uv/concepts/projects/dependencies/):
  contributor groups and installable optional dependencies serve different
  purposes.
- [MkDocs documentation layout](https://www.mkdocs.org/user-guide/writing-your-docs/):
  navigation, relative Markdown links and static assets.

For published results, cite the exact papers, software releases and asset
revisions used. This page does not replace experiment provenance.
