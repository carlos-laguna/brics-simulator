"""Bounded frictionless receiving-tray contact with a freely rotating payload.

This scene extends the existing wind/servo lifecycle. Geometry is a collision proxy;
contact regularisation is assumed, not material calibration. See the contact guide.
"""

import hashlib
import json
from collections.abc import Iterable, Iterator
from contextlib import contextmanager
from dataclasses import asdict, dataclass, field, replace
from itertools import islice
from math import acos, isfinite, sin, sqrt
from typing import Any, Literal

from brics._probe_progress import _observing, _progress
from brics._validation import _real_float
from brics.examples.actuation import ActuationConfig, ActuationSample, VelocityCommand
from brics.examples.free_fall import SimulationError
from brics.examples.pendulum import _validate_steps
from brics.examples.wind import WindCheckpoint, WindConfig, WindSample, _WindScene
from brics.examples.wind import backend_description as _wind_description

_Vector = tuple[float, float, float]
_CONTACT_SOLREF = (0.02, 1.0)
_CONTACT_SOLIMP = (0.9, 0.95, 0.001, 0.5, 2.0)
_SURFACES = ("seat", "rim_x_neg", "rim_x_pos", "rim_y_neg", "rim_y_pos")
_CONTACT_CAPACITY = 64
_ROW_CAPACITY = 128
_CONTACT_SOLVER_TOLERANCE = 1e-12


@dataclass(frozen=True, slots=True)
class ContactConfig:
    """Original profiles and a fixed box/tray collision family, in world SI units.

    Attributes:
        wind: Original servo/wind inputs and total budget. Initial angle is within
            +/-0.01 rad even with zero wind. All original taut/travel guards remain.
        fixture_offset_x_m: Tray centre X relative to the slide, within +/-0.12 m.
        initial_floor_gap_m: Vertical distance below the initial vertical payload
            bottom, 0.011 through 0.03 m. Actual angled initial gaps are recorded.
            Initial touching/overlap are excluded from public execution.

    Payload half extents are (.05,.05,.05) m, centred on its COM. Explicit mass and
    inertia retain PR 5 values; this is a collision proxy, not a uniform cube. The
    static tray has a .18 m square floor, .14 m square interior, .02 m rim width,
    .01 m rim height and .02 m floor thickness. Only payload/tray pairs collide.
    Contact is frictionless, dim1, zero margin/gap, fixed soft regularisation.
    Rotation remains dynamic: |angle|<=.5 rad, |omega|<=5 rad/s, penetration<=2 mm,
    aggregate normal load<=100 N. Unloading/slack/re-tension remain excluded.
    Validation has no engine or output side effects.
    """

    wind: WindConfig = field(default_factory=WindConfig)
    fixture_offset_x_m: float = 0.0
    initial_floor_gap_m: float = 0.02

    def __post_init__(self) -> None:
        if not isinstance(self.wind, WindConfig):
            raise TypeError("wind must be a WindConfig")
        if abs(self.wind.actuation.initial_angle_rad) > 0.01:
            raise ValueError("Contact initial angle must be within +/-0.01 rad")
        for name, low, high in (
            ("fixture_offset_x_m", -0.12, 0.12),
            ("initial_floor_gap_m", 0.011, 0.03),
        ):
            value = _real_float(getattr(self, name), name)
            if not isfinite(value) or not low <= value <= high:
                raise ValueError(f"{name} must be finite and in [{low}, {high}]")
            object.__setattr__(self, name, value)


def contact_reference(
    reference: Literal["seat", "rim", "release"] = "seat",
    *,
    device: str = "cuda:0",
    time_step_s: float = 0.002,
    steps: int | None = None,
) -> ContactConfig:
    """Build a deterministic ordinary approach with unchanged native servo law.

    Args:
        reference: Seat lowers at -.02 m/s for 3 s. Rim uses the same approach,
            tray X=.11 m and a 1 s budget. Release raises at +.02 m/s from 2 s
            after a centred approach, with a 3 s budget. No hidden warm-up.
        device: Explicit CPU or CUDA identity; never falls back.
        time_step_s: Exactly .001 or .002 s, validated before schedule arithmetic.
        steps: Optional original budget truncation/extension within six seconds;
            runtime guards still apply. Zero yields only the initial state.
    """
    if reference not in ("seat", "rim", "release"):
        raise ValueError("Unknown contact reference")
    base = ActuationConfig(device=device, time_step_s=time_step_s, steps=0)
    count = (
        int((1 if reference == "rim" else 3) / base.time_step_s)
        if steps is None
        else steps
    )
    base = replace(base, steps=count)
    events = ((0.0, -0.02), (2.0, 0.02)) if reference == "release" else ((0.0, -0.02),)
    commands = tuple(
        VelocityCommand(int(t / base.time_step_s), v)
        for t, v in events
        if t / base.time_step_s < count
    )
    return ContactConfig(
        WindConfig(replace(base, commands=commands)),
        0.11 if reference == "rim" else 0.0,
    )


@dataclass(frozen=True, slots=True)
class GeometryGap:
    """Endpoint box separating-axis gap in metres for a named fixture surface.

    Positive means separated, negative is overlap depth on the least-overlapping
    separating axis. This is not Euclidean closest distance when separated, nor
    a native force prediction. World and local box axes and their cross-products
    are tested; zero-length cross axes are omitted. Time is the sample endpoint.
    """

    surface: str
    signed_axis_gap_m: float


@dataclass(frozen=True, slots=True)
class ContactPoint:
    """One native candidate at the preceding force stage; indices are not persistent.

    All vectors use world XYZ. Frame is native row-major (normal,tangent1,tangent2),
    geom0 towards geom1. Point is the native midpoint between surfaces, not a fixed
    material point. Normal and force below are signed towards/on the payload.
    Wrench components from the native solver are forces (N), not impulses. Dim1
    excludes tangential, spin and rolling forces/moments. The interval impulse is
    independently force times the declared dt, in N s, with no second integration.

    Point velocities use each body's force-stage COM velocity and omega cross
    (point-COM), before resolution; the fixture is static but both are included.
    Constraint activity, geometric closure (distance<=0), and positive normal
    loading are distinct. Zero-force candidates remain in the record.
    """

    surface: str
    body_names: tuple[str, str]
    geom_names: tuple[str, str]
    body_ids: tuple[int, int]
    geom_ids: tuple[int, int]
    native_index: int
    constraint_rows: tuple[int, ...]
    point_world_m: _Vector
    frame_world: tuple[float, ...]
    normal_towards_payload_world: _Vector
    signed_distance_m: float
    constraint_active: bool
    normal_force_n: float
    force_on_payload_world_n: _Vector
    moment_on_payload_world_n_m: _Vector
    moment_about_payload_com_world_n_m: _Vector
    impulse_on_payload_world_n_s: _Vector
    payload_com_world_m: _Vector
    payload_point_velocity_world_m_s: _Vector
    fixture_point_velocity_world_m_s: _Vector
    relative_velocity_world_m_s: _Vector
    relative_normal_velocity_m_s: float
    tangential_speed_m_s: float


@dataclass(frozen=True, slots=True)
class ContactEvent:
    """One uninterrupted positive-load event per payload/surface pair.

    First resolved contact means an active native row with strictly positive normal
    force. Multiplicity changes do not split an event. Any unloaded interval closes
    it; later re-contact creates another event. Ties use seat, X-/X+, Y-/Y+ order.
    Brackets refer to available force-stage samples; an initial event has no invented
    predecessor. Final open events stay open. Durations sum loaded intervals; peaks
    are simultaneous sums, never sums of peaks at different times. Native point IDs
    are deliberately not tracked. Raw samples retain candidates and separations.
    """

    event_index: int
    surface: str
    onset_bracket_s: tuple[float | None, float]
    last_loaded_time_s: float
    removal_bracket_s: tuple[float, float] | None
    is_open: bool
    loaded_duration_s: float
    impulse_world_n_s: _Vector
    normal_impulse_n_s: float
    peak_aggregate_force_n: float
    peak_point_force_n: float
    first_points: tuple[ContactPoint, ...]


@dataclass(frozen=True, slots=True)
class ContactSample:
    """Copied endpoint, raw preceding contacts and evaluator bookkeeping.

    Attributes:
        wind: Complete original wind/servo sample and their separate clocks.
        geometry: Endpoint separating-axis gaps for all five named surfaces.
        contacts: None initially (no force stage), then a tuple including empty
            available intervals. Values have contact_time_s, not endpoint time.
        contact_time_s: Absolute integer-grid force/point/frame/velocity time.
        native_contact_time_s: Actual native accumulated clock before that step.
        native_time_step_s: Native integration dt (GPU float32 differs from grid).
        events: Complete pair-level history including any open final events.
        seating_dwell_s: Current uninterrupted qualifying dwell; resets on failure.
        phase: approach, contact, seating or separated; evaluator truth only.
        outcome: pending until final boundary, then seated, rim-strike or unsuccessful.
            A valid unsuccessful attempt is not failed execution or a safety label.
    """

    wind: WindSample
    geometry: tuple[GeometryGap, ...]
    contacts: tuple[ContactPoint, ...] | None = None
    contact_time_s: float | None = None
    native_contact_time_s: float | None = None
    native_time_step_s: float | None = None
    events: tuple[ContactEvent, ...] = ()
    seating_dwell_s: float = 0.0
    phase: str = "approach"
    outcome: str = "pending"


def _fixture(config: ContactConfig) -> tuple[tuple[str, _Vector, _Vector], ...]:
    x, z = config.fixture_offset_x_m, -1.0504 - config.initial_floor_gap_m
    return (
        ("seat", (x, 0.0, z - 0.01), (0.09, 0.09, 0.01)),
        ("rim_x_neg", (x - 0.08, 0.0, z + 0.005), (0.01, 0.09, 0.005)),
        ("rim_x_pos", (x + 0.08, 0.0, z + 0.005), (0.01, 0.09, 0.005)),
        ("rim_y_neg", (x, -0.08, z + 0.005), (0.07, 0.01, 0.005)),
        ("rim_y_pos", (x, 0.08, z + 0.005), (0.07, 0.01, 0.005)),
    )


def backend_description(config: ContactConfig) -> dict[str, Any]:
    """Return fresh plain construction, geometry, timing and event definitions."""
    if not isinstance(config, ContactConfig):
        raise TypeError("config must be a ContactConfig")
    return {
        **_wind_description(config.wind),
        "ground_contact": False,
        "fixture_contact": True,
        "tolerance": _CONTACT_SOLVER_TOLERANCE,
        "payload_collision": {
            "shape": "box",
            "half_extents_m": [0.05] * 3,
            "position_body_m": [0.0] * 3,
            "rotation_body_wxyz": [1.0, 0.0, 0.0, 0.0],
            "provenance": "explicit collision proxy; original declared mass/inertia, not a uniform cube",
        },
        "fixture": [
            {
                "name": n,
                "position_world_m": p,
                "half_extents_m": h,
                "rotation_world_wxyz": [1.0, 0.0, 0.0, 0.0],
            }
            for n, p, h in _fixture(config)
        ],
        "collision_pairs": "payload with each named fixture geom only; no support/line geometry",
        "contact_model": {
            "dimension": 1,
            "cone": "pyramidal",
            "friction": [0.0, 0.0, 0.0],
            "margin_m": 0.0,
            "gap_m": 0.0,
            "solref": _CONTACT_SOLREF,
            "solimp": _CONTACT_SOLIMP,
            "provenance": "assumed numerical regularisation; not calibrated materials",
            "collision_path": "native box-box primitives: MuJoCo C CPU / MuJoCo Warp GPU; NATIVECCD disabled",
            "capacity": _CONTACT_CAPACITY,
            "constraint_capacity": _ROW_CAPACITY,
            "continuous_collision_detection": False,
        },
        "contact_envelope": "original taut, speed, travel and six-second guards; initial angle +/-0.01; rotation <=.5 rad, angular speed <=5 rad/s, penetration <=.002 m, aggregate normal force <=100 N",
        "event_definition": "pair-positive-load-v1; active row and normal force >0; no merging across an unloaded interval; ordered seat,X-,X+,Y-,Y+",
        "seating_definition": "v1: continuous .5 s seat loading, no rim loading ever, footprint inside .14 m square, rotation <=.02 rad, COM/support speeds <=.001 m/s, omega <=.01 rad/s, penetration <=.001 m, no slide-limit row",
        "seating_load": "partial; at rest without stop Cz=-100*u, Tz=9.81-Cz; default u=-.02 gives 2 N fixture share",
        "contact_timing": "native geometry, frame, point, pre-resolution velocity and forces at preceding interval start; endpoint geometry separate; initial native observations unavailable",
        "contact_impulse": "native force times declared interval dt; native dt recorded separately",
        "geometry_metric": "endpoint box separating-axis gap, not Euclidean closest distance",
        "safety": "no S0, damage, calibrated impact or real-world safety claim",
    }


def simulate_contact(config: ContactConfig) -> list[ContactSample]:
    """Run the complete original contact budget, returning initial and endpoint rows.

    Args:
        config: Validated box/tray and immutable original servo/wind profiles.

    Raises:
        TypeError: For malformed config, before optional imports.
        SimulationError: For missing runtime/device, contact overflow, non-finite
            results or unsupported motion; no partial trajectory is returned.
    """
    scene = _ContactScene(config)
    with _observing("replay", scene):
        return scene.advance_contact(config.wind.actuation.steps)


def _vector(values: Any) -> _Vector:
    return float(values[0]), float(values[1]), float(values[2])


class _ContactScene(_WindScene):
    """Geometry and observation extension of the sole existing step authority."""

    def __init__(self, config: ContactConfig) -> None:
        if not isinstance(config, ContactConfig):
            raise TypeError("config must be a ContactConfig")
        self.contact_config = config
        super().__init__(config.wind)
        import mujoco

        native = self.solver.mj_model
        # CPU already dispatches box pairs to mjc_BoxBox. This flag selects the
        # corresponding native primitive path on GPU, avoiding the rejected
        # generic-convex shallow-contact gaps. It does not disable any pair.
        native.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_NATIVECCD)
        native.opt.tolerance = _CONTACT_SOLVER_TOLERANCE
        if config.wind.actuation.device != "cpu":
            self.solver.mjw_model.opt.disableflags |= int(
                mujoco.mjtDisableBit.mjDSBL_NATIVECCD
            )
            self.solver.mjw_model.opt.tolerance.fill_(_CONTACT_SOLVER_TOLERANCE)
        names = {
            native.geom(i).name.rsplit("/", 1)[-1].rsplit("_", 1)[0]: i
            for i in range(native.ngeom)
        }
        if set(names) != {*_SURFACES, "payload_box"}:
            raise SimulationError("Unsupported contact geometry mapping")
        self.payload_geom_id = names["payload_box"]
        self.surface_ids = {n: names[n] for n in _SURFACES}
        self.contact_sample = self._observe_contact(0, None)

    def _model_xml(self, xml: str) -> str:
        attrs = f'condim="1" friction="0 0 0" margin="0" gap="0" solref="{" ".join(map(str, _CONTACT_SOLREF))}" solimp="{" ".join(map(str, _CONTACT_SOLIMP))}"'
        payload = f'<geom name="payload_box" type="box" size=".05 .05 .05" contype="1" conaffinity="2" {attrs}/>'
        fixture = "".join(
            f'<geom name="{name}" type="box" pos="{" ".join(map(str, pos))}" size="{" ".join(map(str, size))}" contype="2" conaffinity="1" {attrs}/>'
            for name, pos, size in _fixture(self.contact_config)
        )
        return xml.replace(
            '<site name="payload_site"/>', '<site name="payload_site"/>' + payload
        ).replace("</worldbody>", fixture + "</worldbody>")

    def _collision_options(self) -> dict[str, Any]:
        return {
            "disable_contacts": False,
            "use_mujoco_contacts": True,
            "nconmax": _CONTACT_CAPACITY,
            "njmax": _ROW_CAPACITY,
            "cone": "pyramidal",
            "enable_sleeping": False,
        }

    def _sample(self, step_index: int) -> ActuationSample:
        native_time = self.previous_native_time
        sample = super()._sample(step_index)
        if step_index:
            self.contact_sample = self._observe_contact(step_index, native_time)
        return sample

    def _geometry(self) -> tuple[GeometryGap, ...]:
        import numpy as np

        a = self.wind_sample.actuation
        w, x, y, z = a.rotation_world_wxyz
        rotation = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )
        axes = [*np.eye(3), *rotation.T]
        axes += [np.cross(u, v) for u in np.eye(3) for v in rotation.T]
        axes = [v / np.linalg.norm(v) for v in axes if np.linalg.norm(v) > 1e-12]
        native = self.solver.mj_model
        result = []
        for name, geom in self.surface_ids.items():
            offset = np.asarray(a.position_world_m) - native.geom_pos[geom]
            gap = max(
                abs(np.dot(offset, axis))
                - np.dot(native.geom_size[geom], np.abs(axis))
                - 0.05 * np.sum(np.abs(rotation.T @ axis))
                for axis in axes
            )
            result.append(GeometryGap(name, float(gap)))
        return tuple(result)

    def _read_contacts(self) -> tuple[ContactPoint, ...]:
        import mujoco
        import numpy as np

        cpu = self.config.device == "cpu"
        m = self.solver.mj_model
        d = self.solver.mj_data if cpu else self.solver.mjw_data
        if cpu:
            count, nefc = int(d.ncon), int(d.nefc)
            if any(w.number for w in d.warning):
                raise SimulationError("Native contact execution warning/overflow")
            geoms, positions, frames, distances, dimensions, addresses = (
                d.contact.geom,
                d.contact.pos,
                d.contact.frame.reshape(-1, 3, 3),
                d.contact.dist,
                d.contact.dim,
                d.contact.efc_address,
            )
            types, ids, forces = d.efc_type, d.efc_id, d.efc_force
            coms, cvel, subtree = d.xipos, d.cvel, d.subtree_com
        else:
            count, nefc = int(d.nacon.numpy()[0]), int(d.nefc.numpy()[0])
            if d.overflow.numpy().any() or count > d.naconmax or nefc > d.njmax:
                raise SimulationError("Native contact capacity/solver overflow")
            c = d.contact
            geoms, positions, frames, distances, dimensions = (
                getattr(c, n).numpy() for n in ("geom", "pos", "frame", "dist", "dim")
            )
            addresses = c.efc_address.numpy()[:, 0]
            types, ids, forces = (
                d.efc.type.numpy()[0],
                d.efc.id.numpy()[0],
                d.efc.force.numpy()[0],
            )
            worlds, masks = c.worldid.numpy(), c.type.numpy()
            if any(worlds[i] != 0 or not masks[i] & 1 for i in range(count)):
                raise SimulationError("Unsupported native contact valid-entry mask")
            coms, cvel, subtree = (
                getattr(d, n).numpy()[0] for n in ("xipos", "cvel", "subtree_com")
            )
        if not 0 <= count <= _CONTACT_CAPACITY or not 0 <= nefc <= _ROW_CAPACITY:
            raise SimulationError("Native contact capacity exceeded")
        result = []
        surface_names = {v: k for k, v in self.surface_ids.items()}
        for i in range(count):
            geom = tuple(map(int, geoms[i]))
            if self.payload_geom_id not in geom:
                raise SimulationError("Unexpected collision pair")
            fixture_geom = geom[0] if geom[1] == self.payload_geom_id else geom[1]
            if fixture_geom not in surface_names or dimensions[i] != 1:
                raise SimulationError("Unsupported native contact dimension/pair")
            body0, body1 = map(int, m.geom_bodyid[list(geom)])
            sign = 1 if body1 == self.native_payload_id else -1
            row = int(addresses[i])
            if row < -1 or row >= nefc or row >= len(forces):
                raise SimulationError("Invalid contact constraint row")
            if row >= 0 and (
                types[row] != int(mujoco.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS)
                or ids[row] != i
            ):
                raise SimulationError("Invalid native contact row association")
            # Dim1 is one normal multiplier. No pyramid sum, total-body-force
            # projection, postconstraint pass or forward evaluation is needed.
            force = float(forces[row]) if row >= 0 else 0.0
            normal = sign * np.asarray(frames[i, 0], dtype=float)
            point = np.asarray(positions[i], dtype=float)

            def point_velocity(body: int, point: Any) -> Any:
                centre = coms[body]
                omega = cvel[body, :3]
                vcom = cvel[body, 3:] + np.cross(
                    omega, centre - subtree[m.body_rootid[body]]
                )
                return vcom + np.cross(omega, point - centre)

            pv = point_velocity(self.native_payload_id, point)
            fv = point_velocity(
                body0 if body1 == self.native_payload_id else body1, point
            )
            relative = pv - fv
            vn = float(np.dot(relative, normal))
            world_force = force * normal
            if force < 0:
                raise SimulationError(f"Negative native normal force: {force} N")
            record = ContactPoint(
                surface_names[fixture_geom],
                ("fixture", "payload") if sign == 1 else ("payload", "fixture"),
                (m.geom(geom[0]).name, m.geom(geom[1]).name),
                (body0, body1),
                (geom[0], geom[1]),
                i,
                (row,) if row >= 0 else (),
                _vector(point),
                tuple(map(float, frames[i].reshape(-1))),
                _vector(normal),
                float(distances[i]),
                row >= 0,
                force,
                _vector(world_force),
                (0.0, 0.0, 0.0),
                _vector(np.cross(point - coms[self.native_payload_id], world_force)),
                _vector(world_force * self.config.time_step_s),
                _vector(coms[self.native_payload_id]),
                _vector(pv),
                _vector(fv),
                _vector(relative),
                vn,
                float(np.linalg.norm(relative - vn * normal)),
            )
            for value in asdict(record).values():
                values = value if isinstance(value, tuple) else (value,)
                if any(isinstance(v, (float, int)) and not isfinite(v) for v in values):
                    raise SimulationError(f"Non-finite native contact at index {i}")
            result.append(record)
        return tuple(result)

    def _observe_contact(
        self, step_index: int, native_time: float | None
    ) -> ContactSample:
        a = self.wind_sample.actuation
        geometry = self._geometry()
        if not step_index:
            return ContactSample(
                self.wind_sample,
                geometry,
                outcome="unsuccessful" if not self.config.steps else "pending",
            )
        contacts = self._read_contacts()
        angle = 2 * acos(min(1.0, abs(a.rotation_world_wxyz[0])))
        angular_speed = sqrt(sum(v * v for v in a.angular_velocity_world_rad_s))
        if (
            angle > 0.5
            or angular_speed > 5
            or min(g.signed_axis_gap_m for g in geometry) < -0.002
            or any(c.signed_distance_m < -0.002 for c in contacts)
            or sum(c.normal_force_n for c in contacts) > 100
        ):
            raise SimulationError(
                f"Unsupported contact state at {a.time_s} s: rotation_rad={angle}, angular_speed_rad_s={angular_speed}, geometry={geometry}",
                unsupported_excursion=True,
            )
        time = (step_index - 1) * self.config.time_step_s
        previous = self.contact_sample
        events = list(previous.events)
        for surface in _SURFACES:
            loaded = tuple(
                c for c in contacts if c.surface == surface and c.normal_force_n > 0
            )
            open_index = next(
                (i for i, e in enumerate(events) if e.surface == surface and e.is_open),
                None,
            )
            if not loaded:
                if open_index is not None:
                    event = events[open_index]
                    events[open_index] = replace(
                        event,
                        is_open=False,
                        removal_bracket_s=(event.last_loaded_time_s, time),
                    )
                continue
            aggregate = sum(c.normal_force_n for c in loaded)
            impulse = tuple(
                sum(c.impulse_on_payload_world_n_s[j] for c in loaded) for j in range(3)
            )
            if open_index is None:
                open_index = len(events)
                events.append(
                    ContactEvent(
                        open_index,
                        surface,
                        (previous.contact_time_s, time),
                        time,
                        None,
                        True,
                        0.0,
                        (0.0, 0.0, 0.0),
                        0.0,
                        0.0,
                        0.0,
                        loaded,
                    )
                )
            event = events[open_index]
            events[open_index] = replace(
                event,
                last_loaded_time_s=time,
                loaded_duration_s=event.loaded_duration_s + self.config.time_step_s,
                impulse_world_n_s=_vector(
                    [event.impulse_world_n_s[j] + impulse[j] for j in range(3)]
                ),
                normal_impulse_n_s=event.normal_impulse_n_s
                + aggregate * self.config.time_step_s,
                peak_aggregate_force_n=max(event.peak_aggregate_force_n, aggregate),
                peak_point_force_n=max(
                    event.peak_point_force_n, max(c.normal_force_n for c in loaded)
                ),
            )
        rim = any(e.surface != "seat" for e in events)
        seat_load = any(c.surface == "seat" and c.normal_force_n > 0 for c in contacts)
        # Conservative footprint bound for the small admitted seating angle.
        footprint_radius = 0.05 * (1 + 2 * abs(sin(angle)))
        inside = (
            abs(a.position_world_m[0] - self.contact_config.fixture_offset_x_m)
            + footprint_radius
            <= 0.07
            and abs(a.position_world_m[1]) + footprint_radius <= 0.07
        )
        seated = (
            seat_load
            and not rim
            and inside
            and angle <= 0.02
            and angular_speed <= 0.01
            and sqrt(sum(v * v for v in a.velocity_world_m_s)) <= 0.001
            and abs(a.joint_velocity_m_s) <= 0.001
            and min(g.signed_axis_gap_m for g in geometry) >= -0.001
            and a.joint_limit_state == "none"
        )
        dwell = previous.seating_dwell_s + self.config.time_step_s if seated else 0.0
        phase = (
            "seating"
            if seated
            else "contact"
            if any(c.normal_force_n > 0 for c in contacts)
            else "separated"
            if events
            else "approach"
        )
        outcome = "pending"
        if step_index == self.config.steps:
            outcome = (
                "rim-strike" if rim else "seated" if dwell >= 0.5 else "unsuccessful"
            )
        dt = (
            float(self.solver.mj_model.opt.timestep)
            if self.config.device == "cpu"
            else float(self.solver.mjw_model.opt.timestep.numpy()[0])
        )
        return ContactSample(
            self.wind_sample,
            geometry,
            contacts,
            time,
            native_time,
            dt,
            tuple(events),
            dwell,
            phase,
            outcome,
        )

    @contextmanager
    def _diagnostic_drive(
        self,
        captured: ContactSample,
        reference: Iterable[ContactSample],
        magnitude_n: float,
    ) -> Iterator[int]:
        """Temporarily select a bounded drive, restoring profiles before validation."""
        original = self.contact_config.wind
        servo = original.actuation
        duration_s = 0.8 if abs(self.contact_config.fixture_offset_x_m) > 0.09 else 1.5
        count = min(servo.steps, round(duration_s / servo.time_step_s))
        # Hold above a captured candidate, otherwise try a descent. Neither
        # choice establishes positive loading or a difference in actual motion.
        commands = () if captured.contacts else (VelocityCommand(0, -0.02),)
        force = _diagnostic_force(islice(reference, 1, count + 1), magnitude_n)
        profile = WindConfig(replace(servo, commands=commands), force)
        self.config, self.wind_config = profile.actuation, profile
        try:
            yield count
        finally:
            self.config, self.wind_config = servo, original

    def advance_contact(self, steps: int) -> list[ContactSample]:
        """Observe each completed ordinary step once, within the original budget."""
        self._require_usable()
        _validate_steps(steps, self.config.steps - self.sample.step_index)
        result = [self.contact_sample]
        for _ in range(steps):
            self.advance(1)
            result.append(self.contact_sample)
        return result

    def native_description(self) -> dict[str, Any]:
        """Copy actual compiled geometry, inertia, filtering and solver facts."""
        m = self.solver.mj_model
        return {
            "bodies": [
                {
                    "id": i,
                    "name": m.body(i).name,
                    "mass_kg": float(m.body_mass[i]),
                    "com_body_m": m.body_ipos[i].tolist(),
                    "inertia_principal_kg_m2": m.body_inertia[i].tolist(),
                    "inertia_rotation_body_wxyz": m.body_iquat[i].tolist(),
                }
                for i in range(m.nbody)
            ],
            "geoms": [
                {
                    "id": i,
                    "name": m.geom(i).name,
                    "body_id": int(m.geom_bodyid[i]),
                    "position_body_m": m.geom_pos[i].tolist(),
                    "rotation_body_wxyz": m.geom_quat[i].tolist(),
                    "half_extents_m": m.geom_size[i].tolist(),
                    "contype": int(m.geom_contype[i]),
                    "conaffinity": int(m.geom_conaffinity[i]),
                    "condim": int(m.geom_condim[i]),
                    "friction": m.geom_friction[i].tolist(),
                    "margin_m": float(m.geom_margin[i]),
                    "gap_m": float(m.geom_gap[i]),
                    "solref": m.geom_solref[i].tolist(),
                    "solimp": m.geom_solimp[i].tolist(),
                }
                for i in range(m.ngeom)
            ],
            "enableflags": int(m.opt.enableflags),
            "disableflags": int(m.opt.disableflags),
            "sleeping": self.solver.enable_sleeping,
            "contact_capacity": _CONTACT_CAPACITY,
            "constraint_capacity": _ROW_CAPACITY,
            "deterministic": str(self.solver._deterministic),
            "integration": "Euler",
            "native_collision": self.solver._use_mujoco_contacts,
            "solver_tolerance": float(m.opt.tolerance),
            "solver_iterations": int(m.opt.iterations),
            "gpu_disableflags": int(self.solver.mjw_model.opt.disableflags)
            if self.config.device != "cpu"
            else None,
            "gpu_solver_tolerance": float(
                self.solver.mjw_model.opt.tolerance.numpy()[0]
            )
            if self.config.device != "cpu"
            else None,
        }

    def capture_contact(self) -> "ContactCheckpoint":
        """Copy completed native/input/event state without consuming an interval."""
        self._require_usable()
        try:
            _check_finite(asdict(self.contact_sample))
        except ValueError as error:
            raise SimulationError(str(error)) from error
        snapshot = ContactCheckpoint(
            self.contact_config, self.capture_wind(), self.contact_sample, 1, ""
        )
        return replace(snapshot, _digest=_contact_digest(snapshot))

    def restore_contact(self, checkpoint: "ContactCheckpoint") -> None:
        """Validate before mutation, then copy state/cache without collision evaluation."""
        self._require_usable()
        _validate_contact_checkpoint(checkpoint)
        if checkpoint.config != self.contact_config:
            raise ValueError("Incompatible contact checkpoint configuration")
        self.restore_wind(checkpoint._wind)
        self.contact_sample = checkpoint.sample

    def _checkpoint_compatibility(self) -> str:
        if self.config.device != "cpu" and any(
            value is not None for value in vars(self.solver.mjw_model.callback).values()
        ):
            raise SimulationError(
                "Contact checkpoints require no MuJoCo Warp callbacks"
            )
        return hashlib.sha256(
            json.dumps(
                {
                    "wind": super()._checkpoint_compatibility(),
                    "contact": backend_description(self.contact_config),
                    "config": asdict(self.contact_config),
                },
                sort_keys=True,
            ).encode()
        ).hexdigest()


@dataclass(frozen=True, slots=True)
class ContactCheckpoint:
    """Opaque copied same-process/device contact continuation boundary.

    Attributes:
        config: Original geometry, contact definition, servo/wind profiles and budget.
        sample: Cached completed boundary, including all open events and dwell.

    Native integration/warm starts and Newton inputs are independently owned by the
    wrapped wind snapshot. Collision/constraint workspace is rebuilt at the next
    ordinary step. No forward evaluation, persistence or alternate future API exists.
    """

    _config: ContactConfig = field(repr=False)
    _wind: WindCheckpoint = field(repr=False)
    _sample: ContactSample = field(repr=False)
    _revision: int = field(repr=False)
    _digest: str = field(repr=False)

    @property
    def config(self) -> ContactConfig:
        """Return immutable original compatibility and budget inputs."""
        return self._config

    @property
    def sample(self) -> ContactSample:
        """Return the cached observation without advancing events or physics."""
        return self._sample

    def __reduce__(self) -> Any:
        raise TypeError(
            "Contact checkpoints are in-memory only; persistence is unsupported"
        )


def _contact_digest(checkpoint: ContactCheckpoint) -> str:
    return hashlib.sha256(
        repr(
            (
                checkpoint._revision,
                checkpoint.config,
                checkpoint._wind._digest,
                checkpoint.sample,
            )
        ).encode()
    ).hexdigest()


def _check_finite(value: Any, path: str = "sample") -> None:
    """Reject every numeric leaf, including variable-length raw/event contact records."""
    if isinstance(value, dict):
        for name, item in value.items():
            _check_finite(item, f"{path}.{name}")
    elif isinstance(value, (tuple, list)):
        for i, item in enumerate(value):
            _check_finite(item, f"{path}[{i}]")
    elif isinstance(value, (float, int)) and not isfinite(value):
        raise ValueError(f"Non-finite contact {path}")


def _validate_contact_checkpoint(checkpoint: ContactCheckpoint) -> None:
    from brics.examples.wind import WindCheckpoint, _validate_wind_checkpoint

    if not isinstance(checkpoint, ContactCheckpoint):
        raise TypeError("checkpoint must be a ContactCheckpoint")
    if (
        not isinstance(checkpoint.config, ContactConfig)
        or not isinstance(checkpoint.sample, ContactSample)
        or not isinstance(checkpoint._wind, WindCheckpoint)
        or checkpoint._revision != 1
        or checkpoint._digest != _contact_digest(checkpoint)
    ):
        raise ValueError("Invalid, incomplete or incompatible contact checkpoint")
    _validate_wind_checkpoint(checkpoint._wind)
    if (
        checkpoint._wind.config != checkpoint.config.wind
        or checkpoint._wind.sample != checkpoint.sample.wind
    ):
        raise ValueError("Inconsistent contact checkpoint boundary")
    _check_finite(asdict(checkpoint.sample))


def capture_contact(config: ContactConfig, step_index: int) -> ContactCheckpoint:
    """Run to an absolute boundary and copy native state plus contact/event history.

    Args:
        config: Original immutable episode configuration.
        step_index: Completed boundary from zero through the original final step.
            Capture performs no forward evaluation, next-input selection or warm-up.
    """
    if not isinstance(config, ContactConfig):
        raise TypeError("config must be a ContactConfig")
    _validate_steps(step_index, config.wind.actuation.steps)
    scene = _ContactScene(config)
    scene.advance_contact(step_index)
    return scene.capture_contact()


def continue_contact(
    checkpoint: ContactCheckpoint, *, steps: int | None = None
) -> list[ContactSample]:
    """Restore a fresh compatible scene and return the whole remaining original future.

    Args:
        checkpoint: Copied snapshot from this process, explicit device and runtime.
        steps: Additional count, or None for all remaining steps. Zero returns the
            captured row only. Count that row once when joining/integrating a prefix.

    Raises:
        TypeError: For malformed checkpoint or count before engine construction.
        ValueError: For invalid/incompatible state or exceeded original budget.
        SimulationError: For unavailable engine/device or unsupported continuation.
    """
    _validate_contact_checkpoint(checkpoint)
    remaining = (
        checkpoint.config.wind.actuation.steps
        - checkpoint.sample.wind.actuation.step_index
    )
    count = remaining if steps is None else steps
    _validate_steps(count, remaining)
    scene = _ContactScene(checkpoint.config)
    scene.restore_contact(checkpoint)
    return scene.advance_contact(count)


def _diagnostic_force(rows: Iterable[ContactSample], magnitude_n: float) -> float:
    """Oppose the first non-zero native wind in the matched intervals.

    This includes gusts and transfer rounding. If wind starts at zero, either
    sign already differs on interval zero. Later intervals can still coincide.
    """
    for row in rows:
        force = row.wind.native_wind_force_world_n
        if force is not None and force[0] != 0:
            return -magnitude_n if force[0] > 0 else magnitude_n
    return magnitude_n


def _probe_trajectories(
    config: ContactConfig, snapshot_step: int, destination: str
) -> tuple[
    list[ContactSample],
    list[ContactSample],
    list[ContactSample],
    dict[str, Any],
    tuple[ContactSample, ...],
]:
    """Scene-owned probe; divergent interventions never enter the public API."""
    progress = _progress()
    progress.stage = "reference construction"
    source = _ContactScene(config)
    with _observing("reference", source):
        reference = source.advance_contact(snapshot_step)
        progress.stage = "capture"
        snapshot = source.capture_contact()
        progress.checkpoint_step = source.sample.step_index
        progress.stage = "reference advance"
        remaining = config.wind.actuation.steps - snapshot_step
        reference.extend(source.advance_contact(remaining)[1:])
    progress.stage = "replay construction"
    replay = simulate_contact(config)
    progress.stage = "destination construction"
    target = _ContactScene(config)
    with _observing("destination", target):
        history = None
        rows = [target.contact_sample]
        if destination == "divergent":
            progress.stage = "destination drive"
            with target._diagnostic_drive(snapshot.sample, reference, 0.05) as count:
                rows = target.advance_contact(count)
                history = {
                    "kind": "engine-driven contact/command/wind history",
                    "steps": count,
                    "commands": tuple(asdict(c) for c in target.config.commands),
                    "baseline_force_x_world_n": target.wind_config.baseline_force_x_world_n,
                    "gust": None,
                    "endpoint": asdict(target.contact_sample),
                    "ever_loaded": bool(target.contact_sample.events),
                }
        prior = tuple(rows)
        if prior[-1] != target.contact_sample:
            raise ValueError(
                "Destination history does not end at the live contact boundary"
            )
    progress.stage = "restore"
    target.restore_contact(snapshot)
    with _observing("restored", target):
        restored = target.advance_contact(remaining)
    progress.stage = "provenance"
    provenance = {
        "representation": "contact-native-integration-v1",
        "event_definition": "pair-positive-load-v1",
        "compatibility_sha256": snapshot._wind._servo._state.compatibility,
        "capture_step": snapshot_step,
        "remaining_steps": remaining,
        "remaining_duration_s": remaining * config.wind.actuation.time_step_s,
        "native_time_s": snapshot._wind._servo._state.previous_native_time,
        "native_dtype": "float64"
        if config.wind.actuation.device == "cpu"
        else "float32",
        "destination": destination,
        "divergent_history": history,
        "lifetime": "same process, explicit device, pinned runtime, immutable geometry/settings and original profiles/budget",
        "boundary": "completed validated sample before next input selection; cached force/event interval counted once",
        "construction": source.native_description(),
    }
    return reference, replay, restored, provenance, prior


def _recorded_contact(
    config: ContactConfig,
) -> tuple[list[ContactSample], dict[str, Any]]:
    """Run the scene-owned lifecycle and copy actual construction for the recorder."""
    scene = _ContactScene(config)
    return scene.advance_contact(
        config.wind.actuation.steps
    ), scene.native_description()
