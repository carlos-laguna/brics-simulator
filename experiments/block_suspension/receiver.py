"""Compile collision surfaces for the driven block and the fixed r1 receiver."""

from collections.abc import Iterator
from itertools import chain
from math import cos, sin, tau
from typing import Any

from experiments.hook_load.clearance import approach_gap_m
from experiments.hook_load.fit import RECEIVER, block_design, reference_points

from .motion import _expect
from .travel import _MODEL, _build


def _mesh(name: str, vertices: list[tuple[float, float, float]]) -> str:
    """Triangulate two identical anticlockwise rings, in mm, without a mesher."""
    n = len(vertices) // 2
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces.extend([(i, j, j + n), (i, j + n, i + n)])
        if 0 < i < n - 1:
            faces.extend([(0, j, i), (n, n + i, n + j)])
    xyz = " ".join(str(x / 1000) for x in chain.from_iterable(vertices))
    indices = " ".join(map(str, chain.from_iterable(faces)))
    return f'<mesh name="{name}" vertex="{xyz}" face="{indices}"/>'


def _prism(name: str, x: int, y: int, z: int, cut: int) -> str:
    outline = [
        (-x + cut, -y),
        (x - cut, -y),
        (x, -y + cut),
        (x, y - cut),
        (x - cut, y),
        (-x + cut, y),
        (-x, y - cut),
        (-x, -y + cut),
    ]
    return _mesh(name, [(a, b, c) for c in (-z, z) for a, b in outline])


def _receiver(time_constant_s: float) -> tuple[Any, Any]:
    assets = (
        _prism("casting", 240, 360, 150, 20)
        + _prism("band", 243, 26, 153, 5)
        + _mesh(
            "cap",
            [
                (x, 12 * cos(i * tau / 32), 12 * sin(i * tau / 32))
                for x in (-2.5, 2.5)
                for i in range(32)
            ],
        )
    )
    common = (
        'density="0" condim="1" friction="0 0 0" margin="0" gap="0" '
        f'solref="{time_constant_s} 1" solimp=".9 .95 .001 .5 2"'
    )
    moving = f'{common} type="mesh" contype="1" conaffinity="2"'
    fixed = f'{common} type="box" contype="2" conaffinity="1"'
    load = f'<geom name="Casting" mesh="casting" {moving}/>'
    for i, y in enumerate((-0.270, 0.270)):
        load += f'<geom name="Band{i}" mesh="band" pos="0 {y} 0" {moving}/>'
        for j, z in enumerate((-0.104, 0.104)):
            load += (
                f'<geom name="Rivet{i}_{j}" mesh="cap" pos="-.2455 {y} {z}" {moving}/>'
            )
    walls = f"""
      <geom name="Seat" pos=".43 0 .137" size=".390 .272 .010" {fixed}/>
      <geom name="Front" pos=".43 -.262 .357" size=".370 .010 .210" {fixed}/>
      <geom name="Rear" pos=".43 .262 .357" size=".370 .010 .210" {fixed}/>
      <geom name="Left" pos=".05 0 .357" size=".010 .272 .210" {fixed}/>
      <geom name="Right" pos=".81 0 .357" size=".010 .272 .210" {fixed}/>
    """
    xml = (
        _MODEL.replace("<worldbody>", f"<asset>{assets}</asset><worldbody>")
        .replace("<freejoint/>", "<freejoint/>" + load)
        .replace("</worldbody>", walls + "</worldbody>")
    )
    return _build(
        xml,
        disable_contacts=False,
        # Resolve small forces at the zero stop to the tray reference tolerance.
        tolerance=1e-12,
        use_mujoco_contacts=True,
        enable_multiccd=True,
        enable_sleeping=False,
        nconmax=32,
        njmax=64,
    )


def _inspect(m: Any, tau_s: float) -> tuple[dict[str, int], dict[str, Any]]:
    """Recover body-local vertices from the recentered native convex meshes."""
    import mujoco
    import numpy as np

    ids = {m.geom(i).name.split("/")[-1].rsplit("_", 1)[0]: i for i in range(m.ngeom)}
    _, drawing = block_design(1)
    parts = {k for k in drawing if k.startswith(("Casting", "Band", "Rivet"))}
    if len(ids) != m.ngeom or set(ids) != parts | RECEIVER.keys():
        raise ValueError("Missing or unexpected collision solid")
    # The only excluded pair is support/block. There is no pair override.
    if (
        m.npair
        or list(m.exclude_signature) != [(1 << 16) + 2]
        or m.opt.disableflags
        or m.opt.enableflags
    ):
        raise ValueError("Unexpected collision filtering or solver flags")
    _expect("body types", m.body_contype, (2, 0, 1))
    _expect("body masks", m.body_conaffinity, (1, 0, 2))
    _expect("contact dimension", m.geom_condim, 1)
    _expect("friction", m.geom_friction, 0)
    _expect("contact gains", m.geom_solref, (tau_s, 1))
    _expect("contact impedance", m.geom_solimp, (0.9, 0.95, 0.001, 0.5, 2))
    if m.geom_gap.any() or m.geom_margin.any():
        raise ValueError("Expected zero contact gaps and margins")
    points = {}
    for name, g in ids.items():
        fixed = name in RECEIVER
        kind = mujoco.mjtGeom.mjGEOM_BOX if fixed else mujoco.mjtGeom.mjGEOM_MESH
        if (
            m.geom_bodyid[g],
            m.geom_type[g],
            m.geom_contype[g],
            m.geom_conaffinity[g],
        ) != ((0, kind, 2, 1) if fixed else (2, kind, 1, 2)):
            raise ValueError(f"Wrong owner, shape or mask for {name}")
        if fixed:
            if tuple(m.geom_quat[g]) != (1, 0, 0, 0):
                raise ValueError(f"Unexpected {name} orientation")
            _expect(
                name,
                (m.geom_pos[g] - m.geom_size[g], m.geom_pos[g] + m.geom_size[g]),
                np.array(RECEIVER[name]) - [0, 0, 0.5],
            )
            continue
        mesh = m.geom_dataid[g]
        start, count = m.mesh_vertadr[mesh], m.mesh_vertnum[mesh]
        graph = m.mesh_graphadr[mesh]
        expected = np.array(reference_points(name, drawing[name]))
        if graph < 0 or m.mesh_graph[graph] != count or count != len(expected):
            raise ValueError(f"Wrong convex hull for {name}")
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, m.geom_quat[g])
        local = (
            m.mesh_vert[start : start + count] @ rotation.reshape(3, 3).T
            + m.geom_pos[g]
        )
        # At home local +X maps to world +Y. Compare every corner, including bevels.
        home = local[:, [1, 0, 2]] * [-1, 1, 1] + [0.43, 0, 0.8]
        match = np.max(abs(home[:, None] - expected), axis=2) <= 5e-6
        if not (np.all(match.sum(axis=0) == 1) and np.all(match.sum(axis=1) == 1)):
            raise ValueError(f"Unexpected {name} vertices")
        points[name] = local
    return ids, points


def _world_vertices(
    local: dict[str, Any], p: Any, rotations: Any
) -> Iterator[tuple[str, Any]]:
    """Transform compiled hulls and every omitted detail from the r1 drawing."""
    import numpy as np

    _, design = block_design(1)
    for name, box in design.items():
        vertices = local.get(name)
        if vertices is None:
            home = np.array(reference_points(name, box)) - [0.43, 0, 0.8]
            vertices = home[:, [1, 0, 2]] * [1, -1, 1]
        yield name, rotations @ vertices.T + p[:, :, None]


def clearances() -> list[dict[str, dict[str, float]]]:
    """Measure signed inward gaps on the compiled solids without stepping.

    Return fresh metre gaps by face and covered part. Use heights 500, 400,
    320 mm at Y=0 then −8 mm, both turns (+ then −) at 320 mm, then home.
    Raise ValueError on invalid surfaces or unresolved finite coverage.
    """
    _, solver = _receiver(0.02)
    import numpy as np

    m = solver.mj_model
    ids, local = _inspect(m, 0.02)
    walls = {
        k: (
            tuple(m.geom_pos[g] - m.geom_size[g]),
            tuple(m.geom_pos[g] + m.geom_size[g]),
        )
        for k, g in ids.items()
        if k in RECEIVER
    }
    poses = [(h, y, 0.0) for y in (0.0, -0.008) for h in (0.5, 0.4, 0.32)]
    result = []
    for h, y, yaw in poses + [(0.32, 0.0, 0.02), (0.32, 0.0, -0.02), (0.0, 0.0, 0.0)]:
        c, s = cos(yaw), sin(yaw)
        rotation = np.array([[-s, -c, 0], [c, -s, 0], [0, 0, 1]])
        gaps: dict[str, dict[str, float]] = {face: {} for face in walls}
        for name, points in local.items():
            world = points @ rotation.T + [0.43, y, 0.30 + h]
            mesh = m.geom_dataid[ids[name]]
            first = m.mesh_faceadr[mesh]
            triangles = m.mesh_face[first : first + m.mesh_facenum[mesh]]
            edges = [
                (tuple(world[a]), tuple(world[b]))
                for tri in triangles
                for a, b in zip(tri, np.roll(tri, -1), strict=True)
            ]
            for face, wall in walls.items():
                gap = approach_gap_m(face, wall, edges)
                if gap is not None:
                    gaps[face][name] = float(gap)
        result.append(gaps)
    return result
