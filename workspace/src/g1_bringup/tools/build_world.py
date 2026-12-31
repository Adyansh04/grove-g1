#!/usr/bin/env python3
"""Builds a world from its plan, worlds/<world>.yaml, and workspace/assets/manifest.yaml.

Writes, deterministically:
  mjcf/g1_<world>_scene.xml              the scene, asset paths under @GROVE_ASSETS@/
  worlds/<world>.truth.yaml              rooms, doorways and objects for scoring
  config/sim_sensors_<world>.yaml        sim_sensors.yaml tracking every prop
  g1_navigation/maps/<world>.{pgm,yaml}  the occupancy grid, rasterised from the scene

Host-side tooling in the worldgen venv, after tools/world_assets.py; the plan defaults to the
apartment's:

    ~/ref/grove-worldgen/.venv/bin/python workspace/src/g1_bringup/tools/build_world.py \
        --plan workspace/src/g1_bringup/worlds/home.yaml

With --actors worlds/actors/<name>.yaml it writes only mjcf/actors/<name>.xml: what walks through a
world while it runs, for sim.launch.py's actors:=<name>.

With --draw <file>.svg it writes only the floor plan an architect might have drawn of the world, to
load into canopy's map editor; --wall-shift 0.3 moves each wall by 5 cm up to that, as where a
building differs from its plan.
"""

import argparse
import math
import pathlib
import re

import mujoco
import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy import ndimage

BRINGUP = pathlib.Path(__file__).resolve().parents[1]
WORKSPACE = BRINGUP.parents[1]
ASSETS = WORKSPACE / "assets"
MAPS = WORKSPACE / "src" / "g1_navigation" / "maps"

# sim.launch.py swaps this for the container's asset directory when it stages the scene.
PLACEHOLDER = "@GROVE_ASSETS@"

# The 2D scan keeps LiDAR returns in this band (g1_navigation's scan.yaml).
SCAN_BAND_M = (0.30, 1.50)
MAP_RESOLUTION_M = 0.05
MAP_MARGIN_M = 0.5
# map_server's trinary values, as map_saver_cli writes them.
OCCUPIED, FREE, UNKNOWN = 0, 254, 205

ROBOT_RADIUS_M = 0.45
# torso_link on the standing robot, which puts the head camera at its measured 1.21 m. The cameras'
# mounts on it are g1_description's cameras.yaml.
TORSO_HEIGHT_M = 0.78
CAMERAS_YAML = WORKSPACE / "src" / "g1_description" / "config" / "cameras.yaml"
CAMERA_FOVY_DEG = 58.0
# The farthest depth the world model maps an object from (canopy's objects.max_depth).
DEPTH_RANGE_M = 4.5

# The LiDAR sweep casts against group 2 only; the camera draws groups 0 to 2. Prop meshes are
# for the camera; their bounding-box proxies are what the LiDAR and physics see. Measured sweep
# cost is ~1.2x the facility's this way, against 2.3x to 3.7x with the meshes in group 2.
MESH_GROUP = 1
LIDAR_GROUP = 2

# Wall-face planes sit this far off the box, clear of depth-buffer fighting.
FACE_OFFSET_M = 0.002
# Lighting grid of the wall planes: the renderer lights per vertex.
FACE_GRID_M = 0.25
# Stands in for light bounced off the ceiling and floor, which MuJoCo does not model.
WALL_EMISSION = 0.2

BODY_NAME = re.compile(r"^([a-z][a-z_]*[a-z])_([0-9]+)$")
# sensor_frame.h's ObjectPoseRecord name field.
MAX_BODY_NAME = 31


def fmt(*values):
    """Shortest fixed-point form to 0.1 mm, so the output is stable and diffs stay readable."""
    out = []
    for value in values:
        text = f"{value:.4f}".rstrip("0").rstrip(".")
        out.append("0" if text in ("", "-0") else text)
    return " ".join(out)


def yaw_quat(yaw_deg):
    half = math.radians(yaw_deg) / 2.0
    return (math.cos(half), 0.0, 0.0, math.sin(half))


def rotate(xy, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    x, y = xy
    return (c * x - s * y, s * x + c * y)


class Prop:
    """One body: a single asset, or boxes and positioned asset meshes (the counter). Static,
    unless `free` makes it something the hands pick up: a free joint and one collision box."""

    def __init__(self, room, entry, manifest):
        self.room = room
        self.body = entry["body"]
        match = BODY_NAME.match(self.body)
        if not match or len(self.body) > MAX_BODY_NAME:
            raise ValueError(f"body {self.body!r} is not <class>_<k> within {MAX_BODY_NAME} chars")
        self.cls = match.group(1)
        self.asset = entry.get("asset")
        self.x, self.y, self.yaw = (float(v) for v in entry["pose"])
        # "on" would load as a boolean key under YAML 1.1.
        self.on = entry.get("support")
        self.z_override = entry.get("z")
        self.boxes = entry.get("boxes", [])
        # A smaller copy of an asset, such as a mug a hand can close round.
        self.scale = float(entry.get("scale", 1.0))
        self.free = entry.get("free")
        # A proxy lower than the mesh's bounding box: a table whose cloth rises above its top.
        self.proxy_height = entry.get("proxy_height")
        if self.asset:
            self.meshes = [(self.asset, (0.0, 0.0, 0.0), 0.0)]
        else:
            self.meshes = [
                (m["asset"], tuple(m["pos"]), float(m.get("yaw", 0.0)))
                for m in entry.get("meshes", [])
            ]
        corners = []
        for box in self.boxes:
            corners += [
                np.subtract(box["pos"], np.divide(box["size"], 2)),
                np.add(box["pos"], np.divide(box["size"], 2)),
            ]
        for asset, pos, yaw in self.meshes:
            sx, sy, sz = (v * self.scale for v in manifest[asset]["bbox"])
            for dx in (-sx / 2, sx / 2):
                for dy in (-sy / 2, sy / 2):
                    x, y = rotate((dx, dy), yaw)
                    corners += [
                        (pos[0] + x, pos[1] + y, pos[2]),
                        (pos[0] + x, pos[1] + y, pos[2] + sz),
                    ]
        lo, hi = np.min(corners, 0), np.max(corners, 0)
        if abs(lo[0] + hi[0]) > 1e-3 or abs(lo[1] + hi[1]) > 1e-3 or abs(lo[2]) > 1e-3:
            raise ValueError(f"{self.body}: parts must be centred on the footprint, from z=0")
        self.size = [float(v) for v in hi - lo]
        if self.free:
            # The collision box decides what the hand closes on and where the body rests.
            self.size = [float(v) for v in self.free["size"]]
        self.z_base = 0.0

    def mesh_name(self, asset, k):
        return f"{asset}_{k}" if self.scale == 1.0 else f"{asset}_x{round(self.scale * 100)}_{k}"

    @property
    def centre(self):
        return (self.x, self.y, self.z_base + self.size[2] / 2.0)


def outline_corners(plan: dict) -> list[list[float]]:
    """The outline's corners in order: `outline` is a [[x0, y0], [x1, y1]] rectangle, or a polygon
    of three or more corners."""
    outline = plan["outline"]
    if len(outline) == 2:
        (x0, y0), (x1, y1) = outline
        return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    if len(outline) < 3:
        raise ValueError(f"outline {outline} is neither a rectangle nor a polygon")
    return outline


def outline_bounds(plan: dict) -> tuple[tuple[float, float], tuple[float, float]]:
    """The outline's bounding box, ((x0, y0), (x1, y1)): the floor's and the map's extent."""
    xs, ys = zip(*outline_corners(plan), strict=True)
    return (float(min(xs)), float(min(ys))), (float(max(xs)), float(max(ys)))


def canonical(vx: float, vy: float) -> tuple[float, float]:
    """The one of v and -v that points along +x, or along +y when v is vertical."""
    return (-vx, -vy) if vx < -1e-12 or (abs(vx) <= 1e-12 and vy < 0.0) else (vx, vy)


def wall_frame(a: list[float], b: list[float]) -> tuple:
    """A wall line's frame, (origin, along, across): the line's point nearest the world origin and
    unit vectors along and across it. The same for either drawn direction, so a wall along x runs
    along +x and faces +y, and one along y runs along +y and faces +x."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length < 1e-9:
        raise ValueError(f"wall {a}-{b} has no length")
    ux, uy = canonical(dx / length, dy / length)
    nx, ny = canonical(-uy, ux)
    s = a[0] * ux + a[1] * uy
    return (a[0] - s * ux, a[1] - s * uy), (ux, uy), (nx, ny)


def wall_point(frame: tuple, along: float, across: float = 0.0) -> tuple[float, float]:
    """The point `along` the wall's line from its origin and `across` it, in world x-y."""
    (ox, oy), (ux, uy), (nx, ny) = frame
    return (ox + along * ux + across * nx, oy + along * uy + across * ny)


def wall_segments(plan):
    """Wall boxes along each centreline, at any angle, with the doorways cut out, and a lintel
    over each doorway.

    A segment is (frame, start, end, jambs): positions along the line's `wall_frame`, and `jambs`
    says which ends face a doorway, the only end faces left exposed.
    """
    corners = outline_corners(plan)
    lines = [[corners[i], corners[(i + 1) % len(corners)]] for i in range(len(corners))]
    lines += plan["walls"]
    thickness = plan["wall"]["thickness"]
    segments, lintels, used = [], [], set()
    for a, b in lines:
        frame = wall_frame(a, b)
        (ox, oy), (ux, uy), (nx, ny) = frame
        lo, hi = sorted(((a[0] - ox) * ux + (a[1] - oy) * uy, (b[0] - ox) * ux + (b[1] - oy) * uy))
        # Walls run half a thickness past their ends, so corners and junctions close.
        cuts = [(lo - thickness / 2.0, lo - thickness / 2.0, False)]
        for i, door in enumerate(plan["doorways"]):
            rx, ry = door["centre"][0] - ox, door["centre"][1] - oy
            along, across = rx * ux + ry * uy, rx * nx + ry * ny
            if abs(across) < 1e-6 and lo < along < hi and i not in used:
                cut = (along - door["width"] / 2.0, along + door["width"] / 2.0)
                cuts.append((*cut, True))
                lintels.append((frame, *cut, (False, False)))
                used.add(i)
        cuts.append((hi + thickness / 2.0, hi + thickness / 2.0, False))
        cuts.sort()
        for (_, start, door_before), (end, _, door_after) in zip(cuts, cuts[1:], strict=False):
            if end - start > 1e-6:
                segments.append((frame, start, end, (door_before, door_after)))
    if len(used) != len(plan["doorways"]):
        missing = [d["centre"] for i, d in enumerate(plan["doorways"]) if i not in used]
        raise ValueError(f"doorways not on any wall: {missing}")
    return segments, lintels


def shifted_walls(plan: dict, most: float, seed: int) -> dict:
    """`plan` with each wall moved square to itself by 0.05 m to `most` m, either way: what ends on a
    wall follows it, and its doorways move with it."""
    corners = outline_corners(plan)
    lines = [[corners[i], corners[(i + 1) % len(corners)]] for i in range(len(corners))]
    count = len(lines)
    lines += plan["walls"]
    chance = np.random.default_rng(seed)
    frames = [wall_frame(a, b) for a, b in lines]
    # Walls on one line are one wall, drawn in pieces.
    by_line = {}
    for frame in frames:
        line = tuple(np.round([*frame[0], *frame[2]], 6) + 0.0)
        by_line.setdefault(line, chance.uniform(0.05, most) * chance.choice([-1.0, 1.0]))
    shifts = np.array([by_line[tuple(np.round([*f[0], *f[2]], 6) + 0.0)] for f in frames])

    def across(frame, point):
        return float(np.dot(np.subtract(point, frame[0]), frame[2]))

    def moved(i, point):
        """`point` of wall i, where the shifted wall meets the one it ends on."""
        ends_on = [
            j
            for j, frame in enumerate(frames)
            if abs(across(frame, point)) < 1e-6 and abs(np.dot(frame[2], frames[i][2])) < 0.99
        ]
        walls = [i, *ends_on[:1]]
        normals = np.array([frames[j][2] for j in walls])
        # The least step that puts the point on both shifted lines.
        step = np.linalg.pinv(normals) @ shifts[walls]
        return [float(v) for v in np.add(point, step)]

    walls = [[moved(i, a), moved(i, b)] for i, (a, b) in enumerate(lines)]
    doorways = []
    for door in plan["doorways"]:
        wall = next(i for i, f in enumerate(frames) if abs(across(f, door["centre"])) < 1e-6)
        centre = np.add(door["centre"], shifts[wall] * np.array(frames[wall][2]))
        doorways.append({**door, "centre": [float(v) for v in centre]})
    return {
        **plan,
        "outline": [a for a, _ in walls[:count]],
        "walls": walls[count:],
        "doorways": doorways,
    }


def widest_place(corners: list) -> np.ndarray:
    """The point of a room farthest from its walls, to 0.1 m: where its name goes on a plan."""
    low = np.min(corners, axis=0)
    cells = Image.new("1", tuple(int(v) for v in np.ceil((np.max(corners, axis=0) - low) * 10) + 3))
    ImageDraw.Draw(cells).polygon([tuple((np.array(c) - low) * 10 + 1) for c in corners], fill=1)
    away = ndimage.distance_transform_edt(np.asarray(cells))
    # The middle of the widest places, near one of them: a corridor has many.
    rows, columns = np.nonzero(away >= away.max() - 0.5)
    nearest = np.argmin((rows - rows.mean()) ** 2 + (columns - columns.mean()) ** 2)
    return low + (np.array([columns[nearest], rows[nearest]]) - 1) / 10.0


def drawing_svg(plan: dict) -> str:
    """The world's floor plan as a drawing: walls, the swing of each door, and each room's name."""
    scale, margin = 100.0, 0.6
    (x0, y0), (x1, y1) = outline_bounds(plan)
    width, height = (x1 - x0 + 2 * margin) * scale, (y1 - y0 + 2 * margin) * scale

    def at(x, y):
        return (x - x0 + margin) * scale, (y1 + margin - y) * scale

    def point(x, y):
        return "{:.1f},{:.1f}".format(*at(x, y))

    half = plan["wall"]["thickness"] / 2.0
    segments, lintels = wall_segments(plan)
    parts = []
    for frame, start, end, _ in segments:
        box = [(start, -half), (end, -half), (end, half), (start, half)]
        points = " ".join(point(*wall_point(frame, *corner)) for corner in box)
        parts.append(f'<polygon points="{points}" fill="#222"/>')
    for frame, start, end, _ in lintels:
        hinge, leaf, latch = (
            point(*wall_point(frame, along, across))
            for along, across in ((start, half), (start, half + end - start), (end, half))
        )
        radius = f"{(end - start) * scale:.1f}"
        sweep = int(np.cross([*frame[1], 0], [*frame[2], 0])[2] > 0)
        parts.append(
            f'<path d="M{hinge} L{leaf} A{radius},{radius} 0 0 {sweep} {latch}" fill="none" '
            'stroke="#aaa" stroke-width="2"/>'
        )
    for room in plan["rooms"]:
        x, y = at(*widest_place(outline_corners({"outline": room.get("polygon") or room["rect"]})))
        parts.append(
            f'<text x="{x:.1f}" y="{y:.1f}" font-family="sans-serif" font-size="26" '
            f'text-anchor="middle" fill="#333">{room["name"]}</text>'
        )
    return "\n".join(
        [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{width:.0f}" height="{height:.0f}" '
            f'viewBox="0 0 {width:.0f} {height:.0f}">',
            '<rect width="100%" height="100%" fill="#fff"/>',
            *parts,
            "</svg>\n",
        ]
    )


def face_xml(x, y, nx, ny, half_w, half_h, zc):
    # A plane faces its local +z; x = up x normal and y = up give that.
    return (
        f'pos="{fmt(x, y, zc)}" xyaxes="{fmt(-ny, nx, 0, 0, 0, 1)}" '
        f'size="{fmt(half_w, half_h, FACE_GRID_M)}"'
    )


def wall_faces(segment, thickness, z_lo, z_hi):
    """Plane geoms over a wall box's exposed vertical faces: MuJoCo's box texturing smears a 2D
    texture across vertical faces, and a plane maps it by its own x-y."""
    frame, start, end, jambs = segment
    (ux, uy), (nx, ny) = frame[1], frame[2]
    mid, half_len = (start + end) / 2, (end - start) / 2
    half_h, zc = (z_hi - z_lo) / 2, (z_hi + z_lo) / 2
    faces = []  # (centre x, centre y, outward normal x, y, half width)
    for side in (-1.0, 1.0):
        x, y = wall_point(frame, mid, side * (thickness / 2 + FACE_OFFSET_M))
        faces.append((x, y, side * nx, side * ny, half_len))
    for jamb, at, side in ((jambs[0], start, -1.0), (jambs[1], end, 1.0)):
        if jamb:
            x, y = wall_point(frame, at + side * FACE_OFFSET_M)
            faces.append((x, y, side * ux, side * uy, thickness / 2))
    return [face_xml(*face, half_h, zc) for face in faces]


def pillar_xml(i, pillar, height):
    """A free-standing column of the building, drawn like a wall: a group 2 box under textured
    planes on its four sides. Part of the structure, so not an object in the ground truth."""
    x, y = pillar["centre"]
    sx, sy = pillar["size"]
    yaw = float(pillar.get("yaw", 0.0))
    quat = "" if yaw % 360 == 0 else f' quat="{fmt(*yaw_quat(yaw))}"'
    lines = [
        f'    <geom name="pillar_{i}" class="apt_wall" pos="{fmt(x, y, height / 2)}" '
        f'size="{fmt(sx / 2, sy / 2, height / 2)}"{quat}/>'
    ]
    for (nx, ny), offset, half_w in (
        ((1.0, 0.0), sx / 2, sy / 2),
        ((-1.0, 0.0), sx / 2, sy / 2),
        ((0.0, 1.0), sy / 2, sx / 2),
        ((0.0, -1.0), sy / 2, sx / 2),
    ):
        nx, ny = rotate((nx, ny), yaw)
        at = (x + nx * (offset + FACE_OFFSET_M), y + ny * (offset + FACE_OFFSET_M))
        lines.append(
            f'    <geom class="apt_wall_face" {face_xml(*at, nx, ny, half_w, height / 2, height / 2)}/>'
        )
    return lines


def asset_path(asset_id, file, root):
    return f"{root}/{asset_id}/{file}"


def mean_colour(texture_id):
    with Image.open(ASSETS / texture_id / "diffuse.png") as image:
        return (np.asarray(image.convert("RGB"), np.float64).mean((0, 1)) / 255.0).tolist()


def assets_xml(props, plan, manifest, root):
    """Textures, materials and meshes for these props, plus the building's when `plan` is given."""
    lines = []
    tiling = {b["texture"] for prop in props for b in prop.boxes if "texture" in b}
    if plan:
        tiling |= {plan["floor"], plan["walls_texture"]}
        tiling |= {p["texture"] for p in plan["floor_patches"]}
    for tex in sorted(tiling):
        tile_w, tile_h = manifest[tex]["tile_m"]
        emission = (
            f' emission="{fmt(WALL_EMISSION)}"' if plan and tex == plan["walls_texture"] else ""
        )
        lines.append(
            f'    <texture name="{tex}" type="2d" file="{asset_path(tex, "diffuse.png", root)}"/>'
        )
        lines.append(
            f'    <material name="{tex}" texture="{tex}" texuniform="true" '
            f'texrepeat="{fmt(1.0 / tile_w, 1.0 / tile_h)}" specular="0.1" '
            f'shininess="0.1"{emission}/>'
        )
    if plan:
        wall = mean_colour(plan["walls_texture"])
        lines.append(
            f'    <material name="wall_flat" rgba="{fmt(*wall, 1)}" specular="0.1" '
            f'shininess="0.1" emission="{fmt(WALL_EMISSION)}"/>'
        )
    written = set()
    for asset_id, scale in sorted({(a, prop.scale) for prop in props for a, _, _ in prop.meshes}):
        scaled = f' scale="{fmt(scale, scale, scale)}"' if scale != 1.0 else ""
        for k, part in enumerate(manifest[asset_id]["parts"]):
            name = f"{asset_id}_{k}" if scale == 1.0 else f"{asset_id}_x{round(scale * 100)}_{k}"
            lines.append(
                f'    <mesh name="{name}" file="{asset_path(asset_id, part["mesh"], root)}"'
                f"{scaled}/>"
            )
            material = (
                f'    <material name="{name}" rgba="{fmt(*part["rgba"])}" '
                f'specular="{fmt(part["specular"])}" shininess="{fmt(part["shininess"])}"'
            )
            if "texture" in part:
                tex_name = f"{asset_id}_{part['texture'].removesuffix('.png')}"
                if tex_name not in written:
                    lines.append(
                        f'    <texture name="{tex_name}" type="2d" '
                        f'file="{asset_path(asset_id, part["texture"], root)}"/>'
                    )
                    written.add(tex_name)
                material += f' texture="{tex_name}"'
            lines.append(material + "/>")
    return lines


def prop_xml(prop, manifest):
    half_h = prop.size[2] / 2.0
    quat = "" if prop.yaw % 360 == 0 else f' quat="{fmt(*yaw_quat(prop.yaw))}"'
    lines = [f'    <body name="{prop.body}" pos="{fmt(*prop.centre)}"{quat}>']
    if prop.free:
        lines.append(f'      <freejoint name="{prop.body}_joint"/>')
    for asset, (px, py, pz), yaw in prop.meshes:
        part_quat = "" if yaw % 360 == 0 else f' quat="{fmt(*yaw_quat(yaw))}"'
        for k in range(len(manifest[asset]["parts"])):
            name = prop.mesh_name(asset, k)
            lines.append(
                f'      <geom class="apt_visual" mesh="{name}" material="{name}" '
                f'pos="{fmt(px, py, pz - half_h)}"{part_quat}/>'
            )
    for box in prop.boxes:
        pos = (box["pos"][0], box["pos"][1], box["pos"][2] - half_h)
        size = f'size="{fmt(*[s / 2 for s in box["size"]])}" pos="{fmt(*pos)}"'
        # A hidden box shapes a scanned container for physics; the mesh is what the camera sees.
        if box.get("hidden"):
            lines.append(f'      <geom class="apt_proxy" {size}/>')
            continue
        look = f'material="{box["texture"]}"' if "texture" in box else f'rgba="{fmt(*box["rgba"])}"'
        lines.append(f'      <geom class="apt_box" {size} {look}/>')
    if prop.free:
        # What the fingers close on and the weld carries; a box, since a cylinder on a box rocks.
        lines.append(
            f'      <geom class="apt_free" size="{fmt(*[s / 2 for s in prop.size])}" '
            f'mass="{fmt(prop.free["mass"])}"/>'
        )
    # Boxes collide and size the ground truth themselves; mesh-only props get a bounding box.
    elif not prop.boxes:
        size = list(prop.size)
        pos = ""
        if prop.proxy_height is not None:
            size[2] = float(prop.proxy_height)
            pos = f' pos="{fmt(0.0, 0.0, size[2] / 2 - half_h)}"'
        lines.append(f'      <geom class="apt_proxy" size="{fmt(*[s / 2 for s in size])}"{pos}/>')
    lines.append("    </body>")
    return lines


def scene_xml(plan, props, manifest, root):
    segments, lintels = wall_segments(plan)
    thickness, height = plan["wall"]["thickness"], plan["wall"]["height"]
    lintel_z = plan["wall"]["lintel"]
    (x0, y0), (x1, y1) = outline_bounds(plan)
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    extent = 0.5 * math.hypot(x1 - x0, y1 - y0)

    out = [
        f'<mujoco model="g1_{plan["name"]}_scene">',
        f"  <!-- Generated by tools/build_world.py from worlds/{plan['name']}.yaml; edit that",
        "       and regenerate. Staged next to the vendored g1_29dof.xml at launch, which also",
        "       swaps @GROVE_ASSETS@ for the asset directory (workspace/assets, fetched by",
        "       tools/world_assets.py).",
        "       The LiDAR sweep sees group 2 only. Walls and floor are group 2 primitives, with",
        "       textured group 1 planes over the wall faces for the camera. Each prop is a static",
        "       body: textured meshes in group 1 for the camera, and a group 2 bounding box that",
        "       the LiDAR hits, the robot collides with and the ground truth is sized from. The",
        "       box is never drawn: mj_ray tests its material's alpha, which is 1, while the",
        "       renderer skips any geom whose own rgba alpha is 0. -->",
        "",
        '  <include file="g1_29dof.xml"/>',
        "",
        f'  <statistic center="{fmt(cx, cy, 1.0)}" extent="{fmt(round(extent, 1))}"/>',
        "",
        "  <visual>",
        '    <headlight diffuse="0.35 0.35 0.35" ambient="0.3 0.3 0.3" specular="0.1 0.1 0.1"/>',
        '    <rgba haze="0.15 0.2 0.25 1"/>',
        '    <global azimuth="120" elevation="-35" offwidth="1920" offheight="1080"/>',
        '    <quality shadowsize="4096"/>',
        "  </visual>",
        "",
        "  <default>",
        '    <default class="apt_visual">',
        f'      <geom type="mesh" group="{MESH_GROUP}" contype="0" conaffinity="0"/>',
        "    </default>",
        '    <default class="apt_proxy">',
        f'      <geom type="box" group="{LIDAR_GROUP}" contype="1" conaffinity="1" '
        'material="proxy" rgba="0.9 0.5 0.1 0"/>',
        "    </default>",
        '    <default class="apt_free">',
        f'      <geom type="box" group="{LIDAR_GROUP}" contype="3" conaffinity="3" '
        'friction="1 0.005 0.0001" material="proxy" rgba="0.9 0.5 0.1 0"/>',
        "    </default>",
        '    <default class="apt_box">',
        f'      <geom type="box" group="{LIDAR_GROUP}" contype="1" conaffinity="1"/>',
        "    </default>",
        '    <default class="apt_wall">',
        f'      <geom type="box" group="{LIDAR_GROUP}" contype="1" conaffinity="1" '
        'material="wall_flat"/>',
        "    </default>",
        '    <default class="apt_wall_face">',
        f'      <geom type="plane" group="{MESH_GROUP}" contype="0" conaffinity="0" '
        f'material="{plan["walls_texture"]}"/>',
        "    </default>",
        "  </default>",
        "",
        "  <asset>",
        '    <texture type="skybox" builtin="gradient" rgb1="0.55 0.65 0.8" rgb2="0.15 0.2 0.3"',
        '             width="512" height="3072"/>',
        '    <material name="proxy" rgba="1 1 1 1"/>',
        *assets_xml(props, plan, manifest, root),
        "  </asset>",
        "",
        "  <worldbody>",
        f'    <geom name="floor" type="plane" group="{LIDAR_GROUP}" pos="{fmt(cx, cy, 0)}" '
        f'size="{fmt((x1 - x0 + thickness) / 2, (y1 - y0 + thickness) / 2, 0.1)}" '
        f'material="{plan["floor"]}"/>',
    ]
    # Visual only: the robot's feet and the LiDAR find the plain floor under them. Planes, not
    # boxes, so they are lit on the same grid as the floor and show no seam.
    for i, patch in enumerate(plan["floor_patches"]):
        (px0, py0), (px1, py1) = patch["rect"]
        out.append(
            f'    <geom name="floor_patch_{i}" type="plane" group="{MESH_GROUP}" contype="0" '
            f'conaffinity="0" pos="{fmt((px0 + px1) / 2, (py0 + py1) / 2, 0.002)}" '
            f'size="{fmt((px1 - px0) / 2, (py1 - py0) / 2, 0.1)}" '
            f'material="{patch["texture"]}"/>'
        )
    out.append("")
    for light in plan["lights"]:
        shadow = "true" if light.get("shadow") else "false"
        diffuse = fmt(*[light["diffuse"]] * 3)
        if light.get("directional"):
            out.append(
                f'    <light name="{light["name"]}" directional="true" '
                f'dir="{fmt(*light["dir"])}" pos="{fmt(cx, cy, 6)}" diffuse="{diffuse}" '
                f'specular="0.1 0.1 0.1" castshadow="{shadow}"/>'
            )
        else:
            out.append(
                f'    <light name="{light["name"]}" pos="{fmt(*light["pos"])}" dir="0 0 -1" '
                f'cutoff="75" exponent="1" diffuse="{diffuse}" specular="0.1 0.1 0.1" '
                f'castshadow="{shadow}"/>'
            )
    out.append("")
    walls = [(s, 0.0, height) for s in segments] + [(s, lintel_z, height) for s in lintels]
    for i, (segment, z_lo, z_hi) in enumerate(walls):
        frame, start, end, _ = segment
        (ux, uy) = frame[1]
        mid, half_len = (start + end) / 2.0, (end - start) / 2.0
        pos = wall_point(frame, mid)
        # A wall along x or y is an unrotated box; any other turns by its line's angle.
        quat = ""
        if abs(uy) < 1e-12:
            size = (half_len, thickness / 2)
        elif abs(ux) < 1e-12:
            size = (thickness / 2, half_len)
        else:
            size = (half_len, thickness / 2)
            quat = f' quat="{fmt(*yaw_quat(math.degrees(math.atan2(uy, ux))))}"'
        out.append(
            f'    <geom name="wall_{i}" class="apt_wall" pos="{fmt(*pos, (z_lo + z_hi) / 2)}" '
            f'size="{fmt(*size, (z_hi - z_lo) / 2)}"{quat}/>'
        )
        for face in wall_faces(segment, thickness, z_lo, z_hi):
            out.append(f'    <geom class="apt_wall_face" {face}/>')
    for i, pillar in enumerate(plan.get("pillars", [])):
        out += pillar_xml(i, pillar, height)
    for room in plan["rooms"]:
        room_props = [p for p in props if p.room == room["id"]]
        if room_props:
            out += ["", f"    <!-- {room['name']} -->"]
            for prop in room_props:
                out += prop_xml(prop, manifest)
    out += [
        "",
        f'    <camera name="overview" pos="{fmt(cx, y0 - 9, 14)}" xyaxes="1 0 0 0 0.7 0.714" '
        'fovy="60"/>',
        "    <!-- Camera intrinsics only: the sensor sampler moves each to its mount in "
        "g1_description's",
        "         cameras.yaml every frame. -->",
        '    <camera name="d435i" mode="fixed" fovy="58" resolution="848 480" pos="0 0 1"/>',
        '    <camera name="chest_d435i" mode="fixed" fovy="58" resolution="848 480" pos="0 0 1"/>',
        "  </worldbody>",
    ]
    free = [prop.body for prop in props if prop.free]
    if free:
        # grasp_weld engages one while the thumb and another digit touch the body: the grasp is
        # real contact, the weld stands in for the friction the walking scene does not model.
        out += ["", "  <equality>"]
        for body in free:
            for side in ("left", "right"):
                out.append(
                    f'    <weld name="grasp_{side}_{body}" body1="{side}_hand_palm_link" '
                    f'body2="{body}" active="false"/>'
                )
        out.append("  </equality>")
    out += ["</mujoco>", ""]
    return "\n".join(out)


# Somebody in mid-stride, facing +x: capsules from one point to another with a radius, and ellipsoids
# at a point with half axes, each in the colour of what it is; metres, from the floor between the feet.
PERSON_COLOURS = {
    "skin": (0.86, 0.66, 0.53),
    "hair": (0.16, 0.10, 0.07),
    "top": (0.70, 0.16, 0.13),
    "trousers": (0.15, 0.20, 0.34),
    "shoes": (0.10, 0.10, 0.10),
    "eyes": (0.05, 0.05, 0.05),
}
PERSON = (
    ("shoes", (0.17, -0.10, 0.04), (0.33, -0.11, 0.04), 0.042),
    ("shoes", (-0.27, 0.10, 0.07), (-0.13, 0.11, 0.04), 0.042),
    ("trousers", (0.19, -0.10, 0.10), (0.11, -0.10, 0.50), 0.052),
    ("trousers", (-0.23, 0.10, 0.12), (-0.05, 0.10, 0.50), 0.052),
    ("trousers", (0.11, -0.10, 0.50), (0.00, -0.09, 0.90), 0.072),
    ("trousers", (-0.05, 0.10, 0.50), (0.00, 0.09, 0.90), 0.072),
    ("trousers", (0.00, -0.07, 0.94), (0.00, 0.07, 0.94), 0.095),
    ("top", (0.00, 0.00, 1.20), (0.115, 0.180, 0.300)),
    ("top", (0.00, -0.14, 1.40), (0.00, 0.14, 1.40), 0.068),
    ("top", (0.00, -0.20, 1.39), (-0.10, -0.23, 1.13), 0.046),
    ("top", (0.00, 0.20, 1.39), (0.10, 0.23, 1.13), 0.046),
    ("top", (-0.10, -0.23, 1.13), (-0.02, -0.21, 0.92), 0.038),
    ("top", (0.10, 0.23, 1.13), (0.24, 0.20, 0.98), 0.038),
    ("skin", (0.00, -0.21, 0.85), (0.045, 0.025, 0.060)),
    ("skin", (0.29, 0.19, 0.95), (0.060, 0.025, 0.045)),
    ("skin", (0.00, 0.00, 1.44), (0.01, 0.00, 1.54), 0.052),
    ("skin", (0.02, 0.00, 1.63), (0.095, 0.075, 0.115)),
    ("skin", (0.12, 0.00, 1.62), (0.020, 0.014, 0.018)),
    ("hair", (-0.01, 0.00, 1.665), (0.100, 0.083, 0.100)),
    ("eyes", (0.105, -0.032, 1.645), (0.010, 0.013, 0.008)),
    ("eyes", (0.105, 0.032, 1.645), (0.010, 0.013, 0.008)),
)
PERSON_BOX_M = (0.66, 0.52, 1.77)


def person_xml(top: str | None) -> list[str]:
    """The shapes of a PERSON whose clothes are of colour `top`, from the middle of its box."""
    colours = PERSON_COLOURS | ({"top": top} if top else {})
    half = PERSON_BOX_M[2] / 2
    lines = []
    for part, at, *shape in PERSON:
        start = (at[0], at[1], at[2] - half)
        if len(shape) == 2:
            (x, y, z), radius = shape
            what = f'type="capsule" fromto="{fmt(*start, x, y, z - half)}" size="{fmt(radius)}"'
        else:
            what = f'type="ellipsoid" pos="{fmt(*start)}" size="{fmt(*shape[0])}"'
        lines.append(f'      <geom class="apt_shape" {what} rgba="{fmt(*colours[part], 1)}"/>')
    return lines


def actor_prop(actor: dict, manifest: dict) -> Prop:
    """An actor as a prop: a model whose front, facing -y, is turned to +x, the way actors walk, or
    the hidden box of a figure."""
    entry = {"body": actor["body"], "pose": [*actor["path"][0][:2], 0]}
    if actor.get("figure") == "person":
        middle = [0, 0, PERSON_BOX_M[2] / 2]
        return Prop(
            None,
            entry | {"boxes": [{"size": PERSON_BOX_M, "pos": middle, "hidden": True}]},
            manifest,
        )
    meshes = [{"asset": actor["asset"], "pos": [0, 0, 0], "yaw": 90}]
    return Prop(None, entry | {"meshes": meshes, "scale": actor.get("scale", 1.0)}, manifest)


def actors_xml(name: str, actors: list[dict], manifest: dict, root: str) -> tuple[str, list[Prop]]:
    """What walks through a world: mocap bodies, and the path of each for the simulator, which moves
    them (unitree_mujoco's scripted_motion.cc). Its names keep clear of the world's, whose props may
    be of the same models."""
    props = [actor_prop(actor, manifest) for actor in actors]
    lines = assets_xml(props, None, manifest, root)
    bodies = []
    for actor, prop in zip(actors, props, strict=True):
        first, *rest = prop_xml(prop, manifest)
        bodies.append(first.replace("<body ", '<body mocap="true" '))
        if "figure" in actor:
            bodies += person_xml(actor.get("top"))
        bodies += rest
    paths = [
        f'    <numeric name="path_{actor["body"]}" data="{int(actor["round"])}  '
        + "  ".join(fmt(*point) for point in actor["path"])
        + '"/>'
        for actor in actors
    ]
    out = [
        f'<mujoco model="g1_{name}_actors">',
        f"  <!-- Generated by tools/build_world.py from worlds/actors/{name}.yaml; edit that and",
        "       regenerate. sim.launch.py's actors:= stages it into any world. -->",
        "  <default>",
        '    <default class="apt_visual">',
        f'      <geom type="mesh" group="{MESH_GROUP}" contype="0" conaffinity="0"/>',
        "    </default>",
        '    <default class="apt_shape">',
        f'      <geom group="{MESH_GROUP}" contype="0" conaffinity="0"/>',
        "    </default>",
        '    <default class="apt_proxy">',
        f'      <geom type="box" group="{LIDAR_GROUP}" contype="1" conaffinity="1" '
        'material="proxy" rgba="0.9 0.5 0.1 0"/>',
        "    </default>",
        "  </default>",
        "",
        "  <asset>",
        '    <material name="proxy" rgba="1 1 1 1"/>',
        *lines,
        "  </asset>",
        "",
        "  <custom>",
        "    <!-- Goes round (1) or ends (0), then x, y, the wait there and the speed from there. -->",
        *paths,
        "  </custom>",
        "",
        "  <worldbody>",
        *bodies,
        "  </worldbody>",
        "</mujoco>",
        "",
    ]
    text = "\n".join(out).replace('"apt_', '"actor_').replace('"proxy"', '"actor_proxy"')
    for asset in {actor["asset"] for actor in actors if "asset" in actor}:
        text = re.sub(rf'"({re.escape(asset)}_[^"/]*)"', r'"actor_\1"', text)
    return text, props


def check_paths(world: str, actors: list[dict], props: list[Prop]) -> None:
    """Refuses a path that touches what the world's map shows."""
    meta = yaml.safe_load((MAPS / f"{world}.yaml").read_text())
    with Image.open(MAPS / meta["image"]) as image:
        occupied = np.asarray(image)[::-1] == OCCUPIED
    clearance = ndimage.distance_transform_edt(~occupied) * MAP_RESOLUTION_M
    for actor, prop in zip(actors, props, strict=True):
        points = [point[:2] for point in actor["path"]]
        points += points[:1] if actor["round"] else []
        for a, b in zip(points, points[1:], strict=False):
            for t in np.linspace(0.0, 1.0, max(2, int(math.dist(a, b) / MAP_RESOLUTION_M))):
                x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
                col = int((x - meta["origin"][0]) / MAP_RESOLUTION_M)
                row = int((y - meta["origin"][1]) / MAP_RESOLUTION_M)
                if clearance[row, col] < max(prop.size[:2]) / 2:
                    raise ValueError(
                        f"{actor['body']} would touch something at ({x:.2f}, {y:.2f}): "
                        f"{clearance[row, col]:.2f} m of room"
                    )


def build_actors(path: pathlib.Path, manifest: dict) -> None:
    """Writes mjcf/actors/<name>.xml from worlds/actors/<name>.yaml, tried in the world it is for."""
    plan = yaml.safe_load(path.read_text())
    text, props = actors_xml(path.stem, plan["actors"], manifest, PLACEHOLDER)
    check_paths(plan["world"], plan["actors"], props)
    scene = (BRINGUP / "mjcf" / f"g1_{plan['world']}_scene.xml").read_text()
    inner = text[text.index("  <default>") : text.rindex("</mujoco>")]
    model = mujoco.MjModel.from_xml_string(
        standalone(scene.replace("</mujoco>", inner + "</mujoco>"))
    )
    if model.nmocap != len(props):
        raise ValueError(f"{model.nmocap} mocap bodies for {len(props)} actors")
    (BRINGUP / "mjcf" / "actors" / f"{path.stem}.xml").write_text(text)
    print(", ".join(f"{p.body} {fmt(*p.size)} m" for p in props))


def standalone(xml):
    """The scene without the robot, with host asset paths: what compiles on the host. The welds
    go too: their palms are the robot's."""
    xml = re.sub(r"\n  <equality>.*?</equality>", "", xml, flags=re.S)
    return xml.replace('<include file="g1_29dof.xml"/>', "").replace(PLACEHOLDER, str(ASSETS))


def footprint_samples(prop):
    """Centre, corners and edge midpoints of the footprint, 10% inside, in world x-y."""
    hx, hy = 0.45 * prop.size[0], 0.45 * prop.size[1]
    local = [(0, 0)] + [(sx * hx, sy * hy) for sx in (-1, 0, 1) for sy in (-1, 0, 1) if sx or sy]
    return [(prop.x + dx, prop.y + dy) for dx, dy in (rotate(p, prop.yaw) for p in local)]


def rest_on_supports(props, plan, manifest):
    """Sets each supported prop's base height to the highest support surface under it."""
    by_body = {p.body: p for p in props}
    for prop in props:
        if not prop.on:
            # A height and nothing under it: it hangs on a wall.
            prop.z_base = float(prop.z_override or 0.0)
            continue
        support = by_body[prop.on]
        if support.on:
            raise ValueError(f"{prop.body}: supports must stand on the floor")
        if prop.z_override is not None:
            prop.z_base = float(prop.z_override)
            continue
        # The support alone, what the camera sees of it: a table's proxy top is its highest point,
        # not the surface under the cup.
        xml = "\n".join(
            [
                "<mujoco>",
                "  <asset>",
                *assets_xml([support], None, manifest, str(ASSETS)),
                "  </asset>",
                "  <default>",
                f'<default class="apt_visual"><geom type="mesh" group="{MESH_GROUP}"/></default>',
                f'<default class="apt_box"><geom type="box" group="{LIDAR_GROUP}"/></default>',
                '<default class="apt_proxy"><geom type="box" group="5"/></default>',
                "  </default>",
                "  <worldbody>",
                *prop_xml(support, manifest),
                "  </worldbody>",
                "</mujoco>",
            ]
        )
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        group = np.zeros(mujoco.mjNGROUP, np.uint8)
        group[[MESH_GROUP, LIDAR_GROUP]] = 1
        top = support.size[2] + 0.1
        heights = []
        for x, y in footprint_samples(prop):
            geom = np.array([-1], np.int32)
            dist = mujoco.mj_ray(
                model, data, np.array([x, y, top]), np.array([0.0, 0.0, -1.0]), group, 1, -1, geom
            )
            if dist >= 0:
                heights.append(top - dist)
        if not heights:
            raise ValueError(f"{prop.body} is not over {support.body}")
        prop.z_base = max(heights) + 0.001


def occupancy(model, data, plan):
    """What the 2D scan can see: the outline of every group 2 box reaching into the scan band.

    Walls, the counter and the prop proxies are all boxes, so this is exact; anything else in
    the LiDAR's group is refused rather than silently left off the map.
    """
    (x0, y0), (x1, y1) = outline_bounds(plan)
    origin = (x0 - MAP_MARGIN_M, y0 - MAP_MARGIN_M)
    width = int(round((x1 - x0 + 2 * MAP_MARGIN_M) / MAP_RESOLUTION_M))
    height = int(round((y1 - y0 + 2 * MAP_MARGIN_M) / MAP_RESOLUTION_M))
    centres_x = origin[0] + (np.arange(width) + 0.5) * MAP_RESOLUTION_M
    centres_y = origin[1] + (np.arange(height) + 0.5) * MAP_RESOLUTION_M
    grid = np.stack(np.meshgrid(centres_x, centres_y), -1)  # row 0 is the lowest y
    occupied = np.zeros((height, width), bool)
    lo, hi = SCAN_BAND_M
    for g in range(model.ngeom):
        if model.geom_group[g] != LIDAR_GROUP or model.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
            continue
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_BOX:
            raise ValueError(f"geom {g} in the LiDAR group is not a box; rasterise it too")
        pos, mat, half = data.geom_xpos[g], data.geom_xmat[g].reshape(3, 3), model.geom_size[g]
        reach = np.abs(mat[2]) @ half  # vertical half-extent, rotated
        if pos[2] + reach < lo or pos[2] - reach > hi:
            continue
        local = (grid - pos[:2]) @ mat[:2, :2]
        occupied |= (np.abs(local[..., 0]) <= half[0]) & (np.abs(local[..., 1]) <= half[1])

    # Free is whatever the spawn point connects to; anything walled off stays unknown, as it
    # would in a scanned map.
    labels, _ = ndimage.label(~occupied)
    free = labels == labels[spawn_cell(origin)]
    # So does what is behind a surface. Drawn solid, furniture is as good a match for a pose that
    # puts the scan inside it as for the right one, and AMCL drifts into it.
    outline = occupied & ndimage.binary_dilation(free, np.ones((3, 3), bool))
    return outline, free, origin, (centres_x, centres_y)


def spawn_cell(origin):
    return (int(-origin[1] / MAP_RESOLUTION_M), int(-origin[0] / MAP_RESOLUTION_M))


def write_map(occupied, free, origin, name):
    image = np.full(occupied.shape, UNKNOWN, np.uint8)
    image[free] = FREE
    image[occupied] = OCCUPIED
    image = image[::-1]  # PGM rows run from the top, i.e. the highest y
    with open(MAPS / f"{name}.pgm", "wb") as out:
        out.write(f"P5\n{image.shape[1]} {image.shape[0]}\n255\n".encode())
        out.write(image.tobytes())
    (MAPS / f"{name}.yaml").write_text(
        f"image: {name}.pgm\nmode: trinary\nresolution: {MAP_RESOLUTION_M}\n"
        f"origin: [{fmt(origin[0])}, {fmt(origin[1])}, 0]\nnegate: 0\n"
        # 205 is occupancy 0.196; a free threshold above that would serve unknown as free.
        "occupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )


def camera_rig():
    """Each camera's height, distance ahead of the pelvis and pitch on the standing robot."""
    mounts = yaml.safe_load(CAMERAS_YAML.read_text())
    if any(m["parent"] != "torso_link" for m in mounts.values()):
        raise ValueError(f"{CAMERAS_YAML}: every camera must mount on torso_link")
    return {
        name: {
            "height_m": round(TORSO_HEIGHT_M + m["xyz"][2], 3),
            "forward_m": round(m["xyz"][0], 3),
            "pitch_deg": round(math.degrees(m["rpy"][1]), 1),
        }
        for name, m in mounts.items()
    }


def reachable(occupied, free, origin):
    """The cells the standing robot can reach from the spawn point: free, ROBOT_RADIUS_M clear of
    anything in the scan, and connected to where it spawns."""
    clearance = ndimage.distance_transform_edt(~occupied) * MAP_RESOLUTION_M
    standable, _ = ndimage.label(free & (clearance >= ROBOT_RADIUS_M))
    spawn = standable[spawn_cell(origin)]
    if spawn == 0:
        raise ValueError("the robot cannot stand at the spawn point")
    return standable == spawn


def reach_by_room(plan, cells, free, origin):
    """The share of each room's free floor the standing robot can reach (`cells`), by room id. A
    small share is a room it can only look into, such as an alcove, or one furniture shuts it out
    of, such as a bed across the door."""
    shares = {}
    height, width = cells.shape
    for room in plan["rooms"]:
        polygon = room.get("polygon")
        if polygon is None:
            (x0, y0), (x1, y1) = room["rect"]
            polygon = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
        mask = Image.new("1", (width, height), 0)
        ImageDraw.Draw(mask).polygon(
            [
                ((x - origin[0]) / MAP_RESOLUTION_M, (y - origin[1]) / MAP_RESOLUTION_M)
                for x, y in polygon
            ],
            fill=1,
        )
        inside = np.asarray(mask, bool)
        floor = np.count_nonzero(free & inside)
        shares[room["id"]] = np.count_nonzero(cells & inside) / floor if floor else 0.0
    return shares


def observable(props, cells, centres, rig):
    """Whether some camera on the standing robot sees part of each prop, within DEPTH_RANGE_M,
    from somewhere the robot can stand (`cells`, the reachable mask). The robot turns, so only
    pitch and the 58 deg vertical field bound a camera: at distance d it sees heights from
    h - d tan(pitch + 29 deg) to h - d tan(pitch - 29 deg). The head's upper edge is below the
    horizon; the chest's is above."""
    cx, cy = centres
    rows, cols = np.nonzero(cells)
    stand = np.stack([cx[cols], cy[rows]], 1)
    half = math.radians(CAMERA_FOVY_DEG / 2.0)
    result = {}
    for prop in props:
        c, s = math.cos(math.radians(prop.yaw)), math.sin(math.radians(prop.yaw))
        rel = stand - (prop.x, prop.y)
        local = np.stack([c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]], 1)
        gap = np.maximum(np.abs(local) - np.array(prop.size[:2]) / 2.0, 0.0)
        distance = np.hypot(gap[:, 0], gap[:, 1])
        seen = False
        for camera in rig.values():
            height, pitch = camera["height_m"], math.radians(camera["pitch_deg"])
            d = np.maximum(distance - camera["forward_m"], 0.0)
            bottom = np.maximum(prop.z_base, height - d * math.tan(pitch + half))
            top = np.minimum(prop.z_base + prop.size[2], height - d * math.tan(pitch - half))
            # The visible part's nearest point to the camera decides the range.
            nearest_z = np.clip(height, bottom, np.maximum(bottom, top))
            in_range = np.hypot(d, nearest_z - height) <= DEPTH_RANGE_M
            seen = seen or bool(np.any((bottom <= top) & in_range))
        result[prop.body] = seen
    return result


def truth_yaml(plan, props, seen, rig):
    rooms = []
    for room in plan["rooms"]:
        if "polygon" in room:
            polygon = room["polygon"]
        else:
            (x0, y0), (x1, y1) = room["rect"]
            polygon = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
        rooms.append(
            {"id": room["id"], "name": room["name"], "type": room["type"], "polygon": polygon}
            # Parts of an open room that go by a type of their own too, such as its kitchen corner.
            | ({"uses": room["uses"]} if "uses" in room else {})
        )
    objects = []
    for prop in props:
        objects.append(
            {
                "body": prop.body,
                "label": prop.cls.replace("_", " "),
                "synonyms": list(plan["synonyms"].get(prop.cls, [])),
                "room": prop.room,
                "centre": [round(v, 4) for v in prop.centre],
                "size": [round(v, 4) for v in prop.size],
                "yaw": prop.yaw,
                "on": prop.on,
                "observable_from_standing": bool(seen[prop.body]),
                "asset": prop.asset or "+".join(sorted({a for a, _, _ in prop.meshes} | {"boxes"})),
            }
        )
    header = (
        f"# Ground truth for the {plan['name']} world, for scoring the semantic map and\n"
        f"# exploration. Generated by tools/build_world.py from {plan['name']}.yaml; do not edit.\n"
        "# World frame, which the committed map shares: the robot spawns at the origin. centre\n"
        "# and size are the prop's bounding box, the same one the simulator publishes; yaw is in\n"
        "# degrees. observable_from_standing: some part of it enters one of the standing robot's\n"
        "# cameras' views, within the world model's depth range, from a pose it can reach.\n"
    )
    body = {
        "world": plan["name"],
        "scene": f"g1_{plan['name']}_scene.xml",
        "cameras": {name: {**camera, "fovy_deg": CAMERA_FOVY_DEG} for name, camera in rig.items()},
        "depth_range_m": DEPTH_RANGE_M,
        "rooms": rooms,
        "doorways": plan["doorways"],
        "objects": objects,
    }
    return header + yaml.safe_dump(body, sort_keys=False, default_flow_style=None, width=100)


def sensor_yaml(props, name):
    """sim_sensors.yaml with object_bodies swapped for this world's props; every other line kept."""
    base = (BRINGUP / "config" / "sim_sensors.yaml").read_text().splitlines()
    start = base.index("object_bodies:")
    end = start + 1
    while end < len(base) and base[end].startswith("  "):
        end += 1
    header = [
        f"# world:={name}: sim_sensors.yaml with every prop tracked. Generated by",
        "# tools/build_world.py; edit sim_sensors.yaml and regenerate.",
    ]
    listing = ["object_bodies:"] + [f"  - {p.body}" for p in props]
    return "\n".join(header + base[:start] + listing + base[end:]) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--plan", type=pathlib.Path, default=BRINGUP / "worlds" / "apartment.yaml")
    parser.add_argument("--actors", type=pathlib.Path, help="worlds/actors/<name>.yaml, on its own")
    parser.add_argument("--draw", type=pathlib.Path, help="an SVG floor plan of the world, alone")
    parser.add_argument("--wall-shift", type=float, default=0.0, help="most a drawn wall is off, m")
    parser.add_argument("--seed", type=int, default=0, help="for --wall-shift")
    args = parser.parse_args()

    if args.draw:
        plan = yaml.safe_load(args.plan.read_text())
        if args.wall_shift > 0.0:
            plan = shifted_walls(plan, args.wall_shift, args.seed)
        args.draw.write_text(drawing_svg(plan))
        return
    manifest = yaml.safe_load((ASSETS / "manifest.yaml").read_text())["assets"]
    if args.actors:
        build_actors(args.actors, manifest)
        return
    plan = yaml.safe_load(args.plan.read_text())
    name = plan["name"]
    props = [
        Prop(room, entry, manifest) for room, entries in plan["props"].items() for entry in entries
    ]
    bodies = [p.body for p in props]
    if len(set(bodies)) != len(bodies):
        raise ValueError("duplicate body names")
    rest_on_supports(props, plan, manifest)

    xml = scene_xml(plan, props, manifest, PLACEHOLDER)
    (BRINGUP / "mjcf" / f"g1_{name}_scene.xml").write_text(xml)

    model = mujoco.MjModel.from_xml_string(standalone(xml))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    occupied, free, origin, centres = occupancy(model, data, plan)
    write_map(occupied, free, origin, name)

    rig = camera_rig()
    cells = reachable(occupied, free, origin)
    seen = observable(props, cells, centres, rig)
    (BRINGUP / "worlds" / f"{name}.truth.yaml").write_text(truth_yaml(plan, props, seen, rig))
    (BRINGUP / "config" / f"sim_sensors_{name}.yaml").write_text(sensor_yaml(props, name))

    print(
        f"{len(props)} props, {model.ngeom} geoms, {model.nmesh} meshes; map "
        f"{occupied.shape[1]}x{occupied.shape[0]}; unobservable: "
        f"{[b for b, s in seen.items() if not s]}; floor the standing robot reaches: "
        + ", ".join(
            f"{room} {share:.0%}"
            for room, share in reach_by_room(plan, cells, free, origin).items()
        )
    )


if __name__ == "__main__":
    main()
