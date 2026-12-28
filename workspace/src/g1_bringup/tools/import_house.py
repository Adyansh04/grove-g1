#!/usr/bin/env python3
"""Turns a SceneSmith house into a world plan, worlds/<name>.yaml, for build_world.py.

SceneSmith's example houses (https://huggingface.co/datasets/nepfaff/scenesmith-example-scenes,
Apache 2.0) are generated homes with a MuJoCo scene each. The plan keeps the rooms and how every
thing stands in them, in larger rooms. build_world.py draws the walls again, with doors as wide as the robot needs, and
world_assets.py fetches each thing's meshes straight out of the house's archive, from the byte
ranges the plan holds.

Run once per house, by whoever adds one; it needs only numpy and PyYAML:

    python3 import_house.py scene_185.tar --name house_185
    python3 import_house.py scene_097.tar --name house_097 --roomier 1.5
"""

from __future__ import annotations

import argparse
import math
import pathlib
import re
import tarfile
from typing import NamedTuple
from xml.etree import ElementTree

import numpy as np
import yaml

WORLDS = pathlib.Path(__file__).resolve().parents[1] / "worlds"
# Two rooms' 5 cm walls back to back, and doors the 0.9 m wide robot walks through with Nav2.
WALL_M = 0.10
WALL_HEIGHT_M = 2.6
DOOR_M = 1.3
# The houses are furnished for people: a robot 0.9 m wide walks between the furniture only once the
# rooms are this much larger each way. The furniture keeps its size.
ROOMIER = 1.25
# Lamps and detectors hang from here up, above the cameras' views.
CEILING_M = 2.2
# A thing smaller than this in two directions, such as a pen, is a few pixels from where the robot
# stands.
SMALLEST_M = (0.07, 0.05)
# Flat on the floor, such as a rug: nothing to stand on or walk round.
FLAT_M = 0.03
# A lean under this is how the thing settled, not how it lies.
LEAN_DEG = 3.0
# The robot spawns at the plan's origin, this clear of everything.
SPAWN_CLEARANCE_M = 0.55

# Other words for a class, for scoring open-vocabulary answers.
SYNONYMS = {
    "accent_chair": ["armchair", "chair", "lounge chair"],
    "alarm_clock": ["clock", "digital clock"],
    "all_in_one_desktop_computer": ["computer", "monitor", "desktop computer"],
    "armchair": ["chair", "lounge chair"],
    "bathroom_canister": ["canister", "jar", "container"],
    "bathroom_vanity": ["vanity", "sink", "cabinet", "washbasin"],
    "bathing_bench": ["bench", "stool"],
    "bathtub": ["bath", "tub"],
    "bedroom_bench": ["bench", "ottoman"],
    "bed": ["double bed"],
    "business_laptop": ["laptop", "notebook computer", "computer"],
    "coffee_mug": ["mug", "cup"],
    "coffee_table": ["table", "low table"],
    "desk": ["writing desk", "table"],
    "desk_chair": ["office chair", "chair"],
    "digital_alarm_clock": ["alarm clock", "clock"],
    "dresser": ["chest of drawers", "cabinet", "drawers"],
    "filing_cabinet": ["file cabinet", "cabinet", "drawers"],
    "floor_cabinet": ["cabinet", "cupboard"],
    "floor_lamp": ["lamp", "standing lamp", "light"],
    "laundry_hamper": ["laundry basket", "hamper", "basket"],
    "literature_rack": ["magazine rack", "brochure stand", "rack", "shelf"],
    "lounge_chair": ["armchair", "chair"],
    "luggage_bench": ["bench", "luggage rack"],
    "nightstand": ["bedside table", "night table", "side table"],
    "office_chair": ["desk chair", "chair", "swivel chair"],
    "office_desk": ["desk", "table"],
    "planter": ["plant", "potted plant", "flower pot"],
    "potted_succulent_plant": ["plant", "potted plant", "succulent"],
    "reception_counter": ["reception desk", "counter", "desk"],
    "shower_screen": ["glass panel", "shower door"],
    "shower_tray": ["shower", "shower base"],
    "side_chair": ["chair", "visitor chair"],
    "side_table": ["end table", "table"],
    "sink_vanity": ["vanity", "sink", "cabinet", "washbasin"],
    "sofa": ["couch", "settee"],
    "storage_cabinet": ["cabinet", "cupboard"],
    "task_chair": ["office chair", "desk chair", "chair"],
    "toilet": ["wc", "lavatory"],
    "towel_ladder_rack": ["towel rack", "ladder", "rack"],
    "tv_unit": ["tv stand", "media console", "cabinet", "sideboard"],
    "vanity_cabinet": ["vanity", "sink", "cabinet", "washbasin"],
    "visitor_chair": ["chair", "side chair"],
    "wardrobe": ["closet", "armoire", "cupboard"],
    "whiteboard": ["white board", "board"],
    "writing_desk": ["desk", "table"],
}
# Pictures on walls go by many names.
PICTURE = re.compile(r"print|art|poster|painting|certificate|sign")
PICTURE_SYNONYMS = ["picture", "framed picture", "painting", "poster", "artwork", "print"]


class Room(NamedTuple):
    """A room's name and its floor rectangle, metres."""

    name: str
    x0: float
    y0: float
    x1: float
    y1: float


class Part(NamedTuple):
    """One visual mesh of a thing, placed in the thing's frame."""

    mesh: str
    texture: str
    rotation: np.ndarray
    offset: np.ndarray


class Thing(NamedTuple):
    """A thing in a room: where the centre of its footprint stands, and its bounding box."""

    room: str
    name: str
    parts: list[Part]
    x: float
    y: float
    z: float
    yaw_deg: float
    size: np.ndarray


def numbers(element: ElementTree.Element, key: str, default: str) -> np.ndarray:
    return np.array([float(v) for v in element.get(key, default).split()])


def rotation(quat: np.ndarray) -> np.ndarray:
    """The rotation matrix of a w-x-y-z quaternion."""
    w, x, y, z = quat / np.linalg.norm(quat)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def quaternion(matrix: np.ndarray) -> list[float]:
    """The w-x-y-z quaternion of a rotation matrix, w not negative."""
    w = math.sqrt(max(0.0, 1.0 + np.trace(matrix))) / 2.0
    if w > 1e-6:
        axis = [
            matrix[2, 1] - matrix[1, 2],
            matrix[0, 2] - matrix[2, 0],
            matrix[1, 0] - matrix[0, 1],
        ]
        return [w, *(a / (4.0 * w) for a in axis)]
    # Half a turn: the axis is the column of (R + I) that is longest.
    columns = matrix + np.eye(3)
    axis = columns[:, int(np.argmax(np.linalg.norm(columns, axis=0)))]
    return [0.0, *(axis / np.linalg.norm(axis))]


class House:
    """A house's archive: its scene, and where each file sits in it."""

    def __init__(self, archive: pathlib.Path) -> None:
        self.tar = tarfile.open(archive)
        self.members = {m.name.removeprefix("./"): m for m in self.tar if m.isfile()}
        self.scene = ElementTree.fromstring(self.read("mujoco/scene.xml"))
        self.meshes = {m.get("name"): m.get("file") for m in self.scene.iter("mesh")}
        textures = {t.get("name"): t.get("file") for t in self.scene.iter("texture")}
        self.textures = {
            m.get("name"): textures.get(m.get("texture")) for m in self.scene.iter("material")
        }
        self.bodies = self.scene.find("worldbody").findall("body")

    def read(self, name: str) -> bytes:
        return self.tar.extractfile(self.members[name]).read()

    def vertices(self, mesh: str) -> np.ndarray:
        lines = self.read(f"mujoco/meshes/{mesh}").split(b"\n")
        return np.array([line.split()[1:4] for line in lines if line.startswith(b"v ")], float)

    def place(self, file: str) -> list[object]:
        """A file of the meshes folder as a plan holds it: its name, first byte and length."""
        member = self.members[f"mujoco/meshes/{file}"]
        return [file, member.offset_data, member.size]

    def rooms(self) -> list[Room]:
        """The rooms, in order along x."""
        rooms = []
        for body in self.bodies:
            name = body.get("name").removeprefix("room_geometry_")
            if name == body.get("name"):
                continue
            floor = next(g for g in body.iter("geom") if "floor_collision" in g.get("name"))
            x, y, _ = numbers(body, "pos", "0 0 0")
            half_x, half_y, _ = numbers(floor, "size", "0 0 0")
            rooms.append(Room(name, x - half_x, y - half_y, x + half_x, y + half_y))
        rooms.sort(key=lambda r: r.x0)
        for left, right in zip(rooms, rooms[1:], strict=False):
            if abs(left.x1 - right.x0) > 0.01:
                raise ValueError(f"{left.name} and {right.name} do not share a wall along x")
        return rooms

    def door(self, left: Room, right: Room) -> float:
        """Where along y the opening between two neighbours is centred."""
        body = next(b for b in self.bodies if b.get("name") == f"room_geometry_{left.name}")
        y = numbers(body, "pos", "0 0 0")[1]
        ends = sorted(
            (y + numbers(g, "pos", "0 0 0")[1] - half, y + numbers(g, "pos", "0 0 0")[1] + half)
            for g in body.iter("geom")
            if "east_wall_collision" in g.get("name")
            for half in [numbers(g, "size", "0 0 0")[1]]
        )
        gaps = [(a, b) for (_, a), (b, _) in zip(ends, ends[1:], strict=False) if b - a > 0.5]
        if len(gaps) != 1:
            raise ValueError(f"{left.name} and {right.name}: {len(gaps)} doors between them")
        return sum(gaps[0]) / 2.0

    def parts(self, body: ElementTree.Element) -> list[Part]:
        """Every visual mesh of a body and the links in it, in the body's frame."""
        found = []

        def walk(element: ElementTree.Element, turn: np.ndarray, at: np.ndarray) -> None:
            for geom in element.findall("geom"):
                if geom.get("type") != "mesh" or geom.get("contype") != "0":
                    continue
                own = turn @ rotation(numbers(geom, "quat", "1 0 0 0"))
                offset = at + turn @ numbers(geom, "pos", "0 0 0")
                texture = self.textures.get(geom.get("material"))
                found.append(Part(self.meshes[geom.get("mesh")], texture, own, offset))
            for link in element.findall("body"):
                walk(
                    link,
                    turn @ rotation(numbers(link, "quat", "1 0 0 0")),
                    at + turn @ numbers(link, "pos", "0 0 0"),
                )

        walk(body, np.eye(3), np.zeros(3))
        return found

    def things(self, rooms: list[Room]) -> list[Thing]:
        """What stands, lies or hangs in the rooms, but for lamps on the ceiling, flat things on
        the floor, and things too small to see."""
        # The longest name first: a room's may begin another's.
        names = sorted((r.name for r in rooms), key=len, reverse=True)
        things = []
        for body in self.bodies:
            full = body.get("name")
            room = next((n for n in names if full.startswith(f"{n}_")), None)
            if room is None:
                continue
            at = numbers(body, "pos", "0 0 0")
            turn = rotation(numbers(body, "quat", "1 0 0 0"))
            yaw = math.atan2(turn[1, 0], turn[0, 0])
            c, s = math.cos(yaw), math.sin(yaw)
            upright = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
            lean = upright.T @ turn
            if math.degrees(math.acos(min(1.0, (np.trace(lean) - 1.0) / 2.0))) < LEAN_DEG:
                lean = np.eye(3)
            parts = [
                Part(p.mesh, p.texture, lean @ p.rotation, lean @ p.offset)
                for p in self.parts(body)
            ]
            if not parts:
                continue
            points = np.vstack([self.vertices(p.mesh) @ p.rotation.T + p.offset for p in parts])
            low, high = points.min(0), points.max(0)
            size = high - low
            foot = at + upright @ np.array([(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, low[2]])
            longest = sorted(size, reverse=True)
            if (
                foot[2] > CEILING_M
                or (foot[2] < 0.05 and size[2] < FLAT_M)
                or longest[0] < SMALLEST_M[0]
                or longest[1] < SMALLEST_M[1]
            ):
                continue
            # living_room_coffee_mug_0_s0_1 is a coffee_mug, bathroom_a5_notebook_0 a notebook.
            words = re.sub(r"_\d.*$", "", full.removeprefix(f"{room}_")).split("_")
            name = "_".join(w for w in words if w.isalpha())
            things.append(Thing(room, name, parts, *foot, math.degrees(yaw), size))
        return things


def spread(things: list[Thing], roomier: float) -> list[Thing]:
    """Each thing where it stands in rooms ``roomier`` times as large, what rests on another moved
    along with it."""
    out = []
    for thing in things:
        on = support(thing, things)
        anchor = thing if on is None else things[on]
        dx, dy = ((roomier - 1.0) * v for v in (anchor.x, anchor.y))
        out.append(thing._replace(x=thing.x + dx, y=thing.y + dy))
    return out


def footprint_gap(thing: Thing, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """How far each point is from a thing's footprint, 0 inside it."""
    c, s = math.cos(math.radians(thing.yaw_deg)), math.sin(math.radians(thing.yaw_deg))
    dx, dy = x - thing.x, y - thing.y
    along = np.abs(c * dx + s * dy) - thing.size[0] / 2
    across = np.abs(-s * dx + c * dy) - thing.size[1] / 2
    return np.hypot(np.maximum(along, 0.0), np.maximum(across, 0.0))


def spawn(rooms: list[Room], things: list[Thing]) -> tuple[float, float]:
    """The clearest point of the house, on a 5 cm grid."""
    best = (0.0, 0.0, 0.0)
    for room in rooms:
        x, y = np.meshgrid(np.arange(room.x0, room.x1, 0.05), np.arange(room.y0, room.y1, 0.05))
        gap = np.minimum.reduce([x - room.x0, room.x1 - x, y - room.y0, room.y1 - y]) - WALL_M / 2
        for thing in things:
            if thing.z < 1.5:
                gap = np.minimum(gap, footprint_gap(thing, x, y))
        at = np.unravel_index(int(np.argmax(gap)), gap.shape)
        best = max(best, (float(gap[at]), float(x[at]), float(y[at])))
    if best[0] < SPAWN_CLEARANCE_M:
        raise ValueError(f"no point of the house is {SPAWN_CLEARANCE_M} m clear")
    return round(best[1], 2), round(best[2], 2)


def support(thing: Thing, things: list[Thing]) -> int | None:
    """Which of `things` a thing rests on or in: the smallest that stands on the floor under it."""
    if thing.z < 0.05:
        return None
    under = [
        (other.size[0] * other.size[1], i)
        for i, other in enumerate(things)
        if other is not thing
        and other.z < 0.05
        and other.size[2] + 0.05 > thing.z
        and footprint_gap(other, np.array(thing.x), np.array(thing.y)) == 0.0
    ]
    return min(under)[1] if under else None


def corners(sides: list[tuple[float, float, float]]) -> list[tuple[float, float]]:
    """The corners of one side of a row of rooms, each side as (from x, to x, y): none where two
    rooms go on at the same depth."""
    line = [(sides[0][0], sides[0][2])]
    for (_, x, y), (_, _, after) in zip(sides, sides[1:], strict=False):
        if abs(after - y) > 0.01:
            line += [(x, y), (x, after)]
    return [*line, (sides[-1][1], sides[-1][2])]


def plan(house: House, name: str, number: str, roomier: float) -> dict:
    """The world plan: build_world.py's format, with where each asset sits in the archive."""
    small = house.rooms()
    neighbours = [(a.name, b.name) for a, b in zip(small, small[1:], strict=False)]
    doors = [roomier * house.door(a, b) for a, b in zip(small, small[1:], strict=False)]
    things = spread(house.things(small), roomier)
    rooms = [Room(r.name, *(roomier * v for v in r[1:])) for r in small]
    x0, y0 = spawn(rooms, things)

    def shift(x: float, y: float) -> list[float]:
        return [round(float(x) - x0, 3), round(float(y) - y0, 3)]

    top = corners([(r.x0, r.x1, r.y1) for r in rooms])
    bottom = corners([(r.x0, r.x1, r.y0) for r in rooms])
    counts: dict[str, int] = {}
    assets: dict[str, dict] = {}
    ids: dict[tuple, str] = {}
    bodies: list[str] = []
    props: dict[str, list[dict]] = {r.name: [] for r in rooms}
    for thing in things:
        counts[thing.name] = counts.get(thing.name, 0) + 1
        bodies.append(f"{thing.name}_{counts[thing.name]}")
    for thing, body in zip(things, bodies, strict=True):
        key = tuple((p.mesh, *np.round(p.rotation, 2).ravel()) for p in thing.parts)
        if key not in ids:
            taken = sum(a["class"] == thing.name for a in assets.values())
            ids[key] = f"ss{number}_{thing.name}" + (f"_{taken + 1}" if taken else "")
            assets[ids[key]] = {
                "class": thing.name,
                "scenesmith": int(number),
                "parts": [
                    {
                        "mesh": house.place(p.mesh),
                        **({"texture": house.place(p.texture)} if p.texture else {}),
                        "pos": [round(float(v), 4) for v in p.offset],
                        "quat": [round(float(v), 5) for v in quaternion(p.rotation)],
                    }
                    for p in thing.parts
                ],
            }
        entry = {
            "body": body,
            "asset": ids[key],
            "pose": [*shift(thing.x, thing.y), round(thing.yaw_deg, 1)],
        }
        on = support(thing, things)
        if on is not None:
            entry["support"] = bodies[on]
        if thing.z >= 0.05:
            entry["z"] = round(float(thing.z), 3)
        props[thing.room].append(entry)

    classes = sorted(counts)
    return {
        "name": name,
        "wall": {"thickness": WALL_M, "height": WALL_HEIGHT_M, "lintel": 2.1},
        "outline": [shift(*corner) for corner in top + bottom[::-1]],
        "rooms": [
            {
                "id": r.name,
                "name": r.name.replace("_", " "),
                "type": r.name,
                "rect": [shift(r.x0, r.y0), shift(r.x1, r.y1)],
            }
            for r in rooms
        ],
        "walls": [
            [shift(a.x1, max(a.y0, b.y0)), shift(a.x1, min(a.y1, b.y1))]
            for a, b in zip(rooms, rooms[1:], strict=False)
        ],
        "doorways": [
            {"between": list(names), "centre": shift(room.x1, y), "width": DOOR_M}
            for names, room, y in zip(neighbours, rooms, doors, strict=False)
        ],
        "floor": "tex_laminate_floor",
        "floor_patches": [
            {"texture": "tex_interior_tiles", "rect": [shift(r.x0, r.y0), shift(r.x1, r.y1)]}
            for r in rooms
            if r.name == "bathroom"
        ],
        "walls_texture": "tex_painted_plaster_wall",
        "lights": [
            {
                "name": "sun",
                "directional": True,
                "dir": [-0.35, 0.25, -0.9],
                "diffuse": 0.4,
                "shadow": True,
            },
            *(
                {
                    "name": r.name,
                    "pos": [*shift((r.x0 + r.x1) / 2, (r.y0 + r.y1) / 2), 2.5],
                    "diffuse": 0.35,
                }
                for r in rooms
            ),
        ],
        "synonyms": {
            c: SYNONYMS.get(c, PICTURE_SYNONYMS if PICTURE.search(c) else [])
            for c in classes
            if c in SYNONYMS or PICTURE.search(c)
        },
        "props": props,
        "assets": assets,
    }


HEADER = """\
# House {number} of SceneSmith's example scenes (Apache 2.0): {rooms}.
# It tests the semantic map on things and rooms nobody here arranged. Written by
# tools/import_house.py: the furniture stands as the house has it, in rooms {roomier} times as large
# each way and behind wider doors, for the robot. tools/build_world.py --plan worlds/{name}.yaml
# turns this into the world's other files.
#
# Metres and degrees, as in apartment.yaml; the robot spawns standing at the origin. A prop with a z
# and no support hangs on a wall. `assets` says where in the house's archive each mesh and texture
# is, as [file, first byte, length], which tools/world_assets.py fetches.

"""


class Plan(yaml.SafeDumper):
    """Writes a list used twice out twice, as a person would."""

    def ignore_aliases(self, data: object) -> bool:
        return True


def dump(value: dict) -> str:
    """The plan as YAML that reads like the hand-written ones: a line for each room, prop and
    asset."""
    lines = []
    for key, item in value.items():
        if key in ("props", "assets"):
            lines.append(f"\n{key}:")
            for name, entries in item.items():
                if key == "assets":
                    lines += flow(f"  {name}: ", entries)
                    continue
                lines.append(f"  {name}:")
                for entry in entries:
                    lines += flow("    - ", entry)
        elif isinstance(item, list) and item and isinstance(item[0], dict):
            lines.append(f"{key}:")
            for entry in item:
                lines += flow("  - ", entry)
        else:
            lines += flow(f"{key}: ", item)
    return "\n".join(lines) + "\n"


def flow(start: str, value: object) -> list[str]:
    """`value` in YAML's flow style after `start`, broken after commas at 100 columns."""
    text = yaml.dump(value, Dumper=Plan, default_flow_style=True, sort_keys=False, width=10**6)
    text = text.removesuffix("\n").removesuffix("\n...")
    lines, line = [], start
    for piece in re.split(r"(?<=, )", text):
        if len(line) + len(piece.rstrip()) > 100 and line != start:
            lines.append(line.rstrip())
            line = " " * (len(start) + 1)
        line += piece
    return [*lines, line]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("archive", type=pathlib.Path, help="the house's scene_<number>.tar")
    parser.add_argument("--name", required=True, help="the world's name, such as house_185")
    parser.add_argument("--out", type=pathlib.Path, default=WORLDS, help="where the plan goes")
    parser.add_argument(
        "--roomier", type=float, default=ROOMIER, help="how many times as large the rooms become"
    )
    args = parser.parse_args()
    number = re.fullmatch(r"scene_(\d+)", args.archive.stem).group(1)
    value = plan(House(args.archive), args.name, number, args.roomier)
    rooms = ", ".join(r["name"] for r in value["rooms"])
    header = HEADER.format(number=number, rooms=rooms, name=args.name, roomier=args.roomier)
    text = header + dump(value)
    (args.out / f"{args.name}.yaml").write_text(text)
    count = sum(len(entries) for entries in value["props"].values())
    print(f"{args.name}: {rooms}; {count} props of {len(value['assets'])} assets")


if __name__ == "__main__":
    main()
