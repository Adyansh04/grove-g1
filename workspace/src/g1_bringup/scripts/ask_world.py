#!/usr/bin/env python3
"""Asks canopy questions about a simulated world and scores its answers against the world's truth.

Is there one, how many, which room, where, on what, and, for what was moved before the run, where
it is now and whether it is known for the same thing. The questions come from
worlds/<world>.truth.yaml, so every built world has its own. The map must share the truth's frame,
as it does on the world's committed map (mode:=localization).

    ros2 run g1_bringup ask_world.py studio
    ros2 run g1_bringup ask_world.py studio --moved 'coffee_table_1:1.5,0;mug_1:1.5,0' --out a.json
    ros2 run g1_bringup ask_world.py studio --list
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import sys
from collections.abc import Callable
from pathlib import Path

import yaml

# How far past a thing's footprint its mapped centre may lie, m (as compare_truth.py matches).
MARGIN_M = 0.4
# Most questions of each kind, so that no one kind fills the set in a world with many things.
MOST = {"exists": 12, "absent": 8, "count": 8, "room": 8, "where": 8, "on": 6}


# What a room of the truth's type may be called besides that.
ALSO_CALLED = {"storage": ("storage room", "warehouse"), "study": ("office",)}


@dataclasses.dataclass(frozen=True, slots=True)
class Question:
    """A question, and what the truth answers.

    ``answer`` is yes or no for ``exists`` and ``absent``, the least and most for ``count``, room
    types for ``room``, words for ``on``, and a footprint (x, y, size x, size y, yaw) for the rest.
    """

    kind: str
    text: str
    label: str
    answer: tuple
    #: What the things asked about go by: canopy's search also brings what only sounds like them.
    words: tuple[str, ...] = ()
    #: Where a moved thing stood before: its old footprint.
    before: tuple = ()


@dataclasses.dataclass(frozen=True, slots=True)
class Mapped:
    """An object as canopy answers with it."""

    id: str
    x: float
    y: float
    #: Its room's id.
    room: str
    #: The label of what it rests on; empty on the floor.
    on: str
    label: str


def inside(polygon: list[list[float]], x: float, y: float) -> bool:
    """Whether a point lies in a polygon."""
    hit = False
    for (x0, y0), (x1, y1) in zip(polygon, polygon[1:] + polygon[:1], strict=True):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            hit = not hit
    return hit


def near(footprint: tuple, x: float, y: float, margin: float = MARGIN_M) -> bool:
    """Whether a point lies on a footprint, or within ``margin`` metres of it."""
    cx, cy, size_x, size_y, yaw = footprint
    along = math.cos(yaw) * (x - cx) + math.sin(yaw) * (y - cy)
    across = -math.sin(yaw) * (x - cx) + math.cos(yaw) * (y - cy)
    return abs(along) <= size_x / 2 + margin and abs(across) <= size_y / 2 + margin


def footprint(thing: dict) -> tuple:
    return (*thing["centre"][:2], *thing["size"][:2], math.radians(thing["yaw"]))


def rooms_of(truth: dict, thing: dict) -> tuple[str, ...]:
    """The words that say rightly which room a thing is in.

    Its room's type, other words for that, and in an open room the type of the part it stands in.
    """
    room = next(room for room in truth["rooms"] if room["id"] == thing["room"])
    x, y = thing["centre"][:2]
    types = [room["type"]]
    for use in room.get("uses", []):
        (x0, y0), (x1, y1) = use["rect"]
        if x0 <= x <= x1 and y0 <= y <= y1:
            types.append(use["type"])
    words = [word for type_ in types for word in (type_, *ALSO_CALLED.get(type_, ()))]
    return tuple(dict.fromkeys(word.replace("_", " ") for word in words))


def parse_moves(text: str) -> dict[str, tuple[float, float]]:
    """``name:dx,dy[,dz];...``, as sim.launch.py's move_bodies takes it, in metres."""
    moves = {}
    for entry in filter(None, (part.strip() for part in text.split(";"))):
        name, _, offset = entry.partition(":")
        dx, dy, *_ = (float(v) for v in offset.split(","))
        moves[name.strip()] = (dx, dy)
    return moves


def spread(items: list, most: int) -> list:
    """At most ``most`` of the items, evenly spaced, so a long list is asked about throughout."""
    if len(items) <= most:
        return items
    return [items[i * len(items) // most] for i in range(most)]


def questions(
    truth: dict, moves: dict[str, tuple[float, float]], elsewhere: list[str]
) -> list[Question]:
    """The questions a world's truth can answer.

    Args:
        truth: The world's truth file, as built.
        moves: What was moved before the run, by body; a thing moved out of every room is gone.
        elsewhere: Labels of other worlds, to ask about what is not here.
    """
    here, moved, gone = [], [], []
    for thing in truth["objects"]:
        if not thing["observable_from_standing"]:
            continue
        old = footprint(thing)
        if thing["body"] in moves:
            dx, dy = moves[thing["body"]]
            x, y, z = thing["centre"]
            thing = thing | {"centre": [x + dx, y + dy, z]}
            room = next(
                (r["id"] for r in truth["rooms"] if inside(r["polygon"], x + dx, y + dy)), None
            )
            if room is None:
                gone.append((thing, old))
                continue
            thing["room"] = room
            moved.append((thing, old))
        here.append(thing)

    labels = sorted({thing["label"] for thing in here})
    words = {w for thing in truth["objects"] for w in (thing["label"], *thing["synonyms"])}
    of_label = {label: [t for t in here if t["label"] == label] for label in labels}
    alone = [things[0] for things in of_label.values() if len(things) == 1]
    names = {t["body"]: (t["label"], *t["synonyms"]) for t in truth["objects"]}
    # A synonym that is another thing's own label counts that thing, not this one.
    called = {
        label: tuple(
            dict.fromkeys(
                word
                for t in things
                for word in (label, *t["synonyms"])
                if word == label or word not in of_label
            )
        )
        for label, things in of_label.items()
    }

    asked = {
        "exists": [
            Question("exists", f"Is there a {label}?", label, (True,), called[label])
            for label in labels
        ],
        "absent": [
            Question("absent", f"Is there a {label}?", label, (False,), (label,))
            for label in sorted(set(elsewhere) - words)
        ],
        "count": [
            Question(
                "count",
                f"How many things called {label} are there?",
                label,
                # Something else that goes by the same word may be counted or not.
                (len(things), sum(label in (t["label"], *t["synonyms"]) for t in here)),
                called[label],
            )
            for label, things in of_label.items()
        ],
        "room": [
            Question("room", f"Which room is the {t['label']} in?", t["label"], rooms_of(truth, t))
            for t in alone
        ],
        "where": [
            Question("where", f"Where is the {t['label']}?", t["label"], footprint(t))
            for t in alone
        ],
        "on": [
            Question("on", f"What is the {t['label']} on?", t["label"], names[t["on"]])
            for t in alone
            # Moved without what it stood on, or that without it, it stands on something else now.
            if t["on"] and moves.get(t["body"]) == moves.get(t["on"])
        ],
    }
    out = [q for kind, qs in asked.items() for q in spread(qs, MOST[kind])]
    for thing, old in moved:
        label = thing["label"]
        out.append(
            Question("moved", f"Where is the {label} now?", label, footprint(thing), before=old)
        )
        out.append(
            Question("same", f"Is it the same {label}?", label, footprint(thing), before=old)
        )
    for thing, old in gone:
        label = thing["label"]
        out.append(Question("gone", f"Is the {label} still there?", label, old))
    return out


def right(
    question: Question,
    found: list[Mapped],
    room_types: dict[str, str],
    came_from: Callable[[str], list[tuple[float, float]]],
) -> tuple[bool, str]:
    """Whether what canopy found answers a question rightly, and its answer in words.

    Args:
        question: The question.
        found: The objects canopy finds for the question's label, best first.
        room_types: The type of each of canopy's rooms, by id.
        came_from: The places an object stood before, by its id, map frame, metres.
    """
    best = found[0] if found else None
    kind = question.kind
    named = [m for m in found if m.label in question.words]
    if kind in ("exists", "absent"):
        return bool(named) == question.answer[0], "yes" if named else "no"
    if kind == "count":
        least, most = question.answer
        return least <= len(named) <= most, str(len(named))
    if kind == "gone":
        left = [m for m in found if near(question.answer, m.x, m.y)]
        return not left, f"{left[0].id} is" if left else "no"
    if kind in ("moved", "same"):
        there = [m for m in found if near(question.answer, m.x, m.y)]
        still = [m for m in found if near(question.before, m.x, m.y)]
        if kind == "moved":
            said = ", ".join(f"{m.id} at ({m.x:.1f}, {m.y:.1f})" for m in found) or "nowhere"
            # A twin that stands where the moved one stood is no mistake of the move's.
            return bool(there) and not [m for m in still if m not in there], said
        known = [m for m in there if any(near(question.before, *p) for p in came_from(m.id))]
        return bool(known), f"{known[0].id} is" if known else "no"
    if best is None:
        return False, "not found"
    if kind == "room":
        said = room_types.get(best.room, "").replace("_", " ") or "no type"
        return said in question.answer, said
    if kind == "where":
        return near(question.answer, best.x, best.y), f"({best.x:.1f}, {best.y:.1f})"
    return best.on in question.answer, best.on or "the floor"


def tally(results: list[dict]) -> dict[str, tuple[int, int]]:
    """How many questions of each kind were answered rightly, and how many there were."""
    kinds: dict[str, tuple[int, int]] = {}
    for result in results:
        good, all_ = kinds.get(result["kind"], (0, 0))
        kinds[result["kind"]] = (good + result["right"], all_ + 1)
    return kinds


def ask(asked: list[Question], timeout_s: float) -> list[dict]:
    """Puts the questions to the running world model."""
    import rclpy
    from canopy_msgs.msg import RoomArray, WorldObject
    from canopy_msgs.srv import FindObjects, ObjectHistory
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile

    rclpy.init()
    node = Node("ask_world")
    room_types: dict[str, str] = {}

    def on_rooms(message: RoomArray) -> None:
        room_types.update({room.id: room.type for room in message.rooms})

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(RoomArray, "/canopy/rooms", on_rooms, latched)
    find = node.create_client(FindObjects, "/canopy/find_objects")
    history = node.create_client(ObjectHistory, "/canopy/object_history")

    def call(client: object, request: object) -> object:
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise RuntimeError(f"{client.srv_name} is not there")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
        if not future.done():
            raise RuntimeError(f"{client.srv_name} did not answer in {timeout_s:.0f} s")
        return future.result()

    def came_from(object_id: str) -> list[tuple[float, float]]:
        events = call(history, ObjectHistory.Request(query=object_id)).events
        return [
            (e.from_position.x, e.from_position.y)
            for e in events
            if e.id == object_id and e.kind in ("moved", "placed", "rode_along")
        ]

    labels: dict[str, str] = {}

    def look_up(label: str) -> list[Mapped]:
        reply = call(find, FindObjects.Request(query=label, max_results=50, include_stale=False))
        labels.update({o.id: o.label for o in reply.objects})
        for support in {o.support_id for o in reply.objects if o.support_id} - set(labels):
            named = call(find, FindObjects.Request(query=support, max_results=1))
            labels.update({o.id: o.label for o in named.objects})
        return [
            Mapped(
                o.id,
                o.pose.position.x,
                o.pose.position.y,
                o.room_id,
                labels.get(o.support_id, ""),
                o.label,
            )
            for o in reply.objects
            if o.state == WorldObject.STATE_ACTIVE
        ]

    results = []
    try:
        for q in asked:
            good, said = right(q, look_up(q.label), room_types, came_from)
            results.append({"kind": q.kind, "text": q.text, "right": good, "said": said})
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return results


def worlds_folder() -> Path:
    """The folder of the worlds' truth files: this package's, sourced or not."""
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory("g1_bringup"), "worlds")
    except (ImportError, LookupError):
        return Path(__file__).resolve().parents[1] / "worlds"


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("world", help="the simulated world, such as studio")
    parser.add_argument("--moved", default="", help="the run's move_bodies")
    parser.add_argument("--list", action="store_true", help="print the questions, ask nothing")
    parser.add_argument("--out", help="write every answer to this JSON file")
    parser.add_argument("--timeout", type=float, default=10.0, help="for each answer, seconds")
    args = parser.parse_args()

    folder = worlds_folder()
    truths = {
        file.name.removesuffix(".truth.yaml"): yaml.safe_load(file.read_text())
        for file in sorted(folder.glob("*.truth.yaml"))
    }
    if args.world not in truths:
        parser.error(f"no {args.world}.truth.yaml in {folder}; there is {', '.join(truths)}")
    elsewhere = [
        thing["label"]
        for name, truth in truths.items()
        if name != args.world
        for thing in truth["objects"]
    ]
    asked = questions(truths[args.world], parse_moves(args.moved), elsewhere)
    if args.list:
        for question in asked:
            print(f"{question.kind:7} {question.text}  {question.answer}")
        return 0
    results = ask(asked, args.timeout)
    for result in results:
        if not result["right"]:
            print(f"wrong  {result['kind']:7} {result['text']}  {result['said']}")
    kinds = tally(results)
    for kind, (good, all_) in kinds.items():
        print(f"{kind:7} {good:3} of {all_}")
    good = sum(g for g, _ in kinds.values())
    print(f"right: {good} of {len(results)} ({100 * good / max(1, len(results)):.0f} %)")
    if args.out:
        Path(args.out).write_text(json.dumps({"world": args.world, "answers": results}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
