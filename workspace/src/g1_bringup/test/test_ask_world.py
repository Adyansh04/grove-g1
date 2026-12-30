"""ask_world: which questions a world's truth makes, and which answers are right."""

import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
from ask_world import (  # noqa: E402
    Mapped,
    Question,
    parse_moves,
    questions,
    right,
    rooms_of,
    tally,
)

ROOMS = [
    {"id": "kitchen", "type": "kitchen", "polygon": [[0, 0], [4, 0], [4, 4], [0, 4]]},
    {"id": "bedroom", "type": "bedroom", "polygon": [[4, 0], [8, 0], [8, 4], [4, 4]]},
]


def thing(body, label, centre, *, room="kitchen", on=None, synonyms=(), seen=True):
    return {
        "body": body,
        "label": label,
        "synonyms": list(synonyms),
        "room": room,
        "centre": [*centre, 0.4],
        "size": [1.0, 0.5, 0.8],
        "yaw": 0.0,
        "on": on,
        "observable_from_standing": seen,
    }


TRUTH = {
    "rooms": ROOMS,
    "objects": [
        thing("table_1", "table", (1, 1), synonyms=["desk"]),
        thing("mug_1", "mug", (1, 1), on="table_1"),
        thing("mug_2", "mug", (6, 1), room="bedroom"),
        thing("cup_1", "cup", (6, 2), room="bedroom", synonyms=["mug"]),
        thing("hidden_1", "hidden", (2, 2), seen=False),
    ],
}


def mapped(id_="O1", x=0.0, y=0.0, *, room="", on="", label="table"):
    return Mapped(id_, x, y, room, on, label)


def ask(kind, moves="", elsewhere=()):
    return [q for q in questions(TRUTH, parse_moves(moves), list(elsewhere)) if q.kind == kind]


def answer(question, found, rooms=None, came_from=None):
    return right(question, found, rooms or {}, lambda _: came_from or [])[0]


def test_only_things_the_robot_can_see_are_asked_about():
    assert [q.label for q in ask("exists")] == ["cup", "mug", "table"]
    assert [q.label for q in ask("where")] == ["cup", "table"], "two mugs: which one is unclear"


def test_absent_things_go_by_none_of_the_words_used_here():
    assert [q.label for q in ask("absent", elsewhere=["desk", "forklift", "mug"])] == ["forklift"]


def test_a_count_allows_for_what_goes_by_the_same_word():
    mugs = next(q for q in ask("count") if q.label == "mug")
    assert mugs.answer == (2, 3)
    found = [mapped(f"O{i}", label="mug") for i in range(3)]
    assert answer(mugs, found[:2]) and answer(mugs, found)
    assert not answer(mugs, found[:1])


def test_what_only_sounds_like_the_word_is_not_counted():
    # The search for "mug" brings these too.
    alike = [mapped("O7", label="mug tree"), mapped("O8", label="cup")]
    mugs = next(q for q in ask("count") if q.label == "mug")
    assert answer(mugs, [mapped("O1", label="mug"), mapped("O2", label="mug"), *alike])
    assert not answer(mugs, [mapped("O1", label="mug"), *alike])
    table = next(q for q in ask("exists") if q.label == "table")
    assert answer(table, [mapped(label="desk")]), "its synonym"
    assert not answer(table, [mapped(label="table lamp")])
    (jack,) = ask("absent", elsewhere=["pallet jack"])
    assert answer(jack, [mapped(label="pallet")])
    assert not answer(jack, [mapped(label="pallet jack")])


def test_a_room_goes_by_every_word_for_it():
    rooms = [
        {"id": "a", "type": "living_room", "uses": [{"type": "kitchen", "rect": [[0, 0], [2, 2]]}]},
        {"id": "b", "type": "storage"},
    ]
    truth = {"rooms": rooms}
    sofa, stove = ({"room": "a", "centre": [x, 1, 0]} for x in (5, 1))
    assert rooms_of(truth, sofa) == ("living room",)
    assert rooms_of(truth, stove) == ("living room", "kitchen")
    assert "storage room" in rooms_of(truth, {"room": "b", "centre": [0, 0, 0]})


def test_a_moved_thing_is_looked_for_in_its_new_place_and_room():
    moves = "table_1:5,0"
    (moved,) = ask("moved", moves)
    room = next(q for q in ask("room", moves) if q.label == "table")
    assert room.answer == ("bedroom",)
    new, old = mapped("O1", 6.1, 1.0, room="R2"), mapped("O2", 1.0, 1.1, room="R1")
    assert answer(moved, [new])
    assert not answer(moved, [new, old]), "it cannot stand in both places"
    assert not answer(moved, [old])
    assert not answer(moved, [])


def test_the_same_thing_has_come_from_where_it_stood():
    (same,) = ask("same", "table_1:5,0")
    new = mapped("O1", 6.1, 1.0, room="R2")
    assert answer(same, [new], came_from=[(1.0, 1.0)])
    assert not answer(same, [new], came_from=[(3.0, 3.0)])
    assert not answer(same, [new])


def test_what_left_the_building_is_gone():
    (gone,) = ask("gone", "table_1:50,0")
    assert not ask("moved", "table_1:50,0")
    assert "table" not in [q.label for q in ask("exists", "table_1:50,0")]
    assert answer(gone, []) and not answer(gone, [mapped("O1", 1.0, 1.0, room="R1")])


@pytest.mark.parametrize(
    ("kind", "label", "said", "is_right"),
    [
        ("room", "table", mapped("O1", 1, 1, room="R1"), True),
        ("room", "table", mapped("O1", 1, 1, room="R9"), False),
        ("where", "table", mapped("O1", 1.8, 1, room="R1"), True),
        ("where", "table", mapped("O1", 2.0, 1, room="R1"), False),
        ("where", "table", mapped("O1", 1, 1.7, room="R1"), False),
    ],
)
def test_rooms_and_places(kind, label, said, is_right):
    question = next(q for q in ask(kind) if q.label == label)
    assert answer(question, [said], rooms={"R1": "kitchen"}) is is_right


def test_what_a_thing_rests_on_may_go_by_another_word():
    question = Question("on", "", "mug", ("table", "desk"))
    assert answer(question, [mapped(on="desk", label="mug")])
    assert not answer(question, [mapped(label="mug")])
    assert not answer(question, [])


def test_what_a_thing_stands_on_is_not_asked_once_only_one_of_them_moved():
    truth = {"rooms": ROOMS, "objects": [TRUTH["objects"][0], TRUTH["objects"][1]]}

    def on(moves):
        return [q for q in questions(truth, parse_moves(moves), []) if q.kind == "on"]

    assert len(on("")) == 1
    assert len(on("table_1:1,0;mug_1:1,0")) == 1, "it went with its table"
    assert not on("mug_1:1,0")
    assert not on("table_1:1,0")


def test_every_built_world_has_enough_questions():
    folder = os.path.join(HERE, "..", "worlds")
    for file in sorted(os.listdir(folder)):
        if file.endswith(".truth.yaml"):
            with open(os.path.join(folder, file)) as text:
                truth = yaml.safe_load(text)
            asked = questions(truth, {}, ["forklift", "toilet", "sofa", "sink", "bed", "crate"])
            assert 30 <= len(asked) <= 50, f"{file}: {len(asked)}"
            assert all(len(q.answer) > 0 for q in asked)


def test_the_tally_counts_by_kind():
    results = [{"kind": "where", "right": r} for r in (True, False, True)]
    assert tally(results) == {"where": (2, 3)}
