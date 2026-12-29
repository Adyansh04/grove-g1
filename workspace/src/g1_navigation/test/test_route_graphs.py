"""Each committed map has lanes for Nav2's route server: with room for the robot, and all in one piece."""

import json
import math
import os
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

MAPS = Path(os.environ["G1_NAVIGATION_CONFIG_DIR"]).parent / "maps"
GRAPHS = Path(os.environ["G1_ROUTE_GRAPHS_DIR"])
ROBOT_RADIUS_M = 0.45


@pytest.mark.parametrize("name", sorted(path.stem for path in MAPS.glob("*.yaml")))
def test_every_lane_fits_the_robot_and_all_are_one(name):
    meta = yaml.safe_load((MAPS / f"{name}.yaml").read_text())
    picture = cv2.imread(str(MAPS / meta["image"]), cv2.IMREAD_GRAYSCALE)
    resolution, origin = meta["resolution"], meta["origin"]
    free = np.flipud(1.0 - picture / 255.0 < meta["free_thresh"]).astype(np.uint8)
    clearance = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * resolution
    features = json.loads((GRAPHS / f"{name}.geojson").read_text())["features"]
    places = [f for f in features if f["geometry"]["type"] == "Point"]
    lanes = [f for f in features if f["geometry"]["type"] != "Point"]
    assert len(places) > 10

    joined = {f["properties"]["id"]: set() for f in places}
    for lane in lanes:
        start, end = lane["geometry"]["coordinates"][0]
        steps = max(1, round(math.dist(start, end) / (0.5 * resolution)))
        for n in range(steps + 1):
            x, y = (a + (b - a) * n / steps for a, b in zip(start, end, strict=True))
            row, col = int((y - origin[1]) / resolution), int((x - origin[0]) / resolution)
            # A lane runs between cell centres: a point of it lies up to a cell nearer.
            assert clearance[row, col] >= ROBOT_RADIUS_M - resolution, (name, start, end)
        ends = lane["properties"]
        joined[ends["startid"]].add(ends["endid"])

    first = places[0]["properties"]["id"]
    reached, waiting = {first}, [first]
    while waiting:
        for other in joined[waiting.pop()] - reached:
            reached.add(other)
            waiting.append(other)
    assert len(reached) == len(places)
