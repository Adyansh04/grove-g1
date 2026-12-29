"""sim.launch.py's actors:=<name>: what walks through a world, from worlds/actors to the staged scene."""

import importlib.util
import pathlib
import re

import pytest
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
PLANS = sorted((PACKAGE / "worlds" / "actors").glob("*.yaml"))


@pytest.fixture(scope="module")
def sim_launch():
    spec = importlib.util.spec_from_file_location(
        "sim_launch", PACKAGE / "launch" / "sim.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.ACTORS_DIR = str(PACKAGE / "mjcf" / "actors")
    return module


@pytest.mark.parametrize("plan", PLANS, ids=lambda path: path.stem)
def test_a_plan_and_its_scene_say_the_same(sim_launch, plan):
    """Edited without tools/build_world.py --actors, a plan would change nothing in the simulator."""
    actors = yaml.safe_load(plan.read_text())["actors"]
    assert sim_launch._actor_bodies(plan.stem) == [actor["body"] for actor in actors]
    scene = (PACKAGE / "mjcf" / "actors" / f"{plan.stem}.xml").read_text()
    for actor in actors:
        path = re.search(rf'name="path_{actor["body"]}" data="([^"]+)"', scene)
        numbers = [float(n) for n in path.group(1).split()]
        wanted = [float(actor["round"]), *(float(v) for point in actor["path"] for v in point)]
        assert numbers == pytest.approx(wanted, abs=1e-3)


def test_an_unknown_name_is_refused_with_the_known_ones(sim_launch):
    with pytest.raises(RuntimeError, match="apartment_cart, apartment_person"):
        sim_launch._actors_file("nobody")


def test_a_scene_takes_its_actors_in(sim_launch, tmp_path):
    source, target = tmp_path / "scene.xml", tmp_path / "staged.xml"
    source.write_text("<mujoco>\n</mujoco>\n")
    sim_launch._stage_file(str(source), str(target), "dex3", include="walking.xml")
    assert '<include file="walking.xml"/>' in target.read_text()
