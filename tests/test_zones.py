"""Zones from Python: spawn areas, goals, and a reset with a layout seed."""

from __future__ import annotations

import pytest

from sim2bot import Sim, UnsupportedError, Zone
from sim2bot.client import Reply

ZONE_METHODS = ["scene.get", "scene.reset", "zone.add", "zone.list", "zone.remove"]


class ZoneSim(Sim):
    """A Sim whose requests are recorded and answered per method."""

    def __init__(self, replies: dict, methods: list[str] | None = None) -> None:
        super().__init__()
        self.sent: list[dict] = []
        self.replies = replies
        self._scene = {
            "type": "scene",
            "robots": [{"index": 0, "id": "robot_k3j9x2", "name": "Franka Emika Panda", "dof": 7, "model": "franka-emika-panda"}],
            "app": {"protocol": 1, "requests": True, "robot_ids": True, "methods": methods or ZONE_METHODS},
        }

    def _request_raw(self, message: dict, timeout):  # type: ignore[override]
        self.sent.append(message)
        return Reply(self.replies.get(message.get("method"), {}))


GOAL = {"id": "zone_goal", "name": "basket goal", "role": "goal", "position": [0.42, -0.2, 0.37], "size": [0.3, 0.3, 0.15]}


def test_a_spawn_area_names_its_objects_and_how_they_turn():
    sim = ZoneSim({"zone.add": {"zone": {"id": "zone_a", "name": "Spawn area", "role": "spawn"}}})
    zone = sim.scene.add_zone(on="table", at=(0.4, 0.2), spawn=["apple", "can"], turn=45, size=(0.26, 0.3, 0.12))
    assert isinstance(zone, Zone) and zone.role == "spawn" and zone.name == "Spawn area"
    params = sim.sent[0]["params"]
    assert sim.sent[0]["method"] == "zone.add"
    assert params == {
        "role": "spawn",
        "on": "table",
        "at": [0.4, 0.2],
        "objects": ["apple", "can"],
        "turn": 45.0,
        "size": [0.26, 0.3, 0.12],
    }


def test_a_goal_wraps_an_object_and_reads_its_state_each_time():
    sim = ZoneSim({"zone.add": {"zone": GOAL}, "zone.list": {"zones": [{**GOAL, "met": True, "inside": True, "met_at": 4.25}]}})
    goal = sim.scene.add_zone("basket goal", around="basket", done_when=("apple", "inside"), hold=0.8)
    params = sim.sent[0]["params"]
    assert params == {"role": "goal", "name": "basket goal", "around": "basket", "done_when": "apple", "hold": 0.8}
    assert goal.met is True
    assert goal.met_at == 4.25
    assert sim.sent[-1]["method"] == "zone.list"


def test_around_without_done_when_is_a_mistake():
    sim = ZoneSim({})
    with pytest.raises(ValueError):
        sim.scene.add_zone(around="basket")
    assert sim.sent == []


def test_reset_with_a_seed_waits_and_returns_it():
    sim = ZoneSim({"scene.reset": {"seed": 7, "placed": ["obj_apple"], "missing": []}})
    assert sim.reset(seed=7) == 7
    assert sim.sent[0]["method"] == "scene.reset"
    assert sim.sent[0]["params"] == {"robot": "robot_k3j9x2", "seed": 7}


def test_reset_with_a_seed_needs_a_browser_that_has_zones():
    sim = ZoneSim({}, methods=["scene.get"])
    with pytest.raises(UnsupportedError):
        sim.reset(seed=1)


def test_zones_lists_and_finds_by_name():
    sim = ZoneSim({"zone.list": {"zones": [GOAL]}})
    assert [zone.name for zone in sim.scene.zones()] == ["basket goal"]
    assert sim.scene.zone("basket goal").id == "zone_goal"
