"""Unit tests for the nav toy sim (examples/nav_toy_sim.py): the unicycle kinematics,
and the Dora Nav stand-in built on nav-base's FakeDoraNav (skipped without nav-base 0.2+)."""
from __future__ import annotations

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "examples"))

from nav_toy_sim import ToySim, make_toy_dora_nav, status_text  # noqa: E402


def _drive(sim: ToySim, steps: int = 2000, dt: float = 0.05) -> None:
    for _ in range(steps):
        sim.step(dt)
        if sim.status == "arrived":
            return


def test_goal_drives_to_target_and_arrives():
    sim = ToySim()
    sim.set_goal(2.0, 0.0)
    assert sim.status == "following"
    _drive(sim)
    assert sim.status == "arrived"
    assert math.hypot(sim.x - 2.0, sim.y - 0.0) < 0.15


def test_goal_reaches_offset_target():
    sim = ToySim()
    sim.set_goal(-1.5, 2.0)
    _drive(sim)
    assert sim.status == "arrived"
    assert math.hypot(sim.x + 1.5, sim.y - 2.0) < 0.15


def test_goal_heading_is_reached_after_the_position():
    sim = ToySim()
    sim.set_goal(1.0, 1.0, yaw=-math.pi / 2)
    _drive(sim)
    assert sim.status == "arrived"
    assert math.hypot(sim.x - 1.0, sim.y - 1.0) < 0.15
    assert abs(sim.theta + math.pi / 2) < 0.06


def test_turn_in_place():
    sim = ToySim()
    sim.set_goal(0.0, 0.0, yaw=math.pi)
    _drive(sim)
    assert sim.status == "arrived"
    assert (sim.x, sim.y) == (0.0, 0.0)
    assert abs(abs(sim.theta) - math.pi) < 0.06


def test_cancel_goes_idle_and_stops():
    sim = ToySim()
    sim.set_goal(5.0, 5.0)
    sim.step(0.05)
    sim.cancel()
    assert sim.status == "idle"
    x_before, y_before = sim.x, sim.y
    sim.step(0.05)
    assert (sim.x, sim.y) == (x_before, y_before)


def test_pose_is_json_friendly():
    sim = ToySim()
    sim.set_goal(1.0, 1.0)
    sim.step(0.05)
    p = sim.pose
    assert set(p) == {"x", "y", "theta"}
    assert all(isinstance(v, float) for v in p.values())


def test_status_text():
    assert status_text(None, armed=True, estop=False) == "idle"
    assert status_text(None, armed=False, estop=False) == "disarmed"
    assert status_text({"state": "ACTIVE", "reason": ""}, True, False) == "ACTIVE"
    assert status_text({"state": "CANCELED", "reason": "user"}, True, False) == "CANCELED (user)"
    assert status_text({"state": "ACTIVE", "reason": ""}, False, True).startswith("ESTOP")


# ---- the Dora Nav stand-in (needs nav-base >= 0.2 installed) ----

def _toy():
    fake_dora_nav = pytest.importorskip("nav_base_node.fake_dora_nav")
    if not hasattr(fake_dora_nav.FakeDoraNav, "drive"):
        pytest.skip("nav-base < 0.2: no FakeDoraNav.drive")
    toy = make_toy_dora_nav(port=0)
    toy.stop()  # handle() and step() need no server thread
    return toy


def test_toy_dora_nav_drives_a_goal_like_the_unicycle():
    toy = _toy()
    r = toy.handle({"cmd": "goal", "id": "g1", "x": 1.0, "y": 1.0, "yaw": math.pi / 2})
    assert (r["result"], r["goal_id"]) == ("ok", "g1")
    for _ in range(400):
        toy.step(0.05)
        if toy.goal["state"] != "ACTIVE":
            break
    assert toy.goal["state"] == "SUCCEEDED"
    assert math.hypot(toy.x - 1.0, toy.y - 1.0) < 0.15
    assert abs(toy.yaw - math.pi / 2) < 0.06
    st = toy.handle({"cmd": "status", "id": "s"})["status"]
    assert st["goal"]["state"] == "SUCCEEDED"
    assert (st["pose"]["x"], st["pose"]["y"]) == (toy.x, toy.y)


def test_toy_dora_nav_keeps_the_interface_rules():
    toy = _toy()
    assert toy.handle({"cmd": "arm", "id": "a"})["result"] == "not_allowed"
    toy.handle({"cmd": "goal", "id": "g1", "x": 3.0, "y": 0.0})
    toy.step(0.5)
    assert toy.handle({"cmd": "cancel", "id": "c"})["ok"] is True
    x = toy.x
    toy.step(1.0)
    assert toy.x == x  # canceled: no more motion
    toy.handle({"cmd": "estop", "id": "e"})
    assert toy.handle({"cmd": "goal", "id": "g2", "x": 0.0, "y": 0.0})["result"] == "estop_active"


def test_toy_dora_nav_follows_an_initial_pose():
    toy = _toy()
    toy.handle({"cmd": "initialpose", "id": "i", "x": 2.0, "y": 2.0, "yaw": 0.0})
    toy.handle({"cmd": "goal", "id": "g1", "x": 3.0, "y": 2.0})
    toy.step(0.5)
    assert 2.0 < toy.x < 3.0 and abs(toy.y - 2.0) < 1e-6
