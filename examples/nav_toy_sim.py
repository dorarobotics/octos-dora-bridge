#!/usr/bin/env python3
"""Kinematic toy sim for nav-base — a visual stand-in for Dora Nav.

nav-base (0.2+) drives Dora Nav through Dora Nav's navigation interface v1: JSON
over UDP to 127.0.0.1:9999 on the robot, no shared dora topics. This node serves
that interface — through nav-base's own ``FakeDoraNav``, so requests are handled
exactly as nav-base is tested against — and moves a unicycle: it turns toward the
goal, drives once facing it, then turns in place to the goal's heading. It starts
armed, as if a person at the robot had armed it (nav-base cannot arm it: the
application port refuses ``arm``).

Its dora outputs feed the viewers: ``pose``, ``status`` (the goal's state, or
``idle`` / ``disarmed`` / ``ESTOP``), ``obstacles`` (static, for the map view) and
``goal`` (when a new goal arrives or its state changes).

This is a TOY (no localization, planning, or collision) — its only job is to give
the nav-base verbs something visible to drive. ``ToySim`` is pure and unit-tested;
``make_toy_dora_nav`` needs nav-base installed; ``main()`` is the thin dora wrapper.
"""
from __future__ import annotations

import json
import math
import os
from typing import Any

MAX_LIN = 0.6          # m/s
MAX_ANG = 1.5          # rad/s
GOAL_TOL = 0.12        # m — "arrived" radius
YAW_TOL = 0.05         # rad — final-heading tolerance
HEADING_GATE = 0.35    # rad — only drive forward once roughly facing the goal

# A couple of static obstacles so the map view isn't empty. (x, y, radius)
DEFAULT_OBSTACLES = [
    {"x": 1.2, "y": 0.8, "radius": 0.25},
    {"x": 2.0, "y": -0.9, "radius": 0.3},
    {"x": -0.8, "y": 1.5, "radius": 0.2},
]


def _wrap(a: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def _clamp(v: float, limit: float) -> float:
    return max(-limit, min(limit, v))


class ToySim:
    """Unicycle-model kinematic toy. All motion goes through `step(dt)`."""

    def __init__(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.status = "idle"           # idle | following | arrived
        self._target: tuple[float, float, float | None] | None = None
        self._at_xy = False            # reached (x, y); now turning to the heading

    # ---- intents ----
    def set_goal(self, x: float, y: float, yaw: float | None = None) -> None:
        self._target = (x, y, yaw)
        self._at_xy = False
        self.status = "following"

    def cancel(self) -> None:
        self._target = None
        self.status = "idle"

    # ---- integration ----
    def step(self, dt: float) -> None:
        if self._target is None:
            return
        tx, ty, tyaw = self._target
        if not self._at_xy:
            dx, dy = tx - self.x, ty - self.y
            dist = math.hypot(dx, dy)
            if dist >= GOAL_TOL:
                ang_err = _wrap(math.atan2(dy, dx) - self.theta)
                self.theta = _wrap(self.theta + _clamp(ang_err, MAX_ANG * dt))
                if abs(ang_err) < HEADING_GATE:
                    step = min(MAX_LIN * dt, dist)
                    self.x += step * math.cos(self.theta)
                    self.y += step * math.sin(self.theta)
                return
            self._at_xy = True
        if tyaw is not None:
            err = _wrap(tyaw - self.theta)
            if abs(err) > YAW_TOL:
                self.theta = _wrap(self.theta + _clamp(err, MAX_ANG * dt))
                return
        self._target = None
        self.status = "arrived"

    @property
    def pose(self) -> dict[str, float]:
        return {"x": round(self.x, 4), "y": round(self.y, 4), "theta": round(self.theta, 4)}


def status_text(goal: dict[str, Any] | None, armed: bool, estop: bool) -> str:
    """The viewers' one-line status."""
    if estop:
        return "ESTOP (release at the robot)"
    if goal is None:
        return "idle" if armed else "disarmed"
    reason = goal.get("reason")
    return f"{goal['state']} ({reason})" if reason else str(goal["state"])


def make_toy_dora_nav(port: int = 9999, robot_id: str = "toy_sim") -> Any:
    """A Dora Nav stand-in on 127.0.0.1:``port``: nav-base's ``FakeDoraNav`` (the
    navigation interface v1) whose robot moves like a ``ToySim``. Call ``.start()``
    to serve, ``.step(dt)`` to move, ``.stop()`` to close. Needs nav-base >= 0.2."""
    from nav_base_node.fake_dora_nav import FakeDoraNav

    class ToyDoraNav(FakeDoraNav):  # type: ignore[misc]
        def __init__(self) -> None:
            super().__init__(port=port, robot_id=robot_id, auto_step=False)
            self.sim = ToySim()
            self._sim_goal: tuple[Any, ...] | None = None

        def drive(self, goal: dict[str, Any], dt: float) -> bool:
            sim = self.sim
            sim.x, sim.y, sim.theta = self.x, self.y, self.yaw  # an initialpose may move it
            key = (goal["id"], goal["x"], goal["y"], goal["yaw"])
            if key != self._sim_goal:
                sim.set_goal(goal["x"], goal["y"], goal["yaw"])
                self._sim_goal = key
            sim.step(dt)
            self.x, self.y, self.yaw = sim.x, sim.y, sim.theta
            return sim.status == "arrived"

    return ToyDoraNav()


def main() -> None:  # pragma: no cover — needs a running dora daemon
    import pyarrow as pa
    from dora import Node

    dt = float(os.environ.get("TOY_SIM_DT", "0.05"))
    toy = make_toy_dora_nav(
        port=int(os.environ.get("DORA_NAV_PORT", "9999")),
        robot_id=os.environ.get("DORA_NAV_ROBOT_ID", "toy_sim"),
    )
    toy.start()
    print(f"[toy_sim] Dora Nav stand-in on {toy.addr}, armed", flush=True)
    node = Node()

    def emit(out_id: str, payload: Any) -> None:
        node.send_output(out_id, pa.array([json.dumps(payload)]))

    last_goal: tuple[Any, ...] | None = None
    try:
        for event in node:
            if event["type"] == "STOP":
                break
            if event["type"] != "INPUT" or event["id"] != "tick":
                continue
            toy.step(dt)
            goal = toy.goal
            emit("pose", {"x": round(toy.x, 4), "y": round(toy.y, 4),
                          "theta": round(toy.yaw, 4)})
            emit("status", status_text(goal, toy.armed, toy.estop))
            emit("obstacles", DEFAULT_OBSTACLES)
            key = None if goal is None else (goal["id"], goal["state"])
            if goal is not None and key != last_goal:
                emit("goal", {k: goal[k] for k in ("id", "state", "x", "y", "yaw")})
                last_goal = key
    finally:
        toy.stop()


if __name__ == "__main__":
    main()
