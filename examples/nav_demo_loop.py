#!/usr/bin/env python3
"""Looping nav-base visual demo — drives the toy sim continuously (NO estop, so
the robot never latches). Watch the rerun window: the blue robot box drives a
patrol loop through waypoints, turns around in place, and stops, over and over."""
from __future__ import annotations

import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(__file__))
from _demo_common import call, require_healthz  # noqa: E402

BASE = os.environ.get("NAV_BRIDGE_URL", "http://127.0.0.1:8769")


def _pose(x: float, y: float, yaw: float = 0.0) -> dict:
    q = [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]  # heading as a quaternion
    return {"position": [x, y, 0.0], "orientation": q}


def _goto(x: float, y: float, settle: float, yaw: float = 0.0) -> None:
    call(BASE, "vendor.dora_nav.base.go_to_pose", pose=_pose(x, y, yaw), control_source="demo")
    time.sleep(settle)


def main() -> int:
    require_healthz(BASE)
    waypoints = [(2.0, 0.0, 7), (2.0, 2.0, 7), (-1.0, 2.0, 8), (0.0, 2.0, 6), (0.0, 0.0, 7)]
    lap = 0
    while True:
        lap += 1
        print(f"[loop] lap {lap} — patrolling", flush=True)
        for x, y, settle in waypoints:
            _goto(x, y, settle)
        # turn around in place (a goal with a heading), then stop
        _goto(0.0, 0.0, 3, yaw=math.pi)
        call(BASE, "vendor.dora_nav.base.stop")
        time.sleep(2)


if __name__ == "__main__":
    raise SystemExit(main())
