---
name: nav-base
description: Mobile-base navigation via Dora Nav (its navigation interface v1), SPEC-VENDOR-NODE-V1 over local bridge
version: 0.2.0
author: dorarobotics
robot_type: nav-base
required_safety_tier: safe_motion
hardware_requirements: dora-nav-stack (Dora Nav with navigation interface v1), mobile-base, lidar, nav-base-bridge
preflight:
  - label: check waypoints file exists
    command: bash -c 'test -f /opt/octos-dora-bridge/load_path.yml || test "${NAV_FAKE_MAP:-0}" = "1"'
    timeout_secs: 3
    critical: true
init:
  - label: start dora bridge dataflow
    command: cd /opt/octos-dora-bridge && dora up && dora start dataflows/nav-base-bridge.yaml
    timeout_secs: 30
    critical: true
ready_check:
  - label: bridge HTTP responds
    command: curl -fsS -m 2 http://127.0.0.1:8769/healthz
    timeout_secs: 3
    retries: 10
    critical: true
shutdown:
  - label: stop dora dataflow
    command: dora stop --grace 5
    timeout_secs: 10
    critical: false
emergency_shutdown:
  - label: estop via bridge
    command: curl -fsS -X POST http://127.0.0.1:8769/tools/robot.estop -H "Content-Type: application/json" -d '{"args":{"reason":"emergency"}}'
    timeout_secs: 5
    critical: true
---

# nav-base (mobile navigation base)

You control a mobile base through a local HTTP bridge at `http://127.0.0.1:8769`.
The base runs Dora Nav (localization, planning, a safety gate); the bridge speaks
SPEC-VENDOR-NODE-V1, and nav-base-dora-node passes your verbs to Dora Nav's
navigation interface.

## Motion verbs

- `vendor.dora_nav.base.go_to_pose` — Args: `{"pose": {"position": [x,y,z], "orientation": [x,y,z,w]}}` in the map frame (z, roll and pitch are ignored; the heading comes from the quaternion). OK means Dora Nav **accepted** the goal (`data.goal_id`), not that the base arrived.
- `vendor.dora_nav.base.go_to_named` — Args: `{"name": "kitchen"}`. Resolved via the configured `WAYPOINTS_PATH` YAML file.
- `vendor.dora_nav.base.stop` — Cancels the goal; the base stops and can take the next goal right away. Privileged (works during estop).

## Localization verbs

- `vendor.dora_nav.localization.get_pose` — Latest robot pose (`{"x", "y", "theta", "frame", "age_s"}`). Fails when Dora Nav's pose is stale or Dora Nav does not answer.
- `vendor.dora_nav.localization.set_initial_pose` — Args: `{"pose": {...}}` as for `go_to_pose`. Tells localization where the robot is (relocalization).

## Common operations

- **Go somewhere:** `POST /tools/vendor.dora_nav.base.go_to_named` with `{"args":{"name":"kitchen"}}`.
- **Where am I:** `POST /tools/vendor.dora_nav.localization.get_pose` with `{"args":{}}`.
- **Did it arrive:** `POST /tools/get_state` with `{"args":{}}`, then read `data.stream.nav_status` (`ACTIVE` while driving, then `SUCCEEDED`, `ABORTED` or `CANCELED`). Poll it every second or so.
- **Stop:** `POST /tools/vendor.dora_nav.base.stop`. `robot.estop` is a full emergency stop: the base stays stopped until a person at the robot releases it.

## Quirks

- **Arming happens at the robot, not here.** Dora Nav takes goals only while its safety gate is armed, and only a person at the robot can arm it or release an e-stop. A goal while it is not armed fails with `VENDOR_ERROR`, `data.dora_nav_result: "not_armed"`: ask the operator to arm the robot. (The sim's `toy_sim` starts armed.)
- **Status updates are asynchronous.** Watch the `state` stream (the `get_state` tool returns its latest message under `data.stream`): `nav_status` goes `ACTIVE` → `SUCCEEDED`, or `ABORTED` (the reason, e.g. `no_path`, is in `dora_nav.goal.reason`), or `CANCELED`. `state.dora_nav` also says whether Dora Nav is connected, armed and e-stopped.
- **No velocity commands, no obstacle list.** There is no `set_velocity` or `get_obstacles`: Dora Nav plans around obstacles itself. Manual driving belongs to the robot vendor's own tools.
- **Maps live in Dora Nav, not this node.** On real hardware the map belongs to Dora Nav's site; nav-base only sends goals and reads Dora Nav's status. In sim, `toy_sim` stands in for Dora Nav — no map file is needed. The node reads `WAYPOINTS_PATH` (default `load_path.yml`) and only for `go_to_named`. `NAV_FAKE_MAP=1` is a preflight bypass (lets `init` start without a `load_path.yml` present) — the node does not consume it.

## Error codes

| Code | Meaning | What to do |
|---|---|---|
| `VENDOR_ERROR`, `data.dora_nav_result` `not_armed` / `estop_active` | Dora Nav is not armed, or its e-stop is latched | Ask the operator at the robot to arm / release it; don't retry blindly |
| `VENDOR_ERROR`, `data.dora_nav_result` `unreachable` | Dora Nav does not answer (not running) | Operator recovery |
| `VENDOR_ERROR` "node is estopped" | nav-base latched an estop (`robot.estop`, or a heartbeat timeout during a goal) | Operator recovery: restart the dataflow |
| `CONTROLLER_BUSY` | Another caller holds the motion slot (held until its goal ends) | Wait for the goal to end, or `robot.release_control` then retry |
| `INVALID_PARAMS` | Bad args (unknown waypoint, malformed pose) | Fix args |
| `BRIDGE_TIMEOUT` | No `cmd_response` within 30 s | nav-base answers within about a second; a timeout means a stuck node — operator recovery |
| `BRIDGE_DOWN` | Bridge lost its dora session | Operator recovery |
