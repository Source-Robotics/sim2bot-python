# Changelog

All notable changes to the `sim2bot` package are recorded here. The format
follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions
follow [Semantic Versioning](https://semver.org/).

Each release states the Sim2Bot application versions it was verified against,
because the protocol is what the two share.

## [Unreleased]

The Sim2Bot API: scene building, requests with answers, smooth motion and
real grasps, panels in the tab, and an MCP server for AI agents. "Sim2Bot API"
names the whole surface; this package is its Python SDK, `sim2bot mcp` its MCP
server, and `docs/protocol.md` its bridge protocol for other languages.
Requires a Sim2Bot tab from 24 October 2026 or later for the new requests;
everything from 0.1 keeps working with older tabs.

### Added

- `sim.scene`: build and inspect the scene from Python — `add_robot`,
  `add_object`, `add_camera`, `add_light`, `remove`, `clear`,
  `set_environment`, `scatter`, placement by relation (`on`, `next_to` + `side`,
  `inside`), `batch()` for one rebuild, `apply(spec)` / `spec()` for whole-scene
  documents with `dry_run`, `describe()`, `settle()`, `contacts()`, `save()`,
  `open()`, `saved()` and `export_mujoco()`. Handles (`ObjectHandle`,
  `CameraHandle`, `LightHandle`) read live poses and `move`, `set`, `teleport`,
  `apply_force` and `remove`.
- `sim.catalog()`: everything that can be added, with real sizes in metres.
- `sim.robot(name_or_id)` and `sim.robots`: `RobotHandle`s that address a robot by
  stable id, with `move_to`, `move_to_pose`, `go_home`, `go_to_keyframe`,
  `gripper`, `attach`, `release` and `wait=True` throughout.
- `wait=True` on `move_to`, `move_to_pose` and `move_trajectory`: returns when
  the motion is done; raises `MotionTimeout`, `MotionError` or `Unreachable`
  (also when the arm keeps drifting without getting closer, and within 3 s
  when no telemetry arrives, saying why).
- Waiting moves are smooth: `move_to`, `move_to_pose`, `go_home` and
  `go_to_keyframe` with `wait=True` play a timed joint trajectory on a
  minimum-jerk clock (joints under `sim.joint_speed`, 1 rad/s). A step
  target saturated the Franka's wrist servos and the arm swung by
  centimetres. Without `wait` the target still applies at once.
- `arm.grasp(obj)` closes the gripper, waits for the fingers to stop and
  returns a `Grasp`, truthy when the gripper really holds `obj`: the browser
  reads it from the contacts (pressed from opposite sides), with the squeeze
  force and what the fingers touch. `arm.holding` is the object held now.
  Telemetry adds the measured gripper (`state.gripper_opening`,
  `gripper_speed`, `gripper_force`); `gripper` stays the commanded fraction.
- `sim.physics(cone=..., impratio=...)`: the scene's contact model, saved
  with the scene. `"elliptic"`/10 ("Grasping") is the default; `physics()`
  also reports the integrator and solver iterations.
- `move_linear()`: a straight tool path, holding the gripper's orientation (or
  turning it smoothly). The browser solves the whole line first (`robot.ik`,
  each point from the one before) and the arm follows it as one trajectory at
  up to `speed` (`sim.linear_speed`, 0.15 m/s): within 2 mm of the line where
  2 cm step targets wandered by 2–3 cm. A line the arm cannot follow raises
  `Unreachable` before anything moves.
- `sim.pause()`, `resume()`, `paused`, `time()`, `run_for(seconds)`,
  `screenshot(view=..., camera=...)`, `physics(gravity=..., floor_friction=...)`,
  `info()`, `supports(method)` and the low-level `request()`.
- `sim.depth()` and `sim.segmentation()` (and `CameraHandle.depth()` /
  `.segmentation()`): `DepthFrame` in metres with intrinsics and `.points()`;
  `SegmentationFrame` with a label per scene object or robot, a legend,
  `.mask(item)` and `.counts()`.
- `Pose` (position and `[x, y, z, w]` quaternion, `.above()`, `.offset()`).
- Typed errors with codes and hints: `Sim2BotError` and its subclasses.
- `sim.panel()`: buttons, switches and status lines shown over the 3D view
  in the Sim2Bot tab. A press runs the script's function on a worker thread,
  one at a time, with the panel showing it is busy; `stop_button()` and
  `stop_requested` let a long action end cleanly; `wait()` suits scripts
  written as a loop. The panel renews itself and disappears when the script
  ends: closing waits for a redraw already on its way, so `ui.clear` always
  arrives last (a late redraw used to bring the panel back for its 10 s ttl).
  See `examples/buttons.py`.
- `sim2bot mcp`: an MCP server whose tools build and check scenes.
- `physics()` also reports where the tab runs physics (`runtime`: page or
  worker) and how long it held recent commands before using them
  (`command_delay_ms`: p50, p95, max).
- Velocity feedforward, on by default and saved with the scene
  (`sim.physics(feedforward=False)` turns it off): an arm no longer trails
  streamed and trajectory targets by its servos' kv/kp (a Franka followed a
  streamed hand 100 ms behind without it, 0-12 ms with it). `physics()` reports
  it and the `dynamics` mode.
- A tab with no physics model (MuJoCo did not load) is reported as such:
  scene changes raise `no_physics`, `go_home()` says the tab does not know
  the robot's joints instead of "q has 0 values", `performance()` answers
  `physics_model`, and `sim2bot benchmark` checks it before running.
- `sim.performance()`: what Tools -> Info shows (frame and physics rates, real
  time, how long commands wait, telemetry and camera rates, and per robot how
  far behind its commands it follows); the MCP server's `performance` tool.
- `sim2bot benchmark` (`sim2bot.benchmark`): how closely a robot follows a
  streamed hand on your machine, from a panel in the tab; `--compare` walks
  through feedforward, page and thread, and Hybrid. It starts from the model's
  `ready` keyframe when there is one, else `home`, and shrinks the loop until
  the tab's IK says every pose is in reach and no joint turns faster than
  `--max-joint-speed` (2.5 rad/s): the Panda keeps the full 20 cm loop, a
  PAR6 gets a smaller one instead of a wrist spinning through its singularity.
  Results record the robot, start pose, loop size and peak speeds.
- Examples: `teleop_benchmark.py` (how closely the arm follows a hand streamed
  at 60 and 100 Hz over WebSocket and UDP) and `vr_teleop.py` (a VR
  controller drives the arm, through WebXR or SteamVR, or a simulated hand).
- Protocol: `request`, `reply` and `reply_part` messages; an optional `id` on
  any command for an acknowledgement; `robot` may be a stable scene id; the
  simulator hello's `app` capabilities; robot `model` in discovery; the
  `ui.set` / `ui.clear` requests and the `ui_event` message for script panels;
  `robot.ik` (IK without moving), `robot.keyframe`'s `apply: false`,
  `robot.grasp_state`, `physics.set` `cone`/`impratio`, and the measured
  `gripperOpening` in telemetry. All additive: protocol v1, new fixtures in
  `fixtures/v1/`.
- Bridge: routes each reply to the controller that asked, under ids the bridge
  makes; refuses malformed requests, fails waiting requests when a tab closes,
  pushes the scene to controllers whenever the browser re-announces it, and
  passes panel presses (`ui_event`) to the controllers in the tab's room.

### Changed

- The client class is `Sim`; `Robot` remains as an alias for it.
- `move_to_pose` uses only the position of a `Pose` passed as `position`
  (an object's pose says how the object is turned, not how the tool should
  be); give `orientation=` (a quaternion or a `Pose`) for the tool.
- Commands addressed to a robot the scene does not have now raise
  `RobotNotFound` once the scene has been described, instead of being silently
  ignored by the browser. A joint target outside the limits or of the wrong
  length raises `CommandRejected` before it is sent.

### Fixed

- One controller no longer holds up the others. The bridge sends each
  connection its messages from that connection's own queue, and a client that
  falls behind loses old telemetry and camera frames instead of the bridge
  queuing them. A WebSocket controller that stopped reading used to stop
  telemetry and replies for every controller in its room, and a TCP client that
  never read had every packet buffered in the bridge's memory. Replies and
  events are never dropped: a client that leaves more than 64 MiB of them
  unread is disconnected with the reason. See *Delivery* in `docs/protocol.md`.
- The bridge forgets a UDP client after 30 s without a datagram
  (`BRIDGE_UDP_CLIENT_TIMEOUT`), so its controller count comes back down when a
  script exits; it used to keep every address it had ever heard from.
  `Sim(transport="udp")` sends a `keepalive` every 5 s, so a script that only
  reads telemetry stays registered. A UDP script from 0.1 that sends nothing
  for 30 s stops receiving telemetry until it sends again; bridges from 0.1
  ignore the keepalive.
- A raw TCP client on a LAN-bound bridge received its room's telemetry, and
  counted as a controller, from the moment it connected, before its first
  message had shown the token. It now gets nothing until it has. Same-machine
  clients are unchanged. See *Access* in `docs/protocol.md`.
- Two Sim2Bot tabs in one room (a duplicate tab, or local and staging both on
  the default room): controllers heard both tabs' telemetry, so `state()`
  alternated between two simulations under one robot index, and every scene
  edit in either tab made it the command target. The room's simulator is now
  its most recently connected tab: commands, requests, `describe` and
  telemetry all use that tab alone, a re-announcement does not take the room
  over, and when the tab leaves the next newest takes over and controllers
  receive its `scene`.

## [0.1.0] — 2026-09-16

First public release: the client, the local bridge and the protocol fixtures,
extracted from the Sim2Bot monorepo.

### Added

- `Robot` client: joint position and velocity targets, Cartesian targets via the
  browser's IK, timed joint trajectories, gripper, mobile and aerial base
  velocity, reset and stop.
- Telemetry with joint position, velocity, acceleration and jerk, TCP pose,
  twist, acceleration and jerk, gripper state and room devices, read
  latest-value.
- Camera subscriptions with JPEG and raw codecs, decoded to numpy images with
  the `[cv2]` extra.
- Scene discovery (`describe`, `cameras`, `room_devices`) with stable robot IDs.
- Debug markers: spheres, boxes, arrows, lines, text, axes and point clouds.
- Rooms, so one script pairs with one browser tab.
- WebSocket, raw TCP and UDP control transports.
- The local bridge, runnable as `sim2bot bridge` or started automatically with
  `Robot(auto_bridge=True)`.
- CLI: `bridge`, `doctor`, `list-robots`, `open`.
- `fixtures/v1/`, the published wire-format contract.

### Changed

- `sim2bot open` now opens <https://app.sim2bot.com> by default. Set
  `SIM2BOT_APP_URL` to point it elsewhere, such as a development server.

### Verified against

**Protocol v1.** Sim2Bot is a hosted browser application, so everyone runs the
current build and there is no application version to pin. What is pinned is the
protocol, and `fixtures/v1/` is checked from both sides:

- this package's `tests/test_fixtures.py` asserts the client puts exactly those
  messages on the wire and reads that telemetry back;
- the application's own suite asserts that the validator its socket handler
  gates on accepts every one of them.

Both sides were run against these fixtures on 16 September 2026.

If the wire format ever changes incompatibly, this package gets a matching
release and the fixtures gain a `v2` directory. `v1` stays where it is.

[Unreleased]: https://github.com/Source-Robotics/sim2bot-python/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/Source-Robotics/sim2bot-python/releases/tag/v0.1.0
