# sim2bot — the Python SDK for the Sim2Bot API

[![CI](https://github.com/Source-Robotics/sim2bot-python/actions/workflows/ci.yml/badge.svg)](https://github.com/Source-Robotics/sim2bot-python/actions/workflows/ci.yml)
[![PyPI](https://img.shields.io/pypi/v/sim2bot.svg)](https://pypi.org/project/sim2bot/)
[![Python versions](https://img.shields.io/pypi/pyversions/sim2bot.svg)](https://pypi.org/project/sim2bot/)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Build scenes in [Sim2Bot](https://sim2bot.com/) and drive the robots in them from
Python, the same way you would talk to real ones: send joint or Cartesian
targets, read telemetry, open and close a gripper, subscribe to camera feeds.

The **Sim2Bot API** is how code controls and builds Sim2Bot. This package is
one of three ways in:

| Way in | For | How |
| --- | --- | --- |
| **Python SDK** (this package) | scripts, notebooks, training pipelines | `pip install sim2bot`, then `from sim2bot import Sim` |
| **MCP server** | AI agents (Claude, Cursor, Codex) | `sim2bot mcp` ([below](#agents-sim2bot-mcp)) |
| **Bridge protocol** | any other language | JSON over WebSocket, TCP or UDP ([`docs/protocol.md`](docs/protocol.md)) |

What it covers: the **scene** (build, place, inspect, save, export),
**robots** (move, grasp, read telemetry), **sensing** (cameras, depth,
segmentation, contacts), **panels** (buttons your script puts in the tab) and
**agents**.

```python
from sim2bot import Sim

with Sim(auto_bridge=True, wait_for_sim=True) as sim:
    with sim.scene.batch(clear=True, environment="studio"):
        arm = sim.scene.add_robot("franka-emika-panda")
        table = sim.scene.add_object("table", at=(0.55, 0, 0), size=(0.6, 0.8, 0.4))
        apple = sim.scene.add_object("apple", on=table)
    arm.move_to(arm.home, wait=True)
    arm.move_to_pose(apple.pose.above(0.10), wait=True)
```

`Sim` was called `Robot` before 0.2; `Robot` still works and is the same class.

## How the pieces fit

Sim2Bot runs the physics (MuJoCo, compiled to WebAssembly) **in your browser**.
This package talks to that tab through a small local relay — the *bridge* — that
ships inside the package itself:

```
your Python script  ──►  sim2bot bridge (localhost)  ──►  Sim2Bot tab in your browser
      commands                 relay only                      MuJoCo physics
      telemetry  ◄──                                  ◄──      cameras, sensors
```

The bridge forwards messages and holds no robot state of its own. Nothing about
your scene leaves your machine.

## Install

```sh
pip install sim2bot                 # control + telemetry
pip install "sim2bot[cv2]"          # + camera frames decoded to numpy images
```

Python 3.9 or newer.

## First run

1. Run your script. `auto_bridge=True` starts the local bridge if it is not
   already running, and `wait_for_sim=True` waits for the browser.
2. Open [app.sim2bot.com](https://app.sim2bot.com/), load a robot, and click
   **Tools → Bridge → Connect**.

```python
from sim2bot import Robot

with Robot(auto_bridge=True, wait_for_sim=True) as robot:
    for info in robot.describe():
        print(f"[{info.index}] {info.name} id={info.id} dof={info.dof}")
```

`wait_for_sim=True` blocks until a simulator announces at least one robot; pass
`wait_for_sim_timeout=30` for a finite wait.

## Scene: build and inspect it

Everything a person can add in the app's Scene panel, a script can add: robots,
objects from the library (or your own uploads), cameras, lights and the
environment. A scene built here is an ordinary Sim2Bot scene — it shows in the
Scene Tree, **Undo** reverts it, and Save keeps it.

```python
from sim2bot import Sim, SceneError

with Sim(auto_bridge=True, wait_for_sim=True) as sim:
    scene = sim.scene
    for item in sim.catalog(search="fruit"):          # what exists, with sizes
        print(item.describe())                         # apple (object)  0.075 × 0.075 × 0.072 m  0.15 kg ...

    # Several edits, one rebuild. Items can refer to ones added before them.
    with scene.batch(clear=True, environment="studio"):
        arm = scene.add_robot("franka-emika-panda", at=(0, 0))
        table = scene.add_object("table", "table", at=(0.55, 0, 0), size=(0.6, 0.8, 0.4))
        apple = scene.add_object("apple", on=table)
        scene.add_object("coke", on=table, next_to=apple, side="+y", gap=0.05)
        scene.add_object("orange-perforated-basket", on=table, at=(0.55, -0.25))
        scene.add_camera("overhead", at=(1.2, 0, 0.9), look_at=apple)
        scene.add_light("spot", at=(0.5, 0, 1.5), look_at=table)

    scene.scatter(["orange", "orange", "apple"], on=table, min_gap=0.04, seed=7)

    print(scene.describe())                            # one line per thing
    print(scene.settle(seconds=1.0))                   # what fell or slid
    sim.screenshot("three-quarter", path="scene.png")  # without moving your view
    scene.save("pick-the-apple")                       # into your account
    scene.export_mujoco("pick.zip")                    # stock MuJoCo, to train elsewhere

    try:
        scene.add_object("aple")
    except SceneError as error:
        print(error)        # No object called "aple". Did you mean "apple"? ...
```

Placement is by relation where that is easier than coordinates: `on` rests an
object on another's top (finding free space), `next_to` puts it beside on a side
you name, `inside` drops it into a container, `scatter` spreads several without
overlap (a `seed` repeats the layout). `at` is where an object's base stands.

Or describe the whole scene as a document, check it, then apply it:

```python
spec = {
    "environment": "studio",
    "robots": [{"model": "franka-emika-panda", "at": [0, 0]}],
    "objects": [
        {"name": "table", "kind": "table", "at": [0.55, 0, 0], "size": [0.6, 0.8, 0.4]},
        {"name": "apple", "kind": "apple", "on": "table"},
    ],
    "cameras": [{"name": "overhead", "at": [1.2, 0, 0.9], "look_at": "apple"}],
}
report = sim.scene.apply(spec, dry_run=True)   # nothing changes; poses are reported
sim.scene.apply(spec)
spec = sim.scene.spec()                        # the scene now, in the same shape
```

## Robots: move, grasp, read

```python
arm = sim.robot("franka-emika-panda")          # by catalogue model, name, id or index
arm.move_to(arm.home, wait=True)               # a smooth move; returns when the arm is there
arm.open_gripper()
arm.move_linear(apple.pose.above(0.12))        # a straight line, gripper kept as it is
arm.move_linear(apple.pose.above(0.0))         # fingers either side of the apple's middle
grasp = arm.grasp(apple)                       # close; truthy when it really holds the apple
arm.move_linear(basket.pose.above(0.15), speed=0.2)
arm.open_gripper()
```

Waiting moves are smooth: `move_to`, `move_to_pose` and `go_home` with
`wait=True`, and `move_linear`, play a timed joint trajectory that speeds up
and slows down gently, with joints under `sim.joint_speed` (1 rad/s) and the
tool under `sim.linear_speed` (0.15 m/s). `move_linear` has the browser solve
the whole straight line first and refuses one the arm cannot follow before
anything moves. Without `wait`, `move_to` and `move_to_pose` apply the target
at once, for control loops that stream their own.

`arm.grasp(obj)` closes the gripper, waits for the fingers to stop, and
returns a `Grasp` that is truthy when the gripper holds `obj`. Physics has no
notion of a grasp, so the browser reads it from the contacts: an object is
held when the gripper presses it from opposite sides (a finger resting on top
does not count). `grasp.squeeze` is the force (N), `grasp.touching` what the
fingers touch, and `arm.holding` the object held right now. Telemetry carries
the measured opening as well as the commanded one: `state.gripper_opening`
(metres between the fingers), `gripper_speed` and `gripper_force`.

Whether a held object stays put depends on the scene's contact model:
`sim.physics(cone="elliptic", impratio=10)` ("Grasping", the default) holds
it; `sim.physics(cone="pyramidal", impratio=1)` (MuJoCo's own default, "Soft")
lets it creep out within seconds.

Prefer `move_linear` for moves near objects: `move_to_pose` moves joint by
joint, which can swing the hand through whatever is in the way. `attach()` /
`release()` remain for a kinematic grasp ("Attach to gripper" in the app),
which nothing can knock loose. A handle addresses
its robot by stable id, so it keeps reaching the same robot after others are
added or removed. Joint targets outside the limits, or of the
wrong length, are refused before anything is sent (`CommandRejected`).

`sim.pause()`, `sim.resume()` and `sim.run_for(seconds)` control the clock;
`sim.physics(gravity=-1.62)` changes it.

## Sensing: depth and segmentation

```python
depth = sim.depth("three-quarter")            # or camera=overhead.stream_id
cloud = depth.points(max_depth=3.0)           # (N, 3) camera-frame points, metres
seg = sim.segmentation(camera=overhead.stream_id)
apple_pixels = seg.mask("apple")              # True where the apple is visible
print(seg.counts())                           # pixels per item
```

Depth is metres along the view axis (0 where nothing was hit); labels are one
per scene object or robot, 0 for background, named in `seg.legend`. Both carry
the camera's intrinsics. `.array()`, `.points()` and `.mask()` need NumPy.

## Panels: buttons in the Sim2Bot tab

A script can put its own panel in the Sim2Bot tab (inside the bridge
thumbnail at the bottom left), so a demo runs from a button instead of the
terminal:

```python
with Sim(auto_bridge=True, wait_for_sim=True) as sim:
    arm = sim.robot()
    panel = sim.panel("Pick demo")          # title defaults to the script's name
    status = panel.text("Ready")

    @panel.button("Pick the apple", style="primary")
    def pick():
        status.value = "Picking..."
        ...                                 # move the arm; the panel shows it is busy
        status.value = "Done"

    slow = panel.toggle("Slow motion")      # read slow.value (or bool(slow)) anywhere
    panel.stop_button()                     # sets panel.stop_requested while an action runs
    panel.run()                             # buttons work until Ctrl+C; then the panel goes
```

A press runs the function on the panel's worker thread, one action at a
time; the other buttons grey out until it returns. Change `label`, `enabled`
or `visible` on any control, or `panel.hide()` / `panel.show()`, and the tab
redraws it. `examples/buttons.py` is the full pick-and-place version.

## Agents: `sim2bot mcp`

**Experimental.** The MCP server has unit tests but has not yet been tried by
hand with an agent; expect rough edges.

`sim2bot mcp` is an [MCP](https://modelcontextprotocol.io/) server, so Claude,
Cursor and other agents can build scenes for you ("a table with an apple on it
and a Franka beside it"). Add it to the client's MCP configuration:

```json
{ "mcpServers": { "sim2bot": { "command": "sim2bot", "args": ["mcp"] } } }
```

Its tools — `describe_scene`, `search_catalog`, `apply_scene` (with a dry run),
`settle`, `look` (a picture), `save_scene`, `open_scene`, `export_mujoco`,
`performance` — build and check scenes in your open, signed-in Sim2Bot tab. They do not drive robots,
and there is no "run any code" tool.

## Everything else you can do

```python
from sim2bot import Robot

with Robot() as robot:                      # ws://localhost:8765/ws
    info = robot.describe()                 # dof, home, limits, gripper, cameras, ...
    print(info[0].index, info[0].id, info[0].name, info[0].dof)

    robot.move_to(info[0].home)             # joint position target
    robot.set_velocity([0.1] * info[0].dof) # joint velocity target
    robot.move_to_pose([0.45, 0.0, 0.35])   # Cartesian target, solved by browser IK
    robot.move_trajectory([(0.0, q0), (1.5, q1)])   # timed joint trajectory
    robot.stop()

    state = robot.state()
    print(state.q, state.qd, state.qdd, state.qddd)   # position ... jerk
    print(state.tcp, state.tcp_orientation)           # TCP position + quaternion
    print(state.tcp_linear_velocity, state.tcp_angular_velocity)

    if info[0].has_gripper:
        robot.gripper(1.0)                  # 0.0 closed .. 1.0 open

    robot.base_velocity(vx=0.4, omega=0.35) # mobile / aerial bases

    robot.marker("goal", "sphere", position=[0.45, 0, 0.35], scale=0.06)

    for device in robot.room_devices():     # doors and windows in the scene
        if device.motion == "actuated":
            robot.set_room_opening(device.id, 1.0)

    for cam in robot.cameras():
        print(cam["id"], cam["label"])

    with robot.camera("model:0", fps=30) as feed:     # codec="raw" for lowest latency
        frame = feed.read(timeout=2.0)
        image = frame.image()               # numpy BGR — needs the [cv2] extra
```

Telemetry and camera reads are **latest-value, drop-don't-queue**: they return
the present, never a backlog.

Robot discovery gives you both `index` and `id`. Commands take either, or the
robot's name (`robot.move_to(q, robot="Franka Emika Panda")`); an `id` keeps
addressing the same robot when others are added or removed, an index does not.

Camera parameters you leave unset (`fps`, `width`, `height`, `quality`, `codec`)
inherit that camera's setting in the app, so your script overrides the GUI only
where it says so.

Runnable versions of all of this are in [`examples/`](examples/).

## Command line

```sh
sim2bot bridge        # run the local bridge explicitly
sim2bot doctor        # check bridge, browser, TCP/UDP, video, OpenCV
sim2bot list-robots   # wait for the simulator and print index / id / name
sim2bot open          # open the app (override with SIM2BOT_APP_URL)
sim2bot mcp           # MCP server for AI agents (stdio)
sim2bot benchmark     # how closely a robot follows a streamed hand (--compare for the full walk-through)
```

## Transport

WebSocket by default. For a lower-latency control path with no TCP
head-of-line blocking:

```python
Robot(transport="udp")                      # control + telemetry over UDP (8771)
```

Camera frames always use the binary video WebSocket, because one frame is far
larger than a datagram. On localhost the two transports perform about the same;
UDP's advantage shows over a real network.

## Real-time control and teleop

Commands are accepted at any rate and the newest one wins; nothing queues.
Stream `move_to_pose(...)`, `move_to(...)` or `gripper(...)` **without**
`wait` for live control (`wait=True` plays a smooth, timed move instead).

- The tab uses the newest command once per frame, about 60 Hz, or at every
  physics step with Settings → Performance → Physics → *Separate thread*.
- Telemetry arrives at up to 60 packets per second per robot; each packet
  carries every physics step since the last (`state.samples`, 500 a second
  at a 2 ms timestep). Cameras stream at up to 30 fps.
- Keep the tab in front: browsers slow background tabs to about one frame a
  second. A browser tab is not a hard real-time controller.
- **Velocity feedforward** (on by default, saved with the scene;
  `sim.physics(feedforward=False)` turns it off) leads each joint's target by
  how far its servo would otherwise trail: a Franka followed a streamed hand
  about 100 ms behind without it, and 0–12 ms behind with it.

`sim.performance()` returns what Tools → Info shows, live: frame and physics
rates, real time, how long commands wait, telemetry and camera rates, and per
robot how far behind its commands it follows. `sim2bot benchmark` measures
your setup with a known motion (a hand-like loop at 60 and 100 Hz, sized to
what the robot can follow) from a panel in the tab; `--compare` walks through feedforward off and on, physics on
the page and on its own thread, and Hybrid. `examples/vr_teleop.py` drives the
arm from a VR controller (WebXR or SteamVR), with a simulated hand for trying
it without a headset.

## More than one simulator, and other machines

Use a room to pair one script with one browser tab:

```python
Robot(room="bench-a")                       # or SIM2BOT_BRIDGE_ROOM=bench-a
```

Without a room, commands go to the most recently connected tab.

Scripts on the same machine need no credentials. To drive the bridge from
another machine on the LAN, bind it to a LAN interface **with a token** — the
bridge refuses non-loopback clients otherwise:

```sh
SIM2BOT_BRIDGE_TOKEN=choose-a-secret sim2bot bridge --host 0.0.0.0
```

```python
Robot(url="ws://192.168.1.42:8765/ws", api_key="choose-a-secret")
```

## Errors

Everything this package raises on purpose derives from `Sim2BotError`, with a
stable `code`, a `message`, and usually a `hint` saying what would work:
`SceneError` (an edit refused; nothing in its batch was applied),
`RobotNotFound`, `CommandRejected`, `MotionTimeout`, `Unreachable`,
`RequestTimeout`, `NoSimulatorError`, and `UnsupportedError` when the open
Sim2Bot tab is older than this package (reload it).

## Protocol

The wire format is documented in [`docs/protocol.md`](docs/protocol.md), and
[`fixtures/v1/`](fixtures/v1/) holds one example message per type. Those
fixtures are the contract: the tests here check this SDK against them, and the
Sim2Bot app checks its own implementation against the same files. If you are
writing a client in another language, implement against the fixtures.

## Versions

The package version is the version to quote in a bug report. Each release says
which Sim2Bot app versions it is verified against in
[`CHANGELOG.md`](CHANGELOG.md).

## Contributing

Issues and pull requests are welcome — see [`CONTRIBUTING.md`](CONTRIBUTING.md).
This repository holds the Python client, the relay and the protocol fixtures.
The Sim2Bot application itself is closed source, so bugs in the simulator, the
GUI or rendering are reported here but fixed there.

## Licence

MIT — see [`LICENSE`](LICENSE).
