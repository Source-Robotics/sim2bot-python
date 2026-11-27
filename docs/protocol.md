# Sim2Bot bridge protocol v1

The bridge protocol is the Sim2Bot API's wire format: what the Python SDK and
`sim2bot mcp` speak, and what a client in any other language can speak to
Sim2Bot directly. It is JSON over WebSocket, TCP newline-delimited JSON, or UDP
datagrams. Binary camera frames use the separate `/video` WebSocket, framed as
described under [Camera frames](#camera-frames).

This document travels with the `sim2bot` package, and `fixtures/v1/` holds one
checked example of every message in it.

All controller commands may include:

- `robot`: non-negative robot index, default `0`.
- `room`: optional pairing/session id using letters, numbers, `.`, `_`, or `-`.

If `room` is omitted, the bridge uses the `default` room. The bridge relays
commands only inside one room, and within that room sends controller commands to
the newest connected simulator tab.

## One simulator per room

A room's simulator is its most recently connected tab. Commands and requests go
to it, `describe` and the pushed `scene` describe it, and only its telemetry
reaches the room's controllers, so a second tab in the room never mixes another
simulation into the same robot index. A tab's re-announced `hello` (it sends one
after every scene edit) does not make it the newest; reconnecting it does. When
it disconnects, the newest remaining tab takes over and the room's controllers
receive that tab's `scene`.

## Access

Clients on the same machine need no token. A bridge bound to a LAN interface
accepts any other client only with its token (`SIM2BOT_BRIDGE_TOKEN`):

- WebSocket: an `Authorization: Bearer <token>` or `X-Sim2Bot-Token` header, or
  a `token` query parameter. Without it the connection is closed with code 1008.
- TCP: the first message carries `"token": "<token>"` (`authToken`, `apiKey`
  and `api_key` also work). Until it does, the connection receives nothing and
  is not counted as a controller. A first message without the right token gets
  `{"type": "error", "error": "unauthorized"}` and the connection is closed.
- UDP: every datagram carries the token; any other datagram is ignored.

The bridge removes the token before relaying a message.

## Delivery

The bridge sends each connection its messages from that connection's own queue,
so a client that reads slowly, or not at all, delays only itself.

- Live data keeps only its newest values. A client that falls behind loses old
  `telemetry` packets (the newest 8 per robot wait for it), old camera frames
  (the newest per camera waits) and superseded `scene` and `bridge_status`
  messages: never a newer one, and never out of order. A dropped packet's
  `samples` go with it.
- Everything else (replies and their parts, `ui_event`, errors, and the commands
  and requests sent to a tab) is delivered in order and never dropped. A
  connection that leaves more than 64 MiB of it unread is closed instead: a
  WebSocket with code 1008 and the reason, a TCP client after a last
  `{"type": "error", "error": "too_slow", "message": "..."}` line.
- UDP has no connection. The bridge sends telemetry to an address that has sent
  it a datagram in the last 30 seconds (`BRIDGE_UDP_CLIENT_TIMEOUT` on the
  bridge), and drops telemetry rather than queue it when its own socket is
  backed up. A UDP client that only listens sends `keepalive` every few
  seconds; the SDK sends one every 5 s. Any datagram counts, and a forgotten
  address is back with its next one.

## Camera identity is independent of robot identity

Robot commands and telemetry use the optional `robot` index. Camera streaming
does **not**: `camera_subscribe` and `camera_unsubscribe` identify only a global
scene camera ID. This lets one overhead/world camera be used while controlling
two or more robot arms, and lets several controllers subscribe to that same feed.

The camera list returned by `describe` includes a `mount` field describing its
physical pose source:

- `{ "kind": "world" }` — fixed scene/overhead camera;
- `{ "kind": "robot", "robotId": "…", "robotName": "…" }` — model or custom camera mounted to a robot;
- `{ "kind": "object", "objectId": "…" }` — camera riding with a scene object;
- `{ "kind": "sensor", "anchor": "…" }` — authored camera sensor bound to a model anchor.

`mount` is discovery metadata only. It does not grant ownership, change stream
routing, or restrict control of any robot. The legacy optional `robot` display
field remains for compatibility; new clients should use `mount`.

## Checked examples

Every message in the tables below has a fixture in [`../fixtures/v1/`](../fixtures/v1/),
and each implementation checks itself against those files:

| Gate | Asserts |
|---|---|
| `tests/test_fixtures.py` (this repository) | The client really sends each fixture's message, really reads that telemetry back, and no message type the client sends is missing its example |
| the Sim2Bot application's own suite | Each fixture is accepted by the validator the simulator's socket handler actually gates on, and every command type it knows has a fixture |

The second gate is what stops this page drifting: adding a command type without
an example fails that build and names the type.

Adding a command type therefore means a fixture, a row below, client support
here, and a matching application release.

Timing summary:

- Robot telemetry packets are configurable up to 60 Hz per robot.
- Telemetry packets may include `samples`, a batch of MuJoCo substep states at
  the model timestep rate.
- Latest-state telemetry includes `q`/`qd`/`qdd`/`qddd` and full TCP pose plus
  linear/angular velocity, acceleration, and jerk. The legacy `tcp: [x,y,z]`
  field remains available.
- `gripper` is the *commanded* opening fraction. `gripperOpening` is the
  gripper as measured: `kind` (`prismatic` or `revolute`), `actual` and
  `commanded` (metres between sliding fingers, radians for a hinged jaw),
  `velocity` (per second, negative while closing) and `effort` (the motor's
  force, N or N·m). Fingers closed on an object stop short: `actual` stays at
  the object's width while `commanded` reads closed.
- Camera subscriptions are clamped to 1–30 FPS.
- Commands are forwarded immediately, but the current browser simulator applies
  the newest command on the next visible-tab sim tick, normally around 60 Hz.
- The browser loop is not hard real time. A backgrounded tab is throttled by the
  browser, and rates fall accordingly. See
  [docs.sim2bot.com](https://docs.sim2bot.com/) for the full timing model.

## Every message, in full

Field names are exact. `robot` and `room` are omitted below — every command
accepts both, as described above. Where this table and a fixture disagree, the
fixture is right: it is the file both implementations are tested against.

### Session

| Message | Payload | Notes |
| --- | --- | --- |
| `hello` | `role: "simulator" \| "controller"` | First message on any connection. A simulator's hello also carries `robots`, `cameras`, `devices` and, from browsers that answer requests, `app` (below) |
| `describe` | — | Asks for the room's announced robots, cameras and room devices |
| `keepalive` | — | UDP only: keeps a client that sends nothing else registered (see [Delivery](#delivery)). The bridge neither answers nor forwards it |
| `scene` | *(reply)* `robots[]`, `cameras[]`, `devices[]`, `app?` | The bridge's answer to `describe`, served from the last hello of the room's simulator (see [One simulator per room](#one-simulator-per-room)). Also pushed to every controller in the room when that tab re-announces (a robot added or removed) or a tab that has announced its robots takes over |
| `bridge_status` | *(broadcast)* connected-controller count | Sent by the bridge; not something a controller sends |
| `request` | `id`, `method`, `params` | A question the browser answers once; see [Requests and replies](#requests-and-replies) |
| `reply` | `id`, `ok`, `result` or `error`, `parts?` | The answer, sent only to the controller that asked |
| `reply_part` | `id`, `index`, `data` (base64) | One piece of a binary result, sent before its `reply` |

### Driving a robot

| Message | Payload | Notes |
| --- | --- | --- |
| `joint_position` | `q: number[]` | Target angle per joint, up to the discovered robot DOF (runtime maximum 32). Overrides the local Hold/Sine/Step trajectory |
| `joint_velocity` | `qd: number[]` | Integrated each frame, up to the discovered robot DOF (runtime maximum 32). **500 ms watchdog** — re-send or the arm holds position |
| `joint_trajectory` | `points: {t, q}[]`, `loop?: boolean` | `t` is **seconds from trajectory start**, strictly increasing. Each joint array has the same 32-value safety ceiling. Holds the last point when finished |
| `joint_trajectory_stop` | — | Cancel playback, hold the current pose |
| `tcp_pose` | `position: [x,y,z]`, `orientation?: [x,y,z,w]` | Solved by in-browser IK. Without `orientation` it is position-only; with it, full 6-DOF |
| `gripper` | `fraction: number` | `0` closed … `1` open, mapped onto each gripper actuator's ctrlrange |
| `base_velocity` | `vx, vy, vz, omega` | Robot frame: forward, left, up, yaw. `vz` is aerial-only |
| `reset` | — | Release external targets; return to the local trajectory |
| `stop` | — | Freeze at the current pose |

### Cameras

| Message | Payload | Notes |
| --- | --- | --- |
| `camera_subscribe` | `camera: string`, `fps? width? height? quality? codec?` | `camera` is a global id: `model:<i>`, `custom:<id>` or `sensor:<id>`. **Re-send periodically** — subscriptions expire on a ~3 s TTL so a crashed controller stops the feed. Omitted params fall back to the per-camera GUI defaults |
| `camera_unsubscribe` | `camera: string` | |

Frames arrive on the separate binary `/video` socket, never inline, so a frame
backlog cannot delay a command.

#### Camera frames

Each frame is one binary WebSocket message: a 20-byte little-endian header, a
one-byte camera-ID length, the camera ID as UTF-8, then the encoded image.

| Offset | Type | Field |
| --- | --- | --- |
| 0 | `uint8` | framing version |
| 1 | `uint8` | codec: `0` JPEG, `1` H.264, `2` raw RGBA |
| 2 | `uint16` | flags; bit 0 marks a keyframe |
| 4 | `uint32` | sequence number |
| 8 | `float64` | capture timestamp, seconds since the Unix epoch |
| 16 | `uint16` | width in pixels |
| 18 | `uint16` | height in pixels |
| 20 | `uint8` | length of the camera ID |
| 21 | bytes | camera ID, UTF-8 |
| … | bytes | the frame itself |

Raw frames are `width × height × 4` bytes of RGBA. `sim2bot/client.py` has the
reference reader (`_parse_frame`).

### Debug markers

Purely visual, RViz-style, and **not per-robot**.

| Message | Payload | Notes |
| --- | --- | --- |
| `marker` | `marker: MarkerSpec` | Re-send the same `id` to update it in place |
| `marker_delete` | `id: string` | |
| `marker_clear` | — | Remove all |

`MarkerSpec` carries `id` and `shape` (`sphere`, `box`, `arrow`, `line`, `text`,
`axes`, `points`), plus optional `position`, `orientation`, `scale`, `color`, and
shape-specific `points` / `from` / `to` / `text`. `points` is a point cloud, with
`scale` as the point size.

### Architecture

| Message | Payload | Notes |
| --- | --- | --- |
| `room_opening` | `opening: string`, `fraction: number` | `0` closed … `1` fully open. Motorised openings follow it; passive ones are repositioned as a setup action |

The simulator hello and `scene` discovery response include `devices` entries for
room doors/windows (`id`, `name`, `kind`, `motion`, `wall`, `maxOpenDeg`).
Robot index 0 telemetry includes the scene-level `roomDevices` state array with
each opening's normalized requested `target`, measured normalized `position`,
and hinge `velocity` in rad/s.

## Requests and replies

Added in October 2026 (SDK 0.2). Everything above still works unchanged; a
browser or bridge that predates requests simply never answers one, and the SDK
tells that apart from a slow answer by the `app` object below.

### What the browser supports

A simulator hello (and so every `scene` message) from a browser that answers
requests carries:

```json
"app": {
  "protocol": 1,
  "requests": true,
  "robot_ids": true,
  "methods": ["catalog.list", "scene.apply", "scene.get", "..."],
  "limits": { "edits": 200, "objects": 300, "reply_part_bytes": 524288 }
}
```

`robot_ids: true` means commands may address a robot by its stable scene `id`
instead of its index (below).

### The exchange

1. The controller sends `{"type": "request", "id": "<1-64 chars>", "method": "scene.get", "params": {}}`.
   Method names are lowercase letters, digits, `_` and `.`.
2. The bridge forwards it to the room's simulator under an id of its own
   (`c<n>:<your id>`) and remembers who asked. Two controllers may use the same
   ids; neither can read the other's replies.
3. The browser answers exactly once:
   `{"type": "reply", "id": ..., "ok": true, "result": {...}}`, or
   `{"type": "reply", "id": ..., "ok": false, "error": {"code", "message", "hint?", "details?"}}`.
   A binary result (a PNG, a zip) is sent first as `reply_part` messages of at
   most 512 KiB of base64 each, `index` from 0; the `reply` then says
   `"parts": n`. Join the decoded parts in index order.
4. The bridge passes the reply (and parts) to the asker alone, under the id it
   chose.

The bridge itself answers, without bothering the browser, when there is no
simulator in the room (`no_simulator`), when the request is malformed
(`bad_request`), when one controller has 256 unanswered requests
(`too_many_requests`), and when the tab closes before answering
(`simulator_disconnected`). Only a simulator a request was sent to may answer
it.

### Acknowledged commands

Any command above may carry an `id`. The browser then replies once it has
applied the command (`result: {"robot": "<id>"}`) or says why it did not:
`unknown_robot`, `wrong_length` (the joint vector does not match the robot), or
`bad_command` (a malformed payload, which a command without an id has always
been silently dropped for). The SDK uses this for `wait=True`.

`robot` may be an index or, where `app.robot_ids` is set, the robot's stable
scene id. An id keeps addressing the same robot after others are added or
removed; an index does not.

### Methods

| Method | Params | Result |
| --- | --- | --- |
| `sim.info` | — | the `app` object, plus `environment` and item counts |
| `sim.state` | — | `paused`, `time` (MuJoCo s), `timestep` (s), `busy` |
| `sim.performance` | — | `frame_hz`, `physics_step_hz`, `real_time_factor`, `paused`, `runtime`, `dynamics`, `feedforward`, `step_spacing_ms`, `command_delay_ms`, `telemetry_hz`, `camera_fps`, `robots[]` (`id`, `name`, `commands_per_s`, `lag_ms`: how far behind its commanded targets the arm follows, null without enough motion; `trail_mm`) |
| `sim.pause` / `sim.resume` | — | `paused` |
| `sim.run_for` | `seconds` (0.001–600), `timeout?` (s) | `time`, `ran`, `paused`. A paused simulation advances and pauses again; a running one keeps running |
| `sim.screenshot` | `view?` (`current`, `top`, `front`, `side`, `back`, `three-quarter`) or `camera?` (a camera id), `width?`, `height?` (16–2048) | `mime`, `width`, `height`, `bytes`; PNG in parts |
| `sim.depth` | as `sim.screenshot` (16–1920 × 16–1080) | `width`, `height`, `format: "float32"`, `unit: "m"`, `intrinsics` (`fx`, `fy`, `cx`, `cy`); little-endian float32 per pixel in parts, rows from the top, 0 = nothing hit |
| `sim.segmentation` | as `sim.depth` | `width`, `height`, `format: "uint16"`, `legend[]` (`label`, `type`, `id`, `name`), `intrinsics`; little-endian uint16 per pixel in parts, 0 = background |
| `physics.get` | — | `gravity` (m/s², Z), `floor_friction`, `timestep`, `cone`, `impratio`, `integrator`, `iterations`, `feedforward`, `dynamics` (`physics`, `kinematic`, `hybrid`), `runtime` (`page` or `worker`), `command_delay_ms` (`p50`, `p95`, `max`, `count`: how long recent commands waited to be used) |
| `physics.set` | `gravity?`, `floor_friction?`, `cone?` (`elliptic`, `pyramidal`), `impratio?` (1–100), `feedforward?` (bool: velocity feedforward, on by default, saved with the scene, no rebuild) | as `physics.get`, after any rebuild |
| `catalog.list` | `kind?` (`object`, `robot`, `environment`, `light`, `camera`), `search?` | `items[]`: `id`, `kind`, `name`, `categories`, `description?`, `size?` [w, d, h] m, `mass?`, `fixed?`, `placement?`, `source`, `license?` |
| `scene.get` | — | `environment`, `robots[]`, `objects[]`, `cameras[]`, `lights[]` (ids, live poses, sizes, `on`), and `spec` |
| `scene.apply` | `edits[]` or `spec`, `dry_run?`, `seed?` | `ok`, `dry_run`, `results[]`, `notes[]`, `seed` |
| `scene.settle` | `seconds?` (0.05–10), `threshold?` (m) | `seconds`, `items[]`: `id`, `name`, `moved` (m), `fell`, `tipped` |
| `scene.contacts` | `object?` (a name or id) | `contacts[]`: `a`, `b`, `a_id`, `b_id`, `position`, `normal`, `force` (N) |
| `scene.save` | `name` | `name`, `id?` (saved in the signed-in account) |
| `scene.open` | `name` (or id) | `id`, `name` |
| `scene.list_saved` | — | `scenes[]`: `id`, `name`, `updated` |
| `scene.export_mujoco` | — | `name`, `missing[]`, `bytes`; zip in parts |
| `robot.keyframe` | `robot?`, `name`, `apply?` (default true) | `robot`, `name`, `q` (the keyframe's arm joints), `applied`. With `apply`, the keyframe becomes the joint target; `apply: false` only reads it |
| `robot.grasp_state` | `robot?` | `held` (an object id or null), `held_name`, `squeeze` (N), `touching[]` (ids), `touching_names[]`, `gripper` (the measured reading below). An object is held when the tool presses it from opposite sides |
| `robot.ik` | `robot?`, `poses[]` (1–400: `position`, `orientation?` `[x, y, z, w]`), `seed?` (arm joints) | `q[]`, `ok[]`, `position_error[]` (m), `rotation_error[]` (rad), `near_singular[]`. Nothing moves. Each pose is solved from the previous solution (the first from `seed`, or the live arm), so a dense path comes back continuous |
| `object.attach` | `object`, `robot?` | `object`, `robot` (a kinematic grasp in that robot's hand) |
| `object.release` | — | `released` |
| `object.set_pose` | `object`, `position` (centre, m), `quat_xyzw?` | `object`, `position`. A free object is there at once, at rest; it is also where a reset puts it |
| `object.force` | `object`, `force` [N, world], `duration?` (s) | `object` |
| `scene.reset` | `robot?`, `seed?` (a whole number from 0) | `seed` (the spawn areas' layout seed, or null when there are none), `placed[]`, `missing[]` (ids that did not fit). The toolbar's reset: back to the start or the active snapshot, every spawn area laid out from `seed` (a new one when absent), every goal started over, and the robot's command and trajectory released |
| `zone.add` | `role` (`spawn` or `goal`), `name?`, where: `at` ([x, y] or [x, y, z], the zone's floor) or `on` (an object, with `at` [x, y] on it) or, a goal only, `around` (an object it wraps and moves with); `size?` [w, d, h] m, `yaw_deg?`. Spawn: `objects?` (defaults to the free objects standing there), `turn?` (`any`, `keep`, or the most in degrees), `seed?`. Goal: `done_when` (the object that must be inside), `hold?` (s, default 0.5) | `zone` (as in `zone.list`) |
| `zone.list` | — | `zones[]`: `id`, `name`, `role`, `position`, `yaw_deg`, `size`; spawn: `objects[]`, `turn`, `turn_limit_deg`, `seed`; goal: `done_when`, `hold_seconds`, `moves_with`, `inside`, `met`, `met_at` (simulation s) |
| `zone.remove` | `zone` (a name or id) | `removed` |
| `ui.set` | `panel` (below), `ttl?` (s, 1–60, default 15) | `panel` (its id), `ttl` |
| `ui.clear` | `panel` (an id) | `panel`, `cleared` |

All positions are world frame, metres, Z up. Quaternions are `[x, y, z, w]`.
`yaw` and `fov` are degrees.

### Scene edits

`scene.apply` with `edits` applies them in order, all or nothing: the first
edit that cannot be made fails the batch, the error's `details.edit` says
which, and the scene is unchanged. A successful batch is one model rebuild and
one Undo step in the app.

| `op` | Fields | Meaning |
| --- | --- | --- |
| `add` | `type`: `object`, `robot`, `camera` or `light`; `key?`; `name?`; and the fields below | Add an item. A `name` that already exists updates that item instead |
| `update` | `ref`, then any fields of its type | Change an item; placement fields move it |
| `remove` | `ref` | Remove an item |
| `clear` | `robots?`, `keep?` (refs) | Remove every object, camera and light (and robot, with `robots: true`) except those kept |
| `environment` | `id` | Switch the environment preset |
| `scatter` | `kinds[]`, `keys?`, `names?`, `on?`, `min_gap?`, `seed?` | Add one object per kind, spread over `on` without overlap |

Fields by type:

- **object**: `kind` (catalogue id), `at` ([x, y] on the floor or [x, y, z]:
  the centre of the object's base), `on`, `next_to` + `side` (`+x`, `-x`, `+y`,
  `-y`) + `gap`, `inside`, `size` [w, d, h] (exact for primitives, a uniform fit
  for meshes), `scale`, `mass`, `color` (`#rrggbb` or [r, g, b, a?] 0–1,
  primitives only), `fixed`, `friction`, `yaw` (keeps a mesh's spawn tilt) or
  `quat_xyzw`.
- **robot**: `model` (catalogue id), `at`, `yaw`, `on`, `next_to`, `side`, `gap`.
- **camera**: `at` (required), `look_at` (a ref or [x, y, z]; default the scene's
  centre), `fov`.
- **light**: `kind` (`point`, `spot`, `directional`, `area`), `at`, `look_at`,
  `color`, `intensity`.

A `ref` (and `on`, `next_to`, `inside`, `look_at`) is an item's id, its name, the
label the Scene Tree shows (`cube 2`), the `key` of an item added earlier in the
same batch, or for a robot its catalogue model when only one such robot is in
the scene. `on` also takes `"floor"`.

Placement rules: `on` finds the free spot nearest the support's centre (or
nearest `at`); `next_to` stays on the surface `on` names, or else on the
reference's own support, and without a `side` takes the side with the most
room; `inside` drops the object in from
just above the container. When nothing fits the batch fails with `no_space`.
An explicit `at` is honoured even when it overlaps, with a note. A scene always
keeps one robot: clearing every robot without adding one keeps the first, with
a note.

Results carry, per edit, `op`, `type`, `edit` (its index), `id`, `key`,
`name`, `label`, `kind`, `pose` (`position` of the centre, `quat_xyzw`), `at`,
`size`, `on`, `side` and `notes`.

### Scene documents

`scene.apply` with `spec` makes the scene match a document with the sections
`environment`, `robots`, `objects`, `cameras` and `lights`. Items carrying an
`id`, or the `name` of an existing item, are kept and updated; items the
document leaves out are removed; the rest are added. Robots are left alone
when the document has no `robots` section. Objects that rest `on`, sit
`next_to` or drop `inside` another document object are placed after it.
`scene.get` returns the current scene in this shape as `spec`, so reading,
editing and applying round-trips without changing ids.

### Script panels

A script can show a panel of controls in the Sim2Bot tab, inside its bridge
thumbnail (`Sim.panel()` in the SDK). `ui.set` draws or redraws a whole panel; the browser keeps it for `ttl`
seconds, so the script sends it again every few seconds while it runs and a
script that dies leaves nothing behind for long. `ui.set` and `ui.clear` are
answered at once, even while a long request from the same script is still
running. A tab shows at most four panels; a fifth is refused with `too_many`.

```json
{ "id": "panel_3f9a0c1d2e4b", "title": "Pick demo", "visible": true, "busy": false,
  "controls": [
    { "id": "button_2", "kind": "button", "label": "Pick the apple", "style": "primary",
      "enabled": true, "visible": true, "while_busy": false, "busy": false, "hint": "..." },
    { "id": "toggle_4", "kind": "toggle", "label": "Slow motion", "value": false },
    { "id": "text_1", "kind": "text", "label": "", "value": "Ready" } ] }
```

`kind` is `button`, `toggle` or `text`; another kind is refused with
`not_supported`. Ids are 1–64 letters, digits, `_`, `.`, `:` or `-`. A panel
holds up to 24 controls; labels are cut at 60 characters, text at 200.
`style` is `primary`, `secondary` (the default) or `danger`. While the panel
is `busy`, buttons without `while_busy` are greyed out; `busy` on a button
marks the one whose action is running. Fields the browser does not know are
ignored.

A press in the tab is sent from the simulator to every controller in its
room; the script that owns the panel acts on it, the others ignore it:

```json
{ "type": "ui_event", "panel": "panel_3f9a0c1d2e4b", "control": "toggle_4", "event": "change", "value": true }
```

`event` is `click` for a button and `change` (with the new `value`) for a
toggle. The browser does not change a panel on its own: the script redraws it
(a toggle's new state, a busy button) with its next `ui.set`.

### Error codes

| Code | Meaning |
| --- | --- |
| `bad_request`, `bad_params`, `bad_edit` | A field is missing, misspelt or out of range; the hint names the fields that exist |
| `unknown_method` | This browser does not answer that method (reload the tab) |
| `unknown_asset`, `unknown_environment` | Not in the catalogue; `details.suggestions` has close ids |
| `unknown_ref`, `ambiguous_ref` | Nothing (or more than one thing) in the scene has that name |
| `unknown_scene` | No saved scene by that name |
| `no_space` | No free space where the item was asked to go |
| `limit`, `too_many` | Over a batch or scene limit (`app.limits`), or more than four script panels |
| `not_supported` | This browser cannot do it here (a control kind, depth without float render targets, an export) |
| `scene_busy`, `not_ready` | The scene is loading or the simulator is starting; try again |
| `unknown_robot`, `wrong_length`, `bad_command`, `rejected` | A command or action was refused |
| `timeout` | The physics did not advance in time (a background tab runs at about one frame a second) |
| `no_simulator`, `simulator_disconnected`, `too_many_requests` | Sent by the bridge |
| `internal` | A Sim2Bot fault; the app's Log tab has the detail |
