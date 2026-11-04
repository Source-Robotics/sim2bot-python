"""An MCP server, so AI agents can build and inspect Sim2Bot scenes.

Run ``sim2bot mcp`` as a stdio MCP server from Claude, Cursor, or any client
that speaks the Model Context Protocol. It connects to the local bridge (and
starts one if needed) the first time a tool is used, then builds scenes in
the Sim2Bot tab you have open and signed in.

Add it to a client's MCP configuration, for example::

    {
      "mcpServers": {
        "sim2bot": { "command": "sim2bot", "args": ["mcp"] }
      }
    }

The tools build and check scenes; they do not drive robots. Every tool is a
typed operation over the scene API: there is deliberately no "run any code"
tool, which keeps the bridge a relay and the browser the authority.

No dependency beyond this package: the protocol is newline-delimited JSON-RPC
on stdin and stdout, small enough to implement here, and this keeps the
server working on every Python the SDK supports.
"""

from __future__ import annotations

import base64
import json
import os
import sys
import traceback
from typing import Any, Callable, Optional, TextIO

from .errors import Sim2BotError

SERVER_NAME = "sim2bot"
PROTOCOL_VERSIONS = ("2025-06-18", "2025-03-26", "2024-11-05")

INSTRUCTIONS = """\
Sim2Bot is a robot simulator running in the user's browser (MuJoCo physics).
These tools build and inspect its scene.

Work like this:
1. describe_scene first: what is there now (robots, objects, cameras, lights).
2. search_catalog for the exact ids you may use. Only catalogue ids work;
   unknown names fail with suggestions. Sizes are in metres.
3. apply_scene with dry_run=true to check a batch, then without to apply it.
   Place by relation where you can: "on": "table", "next_to": "apple",
   "inside": "orange-perforated-basket". "at" is where an object's base stands.
4. settle to let physics run a moment and see whether anything fell.
5. look to see a picture, and fix what is wrong.

Units: metres, degrees for yaw and fov, Z up. A scene always keeps one robot:
replace the default by clearing robots and adding one in the same batch.
"""

EDIT_SCHEMA: dict = {
    "type": "object",
    "description": (
        "One scene edit. op=add needs type (object|robot|camera|light): objects take kind "
        "(a catalogue id), robots take model; cameras need at. op=update and op=remove take ref "
        "(a name, id, or the key of an item added earlier in the same batch). op=clear empties "
        "the scene (robots too with robots=true). op=environment takes id. op=scatter spreads "
        "kinds over on without overlap."
    ),
    "properties": {
        "op": {"type": "string", "enum": ["add", "update", "remove", "clear", "environment", "scatter"]},
        "type": {"type": "string", "enum": ["object", "robot", "camera", "light"]},
        "key": {"type": "string", "description": "A name for this item inside the batch, for later edits to refer to."},
        "kind": {"type": "string", "description": "Catalogue id of an object (apple, table, cube) or a light kind (point, spot, directional, area)."},
        "model": {"type": "string", "description": "Catalogue id of a robot, e.g. franka-emika-panda."},
        "name": {"type": "string"},
        "ref": {"type": "string"},
        "id": {"type": "string", "description": "Environment id for op=environment."},
        "at": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 3,
               "description": "Where it stands, metres: [x, y] on the floor or [x, y, z_base]. Cameras and lights: their position."},
        "on": {"type": "string", "description": "Rest on top of this object (or 'floor')."},
        "next_to": {"type": "string", "description": "Beside this object or robot, on the same surface."},
        "side": {"type": "string", "enum": ["+x", "-x", "+y", "-y"]},
        "gap": {"type": "number", "description": "Metres between it and next_to."},
        "inside": {"type": "string", "description": "Drop into this container."},
        "size": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3,
                 "description": "Full width, depth, height in metres."},
        "scale": {"type": "number"},
        "mass": {"type": "number", "description": "Kilograms."},
        "color": {"type": "string", "description": "#rrggbb (primitives and lights)."},
        "fixed": {"type": "boolean", "description": "Weld it in place."},
        "friction": {"type": "number"},
        "yaw": {"type": "number", "description": "Heading in degrees about +Z."},
        "quat_xyzw": {"type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4},
        "look_at": {"description": "Cameras and lights: a name or [x, y, z].",
                    "anyOf": [{"type": "string"}, {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}]},
        "fov": {"type": "number", "description": "Camera vertical field of view, degrees."},
        "intensity": {"type": "number"},
        "robots": {"type": "boolean", "description": "op=clear: remove robots too."},
        "keep": {"type": "array", "items": {"type": "string"}, "description": "op=clear: names or ids to keep."},
        "kinds": {"type": "array", "items": {"type": "string"}, "description": "op=scatter: one catalogue id per object."},
        "keys": {"type": "array", "items": {"type": "string"}},
        "names": {"type": "array", "items": {"type": "string"}},
        "min_gap": {"type": "number", "description": "op=scatter: least metres between objects."},
        "seed": {"type": "integer", "description": "op=scatter: repeatable layout."},
    },
    "required": ["op"],
}

TOOLS: list[dict] = [
    {
        "name": "describe_scene",
        "description": "What is in the scene now: environment, robots, objects (with sizes, poses, what each rests on), cameras, lights. Use this first.",
        "inputSchema": {
            "type": "object",
            "properties": {"include_spec": {"type": "boolean", "description": "Also return the scene as a spec document (JSON) that apply_scene accepts."}},
        },
    },
    {
        "name": "search_catalog",
        "description": "Find what can be added: objects (with real sizes in metres, mass, where they go), robots, environments, lights. Use only ids found here.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "query": {"type": "string", "description": "Words to match, e.g. 'fruit' or 'basket'. Empty lists everything of the kind."},
                "kind": {"type": "string", "enum": ["object", "robot", "environment", "light", "camera"]},
            },
        },
    },
    {
        "name": "apply_scene",
        "description": (
            "Change the scene. Give either edits (applied in order, all or nothing) or spec (the whole scene: "
            "environment, robots, objects, cameras, lights; items it leaves out are removed). Use dry_run=true to "
            "check first. Errors name the failing edit and suggest fixes. The user can Undo the whole batch in the app."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "edits": {"type": "array", "items": EDIT_SCHEMA},
                "spec": {"type": "object", "description": "A scene document, the shape describe_scene(include_spec=true) returns."},
                "dry_run": {"type": "boolean"},
                "seed": {"type": "integer"},
            },
        },
    },
    {
        "name": "settle",
        "description": "Run the physics for a moment and report what moved, fell or tipped over. Use after building to check the scene is stable.",
        "inputSchema": {"type": "object", "properties": {"seconds": {"type": "number", "minimum": 0.05, "maximum": 10}}},
    },
    {
        "name": "look",
        "description": "A picture of the scene, to check your work. Views frame the whole scene; camera renders a scene camera instead.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "view": {"type": "string", "enum": ["three-quarter", "top", "front", "side", "back", "current"]},
                "camera": {"type": "string", "description": "A scene camera id, e.g. custom:<id> from describe_scene."},
                "width": {"type": "integer", "minimum": 64, "maximum": 1600},
                "height": {"type": "integer", "minimum": 64, "maximum": 1200},
            },
        },
    },
    {
        "name": "save_scene",
        "description": "Save the scene to the user's Sim2Bot account under a name (a new version if the name exists).",
        "inputSchema": {"type": "object", "properties": {"name": {"type": "string"}}, "required": ["name"]},
    },
    {
        "name": "list_saved_scenes",
        "description": "Scenes saved in the user's account.",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "open_scene",
        "description": "Open a saved scene, replacing the one on screen.",
        "inputSchema": {"type": "object", "properties": {"name": {"type": "string"}}, "required": ["name"]},
    },
    {
        "name": "performance",
        "description": "How the Sim2Bot tab is performing: frame and physics rates, real-time factor, telemetry and camera rates, how long commands wait, and how closely each robot follows its controller (ms behind, mm trailing).",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "export_mujoco",
        "description": "Write the scene as a stock MuJoCo zip (scene.xml and robot packages) to a file path on this machine, for training elsewhere.",
        "inputSchema": {"type": "object", "properties": {"path": {"type": "string"}}, "required": ["path"]},
    },
]


class _Server:
    def __init__(self, connect: Callable[[], Any]) -> None:
        self._connect = connect
        self._sim: Any = None

    def sim(self) -> Any:
        if self._sim is None:
            self._sim = self._connect()
        return self._sim

    def close(self) -> None:
        if self._sim is not None:
            try:
                self._sim.close()
            except Exception:
                pass
            self._sim = None

    # -- tools ------------------------------------------------------------------

    def call(self, name: str, arguments: dict) -> list[dict]:
        sim = self.sim()
        scene = sim.scene
        if name == "describe_scene":
            text = scene.describe()
            content = [{"type": "text", "text": text}]
            if arguments.get("include_spec"):
                content.append({"type": "text", "text": json.dumps(scene.spec(), indent=1)})
            return content
        if name == "search_catalog":
            items = sim.catalog(kind=arguments.get("kind") or None, search=arguments.get("query") or None)
            if not items:
                return [{"type": "text", "text": "Nothing matches. Try fewer words, or no query to list everything."}]
            return [{"type": "text", "text": "\n".join(item.describe() for item in items)}]
        if name == "apply_scene":
            if "spec" in arguments and arguments["spec"] is not None:
                report = scene.apply(arguments["spec"], dry_run=bool(arguments.get("dry_run")), seed=arguments.get("seed"))
            elif "edits" in arguments and arguments["edits"] is not None:
                report = scene.apply(list(arguments["edits"]), dry_run=bool(arguments.get("dry_run")), seed=arguments.get("seed"))
            else:
                raise ValueError("Give edits (a list) or spec (an object).")
            compact = [
                {key: item[key] for key in ("op", "type", "key", "id", "name", "kind", "at", "size", "on", "side", "notes") if key in item}
                for item in report.results
            ]
            return [
                {"type": "text", "text": str(report)},
                {"type": "text", "text": json.dumps({"results": compact, "notes": report.notes, "seed": report.seed})},
            ]
        if name == "settle":
            return [{"type": "text", "text": str(scene.settle(seconds=float(arguments.get("seconds") or 1.0)))}]
        if name == "look":
            png = sim.screenshot(
                view=str(arguments.get("view") or "three-quarter"),
                camera=arguments.get("camera") or None,
                width=int(arguments.get("width") or 800),
                height=int(arguments.get("height") or 500),
            )
            return [{"type": "image", "data": base64.b64encode(png).decode("ascii"), "mimeType": "image/png"}]
        if name == "save_scene":
            saved = scene.save(str(arguments["name"]))
            return [{"type": "text", "text": f"Saved as {saved.get('name')!r}."}]
        if name == "list_saved_scenes":
            scenes = scene.saved()
            text = "\n".join(f"{item.get('name')}  (updated {item.get('updated')})" for item in scenes) or "No saved scenes."
            return [{"type": "text", "text": text}]
        if name == "open_scene":
            opened = scene.open(str(arguments["name"]))
            return [{"type": "text", "text": f"Opened {opened.get('name')!r}."}]
        if name == "performance":
            perf = sim.performance()
            delay = perf.get("command_delay_ms") or {}
            lines = [
                f"Drawing {perf.get('frame_hz')} frames/s; physics {perf.get('physics_step_hz')} steps/s on the {perf.get('runtime')}, "
                f"real time x{perf.get('real_time_factor')}; dynamics {perf.get('dynamics')}, velocity feedforward "
                f"{'on' if perf.get('feedforward') else 'off'}.",
                f"Telemetry {perf.get('telemetry_hz')} packets/s per robot; cameras {perf.get('camera_fps')} fps; "
                + (f"commands wait {delay.get('p50')} ms (p95 {delay.get('p95')} ms)." if delay else "no recent commands."),
            ]
            for robot in perf.get("robots") or []:
                lag = robot.get("lag_ms")
                lines.append(
                    f"{robot.get('name')}: {robot.get('commands_per_s')} commands/s, "
                    + (f"{lag} ms behind, tool trails {robot.get('trail_mm')} mm." if lag is not None else "not moving enough to measure lag.")
                )
            return [{"type": "text", "text": "\n".join(lines)}]
        if name == "export_mujoco":
            path = os.path.abspath(os.path.expanduser(str(arguments["path"])))
            missing = scene.export_mujoco(path)
            lines = [f"Wrote {path}. Unzip it and run: python -m mujoco.viewer --mjcf=\"$PWD/scene.xml\""]
            lines += [f"Not carried over: {item.get('feature')}: {item.get('reason')}" for item in missing]
            return [{"type": "text", "text": "\n".join(lines)}]
        raise ValueError(f"No tool called {name!r}.")

    # -- protocol ---------------------------------------------------------------

    def handle(self, message: dict) -> Optional[dict]:
        method = message.get("method")
        request_id = message.get("id")
        is_request = "id" in message
        params = message.get("params") if isinstance(message.get("params"), dict) else {}
        if method == "initialize":
            asked = params.get("protocolVersion")
            version = asked if asked in PROTOCOL_VERSIONS else PROTOCOL_VERSIONS[0]
            return _result(request_id, {
                "protocolVersion": version,
                "capabilities": {"tools": {"listChanged": False}},
                "serverInfo": {"name": SERVER_NAME, "version": _version()},
                "instructions": INSTRUCTIONS,
            })
        if method == "ping":
            return _result(request_id, {}) if is_request else None
        if method == "tools/list":
            return _result(request_id, {"tools": TOOLS})
        if method == "tools/call":
            name = str(params.get("name") or "")
            arguments = params.get("arguments") if isinstance(params.get("arguments"), dict) else {}
            try:
                content = self.call(name, arguments)
                return _result(request_id, {"content": content, "isError": False})
            except Sim2BotError as error:
                return _result(request_id, {"content": [{"type": "text", "text": _error_text(error)}], "isError": True})
            except (TimeoutError, ConnectionError, OSError) as error:
                self.close()
                return _result(request_id, {"content": [{"type": "text", "text": (
                    f"Sim2Bot is not connected ({error}). Open Sim2Bot in the browser, sign in, "
                    "and press Connect in the Python panel; then try again."
                )}], "isError": True})
            except (ValueError, TypeError, KeyError) as error:
                return _result(request_id, {"content": [{"type": "text", "text": f"Invalid arguments: {error}"}], "isError": True})
            except Exception as error:  # pragma: no cover - reported, never raised
                traceback.print_exc(file=sys.stderr)
                return _result(request_id, {"content": [{"type": "text", "text": f"Sim2Bot failed: {error}"}], "isError": True})
        if not is_request:
            return None  # notifications (initialized, cancelled) need no answer
        return {"jsonrpc": "2.0", "id": request_id, "error": {"code": -32601, "message": f"Method not found: {method}"}}


def _result(request_id: Any, result: dict) -> dict:
    return {"jsonrpc": "2.0", "id": request_id, "result": result}


def _error_text(error: Sim2BotError) -> str:
    text = f"[{error.code}] {error.message}"
    if error.hint:
        text += f"\nHint: {error.hint}"
    if error.details:
        text += f"\nDetails: {json.dumps(error.details)}"
    return text


def _version() -> str:
    try:
        import importlib.metadata

        return importlib.metadata.version("sim2bot")
    except Exception:  # pragma: no cover
        return "0"


def serve(
    connect: Optional[Callable[[], Any]] = None,
    stdin: TextIO = sys.stdin,
    stdout: TextIO = sys.stdout,
    url: Optional[str] = None,
    room: Optional[str] = None,
) -> int:
    """Run the MCP server on stdio until stdin closes.

    Args:
        connect: Makes the connected client on first use. Defaults to
            ``Sim(auto_bridge=True, wait_for_sim=True)`` on ``url`` and ``room``.
        stdin: Where JSON-RPC requests arrive, one per line.
        stdout: Where answers go. Nothing else is ever written here.
        url: Bridge control URL.
        room: Pairing room shared with the browser tab.
    """
    if connect is None:
        from .client import Sim

        def connect() -> Any:
            options: dict = {"auto_bridge": True, "wait_for_sim": True, "wait_for_sim_timeout": 15.0}
            if url:
                options["url"] = url
            if room:
                options["room"] = room
            return Sim(**options).connect()

    server = _Server(connect)
    try:
        for line in stdin:
            line = line.strip()
            if not line:
                continue
            try:
                message = json.loads(line)
            except ValueError:
                _write(stdout, {"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "Parse error"}})
                continue
            batch = message if isinstance(message, list) else [message]
            answers = [server.handle(item) for item in batch if isinstance(item, dict)]
            for answer in answers:
                if answer is not None:
                    _write(stdout, answer)
    finally:
        server.close()
    return 0


def _write(stdout: TextIO, message: dict) -> None:
    stdout.write(json.dumps(message) + "\n")
    stdout.flush()


__all__ = ["serve", "TOOLS", "INSTRUCTIONS"]
