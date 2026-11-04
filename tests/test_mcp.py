"""The MCP server, driven over its stdio protocol with a stand-in simulator."""

from __future__ import annotations

import base64
import io
import json

from sim2bot import SceneError, SceneReport, SettleReport
from sim2bot.catalog import CatalogItem
from sim2bot.mcp import TOOLS, serve


class FakeScene:
    def __init__(self) -> None:
        self.applied: list = []

    def describe(self) -> str:
        return "environment: studio\nrobots (1):\n  Franka Emika Panda"

    def spec(self) -> dict:
        return {"environment": "studio", "objects": []}

    def apply(self, spec, dry_run=False, seed=None):
        if isinstance(spec, list) and spec and spec[0].get("kind") == "aple":
            raise SceneError(
                'No object called "aple".',
                code="unknown_asset",
                hint='Did you mean "apple"?',
                details={"edit": 0, "suggestions": ["apple"]},
            )
        self.applied.append((spec, dry_run))
        return SceneReport(dry_run=dry_run, results=[{"op": "add", "type": "object", "id": "obj_1", "kind": "apple", "at": [0.5, 0, 0.4]}])

    def settle(self, seconds=1.0):
        return SettleReport(seconds=seconds)


class FakeSim:
    def __init__(self) -> None:
        self.scene = FakeScene()
        self.closed = False

    def catalog(self, kind=None, search=None):
        return [CatalogItem(id="apple", kind="object", size=(0.075, 0.075, 0.072), mass=0.15, placement=["surface"])]

    def screenshot(self, view="current", camera=None, width=960, height=600, path=None):
        return b"\x89PNG fake"

    def performance(self) -> dict:
        return {"frame_hz": 60, "physics_step_hz": 500, "runtime": "worker", "real_time_factor": 1.0,
                "dynamics": "physics", "feedforward": True, "telemetry_hz": 59, "camera_fps": 0,
                "command_delay_ms": {"p50": 0.9, "p95": 1.1},
                "robots": [{"name": "Franka Emika Panda", "commands_per_s": 100, "lag_ms": 6, "trail_mm": 4.8}]}

    def close(self) -> None:
        self.closed = True


def run(*messages: dict, sim: FakeSim | None = None) -> list[dict]:
    fake = sim or FakeSim()
    stdin = io.StringIO("".join(json.dumps(message) + "\n" for message in messages))
    stdout = io.StringIO()
    serve(connect=lambda: fake, stdin=stdin, stdout=stdout)
    return [json.loads(line) for line in stdout.getvalue().splitlines()]


def call(name: str, arguments: dict, request_id: int = 1) -> dict:
    return {"jsonrpc": "2.0", "id": request_id, "method": "tools/call", "params": {"name": name, "arguments": arguments}}


def test_initialize_negotiates_a_version_and_says_how_to_work():
    [answer] = run({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}})
    assert answer["result"]["protocolVersion"] == "2024-11-05"
    assert "describe_scene first" in answer["result"]["instructions"]
    [answer] = run({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "1999-01-01"}})
    assert answer["result"]["protocolVersion"] == "2025-06-18"


def test_notifications_get_no_answer_and_unknown_methods_an_error():
    answers = run(
        {"jsonrpc": "2.0", "method": "notifications/initialized"},
        {"jsonrpc": "2.0", "id": 9, "method": "resources/list"},
    )
    assert answers == [{"jsonrpc": "2.0", "id": 9, "error": {"code": -32601, "message": "Method not found: resources/list"}}]


def test_tools_have_schemas_and_no_run_any_code_tool():
    [answer] = run({"jsonrpc": "2.0", "id": 1, "method": "tools/list"})
    names = [tool["name"] for tool in answer["result"]["tools"]]
    assert names == [tool["name"] for tool in TOOLS]
    assert not any("exec" in name or "code" in name for name in names)
    for tool in answer["result"]["tools"]:
        assert tool["inputSchema"]["type"] == "object"


def test_apply_reports_results_and_a_refusal_is_a_readable_tool_error():
    sim = FakeSim()
    ok, refused = run(
        call("apply_scene", {"edits": [{"op": "add", "type": "object", "kind": "apple"}], "dry_run": True}, 1),
        call("apply_scene", {"edits": [{"op": "add", "type": "object", "kind": "aple"}]}, 2),
        sim=sim,
    )
    assert ok["result"]["isError"] is False
    assert "Would apply 1 edit" in ok["result"]["content"][0]["text"]
    assert json.loads(ok["result"]["content"][1]["text"])["results"][0]["kind"] == "apple"
    assert sim.scene.applied[0][1] is True
    assert refused["result"]["isError"] is True
    text = refused["result"]["content"][0]["text"]
    assert "[unknown_asset]" in text and 'Did you mean "apple"' in text


def test_look_returns_an_image_and_search_lists_sizes():
    picture, found = run(call("look", {"view": "top"}, 1), call("search_catalog", {"query": "fruit"}, 2))
    image = picture["result"]["content"][0]
    assert image["type"] == "image" and image["mimeType"] == "image/png"
    assert base64.b64decode(image["data"]).startswith(b"\x89PNG")
    assert "apple (object)  0.075 × 0.075 × 0.072 m  0.15 kg" in found["result"]["content"][0]["text"]


def test_a_missing_browser_is_explained_and_retried_next_time():
    attempts = []

    def connect():
        attempts.append(1)
        raise TimeoutError("Timed out waiting for Sim2Bot browser simulator")

    stdin = io.StringIO(json.dumps(call("describe_scene", {}, 1)) + "\n" + json.dumps(call("describe_scene", {}, 2)) + "\n")
    stdout = io.StringIO()
    serve(connect=connect, stdin=stdin, stdout=stdout)
    answers = [json.loads(line) for line in stdout.getvalue().splitlines()]
    assert all(answer["result"]["isError"] for answer in answers)
    assert "press Connect in the Python panel" in answers[0]["result"]["content"][0]["text"]
    assert len(attempts) == 2


def test_the_server_starts_as_a_module_too():
    """`python -m sim2bot.cli mcp` (how the demo launcher starts it) answers."""
    import subprocess
    import sys

    result = subprocess.run(
        [sys.executable, "-m", "sim2bot.cli", "mcp"],
        input=json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/list"}) + "\n",
        capture_output=True, text=True, timeout=30,
    )
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout.splitlines()[0])["result"]["tools"]


def test_performance_reads_like_the_info_panel():
    [answer] = run(call("performance", {}))
    text = answer["result"]["content"][0]["text"]
    assert "physics 500 steps/s on the worker" in text
    assert "Franka Emika Panda: 100 commands/s, 6 ms behind, tool trails 4.8 mm." in text
