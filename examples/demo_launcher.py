"""Buttons for the scene demos, so you can start one and watch it in Sim2Bot.

Opens a small page on http://localhost:8790 with a button per demo, a live log,
and a light showing whether a Sim2Bot tab is connected and streaming. Put the
page beside your Sim2Bot tab, press a button, and watch the tab.

    python examples/demo_launcher.py

The page only starts the demos listed below, one at a time, and listens on
localhost only. A browser tab cannot start programs on your computer, which is
why this is a separate page rather than a button inside Sim2Bot.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = int(os.environ.get("SIM2BOT_DEMO_PORT", "8790"))
WORK = os.path.join(tempfile.gettempdir(), "sim2bot-demo")  # where the examples write pictures

DEMOS = {
    "build": ("Build a scene", "A Franka, a table, an apple, a can, a basket and a camera, then a settle check.", ["build_scene.py"]),
    "pick": ("Pick the apple", "Fingers around the apple, into the basket. Needs the scene from Build.", ["scripted_pick.py"]),
    "spec": ("UR5e from a spec", "A whole workbench from one dict, checked with a dry run first.", ["scene_from_spec.py"]),
    "agent": ("Agent session (MCP)", "What an AI agent does through sim2bot mcp: search, dry run, build, settle, look.", ["@agent"]),
    "scatter": ("Scatter fruit", "Five repeatable random layouts, a picture of each.", ["scatter_variations.py", "5"]),
    "all": ("Run them all", "Build, pick, spec, then the agent session.", ["build_scene.py", "|", "scripted_pick.py", "|", "scene_from_spec.py", "|", "@agent"]),
}

AGENT_SPEC = {
    "environment": "studio",
    "robots": [{"model": "franka-emika-panda", "at": [0, 0]}],
    "objects": [
        {"name": "table", "kind": "table", "at": [0.5, 0, 0], "size": [0.5, 0.8, 0.4]},
        {"name": "apple", "kind": "apple", "on": "table"},
        {"name": "orange", "kind": "orange", "on": "table", "next_to": "apple", "side": "+y", "gap": 0.04},
        {"name": "bowl", "kind": "orange-perforated-basket", "on": "table", "at": [0.5, -0.25]},
    ],
}

AGENT_STEPS = [
    ("initialize", "initialize", {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "demo-agent", "version": "0"}}),
    ("search the catalogue for fruit", "tools/call", {"name": "search_catalog", "arguments": {"query": "fruit"}}),
    ("check the scene with a dry run (nothing changes)", "tools/call", {"name": "apply_scene", "arguments": {"spec": AGENT_SPEC, "dry_run": True}}),
    ("build it", "tools/call", {"name": "apply_scene", "arguments": {"spec": AGENT_SPEC}}),
    ("let the physics run for a second", "tools/call", {"name": "settle", "arguments": {"seconds": 1}}),
    ("describe what is there", "tools/call", {"name": "describe_scene", "arguments": {}}),
    ("ask for a banana (not in the catalogue)", "tools/call", {"name": "apply_scene", "arguments": {"edits": [{"op": "add", "type": "object", "kind": "banana", "on": "table"}]}}),
    ("take a picture", "tools/call", {"name": "look", "arguments": {"view": "three-quarter", "width": 640, "height": 400}}),
]


class Runner:
    """One demo at a time; its output goes to a shared log the page polls."""

    def __init__(self) -> None:
        self.lines: list[str] = []
        self.lock = threading.Lock()
        self.current: str | None = None
        self.process: subprocess.Popen | None = None
        self.stop_requested = False
        self.status = {"tab": False, "streaming": False, "robots": []}

    def log(self, text: str) -> None:
        with self.lock:
            for line in text.rstrip("\n").splitlines() or [""]:
                self.lines.append(f"{time.strftime('%H:%M:%S')}  {line}")

    def start(self, key: str) -> str:
        with self.lock:
            if self.current:
                return f"{DEMOS[self.current][0]} is still running"
            self.current = key
            self.stop_requested = False
        threading.Thread(target=self._run, args=(key,), daemon=True).start()
        return "started"

    def stop(self) -> None:
        self.stop_requested = True
        if self.process and self.process.poll() is None:
            self.process.terminate()

    def _run(self, key: str) -> None:
        title, _, plan = DEMOS[key]
        self.log(f"=== {title}")
        try:
            steps = [step for step in " ".join(plan).split(" | ")]
            for step in steps:
                if self.stop_requested:
                    break
                parts = step.split()
                if parts[0] == "@agent":
                    self._agent()
                else:
                    self._script(parts[0], parts[1:])
                if len(steps) > 1 and not self.stop_requested:
                    self.log("(a few seconds to look)")
                    time.sleep(5)
            self.log("=== stopped" if self.stop_requested else f"=== {title}: done")
        except Exception as error:  # reported on the page, never raised into the server
            self.log(f"!!! {type(error).__name__}: {error}")
        finally:
            with self.lock:
                self.current = None
                self.process = None

    def _script(self, name: str, args: list[str]) -> None:
        self.log(f"--- {name} {' '.join(args)}".rstrip())
        os.makedirs(WORK, exist_ok=True)
        self.process = subprocess.Popen(
            [sys.executable, "-u", os.path.join(HERE, name), *args],
            cwd=WORK, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        )
        for line in self.process.stdout:  # type: ignore[union-attr]
            self.log("    " + line.rstrip())
        code = self.process.wait()
        self.log(f"--- {name} finished ({'ok' if code == 0 else f'exit {code}'})")

    def _agent(self) -> None:
        self.log("--- sim2bot mcp: an agent's tool calls, one every 3 s")
        self.process = server = subprocess.Popen(
            [sys.executable, "-m", "sim2bot.cli", "mcp"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
        )
        try:
            for number, (caption, method, params) in enumerate(AGENT_STEPS, start=1):
                if self.stop_requested:
                    break
                self.log(f"  agent: {caption}")
                server.stdin.write(json.dumps({"jsonrpc": "2.0", "id": number, "method": method, "params": params}) + "\n")  # type: ignore[union-attr]
                if number == 1:
                    server.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n")  # type: ignore[union-attr]
                server.stdin.flush()  # type: ignore[union-attr]
                answer = json.loads(server.stdout.readline())  # type: ignore[union-attr]
                result = answer.get("result") or {}
                for part in result.get("content") or []:
                    if part["type"] == "image":
                        self.log("    (a picture came back: the agent can see its scene)")
                    elif not part["text"].startswith("{"):
                        prefix = "    ! " if result.get("isError") else "    "
                        for line in part["text"].splitlines()[:12]:
                            self.log(prefix + line)
                time.sleep(3)
        finally:
            if server.stdin:
                server.stdin.close()
            server.wait(timeout=10)

    def watch_tab(self) -> None:
        """Keep the connection light current: a tab, and telemetry flowing."""
        from sim2bot import Sim

        while True:
            try:
                with Sim(connect_timeout=2) as sim:
                    robots = sim.describe(timeout=2)
                    streaming = False
                    if robots:
                        end = time.time() + 1.5
                        while time.time() < end and not streaming:
                            streaming = sim.state(robots[0].index) is not None
                            time.sleep(0.1)
                    self.status = {"tab": bool(robots), "streaming": streaming, "robots": [r.name for r in robots]}
            except Exception:
                self.status = {"tab": False, "streaming": False, "robots": [], "bridge": "not running"}
            time.sleep(3)


RUNNER = Runner()

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Sim2Bot demos</title>
<style>
  :root { --bg:#f3f4f7; --card:#fff; --text:#1f2530; --muted:#5e6676; --line:rgba(30,40,55,.14); --accent:#3f6fd0; --good:#2f7d4f; --bad:#b03a3a; --log:#11151b; --logtext:#d9e1ec; }
  @media (prefers-color-scheme: dark) { :root { --bg:#0e1116; --card:#171b22; --text:#e8edf4; --muted:#9aa4b4; --line:rgba(230,232,235,.14); --accent:#8fb0f2; --good:#7ccb9a; --bad:#ef8f8f; --log:#0a0d11; } }
  * { box-sizing: border-box; }
  body { margin:0; background:var(--bg); color:var(--text); font:15px/1.5 ui-sans-serif, system-ui, -apple-system, "Segoe UI", sans-serif; }
  main { max-width: 960px; margin: 0 auto; padding: 28px 16px 40px; display:grid; gap:18px; }
  h1 { margin:0; font-size:22px; }
  p { margin:0; color:var(--muted); }
  .status { display:flex; gap:10px; align-items:center; font-size:14px; }
  .dot { width:10px; height:10px; border-radius:50%; background:var(--bad); }
  .dot.on { background:var(--good); }
  .grid { display:grid; grid-template-columns:repeat(auto-fit, minmax(210px, 1fr)); gap:12px; }
  button.demo { text-align:left; padding:14px; border-radius:10px; border:1px solid var(--line); background:var(--card); color:var(--text); cursor:pointer; display:grid; gap:4px; font:inherit; }
  button.demo:hover:not(:disabled) { border-color:var(--accent); }
  button.demo:disabled { opacity:.5; cursor:default; }
  button.demo b { font-size:15px; }
  button.demo span { font-size:13px; color:var(--muted); }
  button.demo.all { border-color:var(--accent); }
  .row { display:flex; gap:10px; align-items:center; justify-content:space-between; flex-wrap:wrap; }
  button.stop { padding:8px 14px; border-radius:8px; border:1px solid var(--line); background:var(--card); color:var(--bad); font:inherit; cursor:pointer; }
  pre { margin:0; background:var(--log); color:var(--logtext); border-radius:10px; padding:14px; height:420px; overflow:auto; font:12.5px/1.5 ui-monospace, SFMono-Regular, Menlo, monospace; white-space:pre-wrap; }
</style></head><body><main>
  <div class="row"><h1>Sim2Bot scene demos</h1><div class="status"><span class="dot" id="dot"></span><span id="state">checking…</span></div></div>
  <p>Put this window beside your Sim2Bot tab (signed in, Tools → Bridge → Connect), press a button, and watch the tab. One demo runs at a time.</p>
  <div class="grid" id="buttons"></div>
  <div class="row"><p id="running">Nothing running.</p><button class="stop" id="stop">Stop</button></div>
  <pre id="log"></pre>
</main>
<script>
const DEMOS = __DEMOS__;
const buttons = document.getElementById("buttons");
for (const [key, [title, text]] of Object.entries(DEMOS)) {
  const b = document.createElement("button");
  b.className = "demo" + (key === "all" ? " all" : "");
  b.innerHTML = `<b>${title}</b><span>${text}</span>`;
  b.onclick = () => fetch("/run?demo=" + key, { method: "POST" });
  b.dataset.key = key;
  buttons.append(b);
}
document.getElementById("stop").onclick = () => fetch("/stop", { method: "POST" });
let since = 0;
const log = document.getElementById("log");
async function poll() {
  try {
    const r = await (await fetch("/state?since=" + since)).json();
    if (r.lines.length) {
      const atEnd = log.scrollTop + log.clientHeight >= log.scrollHeight - 4;
      log.textContent += r.lines.join("\\n") + "\\n";
      since = r.next;
      if (atEnd) log.scrollTop = log.scrollHeight;
    }
    document.getElementById("running").textContent = r.running ? "Running: " + DEMOS[r.running][0] : "Nothing running.";
    for (const b of buttons.children) b.disabled = Boolean(r.running);
    const s = r.status;
    document.getElementById("dot").className = "dot" + (s.streaming ? " on" : "");
    document.getElementById("state").textContent = s.bridge ? "Bridge not running" :
      !s.tab ? "No Sim2Bot tab connected" : s.streaming ? "Tab connected: " + s.robots.join(", ") :
      "Tab connected but not streaming: keep it visible, or reload and Connect";
  } catch (e) { document.getElementById("state").textContent = "Launcher stopped"; }
  setTimeout(poll, 600);
}
poll();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args) -> None:  # quiet console
        return

    def _send(self, body: bytes, kind: str = "application/json", code: int = 200) -> None:
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        url = urlparse(self.path)
        if url.path == "/":
            demos = {key: [title, text] for key, (title, text, _) in DEMOS.items()}
            self._send(PAGE.replace("__DEMOS__", json.dumps(demos)).encode(), "text/html; charset=utf-8")
        elif url.path == "/state":
            since = int(parse_qs(url.query).get("since", ["0"])[0])
            with RUNNER.lock:
                lines = RUNNER.lines[since:]
                payload = {"lines": lines, "next": since + len(lines), "running": RUNNER.current, "status": RUNNER.status}
            self._send(json.dumps(payload).encode())
        else:
            self._send(b'{"error": "not found"}', code=404)

    def do_POST(self) -> None:
        url = urlparse(self.path)
        if url.path == "/run":
            key = parse_qs(url.query).get("demo", [""])[0]
            if key not in DEMOS:
                self._send(b'{"error": "unknown demo"}', code=400)
                return
            self._send(json.dumps({"result": RUNNER.start(key)}).encode())
        elif url.path == "/stop":
            RUNNER.stop()
            self._send(b'{"result": "stopping"}')
        else:
            self._send(b'{"error": "not found"}', code=404)


def main() -> None:
    from sim2bot import ensure_bridge

    ensure_bridge()  # the demos need a relay; reuse the running one or start one
    threading.Thread(target=RUNNER.watch_tab, daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    url = f"http://localhost:{PORT}/"
    print(f"Sim2Bot demos: {url}  (Ctrl+C to stop)")
    if "--no-browser" not in sys.argv:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
