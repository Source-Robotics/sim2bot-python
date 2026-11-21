"""Integration tests for the Sim2Bot bridge relay.

These run the real bridge (uvicorn subprocess on test ports) and exercise it with
real clients — a fake "simulator" + a "controller" over each transport — so we
cover the actual relay, not a mock. Coverage: WebSocket describe/command/telemetry
relay, the bridge_status broadcast, raw TCP, raw UDP, the binary /video relay, and
the scene-cache lifecycle (cached on hello, cleared when the last simulator goes).
Also what a slow or silent controller costs everyone else (nothing), and the
relay's per-connection outbox on its own, in-process.

Run from the repository root:  pytest
"""

from __future__ import annotations

import asyncio
import base64
import contextlib
import json
import os
import socket
import struct
import subprocess
import sys
import time
import urllib.request

import pytest
from websockets.sync.client import connect as ws_connect

# Test ports, offset from the defaults so a running bridge (8765/8770/8771) on the
# dev machine doesn't clash with the test instance.
WS_PORT = 8795
TCP_PORT = 8796
UDP_PORT = 8797
ROBOTS = [{"index": 0, "id": "franka_primary", "name": "Franka", "dof": 7}]


@contextlib.contextmanager
def running_bridge(ws_port, tcp_port, udp_port, **env_extra):
    env = {**os.environ, "BRIDGE_TCP_PORT": str(tcp_port), "BRIDGE_UDP_PORT": str(udp_port), **env_extra}
    proc = subprocess.Popen(
        [sys.executable, "-m", "uvicorn", "sim2bot.bridge_server:app",
         "--host", "127.0.0.1", "--port", str(ws_port), "--log-level", "warning"],
        env=env,
    )
    try:
        deadline = time.time() + 15
        while time.time() < deadline:
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{ws_port}/health", timeout=0.5) as r:
                    if r.status == 200:
                        break
            except Exception:
                time.sleep(0.2)
        else:
            raise RuntimeError("bridge did not become healthy in time")
        yield {"ws": ws_port, "tcp": tcp_port, "udp": udp_port}
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()


@pytest.fixture(scope="session")
def bridge():
    """Start the real bridge on test ports for the whole session."""
    with running_bridge(WS_PORT, TCP_PORT, UDP_PORT) as ports:
        yield ports


@pytest.fixture(scope="session")
def quick_udp_bridge():
    """A second bridge that forgets a silent UDP client after one second."""
    with running_bridge(8798, 8799, 8800, BRIDGE_UDP_CLIENT_TIMEOUT="1.0") as ports:
        yield ports


# --- helpers ------------------------------------------------------------------


def ws(bridge, path="/ws"):
    return ws_connect(f"ws://127.0.0.1:{bridge['ws']}{path}")


def recv_json(conn, want_type=None, timeout=3.0):
    """Read JSON messages until one matches want_type (skipping e.g. bridge_status)."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            raw = conn.recv(timeout=max(0.05, deadline - time.time()))
        except TimeoutError:
            break
        msg = json.loads(raw)
        if want_type is None or msg.get("type") == want_type:
            return msg
    raise AssertionError(f"no {want_type!r} message within {timeout}s")


def hello_sim(conn, robots=ROBOTS, cameras=None, devices=None, room=None):
    message = {"type": "hello", "role": "simulator", "dof": 7,
               "robots": robots, "cameras": cameras or [], "devices": devices or []}
    if room:
        message["room"] = room
    conn.send(json.dumps(message))
    recv_json(conn, "bridge_status")  # sync point: hello processed + scene cached


def hello_controller(conn, room=None):
    message = {"type": "hello", "role": "controller"}
    if room:
        message["room"] = room
    conn.send(json.dumps(message))


def recv_line_json(sock_file):
    # The underlying socket already has a timeout (from create_connection), which
    # readline respects, so a missing newline raises rather than hanging forever.
    line = sock_file.readline()
    assert line, "socket closed before a line arrived"
    return json.loads(line)


# --- tests --------------------------------------------------------------------


def test_ws_describe_command_telemetry(bridge):
    with ws(bridge) as sim, ws(bridge) as ctrl:
        hello_sim(sim)
        hello_controller(ctrl)

        ctrl.send(json.dumps({"type": "describe"}))
        scene = recv_json(ctrl, "scene")
        assert [r["name"] for r in scene["robots"]] == ["Franka"]
        assert scene["robots"][0]["id"] == "franka_primary"

        ctrl.send(json.dumps({"type": "joint_position", "q": [0.1] * 7}))
        cmd = recv_json(sim, "joint_position")
        assert cmd["q"][0] == 0.1

        sim.send(json.dumps({"type": "telemetry", "robot": 0, "id": "franka_primary", "q": [0.2]}))
        tel = recv_json(ctrl, "telemetry")
        assert tel["q"][0] == 0.2
        assert tel["id"] == "franka_primary"


def test_ws_joint_trajectory_relay(bridge):
    with ws(bridge) as sim, ws(bridge) as ctrl:
        hello_sim(sim)
        hello_controller(ctrl)

        points = [{"t": 0.0, "q": [0.0] * 7}, {"t": 1.5, "q": [0.4] * 7}]
        ctrl.send(json.dumps({"type": "joint_trajectory", "points": points, "robot": 0, "loop": False}))
        cmd = recv_json(sim, "joint_trajectory")
        assert cmd["points"] == points
        assert cmd["loop"] is False

        ctrl.send(json.dumps({"type": "joint_trajectory_stop", "robot": 0}))
        cmd = recv_json(sim, "joint_trajectory_stop")
        assert cmd["robot"] == 0


def test_ws_room_device_discovery_and_command(bridge):
    devices = [{
        "id": "main_door",
        "name": "Main door",
        "kind": "door",
        "motion": "actuated",
        "wall": "Wall 1",
        "maxOpenDeg": 110,
    }]
    with ws(bridge) as sim, ws(bridge) as ctrl:
        hello_sim(sim, devices=devices)
        hello_controller(ctrl)

        ctrl.send(json.dumps({"type": "describe"}))
        scene = recv_json(ctrl, "scene")
        assert scene["devices"] == devices

        ctrl.send(json.dumps({
            "type": "room_opening",
            "opening": "main_door",
            "fraction": 0.75,
        }))
        command = recv_json(sim, "room_opening")
        assert command["opening"] == "main_door"
        assert command["fraction"] == 0.75


def test_ws_bridge_status_counts_controllers(bridge):
    with ws(bridge) as sim:
        hello_sim(sim)
        with ws(bridge) as ctrl:
            hello_controller(ctrl)
            status = recv_json(sim, "bridge_status")
            assert status["controllers"] >= 1
            assert status["simulators"] >= 1


def test_ws_rooms_isolate_commands_and_describe(bridge):
    robots_a = [{"index": 0, "id": "robot_a", "name": "Room A", "dof": 7}]
    robots_b = [{"index": 0, "id": "robot_b", "name": "Room B", "dof": 7}]
    with ws(bridge) as sim_a, ws(bridge) as sim_b, ws(bridge) as ctrl_a, ws(bridge) as ctrl_b:
        hello_sim(sim_a, robots=robots_a, room="alpha")
        hello_sim(sim_b, robots=robots_b, room="beta")
        hello_controller(ctrl_a, room="alpha")
        hello_controller(ctrl_b, room="beta")

        ctrl_a.send(json.dumps({"type": "describe"}))
        ctrl_b.send(json.dumps({"type": "describe"}))
        assert recv_json(ctrl_a, "scene")["robots"][0]["id"] == "robot_a"
        assert recv_json(ctrl_b, "scene")["robots"][0]["id"] == "robot_b"

        ctrl_a.send(json.dumps({"type": "joint_position", "q": [0.11] * 7}))
        assert recv_json(sim_a, "joint_position")["q"][0] == 0.11
        with pytest.raises(AssertionError):
            recv_json(sim_b, "joint_position", timeout=0.3)


def test_default_room_uses_newest_simulator(bridge):
    with ws(bridge) as old_sim, ws(bridge) as new_sim, ws(bridge) as ctrl:
        hello_sim(old_sim, robots=[{"index": 0, "id": "old", "name": "Old", "dof": 7}])
        hello_sim(new_sim, robots=[{"index": 0, "id": "new", "name": "New", "dof": 7}])
        hello_controller(ctrl)

        ctrl.send(json.dumps({"type": "joint_position", "q": [0.42] * 7}))
        assert recv_json(new_sim, "joint_position")["q"][0] == 0.42
        with pytest.raises(AssertionError):
            recv_json(old_sim, "joint_position", timeout=0.3)


def robots_named(name):
    return [{"index": 0, "id": name, "name": name, "dof": 7}]


def telemetry_ids(conn, timeout=0.5):
    """Every telemetry robot id that arrives within `timeout`."""
    ids = []
    deadline = time.time() + timeout
    while True:
        try:
            ids.append(recv_json(conn, "telemetry", timeout=max(0.05, deadline - time.time()))["id"])
        except AssertionError:
            return ids


def test_reannouncing_does_not_take_the_room_from_a_newer_tab(bridge):
    """The browser re-sends its hello after every scene edit; that is not connecting."""
    with ws(bridge) as old_sim, ws(bridge) as new_sim, ws(bridge) as ctrl:
        hello_sim(old_sim, robots=robots_named("old"), room="b7-reannounce")
        hello_sim(new_sim, robots=robots_named("new"), room="b7-reannounce")
        hello_controller(ctrl, room="b7-reannounce")
        wait_for_status(new_sim, controllers=1)

        hello_sim(old_sim, robots=robots_named("old-edited"), room="b7-reannounce")
        # Its scene is not pushed: commands do not reach it.
        with pytest.raises(AssertionError):
            recv_json(ctrl, "scene", timeout=0.3)

        ctrl.send(json.dumps({"type": "joint_position", "q": [0.5] * 7}))
        assert recv_json(new_sim, "joint_position")["q"][0] == 0.5
        with pytest.raises(AssertionError):
            recv_json(old_sim, "joint_position", timeout=0.3)
        ctrl.send(json.dumps({"type": "describe"}))
        assert recv_json(ctrl, "scene")["robots"][0]["id"] == "new"

        # The current tab's own re-announcement still reaches the controllers.
        hello_sim(new_sim, robots=robots_named("new-edited"), room="b7-reannounce")
        assert recv_json(ctrl, "scene")["robots"][0]["id"] == "new-edited"


def test_only_the_current_tab_telemetry_reaches_controllers(bridge):
    with ws(bridge) as old_sim, ws(bridge) as new_sim, ws(bridge) as ctrl:
        hello_sim(old_sim, robots=robots_named("old"), room="b7-telemetry")
        hello_sim(new_sim, robots=robots_named("new"), room="b7-telemetry")
        hello_controller(ctrl, room="b7-telemetry")
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp.settimeout(0.5)
        try:
            udp.sendto(json.dumps({"type": "describe", "room": "b7-telemetry"}).encode(), ("127.0.0.1", bridge["udp"]))
            assert json.loads(udp.recvfrom(65535)[0])["robots"][0]["id"] == "new"
            wait_for_status(new_sim, controllers=2)

            for _ in range(3):
                old_sim.send(json.dumps({"type": "telemetry", "robot": 0, "id": "old", "q": [1.0]}))
                new_sim.send(json.dumps({"type": "telemetry", "robot": 0, "id": "new", "q": [2.0]}))
            ids = telemetry_ids(ctrl)
            assert ids and set(ids) == {"new"}
            udp_ids = []
            with pytest.raises(socket.timeout):
                while True:
                    udp_ids.append(json.loads(udp.recvfrom(65535)[0])["id"])
            assert udp_ids and set(udp_ids) == {"new"}
        finally:
            udp.close()


def test_when_the_newest_tab_leaves_the_next_newest_takes_over(bridge):
    with ws(bridge) as first, ws(bridge) as second, ws(bridge) as ctrl:
        hello_sim(first, robots=robots_named("first"), room="b7-leave")
        hello_sim(second, robots=robots_named("second"), room="b7-leave")
        third = ws(bridge)
        hello_sim(third, robots=robots_named("third"), room="b7-leave")
        hello_controller(ctrl, room="b7-leave")
        wait_for_status(third, controllers=1)
        hello_sim(first, robots=robots_named("first"), room="b7-leave")  # edited last
        third.close()

        # The controller hears the new current tab's scene...
        assert recv_json(ctrl, "scene")["robots"][0]["id"] == "second"
        # ...gets its telemetry only, and its commands go there.
        first.send(json.dumps({"type": "telemetry", "robot": 0, "id": "first", "q": [1.0]}))
        second.send(json.dumps({"type": "telemetry", "robot": 0, "id": "second", "q": [2.0]}))
        assert set(telemetry_ids(ctrl)) == {"second"}
        ctrl.send(json.dumps({"type": "stop"}))
        recv_json(second, "stop")
        with pytest.raises(AssertionError):
            recv_json(first, "stop", timeout=0.3)


def test_tcp_describe_command_telemetry(bridge):
    with ws(bridge) as sim:
        hello_sim(sim)
        s = socket.create_connection(("127.0.0.1", bridge["tcp"]), timeout=3)
        f = s.makefile("rb")
        try:
            s.sendall(json.dumps({"type": "describe"}).encode() + b"\n")
            scene = recv_line_json(f)
            assert scene["type"] == "scene" and scene["robots"][0]["name"] == "Franka"

            s.sendall(json.dumps({"type": "joint_velocity", "qd": [0.5]}).encode() + b"\n")
            cmd = recv_json(sim, "joint_velocity")
            assert cmd["qd"][0] == 0.5

            sim.send(json.dumps({"type": "telemetry", "robot": 0, "q": [0.3]}))
            tel = recv_line_json(f)
            assert tel["type"] == "telemetry" and tel["q"][0] == 0.3
        finally:
            f.close()
            s.close()


def test_udp_describe_command_telemetry(bridge):
    with ws(bridge) as sim:
        hello_sim(sim)
        u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        u.settimeout(3)
        addr = ("127.0.0.1", bridge["udp"])
        try:
            u.sendto(json.dumps({"type": "describe"}).encode(), addr)
            scene = json.loads(u.recvfrom(65535)[0])
            assert scene["type"] == "scene" and scene["robots"][0]["name"] == "Franka"

            u.sendto(json.dumps({"type": "joint_position", "q": [0.7]}).encode(), addr)
            cmd = recv_json(sim, "joint_position")
            assert cmd["q"][0] == 0.7

            sim.send(json.dumps({"type": "telemetry", "robot": 0, "q": [0.9]}))
            tel = json.loads(u.recvfrom(65535)[0])
            assert tel["type"] == "telemetry" and tel["q"][0] == 0.9
        finally:
            u.close()


def test_video_relay(bridge):
    with ws(bridge, "/video") as simv, ws(bridge, "/video") as ctrlv:
        simv.send(json.dumps({"type": "hello", "role": "simulator-video"}))
        ctrlv.send(json.dumps({"type": "hello", "role": "controller-video"}))
        time.sleep(0.3)  # let the controller-video hello register
        payload = bytes([1, 2, 3, 4, 5])
        simv.send(payload)
        frame = ctrlv.recv(timeout=3)
        assert isinstance(frame, (bytes, bytearray)) and bytes(frame) == payload


def test_scene_cache_clears_on_simulator_disconnect(bridge):
    with ws(bridge) as sim:
        hello_sim(sim)
    time.sleep(0.4)  # let the disconnect process + cache clear
    with ws(bridge) as ctrl:
        ctrl.send(json.dumps({"type": "hello", "role": "controller"}))
        ctrl.send(json.dumps({"type": "describe"}))
        scene = recv_json(ctrl, "scene")
        assert scene["robots"] == []


# --- requests and replies --------------------------------------------------------

APP = {"protocol": 1, "requests": True, "robot_ids": True, "methods": ["scene.get"]}


def hello_sim_app(conn, room=None):
    message = {"type": "hello", "role": "simulator", "dof": 7, "robots": ROBOTS,
               "cameras": [], "devices": [], "app": APP}
    if room:
        message["room"] = room
    conn.send(json.dumps(message))
    recv_json(conn, "bridge_status")


def test_request_reply_goes_only_to_the_asker(bridge):
    with ws(bridge) as sim, ws(bridge) as asker, ws(bridge) as other:
        hello_sim_app(sim, room="req-a")
        hello_controller(asker, room="req-a")
        hello_controller(other, room="req-a")

        asker.send(json.dumps({"type": "request", "id": "1", "method": "scene.get", "params": {}}))
        request = recv_json(sim, "request")
        assert request["method"] == "scene.get"
        assert request["id"] != "1" and request["id"].endswith(":1")  # relay-made

        # A second controller using the same id gets its own relay id.
        other.send(json.dumps({"type": "request", "id": "1", "method": "scene.get", "params": {}}))
        second = recv_json(sim, "request")
        assert second["id"] != request["id"]

        sim.send(json.dumps({"type": "reply", "id": request["id"], "ok": True, "result": {"n": 1}}))
        reply = recv_json(asker, "reply")
        assert reply == {"type": "reply", "id": "1", "ok": True, "result": {"n": 1}}
        with pytest.raises(AssertionError):
            recv_json(other, "reply", timeout=0.3)

        sim.send(json.dumps({"type": "reply", "id": second["id"], "ok": True, "result": {"n": 2}}))
        assert recv_json(other, "reply")["result"] == {"n": 2}


def test_reply_parts_arrive_before_the_reply(bridge):
    with ws(bridge) as sim, ws(bridge) as ctrl:
        hello_sim_app(sim, room="req-parts")
        hello_controller(ctrl, room="req-parts")
        ctrl.send(json.dumps({"type": "request", "id": "shot", "method": "sim.screenshot", "params": {}}))
        relay_id = recv_json(sim, "request")["id"]
        sim.send(json.dumps({"type": "reply_part", "id": relay_id, "index": 0, "data": "AAAA"}))
        sim.send(json.dumps({"type": "reply_part", "id": relay_id, "index": 1, "data": "BBBB"}))
        sim.send(json.dumps({"type": "reply", "id": relay_id, "ok": True, "result": {}, "parts": 2}))
        assert recv_json(ctrl, "reply_part")["data"] == "AAAA"
        assert recv_json(ctrl, "reply_part")["index"] == 1
        final = recv_json(ctrl, "reply")
        assert final["id"] == "shot" and final["parts"] == 2


def test_request_without_a_simulator_fails_at_once(bridge):
    with ws(bridge) as ctrl:
        hello_controller(ctrl, room="req-empty")
        ctrl.send(json.dumps({"type": "request", "id": "x", "method": "scene.get", "params": {}}))
        reply = recv_json(ctrl, "reply", timeout=1.0)
        assert reply["ok"] is False
        assert reply["error"]["code"] == "no_simulator"
        assert "req-empty" in reply["error"]["message"]


def test_bad_requests_are_refused_by_the_relay(bridge):
    with ws(bridge) as sim, ws(bridge) as ctrl:
        hello_sim_app(sim, room="req-bad")
        hello_controller(ctrl, room="req-bad")
        ctrl.send(json.dumps({"type": "request", "id": "y", "method": "Bad Method!", "params": {}}))
        assert recv_json(ctrl, "reply")["error"]["code"] == "bad_request"
        ctrl.send(json.dumps({"type": "request", "id": "z" * 65, "method": "scene.get"}))
        assert recv_json(ctrl, "reply")["error"]["code"] == "bad_request"


def test_closing_the_tab_fails_waiting_requests(bridge):
    with ws(bridge) as ctrl:
        hello_controller(ctrl, room="req-close")
        sim = ws(bridge)
        hello_sim_app(sim, room="req-close")
        ctrl.send(json.dumps({"type": "request", "id": "w", "method": "scene.get", "params": {}}))
        recv_json(sim, "request")
        sim.close()
        reply = recv_json(ctrl, "reply")
        assert reply["id"] == "w"
        assert reply["error"]["code"] == "simulator_disconnected"


def test_only_the_asked_simulator_may_answer(bridge):
    with ws(bridge) as sim, ws(bridge) as stranger, ws(bridge) as ctrl:
        hello_sim_app(sim, room="req-own")
        hello_sim_app(stranger, room="req-other")
        hello_controller(ctrl, room="req-own")
        ctrl.send(json.dumps({"type": "request", "id": "q", "method": "scene.get", "params": {}}))
        relay_id = recv_json(sim, "request")["id"]
        stranger.send(json.dumps({"type": "reply", "id": relay_id, "ok": True, "result": {"forged": True}}))
        with pytest.raises(AssertionError):
            recv_json(ctrl, "reply", timeout=0.3)
        sim.send(json.dumps({"type": "reply", "id": relay_id, "ok": True, "result": {"real": True}}))
        assert recv_json(ctrl, "reply")["result"] == {"real": True}


def test_command_with_an_id_is_acknowledged(bridge):
    with ws(bridge) as sim, ws(bridge) as ctrl:
        hello_sim_app(sim, room="req-ack")
        hello_controller(ctrl, room="req-ack")
        ctrl.send(json.dumps({"type": "joint_position", "id": "m1", "robot": "franka_primary", "q": [0.1] * 7}))
        command = recv_json(sim, "joint_position")
        assert command["robot"] == "franka_primary"
        sim.send(json.dumps({"type": "reply", "id": command["id"], "ok": True, "result": {}}))
        assert recv_json(ctrl, "reply")["id"] == "m1"


def test_unregistered_command_ids_are_stripped(bridge):
    with ws(bridge) as sim, ws(bridge) as ctrl:
        hello_sim_app(sim, room="req-strip")
        hello_controller(ctrl, room="req-strip")
        ctrl.send(json.dumps({"type": "stop", "id": "x" * 100}))
        command = recv_json(sim, "stop")
        assert "id" not in command


def test_app_capabilities_reach_describe_and_rehello_is_broadcast(bridge):
    with ws(bridge) as sim, ws(bridge) as ctrl:
        hello_controller(ctrl, room="req-app")
        hello_sim_app(sim, room="req-app")
        pushed = recv_json(ctrl, "scene")
        assert pushed["app"]["requests"] is True
        ctrl.send(json.dumps({"type": "describe"}))
        scene = recv_json(ctrl, "scene")
        assert scene["app"] == APP


def test_sdk_request_round_trip_through_the_relay(bridge):
    """The SDK's own request plumbing against the real relay."""
    import threading

    from sim2bot import SceneError, Sim

    with ws(bridge) as sim_ws:
        hello_sim_app(sim_ws, room="req-sdk")

        def answer():
            request = recv_json(sim_ws, "request", timeout=5)
            if request["method"] == "scene.get":
                sim_ws.send(json.dumps({"type": "reply", "id": request["id"], "ok": True,
                                        "result": {"environment": "studio", "objects": [], "robots": []}}))
            request = recv_json(sim_ws, "request", timeout=5)
            sim_ws.send(json.dumps({"type": "reply", "id": request["id"], "ok": False,
                                    "error": {"code": "unknown_asset", "message": "No object called \"aple\".",
                                              "details": {"suggestions": ["apple"]}}}))

        thread = threading.Thread(target=answer, daemon=True)
        thread.start()
        with Sim(url=f"ws://127.0.0.1:{bridge['ws']}/ws", room="req-sdk") as client:
            assert client.scene.environment == "studio"
            with pytest.raises(SceneError) as caught:
                client.scene.add_object("aple")
            assert caught.value.suggestions == ["apple"]
        thread.join(timeout=5)


def test_ui_events_reach_the_controllers_in_the_room(bridge):
    with ws(bridge) as sim, ws(bridge) as ctrl, ws(bridge) as elsewhere:
        hello_sim_app(sim, room="ui-room")
        hello_controller(ctrl, room="ui-room")
        hello_controller(elsewhere, room="ui-other")
        time.sleep(0.2)
        sim.send(json.dumps({"type": "ui_event", "panel": "panel_1", "control": "c1", "event": "click"}))
        event = recv_json(ctrl, "ui_event")
        assert event["control"] == "c1" and event["panel"] == "panel_1"
        with pytest.raises(AssertionError):
            recv_json(elsewhere, "ui_event", timeout=0.3)


# --- slow and silent controllers (drop, don't queue) -----------------------------


def raw_ws(bridge, path="/ws"):
    """A WebSocket controller that never reads: a plain socket with a tiny receive
    buffer, past the handshake. Whatever the relay sends it piles up in the relay."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
    sock.settimeout(3)
    sock.connect(("127.0.0.1", bridge["ws"]))
    key = base64.b64encode(os.urandom(16)).decode()
    sock.sendall(
        f"GET {path} HTTP/1.1\r\nHost: 127.0.0.1:{bridge['ws']}\r\nUpgrade: websocket\r\n"
        f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n".encode()
    )
    response = b""
    while b"\r\n\r\n" not in response:
        response += sock.recv(1)
    assert b" 101 " in response.split(b"\r\n")[0], response
    return sock


def ws_text_frame(text):
    data = text.encode()
    mask = os.urandom(4)
    if len(data) < 126:
        head = bytes([0x81, 0x80 | len(data)])
    else:
        head = bytes([0x81, 0x80 | 126]) + struct.pack("!H", len(data))
    return head + mask + bytes(byte ^ mask[i % 4] for i, byte in enumerate(data))


def wait_for_status(conn, controllers, timeout=5.0):
    """Read until a bridge_status reports this many controllers in the room."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        status = recv_json(conn, "bridge_status", timeout=max(0.05, deadline - time.time()))
        if status["controllers"] == controllers:
            return status
    raise AssertionError(f"no bridge_status with {controllers} controllers")


def read_until_seq(conn, seq, timeout=10.0):
    """Read telemetry until packet `seq` arrives; return the seqs seen on the way."""
    seen = []
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = recv_json(conn, "telemetry", timeout=max(0.05, deadline - time.time()))
        seen.append(msg["seq"])
        if msg["seq"] == seq:
            return seen
    raise AssertionError(f"telemetry {seq} never arrived (last {seen[-1:]})")


def flood_telemetry(sim, count, size, robot=0):
    pad = "x" * size
    for seq in range(count):
        sim.send(json.dumps({"type": "telemetry", "robot": robot, "seq": seq, "pad": pad}))


def test_ws_controller_that_stops_reading_does_not_hold_up_others(bridge):
    """One stalled controller once stopped the simulator's receive loop for all."""
    stuck = raw_ws(bridge)
    try:
        with ws(bridge) as sim, ws(bridge) as ctrl:
            hello_sim_app(sim, room="slow-ws")
            stuck.sendall(ws_text_frame(json.dumps({"type": "hello", "role": "controller", "room": "slow-ws"})))
            hello_controller(ctrl, room="slow-ws")
            wait_for_status(sim, controllers=2)

            flood_telemetry(sim, count=4000, size=2000)  # 8 MB, far past any socket buffer
            seen = read_until_seq(ctrl, 3999)
            assert seen == sorted(seen), "telemetry arrived out of order"

            # Requests and replies still flow for the controller that reads.
            ctrl.send(json.dumps({"type": "request", "id": "after", "method": "scene.get", "params": {}}))
            relay_id = recv_json(sim, "request", timeout=5)["id"]
            sim.send(json.dumps({"type": "reply", "id": relay_id, "ok": True, "result": {"late": False}}))
            assert recv_json(ctrl, "reply", timeout=5)["result"] == {"late": False}
    finally:
        stuck.close()


def test_tcp_controller_that_stops_reading_gets_the_newest_not_a_backlog(bridge):
    """A write-only TCP client once had every packet buffered in relay memory."""
    sent_bytes = 5000 * 4000
    with ws(bridge) as sim, ws(bridge) as ctrl:
        hello_sim_app(sim, room="slow-tcp")
        hello_controller(ctrl, room="slow-tcp")
        tcp = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        tcp.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
        tcp.settimeout(5)
        tcp.connect(("127.0.0.1", bridge["tcp"]))
        reader = tcp.makefile("rb")
        try:
            tcp.sendall(json.dumps({"type": "describe", "room": "slow-tcp"}).encode() + b"\n")
            assert recv_line_json(reader)["type"] == "scene"
            wait_for_status(sim, controllers=2)

            flood_telemetry(sim, count=5000, size=4000)  # 20 MB the TCP client does not read
            read_until_seq(ctrl, 4999)

            # Now read: what was waiting is bounded by the socket buffers, not
            # the flood, and it ends with the newest packet.
            got_bytes, last = 0, None
            while last != 4999:
                line = reader.readline()
                assert line, "TCP connection closed"
                got_bytes += len(line)
                message = json.loads(line)
                if message.get("type") == "telemetry":
                    assert last is None or message["seq"] > last
                    last = message["seq"]
            assert got_bytes < sent_bytes * 0.4, f"read {got_bytes} of {sent_bytes} bytes: a backlog"
        finally:
            reader.close()
            tcp.close()


def make_frame(camera, sequence, size):
    header = struct.pack("<BBHIdHH", 1, 0, 1, sequence, 0.0, 4, 4)
    camera_id = camera.encode()
    return header + bytes([len(camera_id)]) + camera_id + bytes(size)


def test_video_controller_that_stops_reading_does_not_hold_up_others(bridge):
    stuck = raw_ws(bridge, "/video")
    try:
        with ws(bridge, "/video") as simv, ws_connect(
            f"ws://127.0.0.1:{bridge['ws']}/video", max_size=None
        ) as ctrlv:
            stuck.sendall(ws_text_frame(json.dumps({"type": "hello", "role": "controller-video", "room": "slow-video"})))
            simv.send(json.dumps({"type": "hello", "role": "simulator-video", "room": "slow-video"}))
            ctrlv.send(json.dumps({"type": "hello", "role": "controller-video", "room": "slow-video"}))
            # The /video socket has no status message: a frame reaching the
            # reading controller shows the hellos were handled.
            deadline = time.time() + 5
            while True:
                simv.send(make_frame("model:0", 0, 16))
                try:
                    ctrlv.recv(timeout=0.2)
                    break
                except TimeoutError:
                    assert time.time() < deadline, "video controller never registered"

            last = 1500
            for sequence in range(1, last + 1):
                simv.send(make_frame("model:0", sequence, 32 * 1024))  # 48 MB in all
            deadline = time.time() + 15
            newest = 0
            while newest != last:
                frame = ctrlv.recv(timeout=max(0.05, deadline - time.time()))
                newest = struct.unpack_from("<I", frame, 4)[0]
    finally:
        stuck.close()


def test_silent_udp_client_is_forgotten(quick_udp_bridge):
    with ws(quick_udp_bridge) as sim:
        hello_sim_app(sim, room="udp-quiet")
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp.settimeout(2)
        addr = ("127.0.0.1", quick_udp_bridge["udp"])
        try:
            udp.sendto(json.dumps({"type": "describe", "room": "udp-quiet"}).encode(), addr)
            assert json.loads(udp.recvfrom(65535)[0])["type"] == "scene"
            wait_for_status(sim, controllers=1)
            sim.send(json.dumps({"type": "telemetry", "robot": 0, "seq": 1}))
            assert json.loads(udp.recvfrom(65535)[0])["seq"] == 1

            # Silent for longer than the bridge's 1 s timeout: forgotten, and the
            # controller count says so.
            wait_for_status(sim, controllers=0, timeout=5)
            sim.send(json.dumps({"type": "telemetry", "robot": 0, "seq": 2}))
            udp.settimeout(0.5)
            with pytest.raises(socket.timeout):
                udp.recvfrom(65535)

            # Any datagram brings it back.
            udp.sendto(json.dumps({"type": "keepalive", "room": "udp-quiet"}).encode(), addr)
            wait_for_status(sim, controllers=1)
            sim.send(json.dumps({"type": "telemetry", "robot": 0, "seq": 3}))
            udp.settimeout(2)
            assert json.loads(udp.recvfrom(65535)[0])["seq"] == 3
        finally:
            udp.close()


def test_sdk_udp_client_keeps_itself_registered(quick_udp_bridge, monkeypatch):
    """A UDP script that only reads telemetry must not be forgotten."""
    from sim2bot import Sim
    import sim2bot.client

    monkeypatch.setattr(sim2bot.client, "_UDP_KEEPALIVE_S", 0.25)
    with ws(quick_udp_bridge) as sim_ws:
        hello_sim_app(sim_ws, room="udp-keep")
        with Sim(url=f"ws://127.0.0.1:{quick_udp_bridge['ws']}/ws", transport="udp",
                 udp_port=quick_udp_bridge["udp"], room="udp-keep") as client:
            wait_for_status(sim_ws, controllers=1)
            time.sleep(3.0)  # three timeouts without a command
            sim_ws.send(json.dumps({"type": "telemetry", "robot": 0, "id": "franka_primary", "q": [0.25]}))
            deadline = time.time() + 3
            while client.state(0) is None or client.state(0).q != [0.25]:
                assert time.time() < deadline, "telemetry stopped reaching the UDP client"
                time.sleep(0.05)


# --- the outbox, in-process --------------------------------------------------------


def run_outbox(scenario):
    """Run `scenario(Outbox, sent, gate)` against an outbox whose sends wait on `gate`."""
    from sim2bot import bridge_server

    async def main():
        sent = []
        gate = asyncio.Event()
        overflow = []

        async def send(payload):
            await gate.wait()
            sent.append(payload)

        box = bridge_server.Outbox(send, overflow.append)
        try:
            return await scenario(box, sent, gate, overflow)
        finally:
            box.close()

    return asyncio.run(main())


async def settle():
    for _ in range(20):
        await asyncio.sleep(0)


def test_outbox_keeps_only_the_newest_few_packets_per_robot():
    from sim2bot.bridge_server import TELEMETRY_DEPTH as depth

    async def scenario(box, sent, gate, overflow):
        box.put("t0:start", (("telemetry", 0), depth))
        await settle()  # the sender has taken it and is stuck sending it
        for seq in range(1000):
            for robot in (0, 1):
                box.put(f"t{robot}:{seq}", (("telemetry", robot), depth))
        assert len(box) == 2 * depth  # however many arrived
        gate.set()
        await settle()
        return sent

    newest = [f"t{robot}:{seq}" for seq in range(1000 - depth, 1000) for robot in (0, 1)]
    assert run_outbox(scenario) == ["t0:start"] + newest


def test_outbox_never_drops_replies_and_keeps_arrival_order():
    async def scenario(box, sent, gate, overflow):
        box.put("reply-1")
        box.put("scene-a", (("scene",), 1))
        box.put("reply-2")
        box.put("scene-b", (("scene",), 1))  # pushes a out, after reply-2
        box.put("reply-3")
        gate.set()
        await settle()
        return sent

    assert run_outbox(scenario) == ["reply-1", "reply-2", "scene-b", "reply-3"]


def test_outbox_disconnects_a_reader_that_lets_replies_pile_up(monkeypatch):
    from sim2bot import bridge_server

    monkeypatch.setattr(bridge_server, "MAX_BACKLOG_BYTES", 1000)

    async def scenario(box, sent, gate, overflow):
        accepted = [box.put("r" * 100) for _ in range(12)]
        await settle()
        return accepted, box.closed, overflow, box.put("late")

    accepted, closed, overflow, late = run_outbox(scenario)
    assert accepted[:10] == [True] * 10 and accepted[-1] is False
    assert closed and late is False
    assert len(overflow) == 1 and "waiting to be read" in overflow[0]


# --- raw TCP from another machine, in-process (review B15) -------------------------


def run_lan_tcp(monkeypatch, scenario):
    """Run `scenario(reader, writer, bridge_server)` against a TCP client the bridge
    treats as another machine's, on a bridge whose token is "secret"."""
    from sim2bot import bridge_server

    monkeypatch.setenv("SIM2BOT_BRIDGE_TOKEN", "secret")
    monkeypatch.setattr(bridge_server, "is_loopback_host", lambda host: False)

    async def main():
        server = await asyncio.start_server(bridge_server.handle_tcp_client, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        reader, writer = await asyncio.open_connection("127.0.0.1", port)
        try:
            return await scenario(reader, writer, bridge_server)
        finally:
            writer.close()
            for _ in range(200):  # the handler forgets the connection on its way out
                if not bridge_server.tcp_clients and not bridge_server.outboxes:
                    break
                await asyncio.sleep(0.01)
            server.close()
            await server.wait_closed()

    return asyncio.run(main())


async def next_line(reader, timeout=1.0):
    try:
        return await asyncio.wait_for(reader.readline(), timeout)
    except asyncio.TimeoutError:
        return None


def test_lan_tcp_client_gets_no_telemetry_before_it_shows_the_token(monkeypatch):
    """It used to be registered on connect, and heard its room until its first line."""

    async def scenario(reader, writer, bridge_server):
        await settle()
        before = (dict(bridge_server.tcp_clients), next_line(reader, 0.3))
        bridge_server.forward_telemetry_to_raw({"type": "telemetry", "robot": 0, "q": [0.1]}, "default")
        heard_before = await before[1]

        writer.write(json.dumps({"type": "describe", "token": "secret"}).encode() + b"\n")
        await writer.drain()
        scene = json.loads(await next_line(reader))
        registered = list(bridge_server.tcp_clients.values())
        bridge_server.forward_telemetry_to_raw({"type": "telemetry", "robot": 0, "q": [0.2]}, "default")
        heard_after = json.loads(await next_line(reader))
        return before[0], heard_before, scene, registered, heard_after

    clients_before, heard_before, scene, registered, heard_after = run_lan_tcp(monkeypatch, scenario)
    assert clients_before == {} and heard_before is None
    assert scene["type"] == "scene"
    assert registered == ["default"]
    assert heard_after["q"] == [0.2]


def test_lan_tcp_client_with_a_wrong_token_is_refused_and_never_registered(monkeypatch):
    seen_rooms = []

    async def scenario(reader, writer, bridge_server):
        real = bridge_server.broadcast_status
        monkeypatch.setattr(bridge_server, "broadcast_status", lambda room="default": (seen_rooms.append(room), real(room)))
        writer.write(json.dumps({"type": "describe", "room": "bench-a", "token": "guess"}).encode() + b"\n")
        await writer.drain()
        refusal = json.loads(await next_line(reader))
        closed = await next_line(reader) == b""
        return refusal, closed, dict(bridge_server.tcp_clients)

    refusal, closed, clients = run_lan_tcp(monkeypatch, scenario)
    assert refusal == {"type": "error", "error": "unauthorized"}
    assert closed and clients == {}
    assert seen_rooms == []  # it never counted as a controller, in any room
