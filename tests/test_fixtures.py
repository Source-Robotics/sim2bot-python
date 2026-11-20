"""The SDK checked against the published protocol fixtures.

`fixtures/v1/` is this repository's contract: one example message per type, which
the Sim2Bot application checks its own implementation against. These tests check
the other side of it — that the Python client really puts those messages on the
wire, and really reads that telemetry back — so the two cannot drift apart
without a test failing here.

A client written in another language can read these tests as the worked example
of what each fixture means.
"""

from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Any

import pytest

from sim2bot import Robot, RobotInfo, RobotState, SceneError, Sim
from sim2bot.client import Reply
from sim2bot.errors import error_from_reply

FIXTURE_DIR = Path(__file__).resolve().parents[1] / "fixtures" / "v1"
CLIENT_SOURCE = Path(__file__).resolve().parents[1] / "sim2bot" / "client.py"

# Message types the SDK sends that deliberately have no fixture: they carry no
# payload beyond the type itself and a room, so an example would pin nothing.
# Both are handled by the bridge and never reach the browser.
TYPES_WITHOUT_FIXTURE = {"describe", "keepalive"}

Q_START = [0, -0.45, 0, -2.2, 0, 1.75, 0.8]
Q_END = [0.2, -0.35, 0.15, -2, 0.1, 1.5, 0.6]


def fixture(name: str) -> dict:
    return json.loads((FIXTURE_DIR / f"{name}.json").read_text())


class RecordingConnection:
    """Stands in for the WebSocket and keeps what the client sent."""

    def __init__(self) -> None:
        self.messages: list[dict] = []

    def send(self, raw: str) -> None:
        self.messages.append(json.loads(raw))


class NullLock:
    def __enter__(self) -> None:
        return None

    def __exit__(self, *exc: object) -> None:
        return None


@pytest.fixture
def recorder(monkeypatch) -> tuple[Robot, RecordingConnection]:
    """A Robot that records instead of connecting."""
    robot = Robot()
    connection = RecordingConnection()
    monkeypatch.setattr(robot, "_send_lock", NullLock())
    monkeypatch.setattr(robot, "_conn", connection)
    return robot, connection


def matches(sent: Any, expected: Any, where: str = "message") -> None:
    """Every field of the fixture must appear, with the same value, in `sent`.

    Extra fields in the sent message are allowed: the client always addresses a
    robot index, while a fixture may leave an optional field out.
    """
    if isinstance(expected, dict):
        assert isinstance(sent, dict), f"{where}: expected an object, got {type(sent).__name__}"
        for key, value in expected.items():
            assert key in sent, f"{where}: missing {key!r}"
            matches(sent[key], value, f"{where}.{key}")
    elif isinstance(expected, list):
        assert isinstance(sent, list), f"{where}: expected a list"
        assert len(sent) == len(expected), f"{where}: length {len(sent)} != {len(expected)}"
        for index, value in enumerate(expected):
            matches(sent[index], value, f"{where}[{index}]")
    elif isinstance(expected, bool) or expected is None:
        assert sent == expected, f"{where}: {sent!r} != {expected!r}"
    elif isinstance(expected, (int, float)):
        assert sent == pytest.approx(expected), f"{where}: {sent!r} != {expected!r}"
    else:
        assert sent == expected, f"{where}: {sent!r} != {expected!r}"


# --- the fixtures themselves --------------------------------------------------


def test_every_fixture_is_a_typed_object():
    files = sorted(FIXTURE_DIR.glob("*.json"))
    assert files, "no fixtures found"
    for path in files:
        message = json.loads(path.read_text())
        assert isinstance(message, dict), f"{path.name}: not an object"
        assert isinstance(message.get("type"), str) and message["type"], f"{path.name}: no type"
        room = message.get("room")
        if room is not None:
            assert re.fullmatch(r"[A-Za-z0-9._-]{1,80}", room), f"{path.name}: bad room"
        robot = message.get("robot")
        if robot is not None:
            # An index, or (from browsers that announce robot_ids) a stable id.
            assert (isinstance(robot, int) and not isinstance(robot, bool) and robot >= 0) or (
                isinstance(robot, str) and 0 < len(robot) <= 128
            ), f"{path.name}: bad robot address"
        request_id = message.get("id")
        if message["type"] in ("request", "reply", "reply_part") or request_id is not None:
            assert isinstance(request_id, str) and 0 < len(request_id) <= 64, f"{path.name}: bad id"


def test_every_command_the_sdk_sends_has_a_fixture():
    """A new message type must arrive with the example that documents it."""
    sent_types = set(re.findall(r'"type": "([a-z_]+)"', CLIENT_SOURCE.read_text()))
    documented = {json.loads(path.read_text())["type"] for path in FIXTURE_DIR.glob("*.json")}
    undocumented = sent_types - documented - TYPES_WITHOUT_FIXTURE
    assert not undocumented, f"no fixture for: {sorted(undocumented)}"


# --- commands the client puts on the wire -------------------------------------


def test_joint_position(recorder):
    robot, connection = recorder
    robot.move_to(Q_START, robot=0)
    matches(connection.messages[0], fixture("joint_position"))


def test_joint_velocity(recorder):
    robot, connection = recorder
    robot.set_velocity([0.1, 0.0, -0.25, 0.0, 0.3, 0.0, 0.0], robot=0)
    matches(connection.messages[0], fixture("joint_velocity"))


def test_tcp_pose_position_only(recorder):
    robot, connection = recorder
    robot.move_to_pose([0.45, 0.0, 0.35])
    matches(connection.messages[0], fixture("tcp_pose"))
    assert "orientation" not in connection.messages[0]


def test_tcp_pose_with_orientation(recorder):
    robot, connection = recorder
    robot.move_to_pose([0.45, 0.1, 0.35], [0.0, 0.7071068, 0.0, 0.7071068], robot=1)
    matches(connection.messages[0], fixture("tcp_pose_oriented"))


def test_gripper(recorder):
    robot, connection = recorder
    robot.gripper(0.25, robot=0)
    matches(connection.messages[0], fixture("gripper"))


def test_base_velocity(recorder):
    robot, connection = recorder
    robot.base_velocity(vx=0.4, vy=0.0, vz=0.0, omega=0.35, robot=0)
    matches(connection.messages[0], fixture("base_velocity"))


def test_reset_and_stop(recorder):
    robot, connection = recorder
    robot.reset(robot=0)
    robot.stop()
    matches(connection.messages[0], fixture("reset"))
    matches(connection.messages[1], fixture("stop"))


def test_joint_trajectory(recorder):
    robot, connection = recorder
    robot.move_trajectory([(0.0, Q_START), (1.25, Q_END)], robot=0, loop=False)
    robot.stop_trajectory(robot=0)
    matches(connection.messages[0], fixture("joint_trajectory"))
    matches(connection.messages[1], fixture("joint_trajectory_stop"))


def test_room_opening(recorder):
    robot, connection = recorder
    robot.set_room_opening("room_door_ab12cd34", 0.75)
    matches(connection.messages[0], fixture("room_opening"))


def test_markers(recorder):
    robot, connection = recorder
    robot.marker(
        "grasp_target",
        "arrow",
        from_=[0.3, 0.0, 0.4],
        to=[0.3, 0.0, 0.1],
        color=[1.0, 0.35, 0.0, 1.0],
        scale=0.02,
    )
    robot.marker(
        "depth_cloud",
        "points",
        points=[[0.1, 0.0, 0.05], [0.12, 0.01, 0.06], [0.14, -0.01, 0.05]],
        color=[0.2, 0.8, 1.0, 1.0],
        scale=0.004,
    )
    robot.delete_marker("grasp_target")
    robot.clear_markers()

    matches(connection.messages[0], fixture("marker"))
    matches(connection.messages[1], fixture("marker_points"))
    matches(connection.messages[2], fixture("marker_delete"))
    matches(connection.messages[3], fixture("marker_clear"))


def test_camera_subscribe_and_unsubscribe(recorder, monkeypatch):
    robot, connection = recorder
    # The video socket is the only thing a camera subscription needs beyond the
    # control message, and it is not what this test is about.
    monkeypatch.setattr(robot, "_ensure_video", lambda: None)

    stream = robot.camera("model:0", fps=30, width=256, height=256, quality=80, codec=0)
    stream.close()

    matches(connection.messages[0], fixture("camera_subscribe"))
    matches(connection.messages[1], fixture("camera_unsubscribe"))


def test_hello_carries_the_room():
    # A room pairs one script with one browser tab; the client stamps it on every
    # message, which is what makes `hello_room` look the way it does.
    robot = Robot(room="bench-a")
    connection = RecordingConnection()
    robot._send_lock = NullLock()
    robot._conn = connection

    robot._send({"type": "hello", "role": "controller"})
    matches(connection.messages[0], fixture("hello_room"))


# --- telemetry the client reads back ------------------------------------------


def test_telemetry_fixture_parses_into_robot_state():
    message = fixture("telemetry")
    state = RobotState.from_json(message)

    assert state.robot == message["robot"]
    assert state.id == message["id"]
    assert state.name == message["name"]
    assert state.dof == message["dof"]
    assert state.t == pytest.approx(message["t"])
    assert state.q == pytest.approx(message["q"])
    assert state.target == pytest.approx(message["target"])
    assert state.qd == pytest.approx(message["qd"])
    assert state.qdd == pytest.approx(message["qdd"])
    assert state.qddd == pytest.approx(message["qddd"])
    assert state.tcp == pytest.approx(message["tcp"])
    assert state.tcp_orientation == pytest.approx(message["tcpOrientation"])
    assert state.tcp_linear_velocity == pytest.approx(message["tcpLinearVelocity"])
    assert state.tcp_angular_velocity == pytest.approx(message["tcpAngularVelocity"])
    assert state.tcp_linear_acceleration == pytest.approx(message["tcpLinearAcceleration"])
    assert state.tcp_angular_acceleration == pytest.approx(message["tcpAngularAcceleration"])
    assert state.tcp_linear_jerk == pytest.approx(message["tcpLinearJerk"])
    assert state.tcp_angular_jerk == pytest.approx(message["tcpAngularJerk"])
    assert state.gripper == pytest.approx(message["gripper"])
    # Measured, not commanded: an apple holds the fingers 75 mm apart while
    # they are told to close further.
    reading = message["gripperOpening"]
    assert state.gripper_kind == reading["kind"]
    assert state.gripper_opening == pytest.approx(reading["actual"])
    assert state.gripper_opening_target == pytest.approx(reading["commanded"])
    assert state.gripper_speed == pytest.approx(reading["velocity"])
    assert state.gripper_force == pytest.approx(reading["effort"])


# --- requests and replies -------------------------------------------------------


class ScriptedSim(Sim):
    """A Sim whose requests are recorded and answered from a fixture."""

    def __init__(self, answer: dict, app: dict | None = None) -> None:
        super().__init__()
        self.sent: list[dict] = []
        self._answer = answer
        self._scene = {"type": "scene", "robots": [{"index": 0, "id": "robot_k3j9x2", "name": "Franka Emika Panda", "dof": 7, "model": "franka-emika-panda"}],
                       "app": app or fixture("hello_simulator")["app"]}

    def _request_raw(self, message: dict, timeout):  # type: ignore[override]
        self.sent.append(message)
        answer = self._answer
        if not answer.get("ok"):
            raise error_from_reply(answer.get("error"), str(message.get("method")))
        return Reply(answer.get("result") or {})


def test_scene_add_calls_match_the_request_fixture():
    sim = ScriptedSim(fixture("reply_scene_apply"))
    with sim.scene.batch():
        table = sim.scene.add_object("table", "table", at=(0.55, 0, 0), size=(0.6, 0.8, 0.4))
        apple = sim.scene.add_object("apple", on=table)
    sent = sim.sent[0]
    expected = fixture("request_scene_apply")
    assert sent["type"] == expected["type"] and sent["method"] == expected["method"]
    # Keys are generated per process; compare the edits with their keys mapped.
    edits = sent["params"]["edits"]
    assert [edit["op"] for edit in edits] == ["add", "add"]
    matches({**edits[0], "key": "k1"}, expected["params"]["edits"][0])
    assert edits[1]["on"] == edits[0]["key"]
    assert edits[1]["kind"] == "apple"
    # The reply binds the handles to the ids the browser chose.
    del table, apple


def test_reply_binds_handles_by_key():
    from sim2bot import SceneReport
    from sim2bot.scene import ObjectHandle

    reply = fixture("reply_scene_apply")
    sim = ScriptedSim(reply)
    result = reply["result"]["results"][0]
    handle = ObjectHandle(sim.scene, {"kind": "table"}, key=result["key"])
    sim.scene._bind(SceneReport.from_json(reply["result"]), [handle])
    assert handle.id == result["id"]
    assert handle.size == tuple(result["size"])


def test_error_reply_fixture_becomes_a_scene_error_with_suggestions():
    error = error_from_reply(fixture("reply_error")["error"], "scene.apply")
    assert isinstance(error, SceneError)
    assert error.code == "unknown_asset"
    assert error.suggestions == ["apple"]
    assert error.details["edit"] == 1
    assert "Did you mean" in str(error)


def test_reply_parts_reassemble():
    import base64

    sim = Sim()
    pending_id = "c0ffee11d00d2233"
    from sim2bot.client import _PendingReply

    pending = _PendingReply()
    sim._pending[pending_id] = pending
    sim._handle_control_message(fixture("reply_part"))
    sim._handle_control_message(fixture("reply_with_parts"))
    assert pending.event.is_set()
    data = base64.b64decode(pending.parts[0])
    assert data.startswith(b"\x89PNG")
    assert len(data) == fixture("reply_with_parts")["result"]["bytes"]


def test_hello_simulator_announces_model_and_app():
    hello = fixture("hello_simulator")
    info = RobotInfo.from_json(hello["robots"][0])
    assert info.model == "franka-emika-panda"
    assert hello["app"]["requests"] is True
    assert "scene.apply" in hello["app"]["methods"]


def test_a_waiting_move_is_an_acknowledged_smooth_trajectory(monkeypatch):
    # With wait=True the move is sent as a timed trajectory the browser must
    # accept (or say why not) before the SDK follows it; addressed by stable
    # id as in joint_position_ack.json. A step target would make the arm swing.
    sim = ScriptedSim(fixture("reply_command_ack"))
    monkeypatch.setattr(sim, "_wait_motion", lambda *args, **kwargs: None)
    start = [0, -0.785, 0, -2.356, 0, 1.571, 0.785]
    monkeypatch.setattr(sim, "_live_q", lambda info: list(start))
    goal = fixture("joint_position_ack")["q"]
    sim.move_to(goal, robot="Franka Emika Panda", wait=True)
    sent = sim.sent[0]
    assert sent["type"] == "joint_trajectory" and sent["loop"] is False
    assert sent["robot"] == fixture("joint_position_ack")["robot"]
    points = sent["points"]
    assert points[0]["t"] == 0 and points[0]["q"] == pytest.approx(start)
    assert points[-1]["q"] == pytest.approx(goal)
    times = [point["t"] for point in points]
    assert all(b > a for a, b in zip(times, times[1:]))
    fastest = max(
        abs(b["q"][j] - a["q"][j]) / (b["t"] - a["t"]) for a, b in zip(points, points[1:]) for j in range(7)
    )
    assert fastest <= sim.joint_speed * 1.02


def test_minimum_jerk_paths_start_and_end_at_rest():
    from sim2bot.client import _path_duration, _timed_path

    path = [[0.0, 0.0], [0.1, 0.0], [0.2, 0.05], [0.3, 0.1]]
    duration = _path_duration(path, joint_speed=1.0)
    assert duration == pytest.approx(1.875 * 0.1 * 3)  # 0.1 rad per segment, three segments
    points = _timed_path(path, duration)
    assert points[0] == (0.0, [0.0, 0.0]) and points[-1][1] == pytest.approx(path[-1])
    first_step = abs(points[1][1][0] - points[0][1][0])
    middle = len(points) // 2
    middle_step = abs(points[middle + 1][1][0] - points[middle][1][0])
    assert first_step < middle_step / 20  # it eases in instead of jumping
    assert _path_duration([[0.0], [0.0]], joint_speed=1.0) == 0.3  # never shorter than this


def test_depth_and_segmentation_frames_decode_without_numpy():
    import struct

    from sim2bot import DepthFrame, SegmentationFrame

    depth = DepthFrame(width=2, height=2, data=struct.pack("<4f", 0.0, 1.5, 2.0, 0.25), fx=1, fy=1, cx=0.5, cy=0.5)
    assert depth.at(1, 0) == 1.5 and depth.at(1, 1) == 0.25
    seg = SegmentationFrame(
        width=2, height=2, data=struct.pack("<4H", 0, 1, 1, 2),
        legend=[{"label": 1, "type": "object", "id": "obj_a", "name": "apple"},
                {"label": 2, "type": "robot", "id": "robot_b", "name": "arm"}],
    )
    assert seg.label_of("apple") == 1 and seg.label_of("robot_b") == 2 and seg.label_of("nothing") is None
    assert seg.counts() == {"background": 1, "apple": 2, "arm": 1}


def test_a_new_robot_never_reads_the_packet_of_the_robot_it_replaced():
    from sim2bot import RobotInfo, RobotState

    sim = Sim()
    old = RobotState(robot=0, id="robot_old", name="Old", dof=6, t=0.0, q=[0.0] * 6, target=[0.0] * 6)
    sim._states[0] = old
    sim._states_by_id["robot_old"] = old
    new = RobotInfo(index=0, id="robot_new", name="New", dof=7)
    assert sim._state_of(new) is None
    fresh = RobotState(robot=0, id="robot_new", name="New", dof=7, t=1.0, q=[0.1] * 7, target=[0.1] * 7)
    sim._handle_control_message({"type": "telemetry", "robot": 0, "id": "robot_new", "name": "New", "dof": 7,
                                 "t": 1.0, "q": fresh.q, "target": fresh.target})
    assert sim._state_of(new).id == "robot_new"
