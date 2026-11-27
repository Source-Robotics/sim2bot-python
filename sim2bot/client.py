"""Sim2Bot Python client.

A blocking, thread-based client over the local bridge. The control plane (commands
+ telemetry + discovery + requests) runs on the JSON WebSocket; camera feeds run on
a separate binary WebSocket, mirroring the simulator's two-stream design.

Design notes:
  - "Always read the present": both telemetry and camera frames keep only the
    latest value; slow consumers drop intermediate frames instead of lagging.
  - Camera subscriptions are renewed on a timer (the simulator expires a feed a
    few seconds after the last renewal), so a crashed consumer stops the feed.
  - Requests (scene building, screenshots, pause, waits that need an answer)
    carry an id; the bridge routes the browser's reply back to this client
    alone. Plain commands stay one-way and fast.
"""

from __future__ import annotations

import base64
import json
import math
import os
import socket
import struct
import threading
import time
import uuid
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, Callable, Iterable, Iterator, Optional, Sequence, Union
from urllib.parse import urlparse, urlunparse

from websockets.exceptions import ConnectionClosed
from websockets.sync.client import connect as ws_connect

from .errors import (
    CommandRejected,
    MotionTimeout,
    NoSimulatorError,
    NotConnectedError,
    RequestTimeout,
    RobotNotFound,
    Sim2BotError,
    UnsupportedError,
    error_from_reply,
)
from .geometry import Pose, as_position, as_quat
from .names import closest

if TYPE_CHECKING:  # pragma: no cover - import cycle only for type checkers
    from .catalog import CatalogItem
    from .frames import DepthFrame, SegmentationFrame
    from .handles import RobotHandle
    from .scene import Scene
    from .ui import Panel

# A reply bigger than this arrives in parts (see the bridge protocol); a single
# control message is never larger than about 1 MB either way.
_REQUEST_TIMEOUT_S = 15.0

RobotRef = Union[int, str, "RobotHandle", "RobotInfo"]

# Frame header: must match src/bridge/videoFrame.ts.
#   u8 version, u8 codec, u16 flags, u32 sequence, f64 captureTs, u16 width,
#   u16 height, then u8 cameraIdLen, cameraId (utf-8), frame bytes.
_HEADER = struct.Struct("<BBHIdHH")  # 20 bytes
_CODEC_JPEG = 0
_CODEC_H264 = 1
_CODEC_RAW = 2
_FLAG_KEYFRAME = 1
_CODEC_BY_NAME = {"jpeg": _CODEC_JPEG, "h264": _CODEC_H264, "raw": _CODEC_RAW}

# Re-send camera_subscribe at this interval to keep the feed alive (the sim's TTL
# is a few seconds — see CameraStreamManager).
_RENEW_INTERVAL_S = 1.0

# With transport="udp" the bridge knows this client only by the datagrams it
# sends, and forgets an address after 30 s of silence. A script that only reads
# telemetry sends nothing, so the client says it is still there. Bridges older
# than the keepalive ignore it.
_UDP_KEEPALIVE_S = 5.0


@dataclass
class RobotInfo:
    """Model-derived metadata for one robot announced by the simulator.

    Attributes:
        index: Current scene command address. Pass it as ``robot=`` to commands.
        id: Stable identity while this scene instance is loaded.
        name: Human-readable model or instance name.
        dof: Number of controllable arm joints, excluding gripper joints.
        joint_names: Joint names in the exact order expected by commands.
        joint_limits: Per-joint ``[lower, upper]`` limits in radians, or ``None``
            for an unlimited joint.
        home: Model-defined home target in radians and command order.
        has_gripper: Whether the robot exposes a supported gripper.
        locomotion: Capability label such as ``"arm"``, mobile, or aerial.
        base_dof: Number of supported mobile or aerial base degrees of freedom.
        category: Sim2Bot catalog category.
        manufacturer: Authored manufacturer, when declared.
        license: SPDX licence identifier, when declared.
        source_url: Upstream model source, when declared.
        snapshot_digest: SHA-256 identity of the exact bundled model snapshot.
        capabilities: Verified Sim2Bot capability labels.
        arm_actuators: Authored arm actuator names in command order.
        gripper_actuators: Authored gripper actuator names.
        tcp_sites: Authored tool-centre-point site candidates.
        end_effector_bodies: Authored end-effector body candidates.
        keyframes: Named MJCF poses such as ``home`` or ``rest``.
        model_cameras: Cameras compiled as part of this robot model.
        model_sensors: Sensors compiled as part of this robot model.
    """

    index: int
    """Current scene command address passed as ``robot=`` to control methods."""
    id: str
    """Stable robot identity while the current scene instance remains loaded."""
    name: str
    """Human-readable robot model or scene-instance name."""
    dof: int
    """Number of controllable arm joints, excluding gripper joints."""
    joint_names: list[str] = field(default_factory=list)
    """Joint names in the exact order expected by commands and telemetry."""
    joint_limits: list[Optional[list[float]]] = field(default_factory=list)
    """Per-joint ``[lower, upper]`` limits in radians, or ``None`` if unlimited."""
    home: list[float] = field(default_factory=list)
    """Model-defined home joint target in radians and command order."""
    has_gripper: bool = False
    """Whether the robot exposes a gripper supported by `Robot.gripper`."""
    locomotion: str = "arm"
    """Capability label such as ``"arm"``, ``"mobile"``, or ``"aerial"``."""
    base_dof: int = 0
    """Number of supported mobile or aerial base degrees of freedom."""
    category: str = "custom"
    """Sim2Bot catalog category such as ``arm`` or ``mobile-base``."""
    manufacturer: str = ""
    """Authored robot manufacturer, if declared by the model package."""
    license: str = ""
    """SPDX licence identifier for the model package, if declared."""
    source_url: str = ""
    """Upstream source URL for the model package, if declared."""
    source_revision: str = ""
    """Pinned upstream source revision, if declared."""
    snapshot_digest: str = ""
    """SHA-256 identity of the exact bundled model snapshot, if available."""
    capabilities: list[str] = field(default_factory=list)
    """Verified Sim2Bot capability labels for this model."""
    arm_actuators: list[str] = field(default_factory=list)
    """Authored arm actuator names in command order."""
    gripper_actuators: list[str] = field(default_factory=list)
    """Authored gripper actuator names."""
    tcp_sites: list[str] = field(default_factory=list)
    """Authored TCP site candidates in preference order."""
    end_effector_bodies: list[str] = field(default_factory=list)
    """Authored end-effector body candidates in preference order."""
    keyframes: list[str] = field(default_factory=list)
    """Named MJCF keyframe poses exposed by the robot."""
    model_cameras: list[str] = field(default_factory=list)
    """Camera names compiled as part of this robot model."""
    model_sensors: list[str] = field(default_factory=list)
    """Sensor names compiled as part of this robot model."""
    variant: str = ""
    """Selected end-effector/model variant label, if applicable."""
    model: str = ""
    """Catalog id the robot was added from, such as ``franka-emika-panda``.

    Empty when the browser predates this field."""

    @classmethod
    def from_json(cls, data: dict) -> "RobotInfo":
        return cls(
            index=int(data.get("index", 0)),
            id=str(data.get("id") or ""),
            name=str(data.get("name", "")),
            dof=int(data.get("dof", 0)),
            joint_names=list(data.get("jointNames", []) or []),
            joint_limits=list(data.get("jointLimits", []) or []),
            home=list(data.get("home", []) or []),
            has_gripper=bool(data.get("hasGripper", False)),
            locomotion=str(data.get("locomotion", "arm")),
            base_dof=int(data.get("baseDof", 0)),
            category=str(data.get("category") or "custom"),
            manufacturer=str(data.get("manufacturer") or ""),
            license=str(data.get("license") or ""),
            source_url=str(data.get("sourceUrl") or ""),
            source_revision=str(data.get("sourceRevision") or ""),
            snapshot_digest=str(data.get("snapshotDigest") or ""),
            capabilities=list(data.get("capabilities", []) or []),
            arm_actuators=list(data.get("armActuators", []) or []),
            gripper_actuators=list(data.get("gripperActuators", []) or []),
            tcp_sites=list(data.get("tcpSites", []) or []),
            end_effector_bodies=list(data.get("endEffectorBodies", []) or []),
            keyframes=list(data.get("keyframes", []) or []),
            model_cameras=list(data.get("modelCameras", []) or []),
            model_sensors=list(data.get("modelSensors", []) or []),
            variant=str(data.get("variant") or ""),
            model=str(data.get("model") or ""),
        )


@dataclass
class RoomDeviceInfo:
    """Metadata for a door or window announced by the current scene.

    Room-device control is experimental while browser-side actuation is being
    revised. Discovery is safe to use, but do not build critical workflows around
    opening behavior yet.

    Attributes:
        id: Scene-unique device identity used by ``set_room_opening()``.
        name: Human-readable device name.
        kind: Authored type, normally ``"door"`` or ``"window"``.
        motion: Mechanism type, for example hinged, sliding, or fixed.
        wall: ID of the wall that owns the opening.
        max_open_deg: Maximum authored hinge travel in degrees when applicable.
    """

    id: str
    name: str
    kind: str
    motion: str
    wall: str
    max_open_deg: float

    @classmethod
    def from_json(cls, data: dict) -> "RoomDeviceInfo":
        return cls(
            id=str(data.get("id") or ""),
            name=str(data.get("name") or ""),
            kind=str(data.get("kind") or ""),
            motion=str(data.get("motion") or "fixed"),
            wall=str(data.get("wall") or ""),
            max_open_deg=float(data.get("maxOpenDeg", 0.0)),
        )


@dataclass
class RobotState:
    """Latest complete telemetry packet for one robot.

    Joint quantities use the command order announced by
    [`RobotInfo`][sim2bot.client.RobotInfo].
    TCP quantities are expressed in the world frame. Derivatives are unsmoothed;
    any smoothing selected in the GUI is display-only.

    Attributes:
        robot: Current scene robot index.
        id: Robot scene identity.
        name: Human-readable robot name.
        dof: Number of reported arm joints.
        t: MuJoCo simulation time in seconds.
        q: Joint positions in radians.
        target: Latest joint-position targets in radians.
        qd: Joint velocities in radians per second.
        qdd: Joint accelerations in radians per second squared.
        qddd: Joint jerk in radians per second cubed.
        tcp: TCP world position ``[x, y, z]`` in metres.
        tcp_orientation: TCP world quaternion ``[x, y, z, w]``.
        tcp_linear_velocity: World-frame linear velocity in metres per second.
        tcp_angular_velocity: World-frame angular velocity in radians per second.
        tcp_linear_acceleration: Linear acceleration in metres per second squared.
        tcp_angular_acceleration: Angular acceleration in radians per second squared.
        tcp_linear_jerk: Linear jerk in metres per second cubed.
        tcp_angular_jerk: Angular jerk in radians per second cubed.
        gripper: Commanded opening fraction from 0 closed to 1 open, if present.
        gripper_opening: Measured opening (metres between sliding fingers,
            radians for a hinged jaw), if the robot has a gripper.
        gripper_opening_target: The commanded opening in the same unit.
        gripper_speed: How fast the gripper opens (negative while closing).
        gripper_force: The gripper motor's force (N, or N·m for a jaw).
        gripper_kind: ``"prismatic"`` (sliding fingers) or ``"revolute"``.
        sensors: Authored sensor readings associated with this robot packet.
        room_devices: Scene door/window states, currently carried by robot 0.
        capture_ts: Unix capture timestamp for the newest packet sample.
        samples: Physics-substep ``{t, q, qd}`` samples since the prior packet.
    """

    robot: int
    """Current scene robot index used by addressed SDK commands."""
    id: str
    """Stable robot identity while the current scene instance remains loaded."""
    name: str
    """Human-readable robot model or scene-instance name."""
    dof: int
    """Number of reported controllable arm joints."""
    t: float
    """MuJoCo simulation time in seconds for the newest sample."""
    q: list[float]
    """Joint positions in radians and discovered joint order."""
    target: list[float]
    """Latest joint-position targets in radians and discovered joint order."""
    qd: list[float] = field(default_factory=list)
    """Joint velocities in radians per second."""
    qdd: list[float] = field(default_factory=list)
    """Unsmoothed joint accelerations in radians per second squared."""
    qddd: list[float] = field(default_factory=list)
    """Unsmoothed joint jerk in radians per second cubed."""
    tcp: list[float] = field(default_factory=list)
    """TCP world position ``[x, y, z]`` in metres."""
    tcp_orientation: list[float] = field(default_factory=list)
    """TCP world orientation quaternion in ``[x, y, z, w]`` order."""
    tcp_linear_velocity: list[float] = field(default_factory=list)
    """TCP world-frame linear velocity ``[x, y, z]`` in metres per second."""
    tcp_angular_velocity: list[float] = field(default_factory=list)
    """TCP world-frame angular velocity ``[x, y, z]`` in radians per second."""
    tcp_linear_acceleration: list[float] = field(default_factory=list)
    """TCP linear acceleration in metres per second squared."""
    tcp_angular_acceleration: list[float] = field(default_factory=list)
    """TCP angular acceleration in radians per second squared."""
    tcp_linear_jerk: list[float] = field(default_factory=list)
    """TCP linear jerk in metres per second cubed."""
    tcp_angular_jerk: list[float] = field(default_factory=list)
    """TCP angular jerk in radians per second cubed."""
    gripper: Optional[float] = None
    """Commanded opening fraction from 0 closed to 1 open, or ``None``."""
    gripper_opening: Optional[float] = None
    """Measured opening: metres between sliding fingers, radians for a hinged jaw."""
    gripper_opening_target: Optional[float] = None
    """The commanded opening, in the same unit as ``gripper_opening``."""
    gripper_speed: Optional[float] = None
    """How fast the gripper opens, per second (negative while closing)."""
    gripper_force: Optional[float] = None
    """The gripper motor's force: N on fingers or a tendon, N·m on a jaw."""
    gripper_kind: Optional[str] = None
    """``"prismatic"`` for sliding fingers, ``"revolute"`` for a hinged jaw."""
    sensors: list[dict] = field(default_factory=list)
    """Authored sensor readings associated with this robot telemetry packet."""
    # Scene-level door/window joint states. Present on robot 0 telemetry.
    room_devices: list[dict] = field(default_factory=list)
    """Scene door/window states, currently carried on robot 0 telemetry."""
    # Wall-clock capture time (unix s) of the newest sample, for latency.
    capture_ts: Optional[float] = None
    """Browser wall-clock capture timestamp in Unix seconds, if available."""
    # High-rate batch since the previous packet: [{t, q, qd}, ...] at physics rate.
    samples: list[dict] = field(default_factory=list)
    """Physics-substep ``{t, q, qd}`` samples since the previous packet."""

    @classmethod
    def from_json(cls, data: dict) -> "RobotState":
        reading = data.get("gripperOpening") if isinstance(data.get("gripperOpening"), dict) else {}

        def number(key: str) -> Optional[float]:
            value = reading.get(key)
            return float(value) if isinstance(value, (int, float)) else None

        return cls(
            robot=int(data.get("robot", 0)),
            id=str(data.get("id") or ""),
            name=str(data.get("name", "")),
            dof=int(data.get("dof", 0)),
            t=float(data.get("t", 0.0)),
            q=list(data.get("q", []) or []),
            target=list(data.get("target", []) or []),
            qd=list(data.get("qd", []) or []),
            qdd=list(data.get("qdd", []) or []),
            qddd=list(data.get("qddd", []) or []),
            tcp=list(data.get("tcp", []) or []),
            tcp_orientation=list(data.get("tcpOrientation", []) or []),
            tcp_linear_velocity=list(data.get("tcpLinearVelocity", []) or []),
            tcp_angular_velocity=list(data.get("tcpAngularVelocity", []) or []),
            tcp_linear_acceleration=list(data.get("tcpLinearAcceleration", []) or []),
            tcp_angular_acceleration=list(data.get("tcpAngularAcceleration", []) or []),
            tcp_linear_jerk=list(data.get("tcpLinearJerk", []) or []),
            tcp_angular_jerk=list(data.get("tcpAngularJerk", []) or []),
            gripper=data.get("gripper"),
            gripper_opening=number("actual"),
            gripper_opening_target=number("commanded"),
            gripper_speed=number("velocity"),
            gripper_force=number("effort"),
            gripper_kind=reading.get("kind") if isinstance(reading.get("kind"), str) else None,
            sensors=list(data.get("sensors", []) or []),
            room_devices=list(data.get("roomDevices", []) or []),
            capture_ts=data.get("captureTs"),
            samples=list(data.get("samples", []) or []),
        )

    @property
    def latency(self) -> Optional[float]:
        """Return the current telemetry age in seconds.

        Returns:
            Seconds since browser capture, or ``None`` when the packet did not
            include a capture timestamp.
        """
        return (time.time() - self.capture_ts) if self.capture_ts else None

    @property
    def tcp_pose(self) -> Optional[Pose]:
        """The tool point as a [`Pose`][sim2bot.geometry.Pose], or ``None``.

        ``None`` when the packet carried no TCP position. Without an orientation
        in the packet the pose has the identity orientation.
        """
        if len(self.tcp) != 3:
            return None
        quat = self.tcp_orientation if len(self.tcp_orientation) == 4 else (0.0, 0.0, 0.0, 1.0)
        try:
            return Pose(tuple(self.tcp), tuple(quat))  # type: ignore[arg-type]
        except ValueError:
            return None


@dataclass
class CameraFrame:
    """One encoded camera frame plus capture and stream metadata.

    Attributes:
        camera_id: Global scene camera ID used for the subscription.
        codec: Numeric wire codec: 0 JPEG, 1 reserved H.264, or 2 raw RGBA.
        keyframe: Whether the frame is marked as independently decodable.
        sequence: Monotonically increasing sequence number for this feed.
        capture_ts: Browser wall-clock capture timestamp in Unix seconds.
        width: Frame width in pixels.
        height: Frame height in pixels.
        data: Encoded image bytes, excluding the Sim2Bot frame header.
    """

    camera_id: str
    codec: int
    keyframe: bool
    sequence: int
    capture_ts: float
    width: int
    height: int
    data: bytes

    @property
    def age(self) -> float:
        """Return the current frame age in seconds.

        This is an approximate capture-to-consumer measurement based on wall
        clocks. It includes browser production, bridge relay, and Python delay.

        Returns:
            Elapsed wall-clock seconds since the browser captured this frame.
        """
        return time.time() - self.capture_ts

    def image(self) -> Any:
        """Decode the frame to a NumPy BGR image.

        JPEG and raw RGBA frames are supported. Raw WebGL frames are vertically
        flipped and converted from RGBA to BGR. H.264 decoding is reserved for a
        future implementation.

        Returns:
            A ``height × width × 3`` uint8 BGR NumPy array. A truncated raw frame
            returns ``None``.

        Raises:
            RuntimeError: If the optional OpenCV/NumPy dependencies are absent.
            NotImplementedError: If the frame uses the reserved H.264 codec.

        Examples:
            Install ``sim2bot[cv2]``, then decode a received frame::

                frame = stream.read(timeout=2.0)
                if frame is not None:
                    image_bgr = frame.image()
        """
        if self.codec == _CODEC_H264:
            raise NotImplementedError("H.264 decode needs the sim2bot[av] extra.")
        try:
            import cv2  # type: ignore
            import numpy as np  # type: ignore
        except ImportError as exc:  # pragma: no cover - dependency hint
            raise RuntimeError(
                "Decoding camera frames needs OpenCV + numpy: pip install 'sim2bot[cv2]'"
            ) from exc
        if self.codec == _CODEC_RAW:
            # Uncompressed RGBA, bottom-up (WebGL order): reshape, flip, RGBA->BGR.
            need = self.width * self.height * 4
            if len(self.data) < need:
                return None
            arr = np.frombuffer(self.data, np.uint8, count=need)
            img = arr.reshape(self.height, self.width, 4)[::-1]
            return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
        return cv2.imdecode(np.frombuffer(self.data, np.uint8), cv2.IMREAD_COLOR)


def _parse_frame(data: bytes) -> Optional[CameraFrame]:
    if len(data) < _HEADER.size + 1:
        return None
    version, codec, flags, sequence, capture_ts, width, height = _HEADER.unpack_from(data, 0)
    del version
    id_len = data[_HEADER.size]
    start = _HEADER.size + 1 + id_len
    if len(data) < start:
        return None
    camera_id = data[_HEADER.size + 1 : start].decode("utf-8", "replace")
    return CameraFrame(
        camera_id=camera_id,
        codec=codec,
        keyframe=bool(flags & _FLAG_KEYFRAME),
        sequence=sequence,
        capture_ts=capture_ts,
        width=width,
        height=height,
        data=bytes(data[start:]),
    )


def _video_url(control_url: str) -> str:
    parsed = urlparse(control_url)
    if parsed.scheme and parsed.netloc:
        path = parsed.path
        if path.endswith("/ws"):
            path = path[: -len("/ws")] + "/video"
        else:
            path = path.rstrip("/") + "/video"
        return urlunparse(parsed._replace(path=path))
    if control_url.endswith("/ws"):
        return control_url[: -len("/ws")] + "/video"
    return control_url.rstrip("/") + "/video"


class _LatestSlot:
    """Holds only the newest item; readers block until something newer arrives.

    This is the "always read the present" buffer — a slow reader drops the frames
    it missed instead of building a backlog.
    """

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._value: Any = None
        self._seq = 0

    def put(self, value: Any) -> None:
        with self._cond:
            self._value = value
            self._seq += 1
            self._cond.notify_all()

    def get(self, last_seq: int, timeout: float) -> tuple[Any, int]:
        with self._cond:
            if self._seq == last_seq:
                self._cond.wait(timeout)
            if self._seq == last_seq:
                return None, last_seq
            return self._value, self._seq


class CameraStream:
    """Latest-value iterator for a subscribed global scene camera.

    Use it as a context manager or call
    [`close`][sim2bot.client.CameraStream.close] to unsubscribe. The stream
    keeps only the newest frame, so a slow consumer drops intermediate images
    instead of accumulating latency. Iteration also skips frames older than
    ``max_age``.

    Args:
        robot: Owning client connection. The name is historical; cameras are
            global scene resources and are not owned by a robot command address.
        camera_id: ID returned by [`Sim.cameras`][sim2bot.client.Sim.cameras].
        max_age: Maximum frame age in seconds accepted by iterator mode.
    """

    def __init__(self, robot: "Sim", camera_id: str, max_age: float = 0.25) -> None:
        self._robot = robot
        self.camera_id = camera_id
        self._slot = _LatestSlot()
        self._last_seq = 0
        self._max_age = max_age
        self._closed = False

    def _deliver(self, frame: CameraFrame) -> None:
        self._slot.put(frame)

    def read(self, timeout: float = 5.0) -> Optional[CameraFrame]:
        """Wait for a frame newer than the previous read.

        Args:
            timeout: Maximum blocking time in seconds.

        Returns:
            The next [`CameraFrame`][sim2bot.client.CameraFrame], or ``None`` when
            the timeout expires.

        Notes:
            ``read()`` returns the next fresh slot value even if it is older than
            ``max_age``. Iterator mode performs the age filter automatically.
        """
        frame, self._last_seq = self._slot.get(self._last_seq, timeout)
        return frame

    def __iter__(self) -> Iterator[CameraFrame]:
        return self

    def __next__(self) -> CameraFrame:
        while not self._closed:
            frame = self.read()
            if frame is None:
                continue
            # Skip a frame that's already stale (a fresher one is on the way).
            if frame.age > self._max_age:
                continue
            return frame
        raise StopIteration

    def close(self) -> None:
        """Unsubscribe this camera and make the operation idempotently closed.

        Returns:
            Calling the method again after closure has no effect.
        """
        if self._closed:
            return
        self._closed = True
        self._robot._remove_camera(self.camera_id)

    def __enter__(self) -> "CameraStream":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()


# -- smooth motion -----------------------------------------------------------------
#
# A waiting move (move_to, move_to_pose, move_linear, go_home with wait=True)
# is played as a timed joint trajectory on a minimum-jerk clock instead of one
# step target. A step makes the controller saturate: the Franka's wrist servos
# (2000 N·m/rad, limited to 12 N·m) hit their limit 6 mrad from the target and
# lose their damping, so a pick made of 2 cm steps swung by centimetres. The
# browser interpolates the trajectory at physics rate.

#: Peak of the minimum-jerk speed profile over its average.
_MIN_JERK_PEAK = 1.875
#: Trajectory points per second sent to the browser.
_TRAJECTORY_RATE = 50.0


def _min_jerk(tau: float) -> float:
    tau = min(1.0, max(0.0, tau))
    return tau ** 3 * (10.0 - 15.0 * tau + 6.0 * tau * tau)


def _path_duration(path: Sequence[Sequence[float]], joint_speed: float, floor: float = 0.3) -> float:
    """Seconds for a joint path (evenly spaced) whose fastest joint peaks at ``joint_speed``."""
    segments = list(zip(path, path[1:]))
    worst = max((max(abs(b - a) for a, b in zip(p, q)) for p, q in segments), default=0.0)
    return max(floor, _MIN_JERK_PEAK * worst * len(segments) / max(1e-3, joint_speed))


def _timed_path(path: Sequence[Sequence[float]], duration: float) -> list[tuple[float, list[float]]]:
    """``(t, q)`` points along an evenly spaced joint path, timed by a minimum-jerk clock."""
    path = [list(q) for q in path]
    if len(path) == 1:
        path.append(list(path[0]))
    last = len(path) - 1
    count = max(2, int(math.ceil(duration * _TRAJECTORY_RATE)) + 1)
    points = []
    for k in range(count):
        t = duration * k / (count - 1)
        f = _min_jerk(t / duration) * last
        i = min(int(f), last - 1)
        u = f - i
        a, b = path[i], path[i + 1]
        points.append((t, [x + (y - x) * u for x, y in zip(a, b)]))
    return points


def _clamp_to_limits(q: Sequence[float], info: "RobotInfo") -> list[float]:
    out = []
    for i, value in enumerate(q):
        limits = info.joint_limits[i] if i < len(info.joint_limits) else None
        if limits and len(limits) == 2:
            value = min(float(limits[1]), max(float(limits[0]), value))
        out.append(float(value))
    return out


def _without_limits(info: "RobotInfo") -> "RobotInfo":
    """The same robot without joint limits, for checking velocities."""
    from dataclasses import replace

    return replace(info, joint_limits=[])


class _PendingReply:
    __slots__ = ("event", "reply", "parts")

    def __init__(self) -> None:
        self.event = threading.Event()
        self.reply: Optional[dict] = None
        self.parts: dict[int, str] = {}


@dataclass
class Reply:
    """A browser's answer to one request.

    Attributes:
        result: The JSON result object (empty when the method returns nothing).
        data: Binary payload for methods that return bytes (screenshots,
            exports), otherwise ``None``.
    """

    result: dict
    data: Optional[bytes] = None


class Sim:
    """A connection to the Sim2Bot simulator in your browser.

    One ``Sim`` drives every robot in the open scene, reads their telemetry,
    subscribes to cameras, and builds the scene itself through
    [`scene`][sim2bot.client.Sim.scene]. ``Robot`` is the same class under its
    original name; existing scripts keep working unchanged.

    Args:
        url: Control WebSocket URL. Defaults to ``ws://localhost:8765/ws``.
        video_url: Binary camera WebSocket URL. Derived from ``url`` when omitted.
        connect_timeout: WebSocket connection timeout in seconds.
        transport: ``"ws"`` for reliable WebSocket control/telemetry or ``"udp"``
            for latest-value UDP. Camera frames always use the video WebSocket.
        udp_host: UDP bridge host. Derived from ``url`` when omitted.
        udp_port: UDP bridge port. Defaults to 8771.
        auto_bridge: Start a local bridge automatically when none is healthy.
        bridge_timeout: Seconds to wait for an automatically started bridge.
        wait_for_sim: During [`connect`][sim2bot.client.Sim.connect], wait for a
            browser scene.
        wait_for_sim_timeout: Maximum wait in seconds, or ``None`` to wait forever.
        wait_for_sim_poll_interval: Delay between scene discovery attempts.
        api_key: Optional bridge token for deliberately enabled LAN access. It is
            not needed for normal same-device loopback use.
        room: Optional pairing ID. Controllers communicate only with browser
            simulators in the same room.

    Notes:
        This client is blocking and thread-based. Telemetry and camera streams
        deliberately retain only the newest value. It is designed for simulation
        and is not a functional-safety interface for physical hardware.

    Examples:
        Use the client as a context manager so connections always close::

            from sim2bot import Sim

            with Sim(auto_bridge=True, wait_for_sim=True) as sim:
                arm = sim.robot()              # the first robot in the scene
                arm.move_to(arm.home, wait=True)
    """

    def __init__(
        self,
        url: str = "ws://localhost:8765/ws",
        video_url: Optional[str] = None,
        connect_timeout: float = 5.0,
        transport: str = "ws",
        udp_host: Optional[str] = None,
        udp_port: int = 8771,
        auto_bridge: bool = False,
        bridge_timeout: float = 10.0,
        wait_for_sim: bool = False,
        wait_for_sim_timeout: Optional[float] = None,
        wait_for_sim_poll_interval: float = 0.5,
        api_key: Optional[str] = None,
        room: Optional[str] = None,
    ) -> None:
        self.url = url
        self.video_url = video_url or _video_url(url)
        self._connect_timeout = connect_timeout
        self._auto_bridge = auto_bridge
        self._bridge_timeout = bridge_timeout
        self._wait_for_sim_on_connect = wait_for_sim
        self._wait_for_sim_timeout = wait_for_sim_timeout
        self._wait_for_sim_poll_interval = wait_for_sim_poll_interval
        self._api_key = api_key
        self._room = room or os.environ.get("SIM2BOT_BRIDGE_ROOM")
        # Control + telemetry transport: "ws" (WebSocket/TCP, default) or "udp"
        # (lower-latency, drop-don't-queue — best for tight control loops). The
        # camera feed always uses the binary video WebSocket regardless.
        self.transport = transport
        host = udp_host or urlparse(url).hostname or "127.0.0.1"
        self._udp_dest = (host, udp_port)

        self._conn = None  # WebSocket control connection (ws transport)
        self._udp_sock: Optional[socket.socket] = None  # UDP control socket
        # Requests need a reliable, ordered channel. With the UDP transport a
        # WebSocket is opened for them on first use.
        self._request_conn = None
        self._request_conn_lock = threading.Lock()
        self._video_conn = None
        self._send_lock = threading.Lock()
        self._stop = threading.Event()

        self._states: dict[int, RobotState] = {}
        self._states_by_id: dict[str, RobotState] = {}
        # When the newest packet for each robot arrived (monotonic seconds).
        self._arrived_by_id: dict[str, float] = {}
        self._states_lock = threading.Lock()
        self._on_telemetry: Optional[Callable[[RobotState], None]] = None

        self._scene: Optional[dict] = None
        self._scene_event = threading.Event()
        self._scene_api: Optional["Scene"] = None

        self._pending: dict[str, _PendingReply] = {}
        self._pending_lock = threading.Lock()

        # camera_id -> (options dict, CameraStream)
        self._cameras: dict[str, tuple[dict, CameraStream]] = {}
        self._cameras_lock = threading.Lock()

        self._threads: list[threading.Thread] = []
        self._panels: dict[str, "Panel"] = {}
        #: Peak joint speed (rad/s) of waiting moves: ``move_to``, ``go_home``,
        #: ``move_to_pose`` with ``wait=True``.
        self.joint_speed = 1.0
        #: Peak tool speed (m/s) of ``move_linear``.
        self.linear_speed = 0.15

    # -- lifecycle -----------------------------------------------------------

    def connect(self) -> "Sim":
        """Open the configured bridge connection and start reader threads.

        If ``auto_bridge=True``, this first reuses a healthy local bridge or starts
        one. If ``wait_for_sim=True``, the call does not return until a browser
        announces at least one robot or the configured timeout expires.

        Returns:
            This client instance, enabling ``Sim(...).connect()`` chaining.

        Raises:
            TimeoutError: If waiting for a browser simulator times out.
            RuntimeError: If an automatically started bridge cannot become healthy.
            ConnectionClosed: If the WebSocket closes while sending its initial hello.
            OSError: If the configured network endpoint cannot be opened.
        """
        if self._auto_bridge:
            from .bridge import ensure_bridge

            info = ensure_bridge(
                self.url,
                udp_port=self._udp_dest[1],
                timeout=self._bridge_timeout,
            )
            self.url = info.url
            self.video_url = self.video_url or info.video_url
        if self.transport == "udp":
            self._udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._udp_sock.settimeout(1.0)
            # A first datagram registers us with the bridge so telemetry flows
            # back to this socket (the bridge replies to the sender address).
            self._send({"type": "describe"})
            self._spawn(self._control_reader_udp, name="sim2bot-control-udp")
            self._spawn(self._udp_keepalive_loop, name="sim2bot-udp-keepalive")
        else:
            self._conn = conn = self._open_control_ws()
            self._spawn(lambda: self._control_reader_ws(conn), name="sim2bot-control")
        self._spawn(self._renew_loop, name="sim2bot-renew")
        if self._wait_for_sim_on_connect:
            self.wait_for_sim(
                timeout=self._wait_for_sim_timeout,
                poll_interval=self._wait_for_sim_poll_interval,
            )
        return self

    def _open_control_ws(self):
        # max_size=None: a reply part (a screenshot or an export) is up to about
        # 1 MB of base64, the websockets default limit.
        conn = ws_connect(
            self.url,
            open_timeout=self._connect_timeout,
            max_size=None,
            additional_headers=self._auth_headers(),
        )
        hello: dict = {"type": "hello", "role": "controller"}
        if self._room:
            hello["room"] = self._room
        conn.send(json.dumps(hello))
        return conn

    def close(self) -> None:
        """Close control, telemetry, camera, and UDP resources.

        Active camera feeds are unsubscribed first. Calling ``close()`` more than
        once is safe. Requests still waiting for an answer raise
        [`NotConnectedError`][sim2bot.errors.NotConnectedError].

        Returns:
            The method is safe to call repeatedly.
        """
        # Panels first: taking one away is a request, which needs the reader.
        for panel in list(self._panels.values()):
            panel.close()
        self._stop.set()
        with self._cameras_lock:
            camera_ids = list(self._cameras.keys())
        for camera_id in camera_ids:
            self._unsubscribe(camera_id)
        for conn in (self._conn, self._request_conn, self._video_conn, self._udp_sock):
            if conn is not None:
                try:
                    conn.close()
                except Exception:
                    pass
        self._conn = None
        self._request_conn = None
        self._video_conn = None
        self._udp_sock = None
        with self._pending_lock:
            waiting = list(self._pending.values())
            self._pending.clear()
        for pending in waiting:
            pending.event.set()

    def __enter__(self) -> "Sim":
        return self.connect()

    def __exit__(self, *exc: Any) -> None:
        self.close()

    def _spawn(self, target, name: str) -> None:
        thread = threading.Thread(target=target, name=name, daemon=True)
        thread.start()
        self._threads.append(thread)

    def _send(self, message: dict) -> None:
        if self._room:
            message = {**message, "room": self._room}
        if self._api_key and self.transport == "udp":
            message = {**message, "authToken": self._api_key}
        payload = json.dumps(message)
        if self.transport == "udp":
            if self._udp_sock is None:
                raise NotConnectedError("Not connected. Call connect() first, or use `with Sim() as sim:`.")
            self._udp_sock.sendto(payload.encode(), self._udp_dest)
            return
        if self._conn is None:
            raise NotConnectedError("Not connected. Call connect() first, or use `with Sim() as sim:`.")
        with self._send_lock:
            self._conn.send(payload)

    def _send_reliable(self, message: dict) -> None:
        """Send on a channel that can carry a reply: the control WebSocket."""
        if self.transport != "udp":
            self._send(message)
            return
        with self._request_conn_lock:
            if self._request_conn is None:
                if self._udp_sock is None:
                    raise NotConnectedError("Not connected. Call connect() first, or use `with Sim() as sim:`.")
                self._request_conn = self._open_control_ws()
                conn = self._request_conn
                self._spawn(lambda: self._control_reader_ws(conn), name="sim2bot-requests")
        if self._room:
            message = {**message, "room": self._room}
        with self._send_lock:
            self._request_conn.send(json.dumps(message))

    # -- control readers -----------------------------------------------------

    def _handle_control_message(self, message: dict) -> None:
        kind = message.get("type")
        if kind == "telemetry":
            state = RobotState.from_json(message)
            with self._states_lock:
                self._states[state.robot] = state
                if state.id:
                    self._states_by_id[state.id] = state
                    self._arrived_by_id[state.id] = time.monotonic()
            if self._on_telemetry is not None:
                self._on_telemetry(state)  # one call per received packet
        elif kind == "scene":
            self._scene = message
            self._scene_event.set()
        elif kind == "ui_event":
            panel = self._panels.get(message.get("panel"))  # type: ignore[arg-type]
            if panel is not None:
                panel._on_event(message)
        elif kind in ("reply", "reply_part"):
            request_id = message.get("id")
            with self._pending_lock:
                pending = self._pending.get(request_id) if isinstance(request_id, str) else None
            if pending is None:
                return
            if kind == "reply_part":
                index = message.get("index")
                data = message.get("data")
                if isinstance(index, int) and isinstance(data, str):
                    pending.parts[index] = data
                return
            pending.reply = message
            pending.event.set()

    def _control_reader_ws(self, conn) -> None:
        if conn is None:
            return
        while not self._stop.is_set():
            try:
                raw = conn.recv(timeout=1.0)
            except TimeoutError:
                continue
            except ConnectionClosed:
                break
            if isinstance(raw, bytes):
                continue
            try:
                message = json.loads(raw)
            except ValueError:
                continue
            if isinstance(message, dict):
                self._handle_control_message(message)
        # The channel is gone: nothing more can answer what is still waiting.
        with self._pending_lock:
            waiting = list(self._pending.values())
        for pending in waiting:
            pending.event.set()

    def _control_reader_udp(self) -> None:
        sock = self._udp_sock
        if sock is None:
            return
        while not self._stop.is_set():
            try:
                data, _ = sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                message = json.loads(data.decode())
            except ValueError:
                continue
            if isinstance(message, dict):
                self._handle_control_message(message)

    def _udp_keepalive_loop(self) -> None:
        while not self._stop.wait(_UDP_KEEPALIVE_S):
            try:
                self._send({"type": "keepalive"})
            except Exception:
                return

    # -- requests ------------------------------------------------------------

    def _app_info(self) -> dict:
        """What the connected browser announced it supports (may be empty)."""
        if self._scene is None or "app" not in self._scene:
            self.describe(timeout=2.0)
        app = (self._scene or {}).get("app")
        return app if isinstance(app, dict) else {}

    def _require_requests(self) -> dict:
        app = self._app_info()
        if app.get("requests"):
            return app
        robots = (self._scene or {}).get("robots") or []
        if not robots:
            raise NoSimulatorError(
                "No Sim2Bot tab is connected to the bridge.",
                hint="Open Sim2Bot, sign in, and press Connect in the Python panel; or pass wait_for_sim=True.",
            )
        raise UnsupportedError(
            "The connected Sim2Bot tab or bridge is older than this SDK and cannot answer requests.",
            hint="Reload the Sim2Bot tab, and update the bridge with `pip install -U sim2bot`.",
        )

    def supports(self, method: str) -> bool:
        """Whether the connected browser answers ``method``.

        Args:
            method: A request method name such as ``"scene.apply"``.

        Returns:
            ``True`` when the browser announced the method.
        """
        methods = self._app_info().get("methods")
        return isinstance(methods, list) and method in methods

    def request(
        self,
        method: str,
        params: Optional[dict] = None,
        timeout: Optional[float] = None,
    ) -> Reply:
        """Ask the browser something and wait for its answer.

        This is the low-level call the scene, screenshot and pause helpers are
        built on. Most scripts use those instead.

        Args:
            method: Request method name, for example ``"scene.get"``.
            params: JSON-serialisable parameters.
            timeout: Seconds to wait for the answer. Defaults to 15 s.

        Returns:
            The [`Reply`][sim2bot.client.Reply], with any binary payload joined.

        Raises:
            RequestTimeout: If no answer arrives in time.
            UnsupportedError: If the browser or bridge predates requests, or
                does not know ``method``.
            NoSimulatorError: If no Sim2Bot tab is connected.
            SceneError: If a scene edit was refused (nothing was applied).
            RequestError: For any other refusal; ``code`` says why.
        """
        self._require_requests()
        return self._request_raw({"type": "request", "method": method, "params": params or {}}, timeout)

    def _request_raw(self, message: dict, timeout: Optional[float]) -> Reply:
        request_id = uuid.uuid4().hex[:16]
        pending = _PendingReply()
        with self._pending_lock:
            self._pending[request_id] = pending
        label = message.get("method") or message.get("type") or "request"
        wait_s = _REQUEST_TIMEOUT_S if timeout is None else max(0.05, float(timeout))
        try:
            self._send_reliable({**message, "id": request_id})
            answered = pending.event.wait(wait_s)
        finally:
            with self._pending_lock:
                self._pending.pop(request_id, None)
        reply = pending.reply
        if reply is None:
            if self._stop.is_set():
                raise NotConnectedError(f"The connection closed before {label} was answered.")
            if not answered:
                raise RequestTimeout(
                    f"Sim2Bot did not answer {label} within {wait_s:g} s.",
                    hint="Keep the Sim2Bot tab visible: browsers slow background tabs to about one frame a second.",
                    details={"method": label},
                )
            raise NoSimulatorError(f"The bridge connection closed before {label} was answered.")
        if not reply.get("ok"):
            raise error_from_reply(reply.get("error"), str(label))
        result = reply.get("result")
        data = None
        parts = reply.get("parts")
        if isinstance(parts, int) and parts > 0:
            missing = [index for index in range(parts) if index not in pending.parts]
            if missing:
                raise Sim2BotError(
                    f"{label} answered with {parts} parts but {len(missing)} did not arrive.",
                    code="incomplete_reply",
                )
            data = b"".join(base64.b64decode(pending.parts[index]) for index in range(parts))
        return Reply(result if isinstance(result, dict) else {}, data)

    def info(self) -> dict:
        """What the connected Sim2Bot tab supports.

        Returns:
            A dictionary with the browser's ``protocol`` version, the request
            ``methods`` it answers, and its ``limits`` (largest batch, most
            objects). Empty when the browser predates requests.
        """
        return dict(self._app_info())

    # -- discovery + telemetry ----------------------------------------------

    def describe(self, timeout: float = 2.0) -> list[RobotInfo]:
        """Request model-derived metadata for every robot in the current scene.

        Args:
            timeout: Maximum time in seconds to wait for a scene announcement.

        Returns:
            Robots in current scene order. The returned ``index`` is the command
            address to pass as ``robot=``. An empty list means no scene response
            arrived before the timeout or no robot is loaded.

        Raises:
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending discovery.
            OSError: If the selected transport cannot send the request.

        Notes:
            Discover the scene instead of hard-coding degree of freedom, joint
            order, limits, or home targets.
        """
        self._scene_event.clear()
        self._send({"type": "describe"})
        self._scene_event.wait(timeout)
        robots = (self._scene or {}).get("robots", [])
        return [RobotInfo.from_json(item) for item in robots]

    def wait_for_sim(
        self,
        timeout: Optional[float] = None,
        poll_interval: float = 0.5,
    ) -> list[RobotInfo]:
        """Wait until a browser simulator connects and announces robots.

        Args:
            timeout: Maximum total wait in seconds, or ``None`` to wait forever.
            poll_interval: Delay in seconds between unsuccessful discovery calls.

        Returns:
            The non-empty list of discovered
            [`RobotInfo`][sim2bot.client.RobotInfo] objects.

        Raises:
            TimeoutError: If no browser scene appears before ``timeout``.
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes during discovery.
            OSError: If the selected transport cannot send a discovery request.

        Examples:
            This allows a controller to start before the browser::

                with Sim(auto_bridge=True, wait_for_sim=True) as sim:
                    robots = sim.describe()
        """
        deadline = None if timeout is None else time.time() + timeout
        while True:
            describe_timeout = 1.0
            if deadline is not None:
                remaining = deadline - time.time()
                if remaining <= 0:
                    raise TimeoutError("Timed out waiting for Sim2Bot browser simulator")
                describe_timeout = max(0.05, min(describe_timeout, remaining))

            robots = self.describe(timeout=describe_timeout)
            if robots:
                return robots

            if deadline is not None:
                remaining = deadline - time.time()
                if remaining <= 0:
                    raise TimeoutError("Timed out waiting for Sim2Bot browser simulator")
                time.sleep(min(poll_interval, remaining))
            else:
                time.sleep(poll_interval)

    # -- robots by name -----------------------------------------------------

    def _robot_infos(self, refresh: bool = False) -> list[RobotInfo]:
        if refresh or self._scene is None:
            self.describe(timeout=2.0)
        return [RobotInfo.from_json(item) for item in (self._scene or {}).get("robots", [])]

    def _find_robot(self, robot: RobotRef, infos: list[RobotInfo]) -> Optional[RobotInfo]:
        from .handles import RobotHandle

        if isinstance(robot, RobotHandle):
            robot = robot.id
        elif isinstance(robot, RobotInfo):
            robot = robot.id or robot.index
        if isinstance(robot, bool):
            return None
        if isinstance(robot, int):
            return next((info for info in infos if info.index == robot), None)
        key = str(robot)
        for match in (
            lambda info: info.id == key,
            lambda info: info.name == key,
            lambda info: info.name.lower() == key.lower(),
        ):
            found = [info for info in infos if match(info)]
            if len(found) == 1:
                return found[0]
        by_model = [info for info in infos if info.model and info.model == key]
        if len(by_model) == 1:
            return by_model[0]
        if len(by_model) > 1:
            raise RobotNotFound(
                f"{len(by_model)} robots in the scene are {key!r}.",
                hint="Use one's name or id: " + ", ".join(repr(info.name) for info in by_model) + ".",
                details={"candidates": [info.id for info in by_model]},
            )
        return None

    def _resolve_robot(self, robot: RobotRef) -> RobotInfo:
        """The robot ``robot`` names: an index, id, name, model id or handle."""
        infos = self._robot_infos()
        found = self._find_robot(robot, infos)
        if found is None:
            # The scene may have changed since it was last described.
            infos = self._robot_infos(refresh=True)
            found = self._find_robot(robot, infos)
        if found is not None:
            return found
        if not infos:
            raise NoSimulatorError(
                "No Sim2Bot tab is connected to the bridge, so there is no robot to address.",
                hint="Open Sim2Bot, sign in, and press Connect in the Python panel; or pass wait_for_sim=True.",
            )
        names = [info.name for info in infos] + [info.model for info in infos if info.model]
        suggestions = closest(str(robot), names) if not isinstance(robot, int) else []
        listing = ", ".join(f"{info.index}: {info.name!r}" for info in infos)
        raise RobotNotFound(
            f"No robot {robot!r} in the scene.",
            hint=(f"Did you mean {suggestions[0]!r}? " if suggestions else "") + f"The scene has {listing}.",
            details={"suggestions": suggestions},
        )

    def _state_of(self, info: RobotInfo) -> Optional[RobotState]:
        """The newest packet from this robot: by id, or by index only when that
        packet is from the same robot. Right after the scene changes, the
        packet at an index can still be from the robot that stood there before."""
        with self._states_lock:
            state = self._states_by_id.get(info.id) if info.id else None
            if state is not None:
                return state
            indexed = self._states.get(info.index)
        if indexed is not None and (not indexed.id or not info.id or indexed.id == info.id):
            return indexed
        return None

    def _cached_infos(self) -> list[RobotInfo]:
        return [RobotInfo.from_json(item) for item in (self._scene or {}).get("robots", [])]

    def _info_for_checks(self, robot: RobotRef) -> Optional[RobotInfo]:
        """The robot's facts for checking a command, without a needless round trip.

        A bare index is checked against what is already known: before anything
        has been described it is sent as given, as it always was. An index the
        known scene lacks is looked up once more, then refused.
        """
        if isinstance(robot, int) and not isinstance(robot, bool):
            known = self._cached_infos()
            if not known:
                return None
            found = self._find_robot(robot, known)
            return found if found is not None else self._resolve_robot(robot)
        return self._resolve_robot(robot)

    def _address(self, robot: RobotRef) -> Union[int, str]:
        """The wire address for a robot: its stable id where the browser takes it."""
        info = self._info_for_checks(robot)
        if info is None:
            return robot  # type: ignore[return-value]
        if isinstance(robot, int) and not isinstance(robot, bool):
            return info.index
        app = (self._scene or {}).get("app")
        if isinstance(app, dict) and app.get("robot_ids") and info.id:
            return info.id
        return info.index

    @property
    def robots(self) -> list["RobotHandle"]:
        """Handles for every robot in the scene, in scene order.

        Returns:
            One [`RobotHandle`][sim2bot.handles.RobotHandle] per robot, freshly
            discovered.
        """
        from .handles import RobotHandle

        return [RobotHandle(self, info) for info in self._robot_infos(refresh=True)]

    def robot(self, ref: Optional[RobotRef] = None) -> "RobotHandle":
        """A handle for one robot, found by name, id, catalog model or index.

        Args:
            ref: The robot's scene name (``"Franka Emika Panda"``), its stable id,
                the catalog model it was added from (``"franka-emika-panda"``,
                when only one such robot is in the scene), or its index.
                ``None`` means the first robot.

        Returns:
            A [`RobotHandle`][sim2bot.handles.RobotHandle]. Its commands address
            the robot by stable id, so they keep reaching it after other robots
            are added or removed.

        Raises:
            RobotNotFound: If no robot matches; the hint lists what the scene has.
            NoSimulatorError: If no browser scene is connected.

        Examples:
            ::

                arm = sim.robot("franka-emika-panda")
                arm.move_to(arm.home, wait=True)
        """
        from .handles import RobotHandle

        return RobotHandle(self, self._resolve_robot(0 if ref is None else ref))

    def cameras(self, timeout: float = 2.0) -> list[dict]:
        """Return the global scene cameras available for subscription.

        Args:
            timeout: Discovery timeout in seconds when the scene is not cached.

        Returns:
            Camera dictionaries containing an ``id``, label, kind, stream
            defaults, and mount metadata. Mount kind may be ``world``, ``robot``,
            ``object``, or ``sensor``.

        Raises:
            RuntimeError: If discovery is needed and the client is not connected.
            ConnectionClosed: If the WebSocket closes during discovery.
            OSError: If the selected transport cannot send a discovery request.

        Notes:
            Camera IDs are global scene resources. A world-mounted overhead camera
            can observe several robots and is not addressed with ``robot=``.
        """
        if self._scene is None:
            self.describe(timeout)
        return list((self._scene or {}).get("cameras", []))

    def room_devices(self, timeout: float = 2.0) -> list[RoomDeviceInfo]:
        """Return authored doors and windows available for scene-level control.

        Args:
            timeout: Discovery timeout in seconds when the scene is not cached.

        Returns:
            Discovered [`RoomDeviceInfo`][sim2bot.client.RoomDeviceInfo] entries.

        Raises:
            RuntimeError: If discovery is needed and the client is not connected.
            ConnectionClosed: If the WebSocket closes during discovery.
            OSError: If the selected transport cannot send a discovery request.

        Notes:
            Room actuation is experimental while browser-side mechanisms are
            being revised.
        """
        if self._scene is None:
            self.describe(timeout)
        return [
            RoomDeviceInfo.from_json(item)
            for item in (self._scene or {}).get("devices", [])
        ]

    def state(self, robot: RobotRef = 0) -> Optional[RobotState]:
        """Return the newest complete telemetry packet for one robot.

        Args:
            robot: Robot index returned by
                [`describe`][sim2bot.client.Sim.describe], or the robot's id,
                name or handle.

        Returns:
            Latest [`RobotState`][sim2bot.client.RobotState], or ``None`` before
            the first packet arrives.

        Notes:
            State is latest-value rather than queued. A slow consumer does not
            fall behind by reading old packets.
        """
        if isinstance(robot, int) and not isinstance(robot, bool):
            with self._states_lock:
                return self._states.get(robot)
        return self._state_of(self._resolve_robot(robot))

    def on_telemetry(self, callback: Optional[Callable[[RobotState], None]]) -> None:
        """Register or clear a callback for every received robot-state packet.

        Args:
            callback: Function receiving one
                [`RobotState`][sim2bot.client.RobotState], or ``None`` to unregister
                the current callback.

        Returns:
            Registration takes effect immediately.

        Warning:
            The callback runs on the SDK reader thread. Keep it short and
            thread-safe; hand work to your own queue rather than blocking it.
        """
        self._on_telemetry = callback

    def states(self, robot: RobotRef = 0) -> list[dict]:
        """Return physics-substep samples carried by the newest telemetry packet.

        Args:
            robot: Robot index returned by
                [`describe`][sim2bot.client.Sim.describe].

        Returns:
            A list of ``{"t": seconds, "q": radians, "qd": radians_per_second}``
            dictionaries, or an empty list before telemetry arrives.

        Notes:
            The batch preserves model timestep resolution between lower-rate
            packets. It does not turn browser delivery into a deterministic
            wall-clock 500 Hz stream.
        """
        state = self.state(robot)
        return state.samples if state else []

    def wait_until_reached(
        self,
        q: Sequence[float],
        robot: RobotRef = 0,
        tol: float = 0.02,
        timeout: float = 10.0,
    ) -> bool:
        """Wait until every addressed joint is within a target tolerance.

        Args:
            q: Target joint positions in radians and discovered joint order.
            robot: Robot index returned by
                [`describe`][sim2bot.client.Sim.describe].
            tol: Absolute per-joint tolerance in radians.
            timeout: Maximum wait in seconds.

        Returns:
            ``True`` when all supplied joints reach tolerance; ``False`` on timeout.
        """
        deadline = time.time() + timeout
        while time.time() < deadline:
            state = self.state(robot)
            if state and state.q and len(state.q) >= len(q):
                if all(abs(state.q[i] - q[i]) <= tol for i in range(len(q))):
                    return True
            time.sleep(0.02)
        return False

    # -- commands ------------------------------------------------------------

    # -- command checks and waits -------------------------------------------

    @staticmethod
    def _check_joint_vector(q: Sequence[float], info: Optional[RobotInfo], label: str) -> list[float]:
        try:
            values = [float(v) for v in q]
        except (TypeError, ValueError) as exc:
            raise CommandRejected(f"{label} must be a list of numbers.", code="bad_command") from exc
        bad = [i for i, v in enumerate(values) if not math.isfinite(v)]
        if bad:
            raise CommandRejected(
                f"{label}[{bad[0]}] is {values[bad[0]]}; every value must be finite.",
                code="bad_command",
            )
        if info is None or info.dof <= 0:
            return values
        if len(values) != info.dof:
            raise CommandRejected(
                f"{info.name} has {info.dof} arm joints; {label} has {len(values)} values.",
                code="wrong_length",
                hint=f"Joint order: {', '.join(info.joint_names)}." if info.joint_names else None,
                details={"expected": info.dof, "got": len(values)},
            )
        for i, (value, limits) in enumerate(zip(values, info.joint_limits)):
            if not limits or len(limits) != 2:
                continue
            low, high = float(limits[0]), float(limits[1])
            if value < low - 1e-6 or value > high + 1e-6:
                joint = info.joint_names[i] if i < len(info.joint_names) else f"joint {i}"
                raise CommandRejected(
                    f"{label}[{i}] ({joint}) is {value:.4g} rad, outside its limits [{low:.4g}, {high:.4g}].",
                    code="out_of_range",
                    hint="The simulator would clamp it, so the robot would never get there.",
                    details={"joint": i, "name": joint, "value": value, "limits": [low, high]},
                )
        return values

    def _send_checked(self, message: dict, wait: bool, timeout: Optional[float]) -> None:
        """Send a command; with ``wait`` the browser must accept it first."""
        if not wait or not self._app_info().get("requests"):
            self._send(message)
            return
        self._request_raw(message, timeout if timeout is not None else 5.0)

    def _wait_motion(
        self,
        info: RobotInfo,
        reached: Callable[[RobotState], Optional[float]],
        timeout: float,
        label: str,
        on_stopped_short: Callable[[RobotState, float], Exception],
        grace: float = 0.5,
        still_for: float = 0.4,
        still_speed: float = 0.02,
        min_time: float = 0.0,
    ) -> RobotState:
        """Follow telemetry until ``reached`` returns 0 (done) or the arm rests short.

        ``reached`` returns the remaining error (0.0 when within tolerance), or
        None when the packet cannot tell.
        """
        start = time.monotonic()
        deadline = start + timeout
        still_since: Optional[float] = None
        last: Optional[RobotState] = None
        last_error: Optional[float] = None
        # A motion that stops getting closer is stuck, even if the arm still
        # drifts: IK at the edge of the workspace wanders without arriving.
        best_error = math.inf
        best_at = start
        while True:
            now = time.monotonic()
            state = self._state_of(info)
            # Waiting needs live telemetry. Without it the wait cannot end
            # well, so say why after a few seconds instead of at the timeout.
            with self._states_lock:
                arrived = self._arrived_by_id.get(info.id)
            stale = state is None or arrived is None or now - arrived > 3.0
            if stale and now - start > 3.0:
                raise MotionTimeout(
                    f"No live telemetry from the Sim2Bot tab for {info.name}, so the {label} cannot be confirmed.",
                    hint="Keep the Sim2Bot tab visible (browsers throttle background tabs), and if it still says "
                    "Connected, reload it and press Connect again.",
                    details={"telemetry": "missing" if state is None else "stale"},
                )
            if state is not None and not stale:
                last = state
                error = reached(state)
                if error is not None:
                    last_error = error
                    if error <= 0.0 and now - start >= min_time:
                        return state
                    if error < best_error - max(0.002, best_error * 0.02):
                        best_error, best_at = error, now
                    elif now - start > max(grace, min_time) and now - best_at > 2.5:
                        raise on_stopped_short(state, error)
                    speed = max((abs(v) for v in state.qd[: info.dof or len(state.qd)]), default=0.0)
                    if speed < still_speed and now - start > grace:
                        still_since = still_since or now
                        if now - still_since >= still_for:
                            raise on_stopped_short(state, error)
                    else:
                        still_since = None
            if now >= deadline:
                hint = None if last is not None else "No telemetry arrived; is the Sim2Bot tab visible and connected?"
                try:
                    if self._app_info().get("requests") and self.paused:
                        hint = "The simulation is paused, so nothing moves: call sim.resume()."
                except Exception:
                    pass
                raise MotionTimeout(
                    f"{info.name} was still short of the {label} after {timeout:g} s"
                    + (f" (off by {last_error:.4g})." if last_error is not None else "."),
                    hint=hint,
                    details={"error": last_error},
                )
            time.sleep(0.01)

    def _live_q(self, info: RobotInfo) -> list[float]:
        """The robot's joint angles now, from telemetry (clamped into its limits)."""
        deadline = time.monotonic() + 3.0
        while True:
            state = self._state_of(info)
            if state is not None and info.dof > 0 and len(state.q) >= info.dof:
                return _clamp_to_limits(state.q[: info.dof], info)
            if time.monotonic() > deadline:
                raise MotionTimeout(
                    f"No live telemetry from the Sim2Bot tab for {info.name}, so the move cannot start.",
                    hint="Keep the Sim2Bot tab visible, and reconnect it if it says Connected but nothing moves.",
                )
            time.sleep(0.02)

    def _play_joint_path(
        self,
        info: RobotInfo,
        robot: RobotRef,
        path: Sequence[Sequence[float]],
        duration: float,
        timeout: float,
        label: str,
        remaining: Callable[[RobotState], Optional[float]],
        stopped_short: Callable[[RobotState, float], Exception],
    ) -> None:
        """Play an evenly spaced joint path on a minimum-jerk clock and wait for its end."""
        waypoints = [
            {"t": round(t, 4), "q": self._check_joint_vector(_clamp_to_limits(q, info), info, f"path[{index}]")}
            for index, (t, q) in enumerate(_timed_path(path, duration))
        ]
        self._send_checked(
            {"type": "joint_trajectory", "points": waypoints, "robot": self._address(robot), "loop": False}, True, None
        )
        self._wait_motion(
            info, remaining, max(timeout, duration + 5.0), label, stopped_short,
            grace=max(0.5, duration), min_time=duration,
        )

    def _joint_remaining(self, values: Sequence[float], tol: float) -> Callable[[RobotState], Optional[float]]:
        def remaining(state: RobotState) -> Optional[float]:
            if len(state.q) < len(values):
                return None
            error = max(abs(state.q[i] - values[i]) for i in range(len(values)))
            return 0.0 if error <= tol else error

        return remaining

    def _pose_remaining(
        self, goal: Pose, with_angle: bool, tol: float, angle_tol: float
    ) -> Callable[[RobotState], Optional[float]]:
        def remaining(state: RobotState) -> Optional[float]:
            here = state.tcp_pose
            if here is None:
                return None
            distance = here.distance_to(goal)
            angle = here.angle_to(goal) if with_angle and len(state.tcp_orientation) == 4 else 0.0
            if distance <= tol and angle <= angle_tol:
                return 0.0
            return distance + angle * 0.1

        return remaining

    def move_to(
        self,
        q: Sequence[float],
        robot: RobotRef = 0,
        wait: bool = False,
        timeout: float = 15.0,
        tol: float = 0.02,
    ) -> None:
        """Send a joint-position target to one robot.

        Args:
            q: Joint positions in radians, ordered exactly like
                `RobotInfo.joint_names`. Supply ``dof`` values.
            robot: Robot index returned by
                [`describe`][sim2bot.client.Sim.describe], or the robot's id,
                name or handle.
            wait: Move there smoothly and block until every joint is within
                ``tol`` of its target. The move is a timed trajectory whose
                fastest joint peaks at ``sim.joint_speed`` (1 rad/s by default).
                Without ``wait`` the target is applied at once, for control
                loops that stream their own targets.
            timeout: With ``wait``, the longest to wait in seconds (never less
                than the move needs).
            tol: With ``wait``, the per-joint tolerance in radians. The default
                (about 1°) allows for the small steady error a physics-mode
                controller keeps against gravity.

        Returns:
            Without ``wait``, returns as soon as the target is sent.

        Raises:
            CommandRejected: If ``q`` has the wrong length, a non-finite value,
                or a value outside the joint limits. Nothing is sent.
            RobotNotFound: If ``robot`` names no robot in the scene.
            MotionTimeout: With ``wait``, if the arm is still short after ``timeout``.
            MotionError: With ``wait``, if the arm comes to rest short of the
                target (blocked by a collision, or too weak against gravity).
            NotConnectedError: If the client is not connected.

        Notes:
            The command is latest-writer-wins. In physics mode the robot's
            controller tracks the target; in kinematics-only mode it is applied
            directly. Sending a new joint, velocity, TCP, stop, reset, or
            trajectory command replaces the prior external motion mode.

        Warning:
            Use discovered limits and a model-appropriate trajectory. This method
            does not plan around collisions or guarantee a safe path.

        Examples:
            Move the first robot home and wait until it is there::

                arm = sim.describe()[0]
                sim.move_to(arm.home, robot=arm.index, wait=True)
        """
        info = self._info_for_checks(robot)
        values = self._check_joint_vector(q, info, "q")
        address = self._address(robot)
        if not wait or info is None:
            self._send_checked({"type": "joint_position", "q": values, "robot": address}, wait, timeout)
            return
        remaining = self._joint_remaining(values, tol)

        def stopped_short(state: RobotState, error: float) -> Exception:
            from .errors import MotionError

            worst = max(range(len(values)), key=lambda i: abs(state.q[i] - values[i]))
            joint = info.joint_names[worst] if worst < len(info.joint_names) else f"joint {worst}"
            return MotionError(
                f"{info.name} came to rest {error:.4g} rad short of the target at {joint}.",
                hint="Something may block the arm, or the controller cannot hold it against gravity.",
                details={"error": error, "joint": worst},
            )

        path = [self._live_q(info), values]
        duration = _path_duration(path, self.joint_speed)
        self._play_joint_path(info, robot, path, duration, timeout, "joint target", remaining, stopped_short)

    def set_velocity(self, qd: Sequence[float], robot: RobotRef = 0) -> None:
        """Stream a joint-velocity target to one robot.

        Args:
            qd: Joint velocities in radians per second and discovered joint order.
            robot: Robot index returned by
                [`describe`][sim2bot.client.Sim.describe].

        Returns:
            The velocity target is sent asynchronously.

        Raises:
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending the command.
            OSError: If the selected transport cannot send the command.

        Notes:
            Velocity control has a 500 ms safety watchdog. Refresh the command
            faster than that while motion should continue; stale targets expire.
            Commands may be sent faster than the browser applies them, in which
            case the newest value wins.

        Warning:
            This command does not generate collision-free motion. Stop streaming
            or call [`stop`][sim2bot.client.Sim.stop] before leaving a control
            loop.

        Examples:
            Stream a small velocity for 250 ms, then hold::

                sim.set_velocity([0.1] + [0.0] * 6)
                time.sleep(0.25)
                sim.stop()
        """
        info = self._info_for_checks(robot)
        values = self._check_joint_vector(
            qd, None if info is None else _without_limits(info), "qd"
        )
        address = self._address(robot)
        self._send({"type": "joint_velocity", "qd": values, "robot": address})

    def move_to_pose(
        self,
        position: "Pose | Sequence[float]",
        orientation: "Optional[Pose | Sequence[float]]" = None,
        robot: RobotRef = 0,
        wait: bool = False,
        timeout: float = 15.0,
        tol: float = 0.005,
        angle_tol: float = 0.05,
    ) -> None:
        """Command a Cartesian TCP target solved by in-browser inverse kinematics.

        Args:
            position: World-frame ``[x, y, z]`` in metres, or a
                [`Pose`][sim2bot.geometry.Pose], of which only the position is
                used: an object's pose says how the *object* is turned, which
                is not how the tool should be.
            orientation: Optional world-frame quaternion ``[x, y, z, w]`` (or a
                ``Pose``, whose orientation is used) for the tool. Omit it for
                position-only IK.
            robot: Robot index returned by
                [`describe`][sim2bot.client.Sim.describe], or the robot's id,
                name or handle.
            wait: Solve the pose first, move there smoothly (a timed joint
                trajectory, fastest joint peaking at ``sim.joint_speed``), and
                block until the tool point is within ``tol``. An unreachable
                pose raises before anything moves. Without ``wait`` the target
                is applied at once, for streaming.
            timeout: With ``wait``, the longest to wait in seconds.
            tol: With ``wait``, the position tolerance in metres.
            angle_tol: With ``wait`` and an orientation, the tolerance in radians.

        Returns:
            Without ``wait``, returns as soon as the target is sent.

        Raises:
            TypeError: If position or orientation is not an iterable of numbers.
            ValueError: If a supplied component cannot be converted to ``float``.
            Unreachable: With ``wait``, if the arm comes to rest short of the
                pose; ``details["distance"]`` says how far, in metres.
            MotionTimeout: With ``wait``, if the arm is still moving after ``timeout``.
            NotConnectedError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending the command.
            OSError: If the selected transport cannot send the command.

        Notes:
            The IK solution drives the same external target path as joint control.
            Unreachable targets may settle at the closest configuration the solver
            finds; verify `RobotState.tcp` before continuing.

        Warning:
            IK does not imply a collision-free path and can choose a different
            joint configuration near singularities.

        Examples:
            Send a position-only target, then a full pose::

                sim.move_to_pose([0.45, 0.0, 0.35])
                sim.move_to_pose([0.45, 0.0, 0.35], [0.0, 0.0, 0.0, 1.0])
        """
        if isinstance(orientation, Pose):
            orientation = orientation.quat_xyzw
        target = as_position(position)
        quat = as_quat(orientation, "orientation")
        message: dict = {
            "type": "tcp_pose",
            "position": target,
            "robot": self._address(robot),
        }
        if quat is not None:
            message["orientation"] = quat
        smooth = wait and self.supports("robot.ik")
        if not smooth:
            self._send_checked(message, wait, timeout)
        if not wait:
            return
        info = self._resolve_robot(robot)
        goal = Pose(tuple(target), tuple(quat) if quat else (0.0, 0.0, 0.0, 1.0))  # type: ignore[arg-type]
        remaining = self._pose_remaining(goal, quat is not None, tol, angle_tol)

        def stopped_short(state: RobotState, error: float) -> Exception:
            from .errors import Unreachable

            here = state.tcp_pose
            distance = here.distance_to(goal) if here is not None else float("nan")
            return Unreachable(
                f"{info.name} came to rest {distance * 1000:.1f} mm from the target pose.",
                hint="The pose may be out of reach, blocked, or need a different orientation.",
                details={"distance": distance, "tcp": list(here.position) if here else None},
            )

        if not smooth:
            self._wait_motion(info, remaining, timeout, "target pose", stopped_short, grace=0.6)
            return
        start = self._live_q(info)
        pose: dict = {"position": target}
        if quat is not None:
            pose["orientation"] = quat
        solved = self.request("robot.ik", {"robot": info.id, "poses": [pose], "seed": start}).result
        miss = float(solved["position_error"][0])
        turn = float(solved["rotation_error"][0]) if quat is not None else 0.0
        if miss > max(tol, 0.002) or turn > angle_tol:
            from .errors import Unreachable

            raise Unreachable(
                f"{info.name} cannot reach the target pose: the closest it gets is {miss * 1000:.1f} mm"
                + (f" and {math.degrees(turn):.1f}° away." if quat is not None else " away.")
                + " Nothing moved.",
                hint="Pick a nearer target, or another tool orientation.",
                details={"distance": miss, "angle": turn},
            )
        path = [start, solved["q"][0]]
        duration = _path_duration(path, self.joint_speed)
        self._play_joint_path(info, robot, path, duration, timeout, "target pose", remaining, stopped_short)

    def move_linear(
        self,
        position: "Pose | Sequence[float]",
        orientation: "Optional[Pose | Sequence[float]]" = None,
        robot: RobotRef = 0,
        step: float = 0.01,
        timeout: float = 30.0,
        tol: float = 0.005,
        angle_tol: float = 0.05,
        speed: Optional[float] = None,
    ) -> None:
        """Move the tool point along a straight line, smoothly, and wait.

        The browser solves IK for the whole line first (each point from the
        one before, so the elbow does not flip on the way) and the arm then
        follows it as one timed trajectory: it speeds up, cruises and slows
        down, with the tool peaking at ``speed``. A line that leaves the arm's
        reach, or passes a point where the joints would have to jump, is
        refused before anything moves.

        Args:
            position: Where the tool point should end, world frame, metres
                (only the position of a ``Pose`` is used).
            orientation: The tool's final orientation ``[x, y, z, w]`` (or a
                ``Pose``). Omitted, the tool keeps the orientation it has.
            robot: Robot index, id, name or handle.
            step: Spacing of the IK points along the line, in metres.
            timeout: Seconds for the whole move (never less than it needs).
            tol: Final position tolerance in metres.
            angle_tol: Final orientation tolerance in radians.
            speed: Peak tool speed in m/s; defaults to ``sim.linear_speed``
                (0.15). Joints also stay under ``sim.joint_speed``.

        Raises:
            Unreachable: If the line leaves the arm's reach or makes its joints
                jump (nothing moves), or the arm comes to rest short of the end.
            MotionTimeout: If the move takes longer than ``timeout``.

        Examples:
            Lower the gripper straight down onto an object::

                arm.move_linear(apple.pose.above(0.06))
        """
        from .errors import Unreachable
        from .geometry import slerp

        info = self._resolve_robot(robot)
        here = self._live_tcp(info)
        goal = as_position(position)
        if isinstance(orientation, Pose):
            orientation = orientation.quat_xyzw
        start_quat = here.quat_xyzw
        end_quat = tuple(as_quat(orientation, "orientation")) if orientation is not None else start_quat
        if not self.supports("robot.ik"):
            self._move_linear_steps(info, robot, here, goal, start_quat, end_quat, timeout, tol, angle_tol)
            return
        length = math.dist(here.position, goal)
        turn = here.angle_to(Pose(tuple(goal), end_quat))  # type: ignore[arg-type]
        steps = max(1, math.ceil(length / max(0.002, float(step))), math.ceil(turn / 0.05))
        steps = min(steps, 400)
        poses = []
        for index in range(1, steps + 1):
            t = index / steps
            point = [here.position[k] + (goal[k] - here.position[k]) * t for k in range(3)]
            poses.append({"position": point, "orientation": list(slerp(start_quat, end_quat, t))})
        start = self._live_q(info)
        solved = self.request("robot.ik", {"robot": info.id, "poses": poses, "seed": start}).result
        path = [start] + [list(q) for q in solved["q"]]
        for index in range(steps):
            miss = float(solved["position_error"][index])
            twist = float(solved["rotation_error"][index])
            jump = max(abs(b - a) for a, b in zip(path[index], path[index + 1]))
            final = index == steps - 1
            if miss > (tol if final else max(2 * tol, 0.004)) or twist > (angle_tol if final else 2 * angle_tol):
                raise Unreachable(
                    f"The straight line leaves {info.name}'s reach {(index + 1) / steps:.0%} of the way, "
                    f"near {[round(v, 3) for v in poses[index]['position']]} "
                    f"({miss * 1000:.1f} mm short). Nothing moved.",
                    hint="Pick a nearer target, keep the tool upright, or go there in two moves.",
                    details={"fraction": (index + 1) / steps, "distance": miss, "angle": twist},
                )
            if jump > 0.5:
                raise Unreachable(
                    f"Following the line would swing {info.name}'s joints by {jump:.2f} rad at once "
                    f"{(index + 1) / steps:.0%} of the way: it passes a singularity or a joint limit. Nothing moved.",
                    hint="Go there in two moves, or with another tool orientation.",
                    details={"fraction": (index + 1) / steps, "jump": jump},
                )
        top = float(speed) if speed is not None else self.linear_speed
        duration = max(
            _MIN_JERK_PEAK * length / max(1e-3, top),
            _MIN_JERK_PEAK * turn / 1.0,
            _path_duration(path, self.joint_speed),
        )
        goal_pose = Pose(tuple(goal), end_quat)  # type: ignore[arg-type]
        remaining = self._pose_remaining(goal_pose, True, tol, angle_tol)

        def stopped_short(state: RobotState, error: float) -> Exception:
            tcp = state.tcp_pose
            distance = tcp.distance_to(goal_pose) if tcp is not None else float("nan")
            return Unreachable(
                f"{info.name} came to rest {distance * 1000:.1f} mm from the end of the line.",
                hint="Something may block the arm.",
                details={"distance": distance},
            )

        self._play_joint_path(info, robot, path, duration, timeout, "end of the line", remaining, stopped_short)

    def _live_tcp(self, info: RobotInfo) -> Pose:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            state = self._state_of(info)
            if state is not None and state.tcp_pose is not None:
                return state.tcp_pose
            time.sleep(0.02)
        raise MotionTimeout(
            f"No live telemetry from the Sim2Bot tab for {info.name}, so a straight line cannot start.",
            hint="Keep the Sim2Bot tab visible, and reconnect it if it says Connected but nothing moves.",
        )

    def _move_linear_steps(
        self,
        info: RobotInfo,
        robot: RobotRef,
        here: Pose,
        goal: list,
        start_quat: Sequence[float],
        end_quat: Sequence[float],
        timeout: float,
        tol: float,
        angle_tol: float,
    ) -> None:
        # For tabs without robot.ik: 2 cm targets, each sent once the arm is
        # close to the last. Jerkier than a trajectory, but straight.
        from .geometry import slerp

        started = time.monotonic()
        length = math.dist(here.position, goal)
        turn = here.angle_to(Pose(tuple(goal), tuple(end_quat)))  # type: ignore[arg-type]
        steps = max(1, math.ceil(length / 0.02), math.ceil(turn / 0.1))
        for index in range(1, steps):
            t = index / steps
            point = [here.position[k] + (goal[k] - here.position[k]) * t for k in range(3)]
            self.move_to_pose(point, slerp(start_quat, end_quat, t), robot=robot)
            step_deadline = time.monotonic() + 0.5
            while time.monotonic() < step_deadline:
                now_state = self._state_of(info)
                now_pose = now_state.tcp_pose if now_state is not None else None
                if now_pose is not None and now_pose.distance_to(point) < 0.01:
                    break
                time.sleep(0.02)
            if time.monotonic() - started > timeout:
                raise MotionTimeout(f"{info.name} took longer than {timeout:g} s to follow the line.")
        remaining = max(1.0, timeout - (time.monotonic() - started))
        self.move_to_pose(goal, end_quat, robot=robot, wait=True, timeout=remaining, tol=tol, angle_tol=angle_tol)

    def gripper(self, fraction: float, robot: RobotRef = 0) -> None:
        """Set normalized gripper openness for one robot.

        Args:
            fraction: ``0.0`` fully closed through ``1.0`` fully open.
            robot: Robot index returned by
                [`describe`][sim2bot.client.Sim.describe].

        Returns:
            Unsupported grippers may ignore the command.

        Raises:
            TypeError: If ``fraction`` cannot be converted to ``float``.
            ValueError: If ``fraction`` is not a numeric value.
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending the command.
            OSError: If the selected transport cannot send the command.

        Notes:
            Robots without a supported gripper ignore the command. Discover
            `RobotInfo.has_gripper` before relying on it.
        """
        value = float(fraction)
        if not math.isfinite(value):
            raise CommandRejected(f"fraction is {value}; it must be a number from 0 to 1.", code="bad_command")
        self._send({"type": "gripper", "fraction": value, "robot": self._address(robot)})

    def set_room_opening(self, opening: str, fraction: float) -> None:
        """Set the target opening fraction of a scene door or window.

        Args:
            opening: Device ID returned by
                [`room_devices`][sim2bot.client.Sim.room_devices].
            fraction: ``0.0`` closed through ``1.0`` fully open. Values are clamped.

        Returns:
            The clamped target is sent asynchronously.

        Raises:
            TypeError: If ``fraction`` cannot be converted to ``float``.
            ValueError: If ``fraction`` is not a numeric value.
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending the command.
            OSError: If the selected transport cannot send the command.

        Warning:
            This API is experimental. Browser-side room actuation is currently
            under revision and may not reliably move every authored mechanism.
            Do not rely on it for automated tests until that work is completed.
        """
        value = max(0.0, min(1.0, float(fraction)))
        self._send(
            {
                "type": "room_opening",
                "opening": str(opening),
                "fraction": value,
            }
        )

    def base_velocity(
        self, vx: float = 0.0, vy: float = 0.0, vz: float = 0.0, omega: float = 0.0,
        robot: RobotRef = 0,
    ) -> None:
        """Command a supported mobile or aerial base velocity.

        Args:
            vx: Forward robot-frame linear velocity in metres per second.
            vy: Leftward robot-frame linear velocity in metres per second.
            vz: Vertical velocity in metres per second for aerial bases.
            omega: Yaw rate in radians per second.
            robot: Intended robot index.

        Returns:
            The latest velocity command replaces the previous one.

        Raises:
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending the command.
            OSError: If the selected transport cannot send the command.

        Warning:
            Multi-base addressing is not complete. The current browser runtime
            drives the scene's primary base even when another ``robot`` index is
            supplied. Treat this API as preview for multi-robot scenes.
        """
        self._send(
            {
                "type": "base_velocity",
                "vx": vx, "vy": vy, "vz": vz, "omega": omega,
                "robot": self._address(robot),
            }
        )

    def reset(self, robot: RobotRef = 0, *, seed: Optional[int] = None) -> Optional[int]:
        """Reset the scene, lay out its spawn areas, and release a robot's command.

        The same reset as the app's toolbar: back to the start (or to the active
        scene snapshot), then every spawn area lays its objects out anew, and
        every goal starts over. With a ``seed`` the layout is that seed's, so
        ``reset(seed=7)`` makes the same layout every time in the same scene.

        Args:
            robot: Robot whose external command is released, and whose
                trajectory stops.
            seed: Layout seed, a whole number from 0. A new one when left out.

        Returns:
            The layout's seed, or ``None`` when the scene has no spawn area or
            the browser predates zones (then the reset is only requested, as
            before, and does not wait).

        Raises:
            UnsupportedError: If ``seed`` is given and the browser predates zones.
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending.

        Example:
            ```python
            goal = sim.scene.zone("Goal")
            successes = 0
            for trial in range(50):
                sim.reset(seed=trial)
                run_policy(sim)
                successes += goal.met
            ```

        Warning:
            The MuJoCo reset is scene-wide, so other robots and dynamic objects
            are also reset even though command release is addressed.
        """
        # A plain reset asks nothing first when the browser's methods are not
        # known yet: the reset command lays the spawn areas out too, it just
        # does not wait or say the seed.
        app = self._app_info() if seed is not None else (self._scene or {}).get("app")
        methods = app.get("methods") if isinstance(app, dict) else None
        if isinstance(methods, list) and "scene.reset" in methods:
            info = self._info_for_checks(robot)
            params: dict = {"robot": info.id} if info is not None and info.id else {}
            if seed is not None:
                if int(seed) < 0:
                    raise ValueError("seed must be a whole number from 0")
                params["seed"] = int(seed)
            value = self.request("scene.reset", params, timeout=30.0).result.get("seed")
            return int(value) if value is not None else None
        if seed is not None:
            raise UnsupportedError("This Sim2Bot tab predates zones and reset(seed=...); reload it to get the newest app.")
        self._send({"type": "reset", "robot": self._address(robot)})
        return None

    def stop(self, robot: RobotRef = 0) -> None:
        """Hold one robot at its current joint pose.

        Args:
            robot: Robot index returned by
                [`describe`][sim2bot.client.Sim.describe].

        Returns:
            The simulator receives a hold-position command.

        Raises:
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending the command.
            OSError: If the selected transport cannot send the command.

        Notes:
            This replaces active velocity, TCP, or trajectory control for the
            addressed robot. It is a simulation hold command, not an emergency
            stop certified for real hardware.
        """
        self._send({"type": "stop", "robot": self._address(robot)})

    def move_trajectory(
        self,
        points: Iterable[tuple[float, Sequence[float]]],
        robot: RobotRef = 0,
        loop: bool = False,
        wait: bool = False,
        timeout: Optional[float] = None,
        tol: float = 0.02,
    ) -> None:
        """Play timestamped joint waypoints on one robot.

        Args:
            points: ``(t, q)`` pairs. ``t`` is seconds from trajectory start and
                must increase strictly; ``q`` contains joint positions in radians.
            robot: Robot index returned by
                [`describe`][sim2bot.client.Sim.describe].
            loop: Repeat from the first point after the last point.

        Returns:
            Playback is started asynchronously in the browser.

        Raises:
            TypeError: If a waypoint is not a ``(time, joints)`` pair.
            ValueError: If a waypoint time or joint value cannot convert to ``float``.
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending the command.
            OSError: If the selected transport cannot send the command.

        Notes:
            The browser interpolates by simulation time. Physics mode servos
            through the normal controller; kinematics-only mode applies the
            interpolated target directly. The last point remains held until a new
            motion, stop, reset, or trajectory-stop command arrives.

            Motion-panel exports store ``t`` in milliseconds. Divide those values
            by 1000 before passing them here.

        Examples:
            Play a two-second out-and-back motion::

                home = sim.describe()[0].home
                bent = [value + 0.2 for value in home]
                sim.move_trajectory([(0.0, home), (1.0, bent), (2.0, home)])
        """
        info = self._info_for_checks(robot)
        waypoints = []
        previous = -math.inf
        for index, point in enumerate(points):
            try:
                t, q = point
            except (TypeError, ValueError) as exc:
                raise TypeError(f"points[{index}] must be a (t, q) pair") from exc
            t = float(t)
            if not math.isfinite(t) or t < 0 or t <= previous:
                raise CommandRejected(
                    f"points[{index}] has t={t}; times must be finite, start at 0 or later, and increase.",
                    code="bad_command",
                )
            previous = t
            waypoints.append({"t": t, "q": self._check_joint_vector(q, info, f"points[{index}].q")})
        if not waypoints:
            raise CommandRejected("A trajectory needs at least one point.", code="bad_command")
        address = self._address(robot)
        self._send_checked(
            {"type": "joint_trajectory", "points": waypoints, "robot": address, "loop": loop},
            wait,
            None,
        )
        if not wait or info is None:
            return
        if loop:
            raise CommandRejected("wait=True cannot wait for a looping trajectory to end.", code="bad_command")
        final = waypoints[-1]["q"]
        budget = timeout if timeout is not None else waypoints[-1]["t"] + 10.0

        def remaining(state: RobotState) -> Optional[float]:
            if len(state.q) < len(final):
                return None
            error = max(abs(state.q[i] - final[i]) for i in range(len(final)))
            return 0.0 if error <= tol else error

        def stopped_short(state: RobotState, error: float) -> Exception:
            from .errors import MotionError

            return MotionError(
                f"{info.name} came to rest {error:.4g} rad short of the trajectory's last point.",
                details={"error": error},
            )

        # A trajectory may start where it ends; only its end counts.
        self._wait_motion(
            info, remaining, budget, "trajectory's last point", stopped_short,
            grace=max(0.5, waypoints[-1]["t"]), min_time=waypoints[-1]["t"],
        )

    def stop_trajectory(self, robot: RobotRef = 0) -> None:
        """Cancel trajectory playback and hold the current joint pose.

        Args:
            robot: Robot index returned by
                [`describe`][sim2bot.client.Sim.describe].

        Returns:
            Playback is cancelled and the current pose is held.

        Raises:
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending the command.
            OSError: If the selected transport cannot send the command.
        """
        self._send({"type": "joint_trajectory_stop", "robot": self._address(robot)})

    # --- Debug markers (RViz-style) --------------------------------------------

    def marker(
        self,
        marker_id: str,
        shape: str,
        position: Optional[Sequence[float]] = None,
        orientation: Optional[Sequence[float]] = None,
        scale: Optional[Union[float, Sequence[float]]] = None,
        color: Optional[Sequence[float]] = None,
        points: Optional[Sequence[Sequence[float]]] = None,
        from_: Optional[Sequence[float]] = None,
        to: Optional[Sequence[float]] = None,
        text: Optional[str] = None,
    ) -> None:
        """Create or update an RViz-style visual debug marker by ID.

        Args:
            marker_id: Scene-unique marker ID. Reuse it to update the same marker.
            shape: ``sphere``, ``box``, ``arrow``, ``line``, ``text``, ``axes``,
                or ``points``.
            position: World-frame ``[x, y, z]`` in metres.
            orientation: World-frame quaternion ``[x, y, z, w]``.
            scale: Uniform size or ``[x, y, z]`` dimensions in metres.
            color: RGBA components from 0 to 1.
            points: World-frame point list for a polyline or point cloud.
            from_: World-frame arrow start ``[x, y, z]``.
            to: World-frame arrow end ``[x, y, z]``.
            text: Label content for a text marker.

        Returns:
            Reusing ``marker_id`` updates the existing marker.

        Raises:
            TypeError: If a vector argument is not an iterable of numbers.
            ValueError: If a vector component cannot be converted to ``float``.
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending the command.
            OSError: If the selected transport cannot send the command.

        Notes:
            Markers are visual-only scene helpers. They do not alter physics and
            are intentionally excluded from simulated camera feeds.

        Examples:
            Draw a target position::

                sim.marker(
                    "goal",
                    "sphere",
                    position=[0.45, 0.0, 0.35],
                    scale=0.06,
                    color=[0.36, 0.54, 0.92, 1.0],
                )
        """
        spec: dict = {"id": marker_id, "shape": shape}
        if position is not None:
            spec["position"] = [float(v) for v in position]
        if orientation is not None:
            spec["orientation"] = [float(v) for v in orientation]
        if scale is not None:
            spec["scale"] = scale if isinstance(scale, (int, float)) else [float(v) for v in scale]
        if color is not None:
            spec["color"] = [float(v) for v in color]
        if points is not None:
            spec["points"] = [[float(v) for v in p] for p in points]
        if from_ is not None:
            spec["from"] = [float(v) for v in from_]
        if to is not None:
            spec["to"] = [float(v) for v in to]
        if text is not None:
            spec["text"] = str(text)
        self._send({"type": "marker", "marker": spec})

    def delete_marker(self, marker_id: str) -> None:
        """Remove one debug marker.

        Args:
            marker_id: ID previously supplied to
                [`marker`][sim2bot.client.Sim.marker].

        Returns:
            Deleting an unknown marker ID is harmless.

        Raises:
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending the command.
            OSError: If the selected transport cannot send the command.
        """
        self._send({"type": "marker_delete", "id": marker_id})

    def clear_markers(self) -> None:
        """Remove every SDK-created debug marker from the current scene.

        Returns:
            Robots, objects, cameras, and room elements are unaffected.

        Raises:
            RuntimeError: If the client is not connected.
            ConnectionClosed: If the WebSocket closes while sending the command.
            OSError: If the selected transport cannot send the command.
        """
        self._send({"type": "marker_clear"})

    # -- scene, catalog and the simulation clock ----------------------------

    @property
    def scene(self) -> "Scene":
        """Build and inspect the scene: robots, objects, cameras, lights.

        Returns:
            The [`Scene`][sim2bot.scene.Scene] for this connection.

        Examples:
            ::

                with Sim(auto_bridge=True, wait_for_sim=True) as sim:
                    sim.scene.clear(environment="studio")
                    table = sim.scene.add_object("table", at=(0.55, 0, 0))
                    apple = sim.scene.add_object("apple", on=table)
        """
        if self._scene_api is None:
            from .scene import Scene

            self._scene_api = Scene(self)
        return self._scene_api

    def panel(self, title: Optional[str] = None, *, visible: bool = True) -> "Panel":
        """Show a panel of buttons, switches and status lines in the Sim2Bot tab.

        The panel sits over the top right of the 3D view. Pressing a button
        there calls its function in this script; see [`Panel`][sim2bot.ui.Panel].

        Args:
            title: The panel's heading. Defaults to the script's file name.
            visible: Start hidden when ``False`` (``panel.show()`` later).

        Returns:
            The [`Panel`][sim2bot.ui.Panel], already on screen.

        Raises:
            UnsupportedError: If the tab is older than script panels.
            RequestError: With code ``too_many`` when four panels already show.

        Examples:
            ::

                with Sim(auto_bridge=True, wait_for_sim=True) as sim:
                    panel = sim.panel("Demo")
                    arm = sim.robot()

                    @panel.button("Home", style="primary")
                    def home():
                        arm.go_home()

                    panel.run()  # until Ctrl+C
        """
        from .ui import Panel

        if not self.supports("ui.set"):
            self._require_requests()
            raise UnsupportedError(
                "This Sim2Bot tab cannot show script panels.",
                hint="Reload the Sim2Bot tab to get the newest version, then press Connect again.",
            )
        panel = Panel(self, title, visible=visible)
        self._panels[panel.id] = panel
        try:
            panel._start()
        except BaseException:
            self._panels.pop(panel.id, None)
            raise
        return panel

    def catalog(self, kind: Optional[str] = None, search: Optional[str] = None) -> list["CatalogItem"]:
        """Everything that can be added to a scene, with real sizes.

        Args:
            kind: Only one kind: ``"object"``, ``"robot"``, ``"environment"``,
                ``"light"`` or ``"camera"``.
            search: Only entries whose id, name, categories or description
                contain these words.

        Returns:
            [`CatalogItem`][sim2bot.catalog.CatalogItem] entries. Object entries
            carry ``size`` (full width, depth, height in metres) and ``mass``.

        Raises:
            UnsupportedError: If the connected browser predates the catalogue.

        Examples:
            ::

                for item in sim.catalog(search="fruit"):
                    print(item.id, item.size, item.mass)
        """
        from .catalog import CatalogItem

        params: dict = {}
        if kind:
            params["kind"] = kind
        if search:
            params["search"] = search
        reply = self.request("catalog.list", params, timeout=30.0)
        return [CatalogItem.from_json(item) for item in reply.result.get("items", [])]

    def pause(self) -> None:
        """Pause the physics. Robots and objects hold where they are."""
        self.request("sim.pause")

    def resume(self) -> None:
        """Resume the physics after [`pause`][sim2bot.client.Sim.pause]."""
        self.request("sim.resume")

    @property
    def paused(self) -> bool:
        """Whether the physics is paused."""
        return bool(self.request("sim.state").result.get("paused"))

    def time(self) -> float:
        """MuJoCo simulation time in seconds (not wall-clock time)."""
        return float(self.request("sim.state").result.get("time") or 0.0)

    def run_for(self, seconds: float, timeout: Optional[float] = None) -> float:
        """Let ``seconds`` of simulation time pass, keeping the pause state.

        A paused simulation advances by ``seconds`` and pauses again, for
        repeatable chunks; a running one simply keeps running, so this is a
        wait in simulation time (let something drop, let a scene settle).

        Args:
            seconds: Simulation time to advance, from 0.001 to 600.
            timeout: Wall-clock seconds to allow. Defaults generously, because
                the browser runs physics in its render loop and a background
                tab is slowed to about one frame a second.

        Returns:
            The simulation time when the wait ended.

        Notes:
            The browser loop is not hard real time: the clock stops on the first
            frame at or after the requested time, so it can overshoot by up to
            one frame of physics steps.
        """
        seconds = float(seconds)
        if not math.isfinite(seconds) or not 0.001 <= seconds <= 600:
            raise ValueError("seconds must be between 0.001 and 600")
        wait = timeout if timeout is not None else 20.0 + seconds * 20.0
        reply = self.request("sim.run_for", {"seconds": seconds, "timeout": wait}, timeout=wait + 5.0)
        return float(reply.result.get("time") or 0.0)

    def screenshot(
        self,
        view: str = "current",
        camera: Optional[str] = None,
        width: int = 960,
        height: int = 600,
        path: Optional[str] = None,
    ) -> bytes:
        """A PNG picture of the scene, without moving your view.

        Args:
            view: ``"current"`` (what the viewport shows), or a framing of the
                whole scene: ``"top"``, ``"front"``, ``"side"``, ``"back"`` or
                ``"three-quarter"``.
            camera: A scene camera id from
                [`cameras`][sim2bot.client.Sim.cameras] instead of a view.
            width: Pixels, 16 to 2048.
            height: Pixels, 16 to 2048.
            path: Also write the PNG to this file.

        Returns:
            The PNG bytes.

        Examples:
            ::

                sim.screenshot("three-quarter", path="scene.png")
        """
        params: dict = {"view": view, "width": int(width), "height": int(height)}
        if camera:
            params["camera"] = camera
        reply = self.request("sim.screenshot", params, timeout=30.0)
        if reply.data is None:
            raise Sim2BotError("Sim2Bot answered the screenshot without a picture.", code="incomplete_reply")
        if path:
            with open(path, "wb") as handle:
                handle.write(reply.data)
        return reply.data

    def _frame_params(self, view: str, camera: Optional[str], width: int, height: int) -> dict:
        params: dict = {"view": view, "width": int(width), "height": int(height)}
        if camera:
            params["camera"] = camera
        return params

    def depth(
        self,
        view: str = "current",
        camera: Optional[str] = None,
        width: int = 640,
        height: int = 480,
    ) -> "DepthFrame":
        """A depth image: each pixel's distance from the camera, in metres.

        Args:
            view: As for [`screenshot`][sim2bot.client.Sim.screenshot].
            camera: A scene camera id instead of a view.
            width: Pixels, 16 to 1920.
            height: Pixels, 16 to 1080.

        Returns:
            A [`DepthFrame`][sim2bot.frames.DepthFrame] with the camera's
            intrinsics, for turning pixels into 3-D points.

        Raises:
            UnsupportedError: If the browser's GPU cannot render float images.
        """
        from .frames import DepthFrame

        reply = self.request("sim.depth", self._frame_params(view, camera, width, height), timeout=60.0)
        if reply.data is None:
            raise Sim2BotError("Sim2Bot answered the depth request without an image.", code="incomplete_reply")
        intr = reply.result.get("intrinsics") or {}
        return DepthFrame(
            width=int(reply.result.get("width") or width),
            height=int(reply.result.get("height") or height),
            data=reply.data,
            fx=float(intr.get("fx") or 0.0),
            fy=float(intr.get("fy") or 0.0),
            cx=float(intr.get("cx") or 0.0),
            cy=float(intr.get("cy") or 0.0),
        )

    def segmentation(
        self,
        view: str = "current",
        camera: Optional[str] = None,
        width: int = 640,
        height: int = 480,
    ) -> "SegmentationFrame":
        """A label image: which scene object or robot each pixel shows.

        Args:
            view: As for [`screenshot`][sim2bot.client.Sim.screenshot].
            camera: A scene camera id instead of a view.
            width: Pixels, 16 to 1920.
            height: Pixels, 16 to 1080.

        Returns:
            A [`SegmentationFrame`][sim2bot.frames.SegmentationFrame]: labels,
            and a legend naming the item behind each label (0 is background).
        """
        from .frames import SegmentationFrame

        reply = self.request("sim.segmentation", self._frame_params(view, camera, width, height), timeout=60.0)
        if reply.data is None:
            raise Sim2BotError("Sim2Bot answered the segmentation request without an image.", code="incomplete_reply")
        intr = reply.result.get("intrinsics") or {}
        return SegmentationFrame(
            width=int(reply.result.get("width") or width),
            height=int(reply.result.get("height") or height),
            data=reply.data,
            legend=[dict(item) for item in reply.result.get("legend") or []],
            fx=float(intr.get("fx") or 0.0),
            fy=float(intr.get("fy") or 0.0),
            cx=float(intr.get("cx") or 0.0),
            cy=float(intr.get("cy") or 0.0),
        )

    def physics(
        self,
        gravity: Optional[float] = None,
        floor_friction: Optional[float] = None,
        cone: Optional[str] = None,
        impratio: Optional[float] = None,
        feedforward: Optional[bool] = None,
    ) -> dict:
        """Read, and optionally change, scene-wide physics settings.

        Args:
            gravity: Vertical gravity in m/s², for example ``-9.81`` (Earth) or
                ``-1.62`` (Moon). Only the Z component is adjustable.
            floor_friction: Sliding friction of the floor, for example ``0.6``.
            cone: The friction cone: ``"elliptic"`` (the default, with
                impratio 10: "Grasping") or ``"pyramidal"`` (MuJoCo's own
                default, with impratio 1: "Soft").
            impratio: How stiff friction is against the contact push, 1 to
                100. Under Soft contacts, objects held by friction creep out;
                higher values hold better and cost more to solve.
            feedforward: Velocity feedforward for streamed and trajectory
                targets: each joint's target leads by its servo's damping lag
                (kv/kp) times the target's velocity, so the arm does not trail
                a moving target (a Franka trails a streamed hand by about
                0.1 s without it, 0-12 ms with it). On by default; saved with
                the scene; physics mode only.

        Returns:
            The settings after any change: ``gravity``, ``floor_friction``,
            ``timestep`` (seconds per physics step), ``cone``, ``impratio``,
            ``integrator`` and ``iterations`` (what the compiled scene runs),
            ``feedforward``, ``dynamics`` (``physics``, ``kinematic`` or
            ``hybrid``), ``runtime`` (``page`` or ``worker``) and
            ``command_delay_ms`` (how long recent commands waited to be used).

        Notes:
            Changing a setting rebuilds the MuJoCo model, exactly as the
            Physics section of the Scene inspector does, and is saved with the
            scene.

        Examples:
            ::

                sim.physics(cone="pyramidal", impratio=1)   # Soft, MuJoCo's default
                sim.physics(cone="elliptic", impratio=10)   # Grasping, the default
        """
        params: dict = {}
        if gravity is not None:
            params["gravity"] = float(gravity)
        if floor_friction is not None:
            params["floor_friction"] = float(floor_friction)
        if cone is not None:
            params["cone"] = str(cone)
        if impratio is not None:
            params["impratio"] = float(impratio)
        if feedforward is not None:
            params["feedforward"] = bool(feedforward)
        method = "physics.set" if params else "physics.get"
        return dict(self.request(method, params, timeout=30.0).result)

    def performance(self) -> dict:
        """How the Sim2Bot tab is performing now: what Tools -> Info shows.

        Returns:
            ``frame_hz`` (drawn frames per second), ``physics_step_hz``,
            ``real_time_factor``, ``paused``, ``runtime`` (``page`` or
            ``worker``), ``dynamics``, ``feedforward``, ``step_spacing_ms`` and
            ``command_delay_ms`` (``p50``, ``p95``, ``max``, ``count``: how long
            recent commands waited to be used), ``telemetry_hz`` (packets per
            second per robot), ``camera_fps``, and ``robots``: per robot
            ``commands_per_s``, ``lag_ms`` (how far behind its commanded targets
            the arm follows; ``None`` without enough motion to tell) and
            ``trail_mm`` (how far the tool point trails).

        Examples:
            Log how closely the arm follows while a controller runs::

                perf = sim.performance()
                for robot in perf["robots"]:
                    print(robot["name"], robot["lag_ms"], "ms behind")
        """
        return dict(self.request("sim.performance", {}).result)

    # -- cameras -------------------------------------------------------------

    def camera(
        self,
        camera_id: str,
        fps: Optional[int] = None,
        width: Optional[int] = None,
        height: Optional[int] = None,
        quality: Optional[float] = None,
        codec: Any = None,
    ) -> CameraStream:
        """Subscribe to a global scene camera and return a latest-frame stream.

        Args:
            camera_id: Required ID returned by
                [`cameras`][sim2bot.client.Sim.cameras], such as
                ``model:0``, ``custom:<id>``, or ``sensor:<id>``.
            fps: Requested frame rate from 1 to 30. ``None`` inherits GUI/default
                stream settings.
            width: Requested width in pixels; currently clamped to 16–1920.
            height: Requested height in pixels; currently clamped to 16–1080.
            quality: JPEG quality from 0.1 to 1.0. Ignored for raw frames.
            codec: ``"jpeg"`` for compact frames or ``"raw"`` for uncompressed
                RGBA. H.264 is reserved for later.

        Returns:
            A [`CameraStream`][sim2bot.client.CameraStream]. Close it or use a
            context manager to stop the subscription.

        Raises:
            RuntimeError: If the control client is not connected.
            TimeoutError: If the video WebSocket cannot connect before its timeout.
            ConnectionClosed: If either WebSocket closes during subscription.
            OSError: If the video or control endpoint cannot be opened or written.

        Notes:
            Cameras are global scene resources and do not take ``robot=``. One
            overhead feed can observe several independently addressed robots.
            Unspecified stream options inherit the camera's GUI configuration.

        Examples:
            Read one world-mounted camera frame::

                overhead = next(
                    item for item in sim.cameras()
                    if item["mount"]["kind"] == "world"
                )
                with sim.camera(overhead["id"], fps=24, width=640, height=480) as stream:
                    frame = stream.read(timeout=2.0)
        """
        self._ensure_video()
        stream = CameraStream(self, camera_id)
        # Send only the params the caller specified, so unset ones fall back to
        # the per-camera GUI default on the sim side (controller overrides GUI).
        options: dict = {"type": "camera_subscribe", "camera": camera_id}
        if fps is not None:
            options["fps"] = fps
        if width is not None:
            options["width"] = width
        if height is not None:
            options["height"] = height
        if quality is not None:
            options["quality"] = quality
        if codec is not None:
            options["codec"] = (
                _CODEC_BY_NAME.get(codec, codec) if isinstance(codec, str) else codec
            )
        with self._cameras_lock:
            self._cameras[camera_id] = (options, stream)
        self._send(options)  # initial subscribe; renewed by _renew_loop
        return stream

    def _remove_camera(self, camera_id: str) -> None:
        self._unsubscribe(camera_id)

    def _unsubscribe(self, camera_id: str) -> None:
        with self._cameras_lock:
            self._cameras.pop(camera_id, None)
        try:
            self._send({"type": "camera_unsubscribe", "camera": camera_id})
        except Exception:
            pass

    def _ensure_video(self) -> None:
        if self._video_conn is not None:
            return
        # max_size=None: video frames can exceed the websockets 1 MB default — a
        # RAW 640x480 RGBA frame is ~1.2 MB, and larger resolutions more. Without
        # this the client rejects big frames and the feed silently stops.
        self._video_conn = ws_connect(
            self.video_url,
            open_timeout=self._connect_timeout,
            max_size=None,
            additional_headers=self._auth_headers(),
        )
        hello = {"type": "hello", "role": "controller-video"}
        if self._room:
            hello["room"] = self._room
        self._video_conn.send(json.dumps(hello))
        self._spawn(self._video_reader, name="sim2bot-video")

    def _auth_headers(self) -> Optional[dict[str, str]]:
        if not self._api_key:
            return None
        return {"Authorization": f"Bearer {self._api_key}"}

    def _video_reader(self) -> None:
        conn = self._video_conn
        if conn is None:
            return
        while not self._stop.is_set():
            try:
                raw = conn.recv(timeout=1.0)
            except TimeoutError:
                continue
            except ConnectionClosed:
                break
            if not isinstance(raw, (bytes, bytearray)):
                continue
            frame = _parse_frame(bytes(raw))
            if frame is None:
                continue
            with self._cameras_lock:
                entry = self._cameras.get(frame.camera_id)
            if entry is not None:
                entry[1]._deliver(frame)

    def _renew_loop(self) -> None:
        while not self._stop.wait(_RENEW_INTERVAL_S):
            with self._cameras_lock:
                options = [opts for opts, _ in self._cameras.values()]
            for opts in options:
                try:
                    self._send(opts)
                except Exception:
                    return


# The original name. `Robot` has always meant the whole simulator connection
# (the docs' own examples call the instance `sim`), so it stays as an alias:
# every script written against 0.1 keeps working unchanged.
Robot = Sim
