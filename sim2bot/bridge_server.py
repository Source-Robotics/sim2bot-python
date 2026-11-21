"""Packaged Sim2Bot local bridge server.

This is the same FastAPI relay used by the development bridge, but kept inside
the Python package so `sim2bot bridge` and `Robot(auto_bridge=True)` can start it
without relying on the repository layout.
"""

from __future__ import annotations

import asyncio
import ipaddress
import itertools
import json
import os
import re
import secrets
import string
import time
from collections import OrderedDict, deque
from dataclasses import dataclass, field
from typing import Any, Awaitable, Callable, Hashable, Optional, Union
from urllib.parse import urlparse

from fastapi import FastAPI, WebSocket, WebSocketDisconnect

app = FastAPI(title="Sim2Bot Simulated Robot Bridge")

simulators: set[WebSocket] = set()
controllers: set[WebSocket] = set()
websocket_rooms: dict[WebSocket, str] = {}
# A room's simulator is its most recently connected tab: commands, requests and
# `describe` go to it, and only its telemetry reaches the room's controllers.
latest_simulator_by_room: dict[str, WebSocket] = {}
# When each simulator joined its room. The tab re-announces its hello after
# every scene edit; that is not joining, and must not take the room over.
simulator_joined: dict[WebSocket, int] = {}
_join_counter = itertools.count(1)

tcp_clients: dict[asyncio.StreamWriter, str] = {}
udp_clients: dict[tuple[str, int], str] = {}
# When each UDP address last sent anything (time.monotonic()).
udp_last_seen: dict[tuple[str, int], float] = {}
udp_transport: asyncio.DatagramTransport | None = None

COMMAND_TYPES = {
    "joint_position",
    "joint_velocity",
    "tcp_pose",
    "gripper",
    "room_opening",
    "base_velocity",
    "camera_subscribe",
    "camera_unsubscribe",
    "marker",
    "marker_delete",
    "marker_clear",
    "reset",
    "stop",
    "joint_trajectory",
    "joint_trajectory_stop",
}

DEFAULT_ROOM = "default"
MAX_ROOM_LENGTH = 80
ROOM_CHARS = set(string.ascii_letters + string.digits + "._-")

# What each simulator last announced; a room's scene is its current simulator's.
scene_by_simulator: dict[WebSocket, dict[str, Any]] = {}

# --- Requests and replies -----------------------------------------------------
#
# A controller may ask the browser something and wait for the answer: a
# `{"type": "request", "id", "method", "params"}` message, or any command that
# carries a string `id`. The relay forwards it to the room's simulator under a
# relay-made id, remembers who asked, and sends the simulator's `reply` (and any
# `reply_part` messages before it) back to that controller alone, under the id
# it chose. The relay never reads the method or the result: the browser decides
# what a method means and is the only authority for the scene.
#
# The relay-made id is what keeps one controller from reading another's
# replies by guessing ids, and what lets two controllers both use "1".

REQUEST_ID_MAX = 64
METHOD_PATTERN = re.compile(r"^[a-z][a-z0-9_.]{0,63}$")
# A controller that never reads its replies, or asks an old browser that never
# answers, must not grow the table without bound.
MAX_PENDING_PER_OWNER = 256
PENDING_TTL_S = 600.0


@dataclass
class PendingRequest:
    owner: object
    original_id: str
    room: str
    simulators: set = field(default_factory=set)
    created: float = field(default_factory=time.monotonic)


pending_requests: dict[str, PendingRequest] = {}
_owner_tags: dict[object, str] = {}
_owner_counter = itertools.count(1)

video_simulators: set[WebSocket] = set()
video_controllers: set[WebSocket] = set()
video_rooms: dict[WebSocket, str] = {}

# --- Delivery ------------------------------------------------------------------
#
# Every WebSocket and TCP connection has its own Outbox, emptied by its own
# task, so a peer that reads slowly, or not at all, only ever delays itself: no
# receive loop in the relay waits for another connection's send.
#
# Live data keeps only its newest values. At most TELEMETRY_DEPTH telemetry
# packets per robot wait for a connection, one frame per camera, and one
# `scene` and `bridge_status`; a newer one pushes the oldest out. Everything
# else (commands, requests, replies and their parts, panel events, relay
# errors) is delivered in order and never dropped. A peer that leaves more
# than MAX_BACKLOG_BYTES of it unread is disconnected, with the reason, instead
# of growing the relay's memory. What a peer receives is always in the order it
# arrived at the relay, less what was pushed out.

MAX_BACKLOG_BYTES = 64 * 1024 * 1024
# A few packets, not one: each carries the physics samples since the one
# before, and a reader only a moment behind (one busy loop turn) keeps them.
TELEMETRY_DEPTH = 8
# Bytes the UDP socket may hold unsent before telemetry is dropped rather than
# queued behind them.
UDP_SEND_BUFFER_LIMIT = 1024 * 1024
# A UDP address is a controller only while it keeps sending: after this long
# without a datagram it is forgotten (BRIDGE_UDP_CLIENT_TIMEOUT overrides it).
# The SDK sends a `keepalive` every 5 s.
UDP_CLIENT_TIMEOUT_S = 30.0
# A TCP client disconnected for falling behind gets this long to read the
# reason before its socket is reset.
TCP_CLOSE_GRACE_S = 5.0
VIDEO_HEADER_BYTES = 20

Payload = Union[str, bytes]
_outbox_sequence = itertools.count()
_background_tasks: set[asyncio.Task] = set()


class Outbox:
    """What the relay still owes one connection, sent by that connection's own task.

    `put(payload)` keeps every payload, in order, up to MAX_BACKLOG_BYTES;
    beyond that the outbox closes and `on_overflow(reason)` runs (on the next
    loop turn). `put(payload, (key, depth))` is live data: at most `depth`
    undelivered payloads with that key wait, and a newer one pushes the oldest
    out.
    """

    def __init__(
        self,
        send: Callable[[Payload], Awaitable[None]],
        on_overflow: Callable[[str], None],
    ) -> None:
        self._send = send
        self._on_overflow = on_overflow
        # Undelivered payloads in arrival order: sequence number -> (payload,
        # bytes it counts against the backlog, live key or None).
        self._items: OrderedDict[int, tuple[Payload, int, Optional[Hashable]]] = OrderedDict()
        # Live key -> sequence numbers of its undelivered payloads, oldest first.
        self._live: dict[Hashable, deque[int]] = {}
        self.backlog_bytes = 0
        self.closed = False
        self._ready = asyncio.Event()
        self._task = asyncio.get_running_loop().create_task(self._run())

    def __len__(self) -> int:
        return len(self._items)

    def put(self, payload: Payload, slot: Optional[tuple[Hashable, int]] = None) -> bool:
        """Queue one payload. False when this connection takes no more."""
        if self.closed:
            return False
        sequence = next(_outbox_sequence)
        if slot is not None:
            key, depth = slot
            waiting = self._live.setdefault(key, deque())
            waiting.append(sequence)
            self._items[sequence] = (payload, 0, key)
            while len(waiting) > depth:
                self._items.pop(waiting.popleft(), None)
        else:
            size = len(payload)
            if self.backlog_bytes + size > MAX_BACKLOG_BYTES:
                self.close()
                reason = (
                    f"Disconnected: more than {MAX_BACKLOG_BYTES // (1024 * 1024)} MiB "
                    "of replies and events were waiting to be read."
                )
                asyncio.get_running_loop().call_soon(self._on_overflow, reason)
                return False
            self._items[sequence] = (payload, size, None)
            self.backlog_bytes += size
        self._ready.set()
        return True

    def close(self) -> None:
        """Drop everything undelivered and stop sending."""
        if self.closed:
            return
        self.closed = True
        self._items.clear()
        self._live.clear()
        self.backlog_bytes = 0
        self._ready.set()
        if self._task is not asyncio.current_task():
            self._task.cancel()

    async def _run(self) -> None:
        try:
            while not self.closed:
                if not self._items:
                    self._ready.clear()
                    await self._ready.wait()
                    continue
                sequence, (payload, size, key) = self._items.popitem(last=False)
                self.backlog_bytes -= size
                if key is not None:
                    # The oldest payload overall is the oldest of its key.
                    waiting = self._live.get(key)
                    if waiting and waiting[0] == sequence:
                        waiting.popleft()
                    if not waiting:
                        self._live.pop(key, None)
                await self._send(payload)
        except asyncio.CancelledError:
            raise
        except Exception:
            # The connection is gone; its own handler notices and cleans up.
            self.close()


outboxes: dict[object, Outbox] = {}


def encode(message: dict) -> str:
    return json.dumps(message, separators=(",", ":"), ensure_ascii=False)


def live_slot(message: dict) -> Optional[tuple[Hashable, int]]:
    """(key, depth) for a message only the newest of which matter; None to keep all."""
    kind = message.get("type")
    if kind == "telemetry":
        # Per robot: a slow reader still hears from every robot.
        robot = message.get("id")
        if not isinstance(robot, str):
            robot = message.get("robot", 0)
        return (("telemetry", robot if isinstance(robot, (str, int)) else None), TELEMETRY_DEPTH)
    if kind in ("scene", "bridge_status"):
        return ((kind,), 1)
    return None


def frame_camera(frame: bytes) -> Optional[bytes]:
    """The camera id in a /video frame header (see docs/protocol.md)."""
    if len(frame) <= VIDEO_HEADER_BYTES:
        return None
    end = VIDEO_HEADER_BYTES + 1 + frame[VIDEO_HEADER_BYTES]
    return bytes(frame[VIDEO_HEADER_BYTES + 1 : end]) if len(frame) >= end else None


def send_to(peer: object, message: dict) -> bool:
    """Queue a message for one connection. False when it is gone."""
    outbox = outboxes.get(peer)
    return outbox is not None and outbox.put(encode(message), live_slot(message))


def websocket_sender(websocket: WebSocket) -> Callable[[Payload], Awaitable[None]]:
    async def send(payload: Payload) -> None:
        if isinstance(payload, bytes):
            await websocket.send_bytes(payload)
        else:
            await websocket.send_text(payload)

    return send


def close_websocket_soon(websocket: WebSocket, reason: str) -> None:
    """Close with a reason, without waiting: the peer may not be reading."""

    async def close() -> None:
        try:
            await websocket.close(code=1008, reason=reason)
        except Exception:
            pass

    task = asyncio.get_running_loop().create_task(close())
    _background_tasks.add(task)
    task.add_done_callback(_background_tasks.discard)


def udp_client_timeout() -> float:
    try:
        value = float(os.environ.get("BRIDGE_UDP_CLIENT_TIMEOUT", UDP_CLIENT_TIMEOUT_S))
    except ValueError:
        return UDP_CLIENT_TIMEOUT_S
    return value if value > 0 else UDP_CLIENT_TIMEOUT_S


def udp_client_alive(addr: tuple[str, int], now: Optional[float] = None) -> bool:
    seen = udp_last_seen.get(addr)
    return seen is not None and (now or time.monotonic()) - seen <= udp_client_timeout()


def expire_udp_clients(now: Optional[float] = None) -> set[str]:
    """Forget UDP addresses that have gone quiet; return the rooms they were in."""
    now = now or time.monotonic()
    rooms: set[str] = set()
    for addr in list(udp_clients):
        if not udp_client_alive(addr, now):
            udp_last_seen.pop(addr, None)
            room = udp_clients.pop(addr, None)
            if room is not None:
                rooms.add(room)
    return rooms


def normalize_room(value: object | None) -> str:
    if not isinstance(value, str):
        return DEFAULT_ROOM
    room = value.strip()
    if not room or len(room) > MAX_ROOM_LENGTH:
        return DEFAULT_ROOM
    if any(ch not in ROOM_CHARS for ch in room):
        return DEFAULT_ROOM
    return room


def message_room(message: dict, fallback: str = DEFAULT_ROOM) -> str:
    return normalize_room(message.get("room") or fallback)


def websocket_room(websocket: WebSocket, fallback: str = DEFAULT_ROOM) -> str:
    return normalize_room(websocket.query_params.get("room") or fallback)


def scene_message(room: str = DEFAULT_ROOM) -> dict:
    current = current_simulator(room)
    scene = scene_by_simulator.get(current) if current is not None else None
    if scene is None:
        scene = {"robots": [], "cameras": [], "devices": []}
    message = {
        "type": "scene",
        "room": room,
        "robots": scene["robots"],
        "cameras": scene["cameras"],
        "devices": scene.get("devices", []),
    }
    # What the browser says it supports (protocol version, request methods).
    # Absent from browsers that predate requests, which is how the SDK tells
    # "too old to answer" from "slow to answer".
    if isinstance(scene.get("app"), dict):
        message["app"] = scene["app"]
    return message


def _owner_tag(owner: object) -> str:
    tag = _owner_tags.get(owner)
    if tag is None:
        tag = f"c{next(_owner_counter)}"
        _owner_tags[owner] = tag
    return tag


def _expire_pending() -> None:
    cutoff = time.monotonic() - PENDING_TTL_S
    for key in [key for key, entry in pending_requests.items() if entry.created < cutoff]:
        pending_requests.pop(key, None)


def error_reply(request_id: object, code: str, message: str, hint: str | None = None) -> dict:
    error: dict[str, Any] = {"code": code, "message": message}
    if hint:
        error["hint"] = hint
    return {"type": "reply", "id": request_id, "ok": False, "error": error}


def valid_request_id(value: object) -> bool:
    return isinstance(value, str) and 0 < len(value) <= REQUEST_ID_MAX


def route_controller_request(message: dict, room: str, owner: object) -> None:
    """Forward a request (or an acknowledged command) and remember who asked."""
    original_id = message.get("id")
    if message.get("type") == "request":
        if not valid_request_id(original_id):
            send_to(owner, error_reply(original_id, "bad_request", "A request needs a string id of 1-64 characters."))
            return
        method = message.get("method")
        if not isinstance(method, str) or not METHOD_PATTERN.match(method):
            send_to(owner, error_reply(original_id, "bad_request", f"Not a method name: {method!r}."))
            return
        params = message.get("params", {})
        if params is not None and not isinstance(params, dict):
            send_to(owner, error_reply(original_id, "bad_request", "A request's params must be an object."))
            return
    targets = simulator_targets(room)
    if not targets:
        send_to(
            owner,
            error_reply(
                original_id,
                "no_simulator",
                "No Sim2Bot tab is connected to this bridge"
                + ("" if room == DEFAULT_ROOM else f" in room {room!r}")
                + ".",
                "Open Sim2Bot, sign in, and press Connect in the Python panel.",
            ),
        )
        return
    _expire_pending()
    if sum(1 for entry in pending_requests.values() if entry.owner is owner) >= MAX_PENDING_PER_OWNER:
        send_to(
            owner,
            error_reply(
                original_id,
                "too_many_requests",
                f"More than {MAX_PENDING_PER_OWNER} requests are waiting for an answer.",
                "Wait for replies before sending more.",
            ),
        )
        return
    relay_id = f"{_owner_tag(owner)}:{original_id}"
    pending_requests[relay_id] = PendingRequest(
        owner=owner, original_id=original_id, room=room, simulators=set(targets)
    )
    broadcast(targets, {**message, "id": relay_id})


def route_simulator_reply(message: dict, simulator: object) -> None:
    """Send a reply (or one part of a large one) to the controller that asked.

    Only a simulator the request was sent to may answer it.
    """
    relay_id = message.get("id")
    if not isinstance(relay_id, str):
        return
    entry = pending_requests.get(relay_id)
    if entry is None or simulator not in entry.simulators:
        return
    if message.get("type") == "reply":
        pending_requests.pop(relay_id, None)
    if not send_to(entry.owner, {**message, "id": entry.original_id}):
        pending_requests.pop(relay_id, None)


def forget_owner(owner: object) -> None:
    for key in [key for key, entry in pending_requests.items() if entry.owner is owner]:
        pending_requests.pop(key, None)
    _owner_tags.pop(owner, None)


def fail_requests_of_simulator(simulator: object) -> None:
    """A tab closed: anything only it could have answered fails now, not later."""
    for key, entry in list(pending_requests.items()):
        if simulator not in entry.simulators:
            continue
        entry.simulators.discard(simulator)
        if entry.simulators:
            continue
        pending_requests.pop(key, None)
        send_to(
            entry.owner,
            error_reply(
                entry.original_id,
                "simulator_disconnected",
                "The Sim2Bot tab disconnected before it answered.",
                "Reconnect the tab; scene edits it had not finished were not applied.",
            ),
        )


def tcp_port() -> int:
    return int(os.environ.get("BRIDGE_TCP_PORT", "8770"))


def udp_port() -> int:
    return int(os.environ.get("BRIDGE_UDP_PORT", "8771"))


def raw_host() -> str:
    return os.environ.get("BRIDGE_RAW_HOST") or os.environ.get("BRIDGE_HOST") or "127.0.0.1"


@app.get("/health")
async def health() -> dict[str, str]:
    return {"status": "ok"}


def bridge_token() -> str | None:
    return (
        os.environ.get("SIM2BOT_BRIDGE_TOKEN")
        or os.environ.get("BRIDGE_AUTH_TOKEN")
        or os.environ.get("SIM2BOT_API_KEY")
    )


def is_loopback_host(host: str | None) -> bool:
    if not host:
        return False
    if host == "localhost":
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def is_loopback_client(websocket: WebSocket) -> bool:
    return is_loopback_host(websocket.client.host if websocket.client else None)


def allowed_origin(websocket: WebSocket) -> bool:
    origin = websocket.headers.get("origin")
    if not origin:
        return True

    allowed = {
        item.strip()
        for item in os.environ.get("BRIDGE_ALLOWED_ORIGINS", "").split(",")
        if item.strip()
    }
    if origin in allowed:
        return True

    parsed = urlparse(origin)
    return is_loopback_host(parsed.hostname)


def websocket_token(websocket: WebSocket) -> str | None:
    for key in ("token", "api_key", "authToken"):
        value = websocket.query_params.get(key)
        if value:
            return value
    auth = websocket.headers.get("authorization", "")
    if auth.lower().startswith("bearer "):
        return auth[7:].strip()
    return websocket.headers.get("x-sim2bot-token")


def token_matches(value: str | None) -> bool:
    expected = bridge_token()
    return bool(expected and value and secrets.compare_digest(value, expected))


async def authorize_websocket(websocket: WebSocket) -> bool:
    if not allowed_origin(websocket):
        await websocket.close(code=1008, reason="Origin is not allowed")
        return False
    if is_loopback_client(websocket):
        return True
    if token_matches(websocket_token(websocket)):
        return True
    await websocket.close(code=1008, reason="Remote bridge access requires a token")
    return False


def sanitize_message(message: dict) -> dict:
    if not any(key in message for key in ("authToken", "apiKey", "api_key", "token")):
        return message
    cleaned = dict(message)
    for key in ("authToken", "apiKey", "api_key", "token"):
        cleaned.pop(key, None)
    return cleaned


def message_token(message: dict) -> str | None:
    for key in ("authToken", "apiKey", "api_key", "token"):
        value = message.get(key)
        if isinstance(value, str) and value:
            return value
    return None


def raw_client_authorized(host: str | None, message: dict) -> bool:
    return is_loopback_host(host) or token_matches(message_token(message))


def broadcast(targets, message: dict) -> None:
    """Queue one message for every connection in `targets`; never waits."""
    if not targets:
        return
    payload = encode(message)
    slot = live_slot(message)
    for peer in list(targets):
        outbox = outboxes.get(peer)
        if outbox is not None:
            outbox.put(payload, slot)


def sockets_in_room(sockets: set[WebSocket], rooms: dict[WebSocket, str], room: str) -> set[WebSocket]:
    return {ws for ws in sockets if rooms.get(ws, DEFAULT_ROOM) == room}


def current_simulator(room: str) -> Optional[WebSocket]:
    """The room's newest connected simulator, or None when it has none."""
    latest = latest_simulator_by_room.get(room)
    if latest in simulators and websocket_rooms.get(latest, DEFAULT_ROOM) == room:
        return latest
    return promote_latest_simulator(room)


def simulator_targets(room: str) -> set[WebSocket]:
    current = current_simulator(room)
    return {current} if current is not None else set()


def controller_targets(room: str) -> set[WebSocket]:
    return sockets_in_room(controllers, websocket_rooms, room)


def register_websocket(websocket: WebSocket, role: str, room: str) -> bool:
    """Record a connection's role and room. True when it became the room's simulator."""
    old_room = websocket_rooms.get(websocket)
    already_here = role == "simulator" and websocket in simulators and old_room == room
    simulators.discard(websocket)
    controllers.discard(websocket)
    websocket_rooms[websocket] = room
    joined = False
    if role == "simulator":
        simulators.add(websocket)
        if not already_here:
            # A tab that has just connected (or moved here) is the newest. A
            # re-announcement is not: a tab edited later does not take the room
            # from one connected later.
            simulator_joined[websocket] = next(_join_counter)
            latest_simulator_by_room[room] = websocket
            joined = True
    else:
        controllers.add(websocket)
        simulator_joined.pop(websocket, None)
        scene_by_simulator.pop(websocket, None)
    if old_room is not None and not already_here and latest_simulator_by_room.get(old_room) is websocket:
        if old_room != room or role != "simulator":
            if promote_latest_simulator(old_room) is not None:
                push_scene(old_room)
    return joined


def promote_latest_simulator(room: str) -> Optional[WebSocket]:
    """Hand the room to its newest remaining simulator; return it."""
    remaining = [ws for ws in simulators if websocket_rooms.get(ws, DEFAULT_ROOM) == room]
    if not remaining:
        latest_simulator_by_room.pop(room, None)
        return None
    newest = max(remaining, key=lambda ws: simulator_joined.get(ws, 0))
    latest_simulator_by_room[room] = newest
    return newest


def push_scene(room: str) -> None:
    """Tell the room's controllers what its current simulator announced."""
    current = current_simulator(room)
    if current is not None and current in scene_by_simulator:
        broadcast(controller_targets(room), scene_message(room))


def without_id(message: dict) -> dict:
    """A command forwarded without a registered id must not carry one.

    The browser answers any command that has an id, and the relay routes the
    answer by that id; an unregistered one could name another controller's
    pending request.
    """
    if "id" not in message:
        return message
    return {key: value for key, value in message.items() if key != "id"}


def forward_to_simulators(message: dict, room: str | None = None) -> None:
    if message.get("type") in COMMAND_TYPES:
        broadcast(simulator_targets(room or message_room(message)), without_id(message))


def forward_telemetry_to_raw(message: dict, room: str) -> None:
    payload = encode(message)
    slot = live_slot(message)
    for writer, client_room in list(tcp_clients.items()):
        if client_room == room:
            outbox = outboxes.get(writer)
            if outbox is not None:
                outbox.put(payload, slot)
    if udp_transport is None or not udp_clients:
        return
    try:
        backed_up = udp_transport.get_write_buffer_size() > UDP_SEND_BUFFER_LIMIT
    except Exception:
        backed_up = False
    if backed_up:
        # Datagrams are already waiting for the socket: drop this one rather
        # than queue it behind them.
        return
    datagram = payload.encode()
    now = time.monotonic()
    for addr, client_room in list(udp_clients.items()):
        if client_room != room or not udp_client_alive(addr, now):
            continue
        try:
            udp_transport.sendto(datagram, addr)
        except Exception:
            udp_clients.pop(addr, None)
            udp_last_seen.pop(addr, None)


def broadcast_status(room: str = DEFAULT_ROOM) -> None:
    now = time.monotonic()
    broadcast(
        sockets_in_room(simulators | controllers, websocket_rooms, room),
        {
            "type": "bridge_status",
            "room": room,
            "simulators": len(sockets_in_room(simulators, websocket_rooms, room)),
            "controllers": (
                len(sockets_in_room(controllers, websocket_rooms, room))
                + sum(1 for client_room in tcp_clients.values() if client_room == room)
                + sum(
                    1
                    for addr, client_room in udp_clients.items()
                    if client_room == room and udp_client_alive(addr, now)
                )
            ),
        },
    )


def forget_websocket(websocket: WebSocket, room: str) -> None:
    """Remove a /ws connection from every table. Safe to call twice."""
    outbox = outboxes.pop(websocket, None)
    if outbox is not None:
        outbox.close()
    room = websocket_rooms.pop(websocket, room)
    was_simulator = websocket in simulators
    simulators.discard(websocket)
    controllers.discard(websocket)
    simulator_joined.pop(websocket, None)
    scene_by_simulator.pop(websocket, None)
    forget_owner(websocket)
    if was_simulator:
        fail_requests_of_simulator(websocket)
    if latest_simulator_by_room.get(room) is websocket:
        # The next newest tab takes over; its controllers hear what it has.
        if promote_latest_simulator(room) is not None:
            push_scene(room)
    broadcast_status(room)


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket) -> None:
    if not await authorize_websocket(websocket):
        return
    await websocket.accept()
    role: str | None = None
    room = websocket_room(websocket)

    def fell_behind(reason: str) -> None:
        forget_websocket(websocket, room)
        close_websocket_soon(websocket, reason)

    outboxes[websocket] = Outbox(websocket_sender(websocket), fell_behind)
    try:
        while True:
            message = await websocket.receive_json()
            if websocket not in outboxes:
                break  # disconnected for falling behind
            if not isinstance(message, dict):
                continue
            message = sanitize_message(message)
            msg_type = message.get("type")

            if msg_type == "hello":
                role = "simulator" if message.get("role") == "simulator" else "controller"
                old_room = room
                room = message_room(message, room)
                joined = register_websocket(websocket, role, room)
                announced = role == "simulator" and bool(message.get("robots"))
                if announced:
                    scene_by_simulator[websocket] = {
                        "robots": message.get("robots") or [],
                        "cameras": message.get("cameras") or [],
                        "devices": message.get("devices") or [],
                        **({"app": message["app"]} if isinstance(message.get("app"), dict) else {}),
                    }
                if old_room != room:
                    broadcast_status(old_room)
                broadcast_status(room)
                if (joined or announced) and current_simulator(room) is websocket:
                    # The browser re-announces after every scene change; pass
                    # it on so a controller's robot list is never stale. An
                    # older tab's announcement describes a scene commands do
                    # not reach, so it is kept until that tab takes over.
                    push_scene(room)
                continue

            if msg_type == "describe":
                send_to(websocket, scene_message(message_room(message, room)))
                continue

            if role is None:
                role = "simulator" if msg_type in ("telemetry", "reply", "reply_part") else "controller"
                room = message_room(message, room)
                register_websocket(websocket, role, room)
                broadcast_status(room)

            if role == "controller" and (
                msg_type == "request"
                or (msg_type in COMMAND_TYPES and valid_request_id(message.get("id")))
            ):
                route_controller_request(message, message_room(message, room), websocket)
            elif role == "controller" and msg_type in COMMAND_TYPES:
                broadcast(simulator_targets(message_room(message, room)), without_id(message))
            elif role == "simulator" and msg_type == "telemetry":
                # Only the room's current tab: two tabs would otherwise give
                # one robot index two different simulations, packet by packet.
                if current_simulator(room) is websocket:
                    broadcast(controller_targets(room), message)
                    forward_telemetry_to_raw(message, room)
            elif role == "simulator" and msg_type in ("reply", "reply_part"):
                route_simulator_reply(message, websocket)
            elif role == "simulator" and msg_type == "ui_event":
                # A press on a script's panel in the tab: every controller in
                # the room hears it; the script that owns the panel acts.
                broadcast(controller_targets(room), message)
    except WebSocketDisconnect:
        pass
    finally:
        forget_websocket(websocket, room)


@app.websocket("/video")
async def video_endpoint(websocket: WebSocket) -> None:
    if not await authorize_websocket(websocket):
        return
    await websocket.accept()
    role: str | None = None
    room = websocket_room(websocket)
    # Only frames are sent here, one per camera at most, so this never fills.
    outboxes[websocket] = Outbox(
        websocket_sender(websocket), lambda reason: close_websocket_soon(websocket, reason)
    )
    try:
        while True:
            message = await websocket.receive()
            if message["type"] == "websocket.disconnect":
                break

            text = message.get("text")
            if text is not None:
                try:
                    data = json.loads(text)
                except ValueError:
                    continue
                if isinstance(data, dict) and data.get("type") == "hello":
                    room = message_room(data, room)
                    role = (
                        "simulator-video"
                        if data.get("role") == "simulator-video"
                        else "controller-video"
                    )
                    (video_simulators if role == "simulator-video" else video_controllers).add(
                        websocket
                    )
                    video_rooms[websocket] = room
                continue

            frame = message.get("bytes")
            if frame is None:
                continue
            if role is None:
                role = "simulator-video"
                video_simulators.add(websocket)
                video_rooms[websocket] = room
            if role == "simulator-video":
                # A newer frame from a camera replaces the one a slow reader has
                # not taken yet. (JPEG and raw frames stand alone; a codec with
                # inter-frames would need to drop up to the next keyframe.)
                slot = (("frame", frame_camera(frame)), 1)
                for ws in list(video_controllers):
                    if video_rooms.get(ws, DEFAULT_ROOM) != room:
                        continue
                    outbox = outboxes.get(ws)
                    if outbox is not None:
                        outbox.put(frame, slot)
    except WebSocketDisconnect:
        pass
    finally:
        outbox = outboxes.pop(websocket, None)
        if outbox is not None:
            outbox.close()
        video_rooms.pop(websocket, None)
        video_simulators.discard(websocket)
        video_controllers.discard(websocket)


def tcp_sender(writer: asyncio.StreamWriter) -> Callable[[Payload], Awaitable[None]]:
    async def send(payload: Payload) -> None:
        writer.write((payload if isinstance(payload, bytes) else payload.encode()) + b"\n")
        await writer.drain()

    return send


def forget_tcp_client(writer: asyncio.StreamWriter) -> None:
    """Remove a TCP connection from every table. Safe to call twice."""
    outbox = outboxes.pop(writer, None)
    if outbox is not None:
        outbox.close()
    forget_owner(writer)
    room = tcp_clients.pop(writer, None)
    if room is not None:
        broadcast_status(room)


def tcp_fell_behind(writer: asyncio.StreamWriter, reason: str) -> None:
    forget_tcp_client(writer)
    try:
        writer.write((encode({"type": "error", "error": "too_slow", "message": reason}) + "\n").encode())
        writer.close()
        # A client that never reads would hold the socket open: reset it.
        asyncio.get_running_loop().call_later(TCP_CLOSE_GRACE_S, writer.transport.abort)
    except Exception:
        pass


async def handle_tcp_client(
    reader: asyncio.StreamReader, writer: asyncio.StreamWriter
) -> None:
    peer = writer.get_extra_info("peername")
    peer_host = peer[0] if isinstance(peer, tuple) and peer else None

    def register(room: str) -> None:
        # Only an authorized connection is a controller: it receives the
        # room's telemetry and counts in bridge_status.
        outboxes[writer] = Outbox(tcp_sender(writer), lambda reason: tcp_fell_behind(writer, reason))
        tcp_clients[writer] = room
        broadcast_status(room)

    # Same-device clients are authorized on connect. Any other must carry the
    # bridge token in its first message, and gets nothing until it has.
    authorized = is_loopback_host(peer_host)
    if authorized:
        register(DEFAULT_ROOM)
    try:
        while True:
            line = await reader.readline()
            if not line or (authorized and writer not in tcp_clients):
                break
            try:
                message = json.loads(line.decode())
            except (ValueError, UnicodeDecodeError):
                continue
            if not isinstance(message, dict):
                continue
            if not authorized:
                if not token_matches(message_token(message)):
                    writer.write(b'{"type":"error","error":"unauthorized"}\n')
                    await writer.drain()
                    break
                authorized = True
                register(message_room(message, DEFAULT_ROOM))
            old_room = tcp_clients.get(writer, DEFAULT_ROOM)
            room = message_room(message, old_room)
            if room != old_room:
                tcp_clients[writer] = room
                broadcast_status(old_room)
                broadcast_status(room)
            message = sanitize_message(message)
            if message.get("type") == "describe":
                send_to(writer, scene_message(room))
            elif message.get("type") == "request" or (
                message.get("type") in COMMAND_TYPES and valid_request_id(message.get("id"))
            ):
                route_controller_request(message, room, writer)
            else:
                forward_to_simulators(message, room)
    except (ConnectionError, asyncio.IncompleteReadError):
        pass
    finally:
        forget_tcp_client(writer)
        try:
            writer.close()
        except Exception:
            pass


class CommandUDPProtocol(asyncio.DatagramProtocol):
    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        try:
            message = json.loads(data.decode())
        except (ValueError, UnicodeDecodeError):
            return
        if not isinstance(message, dict):
            return
        if not raw_client_authorized(addr[0], message):
            return
        # Any datagram, a `keepalive` included, keeps the address registered.
        old_room = udp_clients.get(addr) if udp_client_alive(addr) else None
        room = message_room(message, old_room or DEFAULT_ROOM)
        message = sanitize_message(message)
        udp_clients[addr] = room
        udp_last_seen[addr] = time.monotonic()
        if old_room != room:
            if old_room is not None:
                broadcast_status(old_room)
            broadcast_status(room)
        if message.get("type") == "describe":
            if udp_transport is not None:
                udp_transport.sendto(encode(scene_message(room)).encode(), addr)
            return
        forward_to_simulators(message, room)


async def sweep_udp_clients() -> None:
    """Forget silent UDP clients so the controller count comes back down."""
    while True:
        await asyncio.sleep(min(5.0, udp_client_timeout() / 4))
        for room in expire_udp_clients():
            broadcast_status(room)


@app.on_event("startup")
async def start_raw_endpoints() -> None:
    global udp_transport
    loop = asyncio.get_running_loop()

    tcp_server = await asyncio.start_server(handle_tcp_client, raw_host(), tcp_port())
    app.state.tcp_server = tcp_server

    udp_transport, _ = await loop.create_datagram_endpoint(
        CommandUDPProtocol, local_addr=(raw_host(), udp_port())
    )
    app.state.udp_sweeper = loop.create_task(sweep_udp_clients())


@app.on_event("shutdown")
async def stop_raw_endpoints() -> None:
    sweeper = getattr(app.state, "udp_sweeper", None)
    if sweeper is not None:
        sweeper.cancel()
    server = getattr(app.state, "tcp_server", None)
    if server is not None:
        server.close()
    if udp_transport is not None:
        udp_transport.close()
