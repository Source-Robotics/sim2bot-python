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
from dataclasses import dataclass, field
from typing import Any, Awaitable, Callable
from urllib.parse import urlparse

from fastapi import FastAPI, WebSocket, WebSocketDisconnect

app = FastAPI(title="Sim2Bot Simulated Robot Bridge")

simulators: set[WebSocket] = set()
controllers: set[WebSocket] = set()
websocket_rooms: dict[WebSocket, str] = {}
latest_simulator_by_room: dict[str, WebSocket] = {}

tcp_clients: dict[asyncio.StreamWriter, str] = {}
udp_clients: dict[tuple[str, int], str] = {}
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

scene_by_room: dict[str, dict[str, Any]] = {}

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
    send: Callable[[dict], Awaitable[None]]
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
    scene = scene_by_room.get(room, {"robots": [], "cameras": [], "devices": []})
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


async def route_controller_request(
    message: dict,
    room: str,
    owner: object,
    send: Callable[[dict], Awaitable[None]],
) -> None:
    """Forward a request (or an acknowledged command) and remember who asked."""
    original_id = message.get("id")
    if message.get("type") == "request":
        if not valid_request_id(original_id):
            await send(error_reply(original_id, "bad_request", "A request needs a string id of 1-64 characters."))
            return
        method = message.get("method")
        if not isinstance(method, str) or not METHOD_PATTERN.match(method):
            await send(error_reply(original_id, "bad_request", f"Not a method name: {method!r}."))
            return
        params = message.get("params", {})
        if params is not None and not isinstance(params, dict):
            await send(error_reply(original_id, "bad_request", "A request's params must be an object."))
            return
    targets = simulator_targets(room)
    if not targets:
        await send(
            error_reply(
                original_id,
                "no_simulator",
                "No Sim2Bot tab is connected to this bridge"
                + ("" if room == DEFAULT_ROOM else f" in room {room!r}")
                + ".",
                "Open Sim2Bot, sign in, and press Connect in the Python panel.",
            )
        )
        return
    _expire_pending()
    if sum(1 for entry in pending_requests.values() if entry.owner is owner) >= MAX_PENDING_PER_OWNER:
        await send(
            error_reply(
                original_id,
                "too_many_requests",
                f"More than {MAX_PENDING_PER_OWNER} requests are waiting for an answer.",
                "Wait for replies before sending more.",
            )
        )
        return
    relay_id = f"{_owner_tag(owner)}:{original_id}"
    pending_requests[relay_id] = PendingRequest(
        owner=owner, send=send, original_id=original_id, room=room, simulators=set(targets)
    )
    await broadcast(targets, {**message, "id": relay_id})


async def route_simulator_reply(message: dict, simulator: object) -> None:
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
    try:
        await entry.send({**message, "id": entry.original_id})
    except Exception:
        pending_requests.pop(relay_id, None)


def forget_owner(owner: object) -> None:
    for key in [key for key, entry in pending_requests.items() if entry.owner is owner]:
        pending_requests.pop(key, None)
    _owner_tags.pop(owner, None)


async def fail_requests_of_simulator(simulator: object) -> None:
    """A tab closed: anything only it could have answered fails now, not later."""
    for key, entry in list(pending_requests.items()):
        if simulator not in entry.simulators:
            continue
        entry.simulators.discard(simulator)
        if entry.simulators:
            continue
        pending_requests.pop(key, None)
        try:
            await entry.send(
                error_reply(
                    entry.original_id,
                    "simulator_disconnected",
                    "The Sim2Bot tab disconnected before it answered.",
                    "Reconnect the tab; scene edits it had not finished were not applied.",
                )
            )
        except Exception:
            pass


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


async def broadcast(targets, message: dict) -> None:
    dead: list[WebSocket] = []
    for ws in list(targets):
        try:
            await ws.send_json(message)
        except Exception:
            dead.append(ws)
    for ws in dead:
        targets.discard(ws)


def sockets_in_room(sockets: set[WebSocket], rooms: dict[WebSocket, str], room: str) -> set[WebSocket]:
    return {ws for ws in sockets if rooms.get(ws, DEFAULT_ROOM) == room}


def simulator_targets(room: str) -> set[WebSocket]:
    latest = latest_simulator_by_room.get(room)
    if latest in simulators and websocket_rooms.get(latest, DEFAULT_ROOM) == room:
        return {latest}
    return sockets_in_room(simulators, websocket_rooms, room)


def controller_targets(room: str) -> set[WebSocket]:
    return sockets_in_room(controllers, websocket_rooms, room)


def register_websocket(websocket: WebSocket, role: str, room: str) -> None:
    old_room = websocket_rooms.get(websocket)
    simulators.discard(websocket)
    controllers.discard(websocket)
    websocket_rooms[websocket] = room
    if role == "simulator":
        simulators.add(websocket)
        latest_simulator_by_room[room] = websocket
    else:
        controllers.add(websocket)
    if old_room and old_room != room and latest_simulator_by_room.get(old_room) is websocket:
        promote_latest_simulator(old_room)


def promote_latest_simulator(room: str) -> None:
    for ws in list(simulators):
        if websocket_rooms.get(ws, DEFAULT_ROOM) == room:
            latest_simulator_by_room[room] = ws
            return
    latest_simulator_by_room.pop(room, None)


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
        asyncio.create_task(
            broadcast(simulator_targets(room or message_room(message)), without_id(message))
        )


def forward_telemetry_to_raw(message: dict, room: str) -> None:
    line = (json.dumps(message) + "\n").encode()
    for writer, client_room in list(tcp_clients.items()):
        if client_room != room:
            continue
        try:
            writer.write(line)
        except Exception:
            tcp_clients.pop(writer, None)
    if udp_transport is not None:
        datagram = json.dumps(message).encode()
        for addr, client_room in list(udp_clients.items()):
            if client_room != room:
                continue
            try:
                udp_transport.sendto(datagram, addr)
            except Exception:
                udp_clients.pop(addr, None)


async def broadcast_status(room: str = DEFAULT_ROOM) -> None:
    await broadcast(
        sockets_in_room(simulators | controllers, websocket_rooms, room),
        {
            "type": "bridge_status",
            "room": room,
            "simulators": len(sockets_in_room(simulators, websocket_rooms, room)),
            "controllers": (
                len(sockets_in_room(controllers, websocket_rooms, room))
                + sum(1 for client_room in tcp_clients.values() if client_room == room)
                + sum(1 for client_room in udp_clients.values() if client_room == room)
            ),
        },
    )


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket) -> None:
    if not await authorize_websocket(websocket):
        return
    await websocket.accept()
    role: str | None = None
    room = websocket_room(websocket)

    try:
        while True:
            message = await websocket.receive_json()
            if not isinstance(message, dict):
                continue
            message = sanitize_message(message)
            msg_type = message.get("type")

            if msg_type == "hello":
                role = "simulator" if message.get("role") == "simulator" else "controller"
                old_room = room
                room = message_room(message, room)
                register_websocket(websocket, role, room)
                if role == "simulator" and message.get("robots"):
                    scene_by_room[room] = {
                        "robots": message.get("robots") or [],
                        "cameras": message.get("cameras") or [],
                        "devices": message.get("devices") or [],
                        **({"app": message["app"]} if isinstance(message.get("app"), dict) else {}),
                    }
                if old_room != room:
                    await broadcast_status(old_room)
                await broadcast_status(room)
                if role == "simulator" and message.get("robots"):
                    # The browser re-announces after every scene change; pass
                    # it on so a controller's robot list is never stale.
                    await broadcast(controller_targets(room), scene_message(room))
                continue

            if msg_type == "describe":
                await websocket.send_json(scene_message(message_room(message, room)))
                continue

            if role is None:
                role = "simulator" if msg_type in ("telemetry", "reply", "reply_part") else "controller"
                room = message_room(message, room)
                register_websocket(websocket, role, room)
                await broadcast_status(room)

            if role == "controller" and (
                msg_type == "request"
                or (msg_type in COMMAND_TYPES and valid_request_id(message.get("id")))
            ):
                await route_controller_request(
                    message, message_room(message, room), websocket, websocket.send_json
                )
            elif role == "controller" and msg_type in COMMAND_TYPES:
                await broadcast(simulator_targets(message_room(message, room)), without_id(message))
            elif role == "simulator" and msg_type == "telemetry":
                await broadcast(controller_targets(room), message)
                forward_telemetry_to_raw(message, room)
            elif role == "simulator" and msg_type in ("reply", "reply_part"):
                await route_simulator_reply(message, websocket)
            elif role == "simulator" and msg_type == "ui_event":
                # A press on a script's panel in the tab: every controller in
                # the room hears it; the script that owns the panel acts.
                await broadcast(controller_targets(room), message)
    except WebSocketDisconnect:
        pass
    finally:
        room = websocket_rooms.pop(websocket, room)
        was_simulator = websocket in simulators
        simulators.discard(websocket)
        controllers.discard(websocket)
        forget_owner(websocket)
        if was_simulator:
            await fail_requests_of_simulator(websocket)
        if latest_simulator_by_room.get(room) is websocket:
            promote_latest_simulator(room)
        if not sockets_in_room(simulators, websocket_rooms, room):
            scene_by_room.pop(room, None)
        await broadcast_status(room)


@app.websocket("/video")
async def video_endpoint(websocket: WebSocket) -> None:
    if not await authorize_websocket(websocket):
        return
    await websocket.accept()
    role: str | None = None
    room = websocket_room(websocket)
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
                dead: list[WebSocket] = []
                for ws in list(video_controllers):
                    if video_rooms.get(ws, DEFAULT_ROOM) != room:
                        continue
                    try:
                        await ws.send_bytes(frame)
                    except Exception:
                        dead.append(ws)
                for ws in dead:
                    video_controllers.discard(ws)
    except WebSocketDisconnect:
        pass
    finally:
        video_rooms.pop(websocket, None)
        video_simulators.discard(websocket)
        video_controllers.discard(websocket)


def tcp_sender(writer: asyncio.StreamWriter) -> Callable[[dict], Awaitable[None]]:
    async def send(message: dict) -> None:
        writer.write((json.dumps(message) + "\n").encode())
        await writer.drain()

    return send


async def handle_tcp_client(
    reader: asyncio.StreamReader, writer: asyncio.StreamWriter
) -> None:
    peer = writer.get_extra_info("peername")
    peer_host = peer[0] if isinstance(peer, tuple) and peer else None
    authorized = is_loopback_host(peer_host)
    tcp_clients[writer] = DEFAULT_ROOM
    await broadcast_status(DEFAULT_ROOM)
    try:
        while True:
            line = await reader.readline()
            if not line:
                break
            try:
                message = json.loads(line.decode())
            except (ValueError, UnicodeDecodeError):
                continue
            if isinstance(message, dict):
                old_room = tcp_clients.get(writer, DEFAULT_ROOM)
                room = message_room(message, old_room)
                if room != old_room:
                    tcp_clients[writer] = room
                    await broadcast_status(old_room)
                    await broadcast_status(room)
                if not authorized:
                    authorized = token_matches(message_token(message))
                    if not authorized:
                        writer.write(b'{"type":"error","error":"unauthorized"}\n')
                        await writer.drain()
                        break
                message = sanitize_message(message)
                if message.get("type") == "describe":
                    writer.write((json.dumps(scene_message(room)) + "\n").encode())
                elif message.get("type") == "request" or (
                    message.get("type") in COMMAND_TYPES and valid_request_id(message.get("id"))
                ):
                    await route_controller_request(message, room, writer, tcp_sender(writer))
                else:
                    forward_to_simulators(message, room)
    except (ConnectionError, asyncio.IncompleteReadError):
        pass
    finally:
        forget_owner(writer)
        room = tcp_clients.pop(writer, DEFAULT_ROOM)
        try:
            writer.close()
        except Exception:
            pass
        await broadcast_status(room)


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
        room = message_room(message, udp_clients.get(addr, DEFAULT_ROOM))
        message = sanitize_message(message)
        udp_clients[addr] = room
        if message.get("type") == "describe":
            if udp_transport is not None:
                udp_transport.sendto(json.dumps(scene_message(room)).encode(), addr)
            return
        forward_to_simulators(message, room)


@app.on_event("startup")
async def start_raw_endpoints() -> None:
    global udp_transport
    loop = asyncio.get_running_loop()

    tcp_server = await asyncio.start_server(handle_tcp_client, raw_host(), tcp_port())
    app.state.tcp_server = tcp_server

    udp_transport, _ = await loop.create_datagram_endpoint(
        CommandUDPProtocol, local_addr=(raw_host(), udp_port())
    )


@app.on_event("shutdown")
async def stop_raw_endpoints() -> None:
    server = getattr(app.state, "tcp_server", None)
    if server is not None:
        server.close()
    if udp_transport is not None:
        udp_transport.close()
