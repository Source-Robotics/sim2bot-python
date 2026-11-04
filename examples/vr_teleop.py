"""Teleoperate a Sim2Bot arm from a VR controller, live.

The arm's tool follows your right hand while you hold the grip button,
relative to where you started holding it (a clutch: let go, move your hand
back, grab again). The trigger closes the gripper. Each frame is sent with
`move_to_pose` and no wait, over UDP, so the newest pose always wins.

    python examples/vr_teleop.py --source simulated   # no headset: a hand drawing loops
    python examples/vr_teleop.py --source webxr       # a Quest, or any headset browser with WebXR
    python examples/vr_teleop.py --source steamvr     # SteamVR on Windows or Linux (pip install openvr)

Stand behind the robot, facing the way it faces: forward is the robot's +X.

WebXR only runs on a secure page. With a Quest on a USB cable the simplest way
is to forward the two ports, then open http://localhost:8792 in the Quest
browser and press Start:

    adb reverse tcp:8792 tcp:8792 && adb reverse tcp:8793 tcp:8793

(`--host 0.0.0.0` serves on your network instead; anyone on it could then send
poses, and the headset still needs HTTPS for WebXR.)

This is a skeleton to build on. The simulated source has been run against
Sim2Bot; the WebXR and SteamVR sources follow those APIs but have not yet been
tried with a headset.
"""

from __future__ import annotations

import argparse
import http.server
import json
import math
import threading
import time
from dataclasses import dataclass
from typing import Optional

from sim2bot import Sim

# -- poses -------------------------------------------------------------------------

Quat = tuple[float, float, float, float]  # x, y, z, w


def qmul(a: Quat, b: Quat) -> Quat:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def qconj(q: Quat) -> Quat:
    return (-q[0], -q[1], -q[2], q[3])


def quat_from_matrix(m) -> Quat:
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        return (0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        return ((m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
    return ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s, (m[1][0] - m[0][1]) / s)


# WebXR and SteamVR are Y-up with -Z ahead of the player; Sim2Bot is Z-up with
# +X ahead of the robot. Standing behind the robot: ahead -> +X, left -> +Y, up -> +Z.
VR_TO_ROBOT = ((0.0, 0.0, -1.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
VR_TO_ROBOT_Q = quat_from_matrix(VR_TO_ROBOT)


def to_robot(position, orientation: Quat) -> tuple[list[float], Quat]:
    p = [sum(VR_TO_ROBOT[i][j] * position[j] for j in range(3)) for i in range(3)]
    return p, qmul(qmul(VR_TO_ROBOT_Q, orientation), qconj(VR_TO_ROBOT_Q))


@dataclass
class HandSample:
    """One reading of the hand, already in the robot's world frame."""

    position: list[float]
    orientation: Quat
    grip: bool  # the clutch: the arm follows only while it is held
    trigger: float  # 0 released .. 1 pulled: closes the gripper
    at: float  # time.monotonic() of the reading


# -- hand sources ------------------------------------------------------------------


class SimulatedHand:
    """No headset: a hand that grabs after a second, draws loops, and squeezes now and then."""

    def __init__(self) -> None:
        self.start = time.monotonic()

    def latest(self) -> Optional[HandSample]:
        t = time.monotonic() - self.start
        w = 2 * math.pi / 3.0
        position = [0.06 * math.sin(2 * w * t), 0.10 * math.sin(w * t), 0.03 * math.sin(3 * w * t)]
        return HandSample(position, (0.0, 0.0, 0.0, 1.0), grip=t > 1.0, trigger=1.0 if 4 < t % 8 < 6 else 0.0,
                          at=time.monotonic())


PAGE = """<!doctype html><meta name="viewport" content="width=device-width"><title>Sim2Bot VR teleop</title>
<body style="font:18px system-ui;background:#111;color:#eee;padding:24px">
<h1>Sim2Bot VR teleop</h1><p id="s">Connecting to the script...</p>
<p>Right hand: hold <b>grip</b> to move the arm, pull the <b>trigger</b> to close the gripper.</p>
<button id="go" disabled style="font-size:24px;padding:12px 24px">Start</button>
<script>
const s = document.getElementById("s"), go = document.getElementById("go");
const ws = new WebSocket(`ws://${location.hostname}:WS_PORT`);
ws.onopen = () => {
  s.textContent = navigator.xr ? "Connected. Press Start, then put the headset on."
                               : "Connected, but this page has no WebXR: open it over localhost (adb reverse) or HTTPS.";
  go.disabled = !navigator.xr;
};
ws.onclose = () => { s.textContent = "Lost the script. Restart it and reload this page."; };
go.onclick = async () => {
  const ar = await navigator.xr.isSessionSupported("immersive-ar");
  const session = await navigator.xr.requestSession(ar ? "immersive-ar" : "immersive-vr", { optionalFeatures: ["local-floor"] });
  const gl = document.createElement("canvas").getContext("webgl", { xrCompatible: true });
  session.updateRenderState({ baseLayer: new XRWebGLLayer(session, gl) });
  let space;
  try { space = await session.requestReferenceSpace("local-floor"); } catch { space = await session.requestReferenceSpace("local"); }
  const onFrame = (time, frame) => {
    session.requestAnimationFrame(onFrame);
    gl.bindFramebuffer(gl.FRAMEBUFFER, session.renderState.baseLayer.framebuffer);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT);
    for (const source of session.inputSources) {
      if (source.handedness !== "right" || !source.gripSpace || ws.readyState !== 1) continue;
      const pose = frame.getPose(source.gripSpace, space);
      if (!pose) continue;
      const p = pose.transform.position, q = pose.transform.orientation, pad = source.gamepad;
      ws.send(JSON.stringify({ p: [p.x, p.y, p.z], q: [q.x, q.y, q.z, q.w],
        trigger: pad?.buttons[0]?.value ?? 0, grip: !!pad?.buttons[1]?.pressed }));
    }
  };
  session.requestAnimationFrame(onFrame);
  session.addEventListener("end", () => { s.textContent = "Session ended. Press Start to go again."; });
};
</script>"""


class WebXRHand:
    """A headset browser sends its right controller each frame to this script over a WebSocket."""

    def __init__(self, host: str, page_port: int, ws_port: int) -> None:
        from websockets.sync.server import serve

        self.sample: Optional[HandSample] = None
        page = PAGE.replace("WS_PORT", str(ws_port)).encode()

        class Page(http.server.BaseHTTPRequestHandler):
            def do_GET(self) -> None:  # noqa: N802 - the stdlib's name
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(page)

            def log_message(self, *args) -> None:
                pass

        def receive(connection) -> None:
            for message in connection:
                data = json.loads(message)
                position, orientation = to_robot(data["p"], tuple(data["q"]))
                self.sample = HandSample(position, orientation, bool(data["grip"]), float(data["trigger"]),
                                         time.monotonic())

        self.http = http.server.ThreadingHTTPServer((host, page_port), Page)
        self.ws = serve(receive, host, ws_port)
        threading.Thread(target=self.http.serve_forever, daemon=True).start()
        threading.Thread(target=self.ws.serve_forever, daemon=True).start()
        print(f"Open http://{'localhost' if host == '127.0.0.1' else host}:{page_port} in the headset browser.")

    def latest(self) -> Optional[HandSample]:
        return self.sample


class SteamVRHand:
    """SteamVR's right controller (Windows or Linux, SteamVR running; pip install openvr)."""

    def __init__(self) -> None:
        import openvr

        self.openvr = openvr
        self.system = openvr.init(openvr.VRApplication_Background)

    def latest(self) -> Optional[HandSample]:
        vr = self.openvr
        index = self.system.getTrackedDeviceIndexForControllerRole(vr.TrackedControllerRole_RightHand)
        if index == vr.k_unTrackedDeviceIndexInvalid:
            return None
        poses = self.system.getDeviceToAbsoluteTrackingPose(vr.TrackingUniverseStanding, 0, vr.k_unMaxTrackedDeviceCount)
        pose = poses[index]
        if not pose.bPoseIsValid:
            return None
        m = pose.mDeviceToAbsoluteTracking
        rotation = [[m[i][j] for j in range(3)] for i in range(3)]
        ok, state = self.system.getControllerState(index)
        grip = bool(ok and state.ulButtonPressed & (1 << vr.k_EButton_Grip))
        trigger = float(state.rAxis[1].x) if ok else 0.0
        position, orientation = to_robot([m[0][3], m[1][3], m[2][3]], quat_from_matrix(rotation))
        return HandSample(position, orientation, grip, trigger, time.monotonic())


# -- the loop ----------------------------------------------------------------------

# Where the tool may go (a box in front of a Franka at the origin), and how fast.
WORKSPACE = ((0.25, 0.75), (-0.40, 0.40), (0.10, 0.80))
MAX_SPEED = 0.8  # m/s: a tracking glitch becomes a short move, not a leap
STALE = 0.2  # s without a fresh reading: stop following


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--source", choices=("simulated", "webxr", "steamvr"), default="simulated")
    parser.add_argument("--rate", type=float, default=90.0, help="poses sent per second")
    parser.add_argument("--scale", type=float, default=1.0, help="arm metres per hand metre")
    parser.add_argument("--host", default="127.0.0.1", help="where the WebXR page listens")
    args = parser.parse_args()

    source = (
        SimulatedHand() if args.source == "simulated"
        else WebXRHand(args.host, 8792, 8793) if args.source == "webxr"
        else SteamVRHand()
    )

    with Sim(auto_bridge=True, wait_for_sim=True) as sim, Sim(transport="udp") as fast:
        if sim.paused:
            sim.resume()
        arm = sim.robot()
        panel = sim.panel("VR teleop")
        status = panel.text(f"Source: {args.source}. Hold grip to move; the trigger closes the gripper.")
        rate_text = panel.text("-", label="Sending")
        follow_rotation = panel.toggle("Follow hand rotation", value=True)

        @panel.button("Home")
        def home() -> None:
            arm.go_home(wait=True)

        anchor = None  # (hand position, hand orientation, tool position, tool orientation) at grab
        last_target: Optional[list[float]] = None
        last_grip_command = -1.0
        period = 1.0 / args.rate
        sent, window_start = 0, time.monotonic()
        next_tick = time.monotonic()
        print("Teleop running; Ctrl+C to stop.", flush=True)
        try:
            while not panel.closed:
                next_tick += period
                time.sleep(max(0.0, next_tick - time.monotonic()))
                sample = source.latest()
                fresh = sample is not None and time.monotonic() - sample.at < STALE
                if panel.busy or not fresh or not sample.grip:
                    anchor = None  # let go (or lost tracking): the arm holds where it is
                else:
                    if anchor is None:
                        tool = arm.state.tcp_pose
                        anchor = (sample.position, sample.orientation, list(tool.position), tuple(tool.quat_xyzw))
                        last_target = list(tool.position)
                    hand0, hand_q0, tool0, tool_q0 = anchor
                    target = [tool0[i] + args.scale * (sample.position[i] - hand0[i]) for i in range(3)]
                    target = [min(hi, max(lo, value)) for value, (lo, hi) in zip(target, WORKSPACE)]
                    step = math.dist(target, last_target)
                    if step > MAX_SPEED * period:
                        target = [last_target[i] + (target[i] - last_target[i]) * MAX_SPEED * period / step for i in range(3)]
                    turn = qmul(sample.orientation, qconj(hand_q0)) if follow_rotation.value else (0.0, 0.0, 0.0, 1.0)
                    fast.move_to_pose(target, qmul(turn, tool_q0), robot=0)
                    last_target = target
                    sent += 1
                if fresh and arm.has_gripper:
                    opening = 1.0 - sample.trigger
                    if abs(opening - last_grip_command) > 0.05:
                        fast.gripper(opening, robot=0)
                        last_grip_command = opening
                now = time.monotonic()
                if now - window_start >= 1.0:
                    rate_text.value = f"{sent / (now - window_start):.0f} poses/s" + ("" if anchor else " (not holding grip)")
                    sent, window_start = 0, now
        except KeyboardInterrupt:
            pass
        status.value = "Stopped."
        panel.close()


if __name__ == "__main__":
    main()
