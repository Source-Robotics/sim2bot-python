"""How closely does a Sim2Bot arm follow a streamed hand? ``sim2bot benchmark``.

Streams a hand-like target to a robot's tool point, the way a VR controller or
a teleop rig would: a loop about 20 cm across, up to about 0.4 m/s, sent with
``move_to_pose`` and no wait. It starts from the model's ``ready`` keyframe
when it has one (a working pose clear of singularities), else from ``home``,
and shrinks the loop until inverse kinematics says the robot can follow it
within its reach and at sensible joint speeds, so a small arm gets a small
loop instead of a wrist that spins. From the telemetry it measures:

- how far behind the arm follows: the delay that best lines the tool's path up
  with the commands (it includes the robot controller's own lag),
- how far the tool trails in millimetres, and how closely it traces the shape,
- telemetry packets per second, and physics samples per second inside them,
- how old telemetry is when it arrives, and how long the tab held each command
  before using it (Sim2Bot's own measurement).

A panel in the Sim2Bot tab runs it: press Run. Results show in the panel, are
printed when you finish, and are written to a JSON file. The scene is replaced
by a lone Franka (Undo brings yours back) unless ``keep_scene`` is set, in
which case the first robot in the scene is used where it stands.

``compare=True`` (``sim2bot benchmark --compare``) walks through the setups
that matter: without and with velocity feedforward, physics on the page and on
its own thread, and Dynamics "Hybrid" (the arm placed exactly where it is
told, the floor any controller could reach).
"""

from __future__ import annotations

import json
import math
import statistics
import threading
import time
from typing import TYPE_CHECKING, Optional, Sequence

from .errors import Sim2BotError

if TYPE_CHECKING:  # pragma: no cover
    from .client import Sim

SETTLE = 1.0  # seconds at the start of each run left out of the numbers
PERIOD = 2.5  # seconds per loop of the hand
#: How far the hand swings from its centre along x, y and z (m), at full size.
SWING = (0.06, 0.10, 0.03)
#: Loop sizes tried, largest first, until the robot can follow one.
SCALES = (1.0, 0.8, 0.64, 0.5, 0.4, 0.32, 0.25)
#: Fastest any joint may turn to follow the loop (rad/s), by default. The
#: Panda's full-size loop around its home needs 2.1 (joint 4, which Franka
#: rates at 2.175), so it keeps the loop earlier results used. The PAR6's
#: around its ready pose needs 3.0 (joint 3), so it runs smaller; around its
#: home, where joints 4 and 6 line up, the wrist would spin at 30.
MAX_JOINT_SPEED = 2.5
#: Poses checked per loop, and how closely each must be reached (m, rad).
FIT_POSES = 100
FIT_POSITION = 0.002
FIT_ROTATION = 0.05


def hand(t: float, centre: Sequence[float], scale: float = 1.0) -> list[float]:
    """Where the "hand" is t seconds into a run: a loop with a little bob, ``scale`` times full size."""
    w = 2 * math.pi / PERIOD
    return [
        centre[0] + scale * SWING[0] * math.sin(2 * w * t),
        centre[1] + scale * SWING[1] * math.sin(w * t),
        centre[2] + scale * SWING[2] * math.sin(3 * w * t),
    ]


def fit_loop(
    client: "Sim", robot, centre: Sequence[float], quat, start: Sequence[float],
    max_joint_speed: float = MAX_JOINT_SPEED,
) -> Optional[dict]:
    """The largest loop the robot can follow from joint angles ``start``, or None if none fits.

    Solves the loop with the tab's chained IK (``robot.ik``, each pose seeded
    from the last) and keeps the first of ``SCALES`` that every pose reaches
    and no joint needs more than ``max_joint_speed`` (rad/s) to follow. Returns the
    scale, the peak joint and tool speeds, and why larger loops were refused.
    """
    dt = PERIOD / FIT_POSES
    refused = []
    for scale in SCALES:
        # One full loop from its centre; the arm's own joints only seed it, so
        # a little sag under gravity does not count as speed.
        points = [hand(k * dt, centre, scale) for k in range(FIT_POSES + 1)]
        poses = [{"position": point, "orientation": list(quat)} for point in points]
        solved = client.request("robot.ik", {"robot": robot.id, "poses": poses, "seed": list(start)}).result
        path = [list(q) for q in solved["q"]]
        miss = max(float(e) for e in solved["position_error"])
        twist = max(float(e) for e in solved["rotation_error"])
        joint_speed = max(
            abs(b - a) / dt for before, after in zip(path, path[1:]) for a, b in zip(before, after)
        )
        if miss > FIT_POSITION or twist > FIT_ROTATION:
            refused.append(f"{scale:.0%}: out of reach by {miss * 1000:.0f} mm")
        elif joint_speed > max_joint_speed:
            refused.append(f"{scale:.0%}: a joint would turn {joint_speed:.1f} rad/s")
        else:
            tool_speed = max(math.dist(a, b) / dt for a, b in zip(points, points[1:]))
            return {"scale": scale, "joint_speed": joint_speed, "tool_speed": tool_speed, "refused": refused}
    return None


def stream(
    client: "Sim", rate: float, quat, seconds: float, centre: Sequence[float], robot=0, scale: float = 1.0
) -> list[tuple[float, list[float]]]:
    """Send the hand at ``rate`` Hz on a steady clock; returns (wall time, target) per send."""
    sent = []
    period = 1.0 / rate
    start = time.perf_counter()
    k = 0
    while k * period <= seconds:
        due = start + k * period
        wait = due - time.perf_counter()
        if wait > 0.002:
            time.sleep(wait - 0.001)
        while time.perf_counter() < due:
            pass
        target = hand(k * period, centre, scale)
        client.move_to_pose(target, quat, robot=robot)
        sent.append((time.time(), target))
        k += 1
    return sent


def target_at(sent: Sequence[tuple[float, list[float]]], t: float) -> Optional[list[float]]:
    """The commanded target at wall time ``t``, interpolated between sends."""
    lo, hi = 0, len(sent) - 1
    if not sent or t < sent[0][0] or t > sent[-1][0]:
        return None
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if sent[mid][0] <= t:
            lo = mid
        else:
            hi = mid
    (ta, a), (tb, b) = sent[lo], sent[hi]
    u = 0.0 if tb == ta else (t - ta) / (tb - ta)
    return [a[i] + (b[i] - a[i]) * u for i in range(3)]


def analyse(
    sent, got, rate: float, label: str, runtime: str, dynamics: str, feedforward: bool, browser_delay,
    loop: Optional[dict] = None,
) -> dict:
    """The numbers for one run: sends against the telemetry that came back.

    ``loop`` describes the motion: the robot, the pose it started from, and
    the loop's scale and peak speeds (see [`fit_loop`][sim2bot.benchmark.fit_loop]).
    Trail and shape errors grow with the loop; the delay does not.
    """
    loop = loop or {}
    scale = float(loop.get("scale", 1.0))
    begin = sent[0][0] + SETTLE
    end = sent[-1][0]
    window = [g for g in got if g["capture"] is not None and begin <= g["capture"] <= end]
    duration = max(1e-6, end - begin)

    def errors(lag: float) -> list[float]:
        out = []
        for g in window:
            target = target_at(sent, g["capture"] - lag)
            if target is not None:
                out.append(math.dist(g["tcp"], target))
        return out

    best_lag, best_rms = 0.0, math.inf
    for lag_ms in range(-60, 401, 2):
        found = errors(lag_ms / 1000)
        if found:
            rms = math.sqrt(sum(e * e for e in found) / len(found))
            if rms < best_rms:
                best_lag, best_rms = lag_ms / 1000, rms
    trail = errors(0.0)
    sends = [s[0] for s in sent]
    gaps = sorted(b - a for a, b in zip(sends, sends[1:]))
    ages = [g["arrived"] - g["capture"] for g in window]
    return {
        "robot": loop.get("robot"),
        "start_pose": loop.get("start_pose"),
        "loop_cm": [round(2 * scale * s * 100, 1) for s in SWING],
        "peak_tool_speed_m_s": round(loop["tool_speed"], 2) if "tool_speed" in loop else None,
        "peak_joint_speed_rad_s": round(loop["joint_speed"], 2) if "joint_speed" in loop else None,
        "label": label,
        "runtime": runtime,
        "dynamics": dynamics,
        "feedforward": feedforward,
        "rate_hz": rate,
        "sent_hz": round((len(sends) - 1) / max(1e-6, sends[-1] - sends[0]), 1),
        "send_gap_p95_ms": round(gaps[int(len(gaps) * 0.95)] * 1000, 2) if gaps else None,
        "arm_delay_ms": round(best_lag * 1000) if math.isfinite(best_rms) else None,
        "shape_error_mm": round(best_rms * 1000, 1) if math.isfinite(best_rms) else None,
        "trail_mm": round(statistics.mean(trail) * 1000, 1) if trail else None,
        "packets_per_s": round(len(window) / duration, 1),
        "samples_per_s": round(sum(g["samples"] for g in window) / duration),
        "telemetry_age_ms": round(statistics.median(ages) * 1000, 1) if ages else None,
        "browser_command_delay_ms": browser_delay,
    }


def line(result: dict) -> str:
    """One run as a sentence, for the panel and the terminal."""
    loop = f" · {max(result['loop_cm']):g} cm loop" if result.get("loop_cm") else ""
    return (
        f"{result['runtime']} · {result['label']} · {result['rate_hz']:g} Hz{loop}: "
        f"arm {result['arm_delay_ms']} ms behind, trails {result['trail_mm']} mm, "
        f"traces within {result['shape_error_mm']} mm; {result['packets_per_s']:.0f} packets/s "
        f"({result['samples_per_s']} samples/s), telemetry {result['telemetry_age_ms']} ms old"
    )


def table(results: Sequence[dict]) -> str:
    """The runs as a plain-text table."""
    head = (f"{'robot':12} {'loop':>6} {'physics':8} {'setup':22} {'Hz':>4} {'behind':>8} {'trails':>8} "
            f"{'shape':>7} {'packets':>8} {'age':>7}")
    rows = [head, "-" * len(head)]
    for r in results:
        widest = max(r.get("loop_cm") or [2 * SWING[1] * 100])
        rows.append(
            f"{str(r.get('robot') or '')[:12]:12} {f'{widest:g} cm':>6} "
            f"{r['runtime']:8} {r['label'][:22]:22} {r['rate_hz']:>4g} {str(r['arm_delay_ms']) + ' ms':>8} "
            f"{str(r['trail_mm']) + ' mm':>8} {str(r['shape_error_mm']) + ' mm':>7} {r['packets_per_s']:>7.0f}/s "
            f"{str(r['telemetry_age_ms']) + ' ms':>7}"
        )
    return "\n".join(rows)


def run(
    sim: "Sim",
    rates: Sequence[float] = (60, 100),
    seconds: float = 6.0,
    keep_scene: bool = False,
    compare: bool = False,
    output: Optional[str] = "sim2bot_benchmark.json",
    max_joint_speed: float = MAX_JOINT_SPEED,
) -> list[dict]:
    """Show the benchmark panel in the tab and run it when Run is pressed.

    Args:
        sim: A connected [`Sim`][sim2bot.client.Sim].
        rates: Command rates to stream at, in Hz.
        seconds: Length of each run.
        keep_scene: Use the first robot in the scene where it stands, instead
            of replacing the scene with a lone Franka. It starts from its
            ``ready`` keyframe if it has one, else ``home``, and the loop is
            sized to what it can follow.
        compare: Walk through feedforward off and on, physics on the page and
            on its own thread, and Dynamics "Hybrid", with the panel saying
            what to switch next.
        output: JSON file the results are written to after every run, or None.
        max_joint_speed: Fastest any joint may turn to follow the loop
            (rad/s); the loop shrinks until none has to.

    Returns:
        One dict per run (see [`analyse`][sim2bot.benchmark.analyse]), when the
        panel's Finish is pressed, the comparison is complete, or on Ctrl+C.
    """
    results: list[dict] = []
    done: set[tuple[str, str]] = set()
    finished = threading.Event()
    initial = sim.physics()
    scene_feedforward = bool(initial.get("feedforward", True))

    panel = sim.panel("Sim2Bot benchmark")
    status = panel.text("Keep this tab in front, then press Run. The arm draws loops for a few seconds per run.")
    where = panel.text("", label="Now measuring")

    def mode() -> tuple[str, str, Optional[dict]]:
        info = sim.physics()
        return str(info.get("runtime") or "page"), str(info.get("dynamics") or "physics"), info.get("command_delay_ms")

    def show_mode() -> None:
        runtime, dynamics, _ = mode()
        where.value = f"{dynamics}, physics on the {runtime}"

    def next_step() -> str:
        if not compare:
            return "Done. Press Run again after changing a setting, or Finish."
        if not {("page", "physics"), ("worker", "physics")} <= done:
            other = "Separate thread" if ("page", "physics") in done else "On this page"
            return f"Now set Settings -> Performance -> Physics to '{other}', then press Run again."
        if not any(kind == "perfect" for _, kind in done):
            return "Now set Scene inspector -> Physics -> Dynamics to 'Hybrid', then press Run again."
        finished.set()
        return "Done. Set Dynamics back to 'Physics'."

    @panel.button("Run", style="primary")
    def run_once() -> None:
        try:
            measure()
        except Sim2BotError as error:
            status.value = f"Stopped: {error.message} {error.hint or ''}".strip()

    def measure() -> None:
        perf = sim.performance()
        if perf.get("physics_model") is False:
            status.value = ("The tab is not running physics: it has no MuJoCo model for the scene. "
                            "Reload it (Cmd+Shift+R), press Connect, then Run again.")
            return
        runtime, dynamics, _ = mode()
        show_mode()
        kind = "physics" if dynamics == "physics" else "perfect"
        if compare and kind == "physics":
            setups = [("feedforward off", False, rate) for rate in rates[:1]] + [("feedforward on", True, rate) for rate in rates]
        elif kind == "perfect":
            setups = [("perfect arm", False, rate) for rate in rates]
        else:
            setups = [(f"feedforward {'on' if scene_feedforward else 'off'}", scene_feedforward, rate) for rate in rates]
        if not keep_scene:
            status.value = "Setting up a lone Franka..."
            with sim.scene.batch(clear=True, environment="studio"):
                sim.scene.add_robot("franka-emika-panda", at=(0, 0))
        if sim.paused:
            sim.resume()
        arm = sim.robot()
        start_pose = "ready" if "ready" in arm.keyframes else "home"
        go_start = (lambda: arm.go_to_keyframe("ready", wait=True)) if start_pose == "ready" else (lambda: arm.go_home(wait=True))
        go_start()
        home = arm.state
        quat, centre = home.tcp_orientation, list(home.tcp)
        loop = {"robot": arm.name, "start_pose": start_pose, "scale": 1.0}
        if sim.supports("robot.ik"):
            status.value = f"Sizing the loop to {arm.name}..."
            fitted = fit_loop(sim, arm, centre, quat, list(home.q[: arm.dof]), max_joint_speed)
            if fitted is None:
                status.value = (f"{arm.name} cannot follow even a {SCALES[-1]:.0%} loop around its {start_pose} pose "
                                f"(tool held as it is there). Give the model a 'ready' keyframe with the wrist bent "
                                f"and the tool pointing down, or move the robot, then Run again.")
                return
            loop.update(fitted)
            if fitted["refused"]:
                panel.text(f"{arm.name}: loop at {fitted['scale']:.0%} size from {start_pose} "
                           f"(larger refused: {'; '.join(fitted['refused'])}).")
        try:
            for label, feedforward, rate in setups:
                if panel.stop_requested:
                    status.value = "Stopped."
                    return
                sim.physics(feedforward=feedforward)
                status.value = f"Streaming at {rate:g} Hz: {label} ({dynamics}, physics on the {runtime})..."
                arm.move_linear(hand(0.0, centre, loop["scale"]), quat)
                got: list[dict] = []

                def record(state, got=got, robot_id=arm.id):
                    if state.id == robot_id and state.tcp:
                        got.append({"arrived": time.time(), "capture": state.capture_ts,
                                    "tcp": list(state.tcp), "samples": len(state.samples)})

                sim.on_telemetry(record)
                try:
                    sent = stream(sim, rate, quat, seconds, centre, robot=arm.id, scale=loop["scale"])
                    time.sleep(0.4)  # the last packets
                finally:
                    sim.on_telemetry(None)
                _, _, browser_delay = mode()
                result = analyse(sent, got, rate, label, runtime, dynamics, feedforward, browser_delay, loop)
                results.append(result)
                panel.text(line(result))
                if output:
                    with open(output, "w") as out:
                        json.dump(results, out, indent=2)
        finally:
            sim.physics(feedforward=scene_feedforward)
        go_start()
        done.add((runtime, kind))
        status.value = next_step()

    @panel.button("Check the mode", while_busy=True)
    def check() -> None:
        show_mode()

    @panel.button("Finish")
    def finish() -> None:
        finished.set()

    panel.stop_button()
    show_mode()
    try:
        while not finished.wait(0.5):
            pass
        time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    panel.close()
    return results


def main(argv: Optional[Sequence[str]] = None) -> int:
    """``sim2bot benchmark``: connect, show the panel, print the results."""
    import argparse

    from .client import Sim

    parser = argparse.ArgumentParser(prog="sim2bot benchmark", description=__doc__.split("\n\n")[0])
    add_arguments(parser)
    args = parser.parse_args(argv)
    return run_command(args, Sim)


def add_arguments(parser) -> None:
    parser.add_argument("--rates", default="60,100", help="command rates in Hz, comma-separated (default 60,100)")
    parser.add_argument("--seconds", type=float, default=6.0, help="length of each run (default 6)")
    parser.add_argument("--keep-scene", action="store_true", help="use the first robot in the scene instead of a lone Franka")
    parser.add_argument("--compare", action="store_true", help="walk through feedforward, page and thread, and Hybrid")
    parser.add_argument("--output", default="sim2bot_benchmark.json", help="where to write the results (JSON)")
    parser.add_argument("--max-joint-speed", type=float, default=MAX_JOINT_SPEED,
                        help=f"shrink the loop until no joint turns faster than this, rad/s (default {MAX_JOINT_SPEED:g})")
    parser.add_argument("--url", default=None, help="bridge control URL (default: local bridge)")
    parser.add_argument("--room", default=None)


def run_command(args, sim_class) -> int:
    rates = [float(value) for value in str(args.rates).split(",") if value.strip()]
    kwargs = {"auto_bridge": args.url is None, "wait_for_sim": True}
    if args.url:
        kwargs["url"] = args.url
    if args.room:
        kwargs["room"] = args.room
    print("Waiting for a Sim2Bot tab: open it, sign in, and press Tools -> Bridge -> Connect.", flush=True)
    with sim_class(**kwargs) as sim:
        print("Connected. Press Run in the 'Sim2Bot benchmark' panel in the tab (Ctrl+C here to stop).", flush=True)
        results = run(sim, rates=rates, seconds=args.seconds, keep_scene=args.keep_scene,
                      compare=args.compare, output=args.output, max_joint_speed=args.max_joint_speed)
    if results:
        print(table(results))
        if args.output:
            print(f"Saved to {args.output}")
    else:
        print("No runs.")
    return 0
