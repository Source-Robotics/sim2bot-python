"""The benchmark's arithmetic, on synthetic telemetry with a known delay."""

from __future__ import annotations

import random

import pytest

from sim2bot import Sim
from sim2bot.benchmark import SWING, analyse, fit_loop, hand, table, target_at
from sim2bot.cli import build_parser
from sim2bot.client import Reply


def synthetic(lag: float, rate: float = 60.0) -> tuple[list, list]:
    centre = (0.3, 0.1, 0.4)
    sent = [(1000.0 + k / rate, hand(k / rate, centre)) for k in range(int(6 * rate) + 1)]
    got, t = [], 1000.0
    rng = random.Random(1)
    while t < 1006.0:
        target = target_at(sent, t - lag)
        if target:
            got.append({"arrived": t + 0.01, "capture": t,
                        "tcp": [x + rng.gauss(0, 0.0005) for x in target], "samples": 8})
        t += 1 / 60
    return sent, got


@pytest.mark.parametrize("lag", [0.1, 0.012, -0.01])
def test_it_recovers_a_known_delay(lag):
    sent, got = synthetic(lag)
    result = analyse(sent, got, 60, "feedforward on", "page", "physics", True, None)
    assert result["arm_delay_ms"] == pytest.approx(lag * 1000, abs=3)
    assert result["packets_per_s"] == pytest.approx(60, abs=1)
    assert result["telemetry_age_ms"] == pytest.approx(10, abs=0.5)
    assert result["shape_error_mm"] < 2


def test_the_hand_loops_around_the_robots_own_tool():
    assert hand(0.0, (0.3, 0.1, 0.4)) == pytest.approx([0.3, 0.1, 0.4])
    xs = [hand(k / 100, (0, 0, 0))[1] for k in range(250)]
    assert max(xs) == pytest.approx(0.10, abs=0.002)


def test_the_table_and_the_command():
    sent, got = synthetic(0.006)
    loop = {"robot": "PAR6", "start_pose": "ready", "scale": 0.8, "tool_speed": 0.33, "joint_speed": 2.3}
    result = analyse(sent, got, 100, "feedforward on", "worker", "physics", True, None, loop)
    assert result["loop_cm"] == [9.6, 16.0, 4.8] and result["start_pose"] == "ready"
    text = table([result])
    assert "worker" in text and "feedforward on" in text and "6 ms" in text and "PAR6" in text and "16 cm" in text
    args = build_parser().parse_args(["benchmark", "--rates", "60,90", "--compare", "--keep-scene", "--max-joint-speed", "1.5"])
    assert args.compare and args.keep_scene and args.rates == "60,90" and args.max_joint_speed == 1.5


class FakeIk:
    """robot.ik for a pretend arm whose joint 1 turns `gain` rad per metre of hand travel along y."""

    def __init__(self, gain: float, reach: float = 1.0):
        self.gain, self.reach, self.asked = gain, reach, []

    def request(self, method, params=None, timeout=None):
        assert method == "robot.ik"
        self.asked.append(params)
        ys = [pose["position"][1] for pose in params["poses"]]
        return Reply({
            "q": [[self.gain * y, 0.0] for y in ys],
            "position_error": [max(0.0, abs(y) - self.reach) for y in ys],
            "rotation_error": [0.0 for _ in ys],
        })


class Arm:
    id = "r1"


def test_the_loop_shrinks_until_the_joints_can_follow_it():
    # Full size the hand sweeps y at up to 0.25 m/s, so a gain of 18 rad/m asks
    # 4.5 rad/s: 80% and 64% are still too fast for 2.5, half size is not.
    ik = FakeIk(gain=18.0)
    fitted = fit_loop(ik, Arm(), (0.0, 0.0, 0.0), (0, 0, 0, 1), [0.0, 0.0], max_joint_speed=2.5)
    assert fitted["scale"] == 0.5 and fitted["joint_speed"] <= 2.5
    assert len(fitted["refused"]) == 3 and "rad/s" in fitted["refused"][0]
    assert ik.asked[0]["robot"] == "r1" and ik.asked[0]["seed"] == [0.0, 0.0]


def test_a_loop_out_of_reach_is_refused():
    assert fit_loop(FakeIk(gain=1.0), Arm(), (0.0, 0.0, 0.0), (0, 0, 0, 1), [0.0, 0.0])["scale"] == 1.0
    out_of_reach = FakeIk(gain=1.0, reach=SWING[1] * 0.1)
    assert fit_loop(out_of_reach, Arm(), (0.0, 0.0, 0.0), (0, 0, 0, 1), [0.0, 0.0]) is None


def test_performance_asks_the_tab():
    class Recorded(Sim):
        def request(self, method, params=None, timeout=None):  # type: ignore[override]
            self.asked = method
            return Reply({"frame_hz": 60, "robots": []})

    sim = Recorded()
    assert sim.performance()["frame_hz"] == 60 and sim.asked == "sim.performance"
