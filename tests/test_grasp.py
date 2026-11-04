"""Reading a grasp: what the gripper holds, from the browser's contact check."""

from __future__ import annotations

from sim2bot import Grasp, RobotState


def test_a_grasp_is_truthy_only_when_it_holds_what_was_asked_for():
    reply = {"held": "obj_apple_1", "held_name": "apple", "squeeze": 3.8,
             "touching_names": ["apple"], "gripper": {"kind": "prismatic", "actual": 0.075}}
    assert Grasp.from_reply(reply, None)
    assert Grasp.from_reply(reply, "apple")
    assert Grasp.from_reply(reply, "obj_apple_1")
    assert not Grasp.from_reply(reply, "can")
    empty = Grasp.from_reply({"held": None, "touching_names": ["apple"], "gripper": None}, "apple")
    assert not empty and empty.touching == ["apple"] and empty.opening is None
    held = Grasp.from_reply(reply, "apple")
    assert held.squeeze == 3.8 and held.opening == 0.075


def test_telemetry_without_a_measured_gripper_leaves_the_fields_empty():
    state = RobotState.from_json({"robot": 0, "q": [0.0], "gripper": 1.0})
    assert state.gripper == 1.0
    assert state.gripper_opening is None and state.gripper_force is None and state.gripper_kind is None


def test_go_home_says_the_tab_has_no_physics_model_when_it_knows_no_joints():
    import pytest

    from sim2bot import RobotHandle, RobotInfo, Sim2BotError

    info = RobotInfo(index=0, id="robot_a", name="Franka Emika Panda", dof=7, joint_names=[], joint_limits=[], home=[])

    class Tab:
        def _resolve_robot(self, ref):
            return info

    with pytest.raises(Sim2BotError, match="no home pose") as raised:
        RobotHandle(Tab(), info).go_home(wait=True)
    assert raised.value.code == "no_physics" and "Cmd+Shift+R" in raised.value.hint
