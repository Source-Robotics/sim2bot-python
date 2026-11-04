"""Robot handles: one object per robot in the scene.

A handle addresses its robot by stable id, so its commands keep reaching the
same robot after other robots are added, removed or reordered. Get one with
[`Sim.robot`][sim2bot.client.Sim.robot], [`Sim.robots`][sim2bot.client.Sim.robots]
or [`Scene.add_robot`][sim2bot.scene.Scene.add_robot]::

    arm = sim.robot("franka-emika-panda")
    arm.move_to(arm.home, wait=True)
    arm.move_to_pose(apple.pose.above(0.1), wait=True)
    arm.gripper(0.0)
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Iterable, Optional, Sequence

import time

from .errors import CommandRejected, MotionError, Sim2BotError
from .geometry import Pose

if TYPE_CHECKING:  # pragma: no cover
    from .client import RobotInfo, RobotState, Sim
    from .scene import ObjectHandle


@dataclass
class Grasp:
    """What a gripper holds, read from its contacts (see
    [`RobotHandle.grasp`][sim2bot.handles.RobotHandle.grasp]).

    Physics has no notion of a grasp. An object counts as held when the
    gripper presses it from opposite sides, firmly enough to carry it; a
    finger resting on top, or the hand pushing it along the table, does not.

    A ``Grasp`` is truthy when it holds what was asked for (anything, when
    nothing was named), so ``if not arm.grasp(apple): ...`` reads naturally.
    """

    held: Optional[str] = None
    """The held object's id, or ``None``."""
    held_name: Optional[str] = None
    """The held object's name."""
    wanted: Optional[str] = None
    """The object asked for (an id or a name), or ``None`` for anything."""
    squeeze: float = 0.0
    """How hard the gripper presses the held object: its contacts' normal forces summed (N)."""
    touching: list[str] = field(default_factory=list)
    """Names of every object the gripper touches."""
    opening: Optional[float] = None
    """The measured opening when read (metres between sliding fingers, radians for a jaw)."""

    def __bool__(self) -> bool:
        if self.held is None:
            return False
        return self.wanted is None or self.wanted in (self.held, self.held_name)

    @classmethod
    def from_reply(cls, result: dict, wanted: Optional[str]) -> "Grasp":
        gripper = result.get("gripper") if isinstance(result.get("gripper"), dict) else {}
        actual = gripper.get("actual")
        return cls(
            held=result.get("held"),
            held_name=result.get("held_name"),
            wanted=wanted,
            squeeze=float(result.get("squeeze") or 0.0),
            touching=list(result.get("touching_names") or []),
            opening=float(actual) if isinstance(actual, (int, float)) else None,
        )


class RobotHandle:
    """One robot in the scene.

    Attributes:
        id: Stable scene id. Commands are addressed by it.
        name: Name shown in the Scene Tree.
        model: Catalog id it was added from, such as ``franka-emika-panda``.
    """

    def __init__(self, sim: "Sim", info: "RobotInfo") -> None:
        self._sim = sim
        self._info = info
        self.id = info.id
        self.name = info.name
        self.model = info.model

    def __repr__(self) -> str:
        return f"RobotHandle({self.name!r}, id={self.id!r}, model={self.model!r})"

    def __eq__(self, other: object) -> bool:
        return isinstance(other, RobotHandle) and other.id == self.id

    def __hash__(self) -> int:
        return hash(("robot", self.id))

    # -- facts ---------------------------------------------------------------

    @property
    def info(self) -> "RobotInfo":
        """Fresh discovery facts: joints, limits, home, gripper, cameras."""
        self._info = self._sim._resolve_robot(self.id or self._info.index)
        return self._info

    def _known(self) -> "RobotInfo":
        # A robot added a moment ago may not have been discovered with its
        # joints yet; look again rather than answer with empty facts.
        if self._info.index < 0 or (self._info.dof == 0 and not self._info.joint_names):
            return self.info
        return self._info

    @property
    def index(self) -> int:
        """Current scene index (changes when robots are added or removed)."""
        return self.info.index

    @property
    def dof(self) -> int:
        return self._known().dof

    @property
    def joint_names(self) -> list[str]:
        return list(self._known().joint_names)

    @property
    def joint_limits(self) -> list:
        return list(self._known().joint_limits)

    @property
    def home(self) -> list[float]:
        """The model's home joint target, in radians."""
        return list(self._known().home)

    @property
    def keyframes(self) -> list[str]:
        """Named poses the model defines, such as ``home``."""
        return list(self._known().keyframes)

    @property
    def has_gripper(self) -> bool:
        return self._known().has_gripper

    # -- live state ----------------------------------------------------------

    @property
    def state(self) -> Optional["RobotState"]:
        """The newest telemetry packet, or ``None`` before one arrives."""
        return self._sim.state(self)

    @property
    def q(self) -> list[float]:
        """Current joint positions in radians (empty before telemetry)."""
        state = self.state
        return list(state.q) if state else []

    @property
    def tcp(self) -> Optional[Pose]:
        """Current tool-point pose in the world frame, or ``None``."""
        state = self.state
        return state.tcp_pose if state else None

    @property
    def base_pose(self) -> Pose:
        """Where the robot's base stands, from the scene."""
        item = self._sim.scene._item(self.id)
        return Pose.from_json(item.get("pose") or {})

    # -- motion --------------------------------------------------------------

    def move_to(self, q: Sequence[float], wait: bool = False, timeout: float = 15.0, tol: float = 0.02) -> None:
        """Joint-position target; see [`Sim.move_to`][sim2bot.client.Sim.move_to]."""
        self._sim.move_to(q, robot=self, wait=wait, timeout=timeout, tol=tol)

    def move_to_pose(
        self,
        position: "Pose | Sequence[float]",
        orientation: "Optional[Pose | Sequence[float]]" = None,
        wait: bool = False,
        timeout: float = 15.0,
        tol: float = 0.005,
        angle_tol: float = 0.05,
    ) -> None:
        """Tool-point target; see [`Sim.move_to_pose`][sim2bot.client.Sim.move_to_pose]."""
        self._sim.move_to_pose(
            position, orientation, robot=self, wait=wait, timeout=timeout, tol=tol, angle_tol=angle_tol
        )

    def move_linear(
        self,
        position: "Pose | Sequence[float]",
        orientation: "Optional[Pose | Sequence[float]]" = None,
        step: float = 0.01,
        timeout: float = 30.0,
        speed: Optional[float] = None,
    ) -> None:
        """Straight-line tool move; see [`Sim.move_linear`][sim2bot.client.Sim.move_linear]."""
        self._sim.move_linear(position, orientation, robot=self, step=step, timeout=timeout, speed=speed)

    def go_home(self, wait: bool = False, timeout: float = 15.0) -> None:
        """Move to the model's home joint target (smoothly, with ``wait``).

        Raises:
            Sim2BotError: With code ``no_physics`` when the tab does not know
                the robot's joints, which means it has no physics model for
                the scene (MuJoCo did not load); reload the tab.
        """
        info = self.info
        home = list(info.home)
        if not home or len(home) != info.dof:
            raise Sim2BotError(
                f"The Sim2Bot tab does not know {info.name}'s joints, so it has no home pose to go to.",
                code="no_physics",
                hint="The tab has no physics model for the scene (MuJoCo did not load): reload it with "
                "Cmd+Shift+R, press Connect again, and see the Log tab if the robot still looks like a plain grey arm.",
                details={"dof": info.dof, "home": home},
            )
        self.move_to(home, wait=wait, timeout=timeout)

    def go_to_keyframe(self, name: str, wait: bool = False, timeout: float = 15.0) -> None:
        """Move to a named pose the model defines (see ``keyframes``).

        Raises:
            RequestError: If the model has no keyframe of that name; the hint
                lists the ones it has.
        """
        if wait:
            # Read the pose and go there along a smooth trajectory; a tab that
            # cannot answer without moving (no `q`) has already applied it.
            answer = self._sim.request("robot.keyframe", {"robot": self.id, "name": str(name), "apply": False}).result
            if isinstance(answer.get("q"), list) and answer.get("applied") is False:
                self.move_to(answer["q"], wait=True, timeout=timeout)
                return
        else:
            self._sim.request("robot.keyframe", {"robot": self.id, "name": str(name)})
            return
        # The keyframe becomes the robot's joint target, which telemetry reports
        # as `target`: wait for a packet carrying it, then for the arm.
        deadline = time.monotonic() + 1.0
        before = self.state
        while time.monotonic() < deadline:
            state = self.state
            if state is not None and state is not before and state.target:
                break
            time.sleep(0.02)
        state = self.state
        if state is None or not state.target:
            return
        target = list(state.target)

        def remaining(now: "RobotState") -> Optional[float]:
            if len(now.q) < len(target):
                return None
            error = max(abs(a - b) for a, b in zip(now.q, target))
            return 0.0 if error <= 0.02 else error

        def stopped_short(now: "RobotState", error: float) -> Exception:
            return MotionError(f"{self.name} came to rest {error:.4g} rad short of keyframe {name!r}.")

        self._sim._wait_motion(self.info, remaining, timeout, f"keyframe {name!r}", stopped_short)

    def set_velocity(self, qd: Sequence[float]) -> None:
        """Stream joint velocities; see [`Sim.set_velocity`][sim2bot.client.Sim.set_velocity]."""
        self._sim.set_velocity(qd, robot=self)

    def move_trajectory(
        self,
        points: Iterable[tuple[float, Sequence[float]]],
        loop: bool = False,
        wait: bool = False,
        timeout: Optional[float] = None,
    ) -> None:
        """Timed joint waypoints; see [`Sim.move_trajectory`][sim2bot.client.Sim.move_trajectory]."""
        self._sim.move_trajectory(points, robot=self, loop=loop, wait=wait, timeout=timeout)

    def gripper(self, fraction: float) -> None:
        """Set the gripper opening: ``0.0`` closed through ``1.0`` open."""
        if not self.has_gripper:
            raise CommandRejected(
                f"{self.name} has no gripper this simulator can drive.",
                code="no_gripper",
                hint="Check has_gripper, or choose a variant with a gripper in the Scene panel.",
            )
        self._sim.gripper(fraction, robot=self)

    def open_gripper(self) -> None:
        self.gripper(1.0)

    def close_gripper(self) -> None:
        self.gripper(0.0)

    def grasp(self, obj: "Optional[ObjectHandle | str]" = None, timeout: float = 3.0) -> Grasp:
        """Close the gripper, wait for the fingers to stop, and say what it holds.

        A real, physical grasp: friction holds the object, nothing pins it.
        Close the fingers around it first by moving there (``move_linear``).

        Args:
            obj: The object meant to be held (a handle, name or id), or
                ``None`` for anything.
            timeout: Longest wait for the fingers to come to rest, in seconds.

        Returns:
            A [`Grasp`][sim2bot.handles.Grasp]: truthy when it holds ``obj``
            (or anything), with the squeeze force and what it touches.

        Examples:
            ::

                arm.move_linear(apple.pose.above(0.0))
                if not arm.grasp(apple):
                    raise RuntimeError("missed the apple")
        """
        wanted = None if obj is None else _ref(obj)
        before = self.state
        self.close_gripper()
        # Fingers at rest: the measured opening speed near zero for a moment.
        # Tabs older than the measured reading wait a fixed second instead.
        started = time.monotonic()
        still_since: Optional[float] = None
        while time.monotonic() - started < timeout:
            state = self.state
            now = time.monotonic()
            if state is None or state is before or state.gripper_speed is None:
                if now - started > 1.0:
                    break
            elif abs(state.gripper_speed) < 0.002 and now - started > 0.25:
                still_since = still_since or now
                if now - still_since >= 0.2:
                    break
            else:
                still_since = None
            time.sleep(0.02)
        return self.grasp_state(wanted)

    def grasp_state(self, obj: "Optional[ObjectHandle | str]" = None) -> Grasp:
        """What the gripper holds now, without moving it; see [`grasp`][sim2bot.handles.RobotHandle.grasp]."""
        wanted = None if obj is None else _ref(obj)
        reply = self._sim.request("robot.grasp_state", {"robot": self.id})
        return Grasp.from_reply(reply.result, wanted)

    @property
    def holding(self) -> "Optional[ObjectHandle]":
        """The object the gripper holds now (pressed from opposite sides), or ``None``."""
        held = self.grasp_state().held
        return None if held is None else self._sim.scene.object(held)

    def stop(self) -> None:
        """Hold the current joint pose."""
        self._sim.stop(robot=self)

    def stop_trajectory(self) -> None:
        self._sim.stop_trajectory(robot=self)

    def wait_until_reached(self, q: Sequence[float], tol: float = 0.02, timeout: float = 10.0) -> bool:
        return self._sim.wait_until_reached(q, robot=self, tol=tol, timeout=timeout)

    # -- objects ---------------------------------------------------------------

    def attach(self, obj: "ObjectHandle | str") -> None:
        """Hold a scene object rigidly in this robot's hand.

        A kinematic grasp, the same as "Attach to gripper" in the app: the object
        rides with the hand at its current relative pose, whether or not the
        fingers touch it. Use it to script a pick without tuning contact.
        """
        self._sim.request("object.attach", {"object": _ref(obj), "robot": self.id})

    def release(self) -> None:
        """Let go of an object held by [`attach`][sim2bot.handles.RobotHandle.attach]."""
        self._sim.request("object.release", {"robot": self.id})

    def remove(self) -> None:
        """Remove this robot from the scene (a scene keeps at least one robot)."""
        self._sim.scene.remove(self)


def _ref(value: object) -> str:
    identifier = getattr(value, "id", None)
    return str(identifier) if identifier else str(value)


__all__ = ["Grasp", "RobotHandle"]
