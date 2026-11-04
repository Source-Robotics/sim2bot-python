"""Positions and orientations.

Conventions, everywhere in this package:

* World frame, Z up, metres.
* Quaternions are ``[x, y, z, w]`` (scalar last), the order the rest of the SDK
  and the bridge protocol already use. MuJoCo itself stores ``[w, x, y, z]``;
  the browser converts, so a script never has to.
* ``yaw`` arguments are degrees about +Z, counter-clockwise seen from above.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence


def _vec3(values: Sequence[float], name: str) -> tuple[float, float, float]:
    items = [float(v) for v in values]
    if len(items) != 3 or not all(math.isfinite(v) for v in items):
        raise ValueError(f"{name} must be three finite numbers, got {list(values)!r}")
    return items[0], items[1], items[2]


def _quat(values: Sequence[float], name: str) -> tuple[float, float, float, float]:
    items = [float(v) for v in values]
    if len(items) != 4 or not all(math.isfinite(v) for v in items):
        raise ValueError(f"{name} must be four finite numbers [x, y, z, w], got {list(values)!r}")
    norm = math.sqrt(sum(v * v for v in items))
    if norm < 1e-9:
        raise ValueError(f"{name} must not be all zeros")
    return items[0] / norm, items[1] / norm, items[2] / norm, items[3] / norm


def quat_from_yaw(degrees: float) -> tuple[float, float, float, float]:
    """Quaternion ``[x, y, z, w]`` for a rotation of ``degrees`` about +Z."""
    half = math.radians(float(degrees)) / 2.0
    return 0.0, 0.0, math.sin(half), math.cos(half)


def yaw_of(quat_xyzw: Sequence[float]) -> float:
    """Heading in degrees about +Z of a quaternion ``[x, y, z, w]``."""
    x, y, z, w = _quat(quat_xyzw, "quat_xyzw")
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


@dataclass(frozen=True)
class Pose:
    """A world-frame position and orientation.

    Attributes:
        position: ``(x, y, z)`` in metres.
        quat_xyzw: Orientation quaternion ``(x, y, z, w)``.

    Examples:
        Aim the tool 10 cm above an object (only the position is used, so the
        arm keeps a grasp orientation of its own)::

            arm.move_to_pose(apple.pose.above(0.10), wait=True)

        Hold the tool exactly as it is now while moving it::

            here = arm.tcp
            arm.move_to_pose(here.offset(dx=0.05), orientation=here, wait=True)
    """

    position: tuple[float, float, float]
    quat_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)

    def __post_init__(self) -> None:
        object.__setattr__(self, "position", _vec3(self.position, "position"))
        object.__setattr__(self, "quat_xyzw", _quat(self.quat_xyzw, "quat_xyzw"))

    @classmethod
    def from_json(cls, data: dict) -> "Pose":
        """Read the protocol's ``{"position": [...], "quat_xyzw": [...]}`` shape."""
        return cls(
            tuple(data.get("position") or (0.0, 0.0, 0.0)),  # type: ignore[arg-type]
            tuple(data.get("quat_xyzw") or (0.0, 0.0, 0.0, 1.0)),  # type: ignore[arg-type]
        )

    def to_json(self) -> dict:
        return {"position": list(self.position), "quat_xyzw": list(self.quat_xyzw)}

    @property
    def x(self) -> float:
        return self.position[0]

    @property
    def y(self) -> float:
        return self.position[1]

    @property
    def z(self) -> float:
        return self.position[2]

    @property
    def yaw(self) -> float:
        """Heading about +Z in degrees."""
        return yaw_of(self.quat_xyzw)

    def offset(self, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> "Pose":
        """The same orientation, moved by a world-frame offset in metres."""
        x, y, z = self.position
        return Pose((x + dx, y + dy, z + dz), self.quat_xyzw)

    def above(self, height: float) -> "Pose":
        """The same orientation, ``height`` metres higher (world +Z)."""
        return self.offset(dz=height)

    def distance_to(self, other: "Pose | Sequence[float]") -> float:
        """Straight-line distance in metres to another pose or point."""
        target = other.position if isinstance(other, Pose) else _vec3(other, "point")
        return math.dist(self.position, target)

    def angle_to(self, other: "Pose") -> float:
        """Smallest rotation in radians between this orientation and another."""
        dot = abs(sum(a * b for a, b in zip(self.quat_xyzw, other.quat_xyzw)))
        return 2.0 * math.acos(min(1.0, dot))

    def __iter__(self):
        # `x, y, z = pose` and `list(pose)` read the position, so a Pose can be
        # passed where the older API took a plain [x, y, z].
        return iter(self.position)


def slerp(a: Sequence[float], b: Sequence[float], t: float) -> tuple[float, float, float, float]:
    """Spherical interpolation between quaternions ``[x, y, z, w]``, ``t`` from 0 to 1."""
    qa, qb = _quat(a, "a"), list(_quat(b, "b"))
    dot = sum(x * y for x, y in zip(qa, qb))
    if dot < 0:  # the short way round
        qb = [-v for v in qb]
        dot = -dot
    if dot > 0.9995:
        mixed = [x + (y - x) * t for x, y in zip(qa, qb)]
        return _quat(mixed, "slerp")
    theta = math.acos(dot)
    sa, sb = math.sin((1 - t) * theta), math.sin(t * theta)
    return _quat([(x * sa + y * sb) / math.sin(theta) for x, y in zip(qa, qb)], "slerp")


def as_position(value: "Pose | Sequence[float]", name: str = "position") -> list[float]:
    """Accept a Pose or ``[x, y, z]`` and return a plain list."""
    if isinstance(value, Pose):
        return list(value.position)
    return list(_vec3(value, name))


def as_quat(value: Optional[Sequence[float]], name: str = "quat_xyzw") -> Optional[list[float]]:
    if value is None:
        return None
    return list(_quat(value, name))


__all__ = ["Pose", "quat_from_yaw", "yaw_of", "slerp", "as_position", "as_quat"]
