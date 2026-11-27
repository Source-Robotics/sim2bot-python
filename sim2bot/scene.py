"""Build and inspect the scene from Python.

The scene lives in the browser; this module only asks for changes and reads
the answers. Every change goes through the same code as the app's Scene panel,
so a scene built here is an ordinary Sim2Bot scene: it shows in the Scene Tree,
Undo reverts it, and Save keeps it.

Two ways in, one result:

* **Call by call**: ``scene.add_object("apple", on=table)``. Each call is applied
  at once, or, inside ``with scene.batch():``, all together with one rebuild.
* **As a document**: ``scene.apply(spec)`` makes the scene match a dict, and
  ``scene.spec()`` reads the current scene back in the same shape.

Placement is by relation where that is easier than coordinates: ``on`` rests
an object on another's top, ``next_to`` puts it beside, ``inside`` drops it into
a container, ``scatter`` spreads several without overlap. ``at`` is the point an
object stands on (the centre of its base); a robot's ``at`` is its base.

Units and conventions: metres, degrees for ``yaw`` and ``fov``, quaternions
``[x, y, z, w]``, Z up.
"""

from __future__ import annotations

import itertools
import math
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, Iterator, Optional, Sequence, Union

from .errors import SceneError
from .geometry import Pose, as_quat

if TYPE_CHECKING:  # pragma: no cover
    from .client import Sim
    from .handles import RobotHandle

Ref = Union[str, "ObjectHandle", "CameraHandle", "LightHandle", "RobotHandle"]
Vector = Sequence[float]

_keys = itertools.count(1)


def _ref(value: Any) -> Any:
    """What the browser resolves: an id, a name, a batch key, or a point."""
    if value is None:
        return None
    if isinstance(value, (list, tuple)):
        return [float(v) for v in value]
    identifier = getattr(value, "id", None)
    if identifier:
        return str(identifier)
    key = getattr(value, "key", None)
    if key:
        return str(key)
    return str(value)


def _vector(value: Optional[Vector], name: str, length: int = 3) -> Optional[list[float]]:
    if value is None:
        return None
    items = [float(v) for v in value]
    if len(items) not in ((2, 3) if length == 3 and name == "at" else (length,)):
        raise ValueError(f"{name} must have {length} numbers, got {list(value)!r}")
    if not all(math.isfinite(v) for v in items):
        raise ValueError(f"{name} must be finite numbers, got {list(value)!r}")
    return items


def _color(value: Any) -> Any:
    if value is None or isinstance(value, str):
        return value
    items = [float(v) for v in value]
    if len(items) not in (3, 4):
        raise ValueError("color must be '#rrggbb' or [r, g, b] / [r, g, b, a] from 0 to 1")
    return items


def _clean(edit: dict) -> dict:
    return {key: value for key, value in edit.items() if value is not None}


# -- results -------------------------------------------------------------------


@dataclass
class SceneReport:
    """What a batch of scene edits did (or would do, for a dry run).

    Attributes:
        ok: ``True``; a failed batch raises instead.
        dry_run: Nothing was changed; the poses are what would be used.
        results: One entry per edit: ``op``, ``type``, ``id``, ``name``, the
            chosen ``pose`` and ``at``, ``size``, and any ``notes``.
        notes: Remarks about the whole batch (for example a robot kept so the
            scene is never empty of robots).
        seed: The random seed used by ``scatter``; pass it again to repeat.
    """

    ok: bool = True
    dry_run: bool = False
    results: list[dict] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    seed: Optional[int] = None

    @classmethod
    def from_json(cls, data: dict) -> "SceneReport":
        return cls(
            ok=bool(data.get("ok", True)),
            dry_run=bool(data.get("dry_run")),
            results=[item for item in data.get("results") or [] if isinstance(item, dict)],
            notes=[str(note) for note in data.get("notes") or []],
            seed=data.get("seed") if isinstance(data.get("seed"), int) else None,
        )

    def __str__(self) -> str:
        lines = [("Would apply" if self.dry_run else "Applied") + f" {len(self.results)} edit(s)"]
        for item in self.results:
            label = item.get("name") or item.get("label") or item.get("id") or ""
            where = item.get("at")
            at = f" at ({', '.join(f'{v:.3f}' for v in where)})" if isinstance(where, list) else ""
            lines.append(f"  {item.get('op', '')} {item.get('type', '')} {label}{at}".rstrip())
            for note in item.get("notes") or []:
                lines.append(f"    note: {note}")
        for note in self.notes:
            lines.append(f"  note: {note}")
        return "\n".join(lines)


@dataclass
class SettledItem:
    """One object's movement during a settle check."""

    id: str
    name: str
    moved: float
    """Distance its centre moved, in metres."""
    fell: bool
    """It dropped more than 5 cm, or below the floor."""
    tipped: bool
    """It rotated more than 30 degrees."""


@dataclass
class SettleReport:
    """What happened when the physics ran for a moment.

    Attributes:
        seconds: Simulation time that ran.
        items: Every object that moved more than the threshold.
    """

    seconds: float
    items: list[SettledItem] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        """Nothing fell or tipped over."""
        return not any(item.fell or item.tipped for item in self.items)

    def __str__(self) -> str:
        if not self.items:
            return f"Settled for {self.seconds:.2f} s: nothing moved."
        lines = [f"Settled for {self.seconds:.2f} s:"]
        for item in self.items:
            flags = [flag for flag, on in (("fell", item.fell), ("tipped", item.tipped)) if on]
            lines.append(f"  {item.name or item.id} moved {item.moved * 100:.1f} cm" + (f" ({', '.join(flags)})" if flags else ""))
        return "\n".join(lines)


@dataclass
class Contact:
    """Two things touching.

    Attributes:
        a: Name of the first body's owner (an object, a robot, or ``floor``).
        b: Name of the second.
        a_id: Scene id of the first, when it is a scene object or robot.
        b_id: Scene id of the second.
        position: World contact point in metres.
        normal: Contact normal, pointing from ``a`` to ``b``.
        force: Normal force in newtons.
    """

    a: str
    b: str
    a_id: Optional[str]
    b_id: Optional[str]
    position: tuple[float, float, float]
    normal: tuple[float, float, float]
    force: float

    @classmethod
    def from_json(cls, data: dict) -> "Contact":
        return cls(
            a=str(data.get("a") or ""),
            b=str(data.get("b") or ""),
            a_id=data.get("a_id"),
            b_id=data.get("b_id"),
            position=tuple(data.get("position") or (0.0, 0.0, 0.0)),  # type: ignore[arg-type]
            normal=tuple(data.get("normal") or (0.0, 0.0, 1.0)),  # type: ignore[arg-type]
            force=float(data.get("force") or 0.0),
        )


# -- handles -------------------------------------------------------------------


class _Item:
    _type = "item"

    def __init__(self, scene: "Scene", data: Optional[dict] = None, key: Optional[str] = None) -> None:
        self._scene = scene
        self._data: dict = dict(data or {})
        self.key = key or self._data.get("key")
        self.id: Optional[str] = self._data.get("id")

    def _bind(self, data: dict) -> None:
        self._data = dict(data)
        self.id = data.get("id") or self.id

    def _require_id(self) -> str:
        if not self.id:
            raise SceneError(
                f"This {self._type} is not in the scene yet.",
                code="not_applied",
                hint="Its batch has not been applied; use it after the `with scene.batch():` block.",
            )
        return self.id

    @property
    def name(self) -> str:
        return str(self._data.get("name") or self._data.get("label") or "")

    def refresh(self) -> "_Item":
        """Re-read this item from the browser (its live pose, its size)."""
        self._bind(self._scene._item(self._require_id()))
        return self

    def remove(self) -> None:
        """Remove it from the scene."""
        self._scene.remove(self)

    def __eq__(self, other: object) -> bool:
        return isinstance(other, _Item) and other._type == self._type and (other.id or other.key) == (self.id or self.key)

    def __hash__(self) -> int:
        return hash((self._type, self.id or self.key))

    def __repr__(self) -> str:
        return f"{type(self).__name__}({self.name!r}, id={self.id!r})"


class ObjectHandle(_Item):
    """An object in the scene: a table, an apple, a box.

    ``pose`` and ``position`` are read live from the browser each time, so a
    falling or pushed object reports where it is now.
    """

    _type = "object"

    @property
    def kind(self) -> str:
        """Catalog id it was made from, such as ``apple`` or ``table``."""
        return str(self._data.get("kind") or "")

    @property
    def size(self) -> Optional[tuple[float, float, float]]:
        """Full width, depth and height in metres (axis-aligned, at rest)."""
        value = self._data.get("size")
        return tuple(value) if isinstance(value, list) and len(value) == 3 else None  # type: ignore[return-value]

    @property
    def fixed(self) -> bool:
        return bool(self._data.get("fixed"))

    @property
    def mass(self) -> Optional[float]:
        value = self._data.get("mass")
        return float(value) if isinstance(value, (int, float)) else None

    @property
    def pose(self) -> Pose:
        """Live world pose of the object's centre."""
        return Pose.from_json(self.refresh()._data.get("pose") or {})

    @property
    def position(self) -> tuple[float, float, float]:
        return self.pose.position

    def move(
        self,
        at: Optional[Vector] = None,
        on: Optional[Ref] = None,
        next_to: Optional[Ref] = None,
        side: Optional[str] = None,
        gap: Optional[float] = None,
        inside: Optional[Ref] = None,
        yaw: Optional[float] = None,
        quat_xyzw: Optional[Vector] = None,
    ) -> "ObjectHandle":
        """Place it again, by coordinates or by relation (a scene edit)."""
        self._scene._update(
            self,
            at=_vector(at, "at"),
            on=_ref(on),
            next_to=_ref(next_to),
            side=side,
            gap=gap,
            inside=_ref(inside),
            yaw=yaw,
            quat_xyzw=as_quat(quat_xyzw),
        )
        return self

    def set(
        self,
        name: Optional[str] = None,
        size: Optional[Vector] = None,
        scale: Optional[float] = None,
        mass: Optional[float] = None,
        color: Any = None,
        fixed: Optional[bool] = None,
        friction: Optional[float] = None,
    ) -> "ObjectHandle":
        """Change its properties (a scene edit; the model is rebuilt)."""
        self._scene._update(
            self,
            name=name,
            size=_vector(size, "size"),
            scale=scale,
            mass=mass,
            color=_color(color),
            fixed=fixed,
            friction=friction,
        )
        return self

    def teleport(self, position: Vector, quat_xyzw: Optional[Vector] = None) -> None:
        """Put the object's centre exactly at ``position`` (metres, world frame).

        Unlike [`move`][sim2bot.scene.ObjectHandle.move] there is no placement
        logic: no resting on surfaces, no overlap checks. The object is there at
        once and starts at rest; it is also its new starting place, where a
        reset puts it.
        """
        params: dict = {"object": self._require_id(), "position": _vector(position, "position")}
        if quat_xyzw is not None:
            params["quat_xyzw"] = as_quat(quat_xyzw)
        self._scene._sim.request("object.set_pose", params)

    def apply_force(self, force: Vector, duration: float = 0.1) -> None:
        """Push a free object: ``force`` in newtons (world frame) for ``duration`` seconds.

        The same push as the Disturbance panel's, applied at the object's centre
        of mass. Fixed objects cannot be pushed.
        """
        params: dict = {
            "object": self._require_id(),
            "force": _vector(force, "force"),
            "duration": float(duration),
        }
        self._scene._sim.request("object.force", params)

    def contacts(self) -> list[Contact]:
        """What it is touching now."""
        return self._scene.contacts(self)


class CameraHandle(_Item):
    """A scene camera. Its frames stream like any other camera's."""

    _type = "camera"

    @property
    def stream_id(self) -> str:
        """The id to pass to [`Sim.camera`][sim2bot.client.Sim.camera]."""
        return str(self._data.get("stream_id") or f"custom:{self._require_id()}")

    def move(self, at: Optional[Vector] = None, look_at: Any = None, fov: Optional[float] = None) -> "CameraHandle":
        self._scene._update(self, at=_vector(at, "at"), look_at=_ref(look_at), fov=fov)
        return self

    def picture(self, width: int = 640, height: int = 480, path: Optional[str] = None) -> bytes:
        """One PNG frame from this camera."""
        return self._scene._sim.screenshot(camera=self.stream_id, width=width, height=height, path=path)

    def depth(self, width: int = 640, height: int = 480) -> Any:
        """A [`DepthFrame`][sim2bot.frames.DepthFrame] from this camera."""
        return self._scene._sim.depth(camera=self.stream_id, width=width, height=height)

    def segmentation(self, width: int = 640, height: int = 480) -> Any:
        """A [`SegmentationFrame`][sim2bot.frames.SegmentationFrame] from this camera."""
        return self._scene._sim.segmentation(camera=self.stream_id, width=width, height=height)


class LightHandle(_Item):
    """A scene light."""

    _type = "light"

    def set(
        self,
        at: Optional[Vector] = None,
        look_at: Any = None,
        color: Any = None,
        intensity: Optional[float] = None,
        name: Optional[str] = None,
    ) -> "LightHandle":
        self._scene._update(self, at=_vector(at, "at"), look_at=_ref(look_at), color=_color(color), intensity=intensity, name=name)
        return self


class Zone:
    """A spawn area or a goal: a box in the scene that physics never sees.

    A **spawn area** lays out the objects it holds somewhere inside at every
    reset: upright, apart, clear of what else stands in it, from a seed. A
    **goal** is met once its object has stayed inside for its hold time; it can
    move with an object, such as a basket. Camera images never show a zone.

    Get one from [`Scene.add_zone`][sim2bot.scene.Scene.add_zone],
    [`Scene.zones`][sim2bot.scene.Scene.zones] or
    [`Scene.zone`][sim2bot.scene.Scene.zone].
    """

    def __init__(self, scene: "Scene", data: dict) -> None:
        self._scene = scene
        self.data: dict = dict(data)

    @property
    def id(self) -> str:
        return str(self.data.get("id"))

    @property
    def name(self) -> str:
        return str(self.data.get("name") or self.id)

    @property
    def role(self) -> str:
        """``"spawn"`` or ``"goal"``."""
        return str(self.data.get("role"))

    @property
    def position(self) -> tuple[float, float, float]:
        """The box's centre, metres, world frame (where it was set; a goal that moves with an object follows it)."""
        x, y, z = self.data.get("position") or (0.0, 0.0, 0.0)
        return (float(x), float(y), float(z))

    @property
    def size(self) -> tuple[float, float, float]:
        """Width, depth and height in metres."""
        x, y, z = self.data.get("size") or (0.0, 0.0, 0.0)
        return (float(x), float(y), float(z))

    def refresh(self) -> "Zone":
        """Read this zone again from the browser (a goal's state changes as the simulation runs)."""
        for item in self._scene._zone_list():
            if item.get("id") == self.id:
                self.data = dict(item)
                return self
        raise SceneError(f"The zone {self.name!r} is no longer in the scene.", code="unknown_ref")

    @property
    def met(self) -> bool:
        """A goal: whether it has been met since the last reset. Reads the browser each time.

        Met stays met until the scene is reset, even if the object leaves the
        box again. Always ``False`` for a spawn area.
        """
        return bool(self.refresh().data.get("met"))

    @property
    def inside(self) -> bool:
        """A goal: whether its object is inside the box right now. Reads the browser each time."""
        return bool(self.refresh().data.get("inside"))

    @property
    def met_at(self) -> Optional[float]:
        """A goal: the simulation time (seconds) it was met, or ``None``."""
        value = self.refresh().data.get("met_at")
        return float(value) if value is not None else None

    def remove(self) -> None:
        """Take the zone out of the scene."""
        self._scene._sim.request("zone.remove", {"zone": self.id})

    def __bool__(self) -> bool:
        return True

    def __repr__(self) -> str:
        return f"Zone({self.name!r}, role={self.role!r})"


# -- the scene -------------------------------------------------------------------


class _Batch:
    def __init__(self) -> None:
        self.edits: list[dict] = []
        self.items: list[Any] = []


class Scene:
    """The scene in the connected Sim2Bot tab. Get it as ``sim.scene``."""

    def __init__(self, sim: "Sim") -> None:
        self._sim = sim
        self._batch: Optional[_Batch] = None

    # -- applying edits ---------------------------------------------------------

    def _submit(self, edits: list[dict], items: Sequence[Any] = (), dry_run: bool = False, seed: Optional[int] = None) -> SceneReport:
        if self._batch is not None and not dry_run:
            self._batch.edits.extend(edits)
            self._batch.items.extend(items)
            return SceneReport(ok=True, dry_run=False)
        params: dict = {"edits": edits, "dry_run": dry_run}
        if seed is not None:
            params["seed"] = int(seed)
        return self._send(params, items)

    def _send(self, params: dict, items: Sequence[Any] = ()) -> SceneReport:
        reply = self._sim.request("scene.apply", params, timeout=120.0)
        report = SceneReport.from_json(reply.result)
        if not report.dry_run:
            # Robots may have been added or removed: describe again next time.
            self._sim._scene = None
            self._bind(report, items)
        return report

    def _bind(self, report: SceneReport, items: Sequence[Any]) -> None:
        by_key = {result.get("key"): result for result in report.results if result.get("key")}
        for item in items:
            result = by_key.get(getattr(item, "key", None))
            if result is None:
                continue
            if isinstance(item, _Item):
                item._bind(result)
            else:  # a RobotHandle
                item.id = result.get("id") or item.id
                item.name = result.get("name") or item.name
                try:
                    item._info = self._sim._resolve_robot(item.id)
                except Exception:
                    pass

    def apply(
        self,
        spec: Union[dict, Sequence[dict]],
        dry_run: bool = False,
        seed: Optional[int] = None,
    ) -> SceneReport:
        """Make the scene match a description, or apply a list of edits.

        Args:
            spec: Either a scene document (``environment``, ``robots``,
                ``objects``, ``cameras``, ``lights``, the shape
                [`spec`][sim2bot.scene.Scene.spec] returns), which replaces the
                scene, or a list of edit dicts (``{"op": "add", ...}``).
            dry_run: Check everything and report the poses that would be used,
                without changing the scene.
            seed: Random seed for ``scatter`` placement.

        Returns:
            A [`SceneReport`][sim2bot.scene.SceneReport].

        Raises:
            SceneError: If any item cannot be made or placed. Nothing is
                changed; ``details["edit"]`` is the failing edit's index.

        Examples:
            ::

                spec = {
                    "environment": "studio",
                    "robots": [{"model": "franka-emika-panda", "at": [0, 0, 0]}],
                    "objects": [
                        {"name": "table", "kind": "table", "at": [0.55, 0, 0], "size": [0.6, 0.8, 0.4]},
                        {"kind": "apple", "on": "table"},
                    ],
                }
                if sim.scene.apply(spec, dry_run=True).ok:
                    sim.scene.apply(spec)
        """
        params: dict = {"dry_run": dry_run}
        if isinstance(spec, dict):
            params["spec"] = spec
        else:
            params["edits"] = [dict(edit) for edit in spec]
        if seed is not None:
            params["seed"] = int(seed)
        if self._batch is not None and not dry_run:
            raise SceneError(
                "apply() cannot run inside a batch.",
                code="bad_edit",
                hint="Call it outside `with scene.batch():`, or add items one by one inside it.",
            )
        return self._send(params)

    @contextmanager
    def batch(self, clear: bool = False, environment: Optional[str] = None) -> Iterator["Scene"]:
        """Collect edits and apply them together, with one model rebuild.

        Items added inside the block can be referred to by later edits in the
        same block (``on=table``). Their ids are filled in when the block ends.
        If anything in the block raises, nothing is applied.

        Args:
            clear: Start from an empty scene (robots too: add one in the block).
            environment: Switch to this environment as part of the batch.

        Examples:
            ::

                with sim.scene.batch(clear=True, environment="studio"):
                    arm = sim.scene.add_robot("franka-emika-panda")
                    table = sim.scene.add_object("table", at=(0.55, 0, 0))
                    sim.scene.add_object("apple", on=table)
        """
        if self._batch is not None:
            yield self  # nested: part of the outer batch
            return
        self._batch = _Batch()
        if clear:
            self._batch.edits.append({"op": "clear", "robots": True})
        if environment:
            self._batch.edits.append({"op": "environment", "id": str(environment)})
        try:
            yield self
        except BaseException:
            self._batch = None
            raise
        batch, self._batch = self._batch, None
        if batch.edits:
            self._send({"edits": batch.edits, "dry_run": False}, batch.items)

    def _update(self, item: Any, **fields: Any) -> None:
        edit = _clean({"op": "update", "ref": _ref(item), **fields})
        self._submit([edit], [item] if isinstance(item, _Item) else [])
        if self._batch is None and isinstance(item, _Item) and item.id:
            try:
                item.refresh()
            except Exception:
                pass

    # -- building ---------------------------------------------------------------

    def clear(self, environment: Optional[str] = None, robots: bool = False) -> SceneReport:
        """Remove every object, camera and light.

        Args:
            environment: Also switch to this environment, such as ``"studio"``.
            robots: Remove the robots too. A scene always keeps one robot, so
                outside a batch that adds one, the first robot stays (the report
                says so). Prefer ``with scene.batch(clear=True):``.
        """
        edits: list[dict] = [{"op": "clear", "robots": bool(robots)}]
        if environment:
            edits.append({"op": "environment", "id": str(environment)})
        return self._submit(edits)

    def set_environment(self, environment: str) -> SceneReport:
        """Switch the floor, sky and lighting preset, such as ``"studio"``."""
        return self._submit([{"op": "environment", "id": str(environment)}])

    @property
    def environment(self) -> str:
        """The current environment preset id."""
        return str(self._get().get("environment") or "")

    def add_object(
        self,
        kind: str,
        name: Optional[str] = None,
        *,
        at: Optional[Vector] = None,
        on: Optional[Ref] = None,
        next_to: Optional[Ref] = None,
        side: Optional[str] = None,
        gap: Optional[float] = None,
        inside: Optional[Ref] = None,
        size: Optional[Vector] = None,
        scale: Optional[float] = None,
        mass: Optional[float] = None,
        color: Any = None,
        fixed: Optional[bool] = None,
        friction: Optional[float] = None,
        yaw: Optional[float] = None,
        quat_xyzw: Optional[Vector] = None,
    ) -> ObjectHandle:
        """Add an object from the catalogue.

        Args:
            kind: Catalog id: ``"apple"``, ``"table"``, ``"cube"``,
                ``"orange-perforated-basket"``... See
                [`Sim.catalog`][sim2bot.client.Sim.catalog].
            name: A name to refer to it by. Adding a name that already exists
                updates that object instead of adding a second.
            at: Where it stands: ``(x, y)`` on the floor, or ``(x, y, z)`` for
                the centre of its base.
            on: Rest it on top of this object (free space is found on the top).
            next_to: Put it beside this object or robot, on the same surface.
            side: For ``next_to``: ``"+x"``, ``"-x"``, ``"+y"`` or ``"-y"``;
                omitted means the side with the most room.
            gap: For ``next_to``: the gap in metres (default 0.02).
            inside: Drop it into this container from just above its opening.
            size: Full width, depth, height in metres. Primitives take it
                exactly; meshes are scaled uniformly to fit inside it.
            scale: Uniform scale factor instead of ``size``.
            mass: Kilograms.
            color: ``"#rrggbb"`` or ``[r, g, b(, a)]`` from 0 to 1. Primitives only.
            fixed: Weld it in place instead of letting it fall.
            friction: Sliding friction coefficient, such as ``0.6``.
            yaw: Heading in degrees about +Z.
            quat_xyzw: Full orientation instead of ``yaw``.

        Returns:
            An [`ObjectHandle`][sim2bot.scene.ObjectHandle].

        Raises:
            SceneError: For an unknown kind (with suggestions), an unknown
                reference, or no free space where it was asked to go.

        Examples:
            ::

                table = scene.add_object("table", at=(0.55, 0, 0), size=(0.6, 0.8, 0.4))
                apple = scene.add_object("apple", on=table)
                scene.add_object("coke", on=table, next_to=apple, side="+y", gap=0.05)
        """
        handle = ObjectHandle(self, {"name": name, "kind": kind}, key=f"k{next(_keys)}")
        edit = _clean(
            {
                "op": "add",
                "type": "object",
                "key": handle.key,
                "kind": str(kind),
                "name": name,
                "at": _vector(at, "at"),
                "on": _ref(on),
                "next_to": _ref(next_to),
                "side": side,
                "gap": gap,
                "inside": _ref(inside),
                "size": _vector(size, "size"),
                "scale": scale,
                "mass": mass,
                "color": _color(color),
                "fixed": fixed,
                "friction": friction,
                "yaw": yaw,
                "quat_xyzw": as_quat(quat_xyzw),
            }
        )
        self._submit([edit], [handle])
        return handle

    def add_robot(
        self,
        model: str,
        name: Optional[str] = None,
        *,
        at: Optional[Vector] = None,
        yaw: Optional[float] = None,
        on: Optional[Ref] = None,
        next_to: Optional[Ref] = None,
        side: Optional[str] = None,
        gap: Optional[float] = None,
    ) -> "RobotHandle":
        """Add a robot from the catalogue (or one you uploaded).

        Args:
            model: Catalog id, such as ``"franka-emika-panda"``, ``"ur5e"``,
                ``"so-101"`` or ``"par6-msg"``.
            name: Name shown in the Scene Tree.
            at: Base position ``(x, y)`` or ``(x, y, z)``.
            yaw: Base heading in degrees.
            on: Stand the base on top of this object.
            next_to: Stand it beside this object.
            side: For ``next_to``: ``"+x"``, ``"-x"``, ``"+y"`` or ``"-y"``.
            gap: For ``next_to``: metres between them (default 0.05).

        Returns:
            A [`RobotHandle`][sim2bot.handles.RobotHandle] (bound to the new
            robot when the edit or its batch is applied).
        """
        from .client import RobotInfo
        from .handles import RobotHandle

        key = f"k{next(_keys)}"
        handle = RobotHandle(self._sim, RobotInfo(index=-1, id="", name=name or model, dof=0, model=model))
        handle.key = key  # type: ignore[attr-defined]
        edit = _clean(
            {
                "op": "add",
                "type": "robot",
                "key": key,
                "model": str(model),
                "name": name,
                "at": _vector(at, "at"),
                "yaw": yaw,
                "on": _ref(on),
                "next_to": _ref(next_to),
                "side": side,
                "gap": gap,
            }
        )
        self._submit([edit], [handle])
        return handle

    def add_camera(
        self,
        name: Optional[str] = None,
        *,
        at: Vector,
        look_at: Any = None,
        fov: Optional[float] = None,
    ) -> CameraHandle:
        """Add a fixed camera at ``at``, aimed at a point or an item.

        Args:
            name: Camera name.
            at: Camera position in metres.
            look_at: What it points at: an item (or its name) or ``(x, y, z)``.
                Omitted means the scene's centre.
            fov: Vertical field of view in degrees (default 50).

        Returns:
            A [`CameraHandle`][sim2bot.scene.CameraHandle]; stream it with
            ``sim.camera(handle.stream_id)``.
        """
        handle = CameraHandle(self, {"name": name}, key=f"k{next(_keys)}")
        edit = _clean(
            {
                "op": "add",
                "type": "camera",
                "key": handle.key,
                "name": name,
                "at": _vector(at, "at"),
                "look_at": _ref(look_at),
                "fov": fov,
            }
        )
        self._submit([edit], [handle])
        return handle

    def add_light(
        self,
        kind: str = "point",
        name: Optional[str] = None,
        *,
        at: Optional[Vector] = None,
        look_at: Any = None,
        color: Any = None,
        intensity: Optional[float] = None,
    ) -> LightHandle:
        """Add a light: ``"point"``, ``"spot"``, ``"directional"`` or ``"area"``."""
        handle = LightHandle(self, {"name": name, "kind": kind}, key=f"k{next(_keys)}")
        edit = _clean(
            {
                "op": "add",
                "type": "light",
                "key": handle.key,
                "kind": str(kind),
                "name": name,
                "at": _vector(at, "at"),
                "look_at": _ref(look_at),
                "color": _color(color),
                "intensity": intensity,
            }
        )
        self._submit([edit], [handle])
        return handle

    def scatter(
        self,
        kinds: Sequence[str],
        on: Ref,
        min_gap: float = 0.03,
        seed: Optional[int] = None,
        names: Optional[Sequence[str]] = None,
    ) -> list[ObjectHandle]:
        """Spread several objects over a surface without overlap.

        Args:
            kinds: Catalog ids, one per object (repeat an id for several).
            on: The surface: a table, a box, or ``"floor"``.
            min_gap: Least distance between neighbours, in metres.
            seed: Make the layout repeatable. The report carries the seed used
                when you pass none.
            names: Optional names, one per kind.

        Raises:
            SceneError: ``no_space`` when they do not fit; the message says how
                many would.
        """
        handles = [ObjectHandle(self, {"kind": kind}, key=f"k{next(_keys)}") for kind in kinds]
        edit = _clean(
            {
                "op": "scatter",
                "kinds": [str(kind) for kind in kinds],
                "keys": [handle.key for handle in handles],
                "names": list(names) if names else None,
                "on": _ref(on),
                "min_gap": float(min_gap),
                "seed": int(seed) if seed is not None else None,
            }
        )
        self._submit([edit], handles)
        return handles

    def add_zone(
        self,
        name: Optional[str] = None,
        *,
        at: Optional[Vector] = None,
        on: Optional[Ref] = None,
        around: Optional[Ref] = None,
        size: Optional[Vector] = None,
        spawn: Optional[Sequence[Ref]] = None,
        done_when: Any = None,
        hold: float = 0.5,
        turn: Union[str, float, None] = None,
        seed: Optional[int] = None,
        yaw_deg: Optional[float] = None,
    ) -> Zone:
        """Add a spawn area, or (with ``done_when``) a goal.

        A spawn area lays out its objects anew at every
        [`Sim.reset`][sim2bot.client.Sim.reset]; a goal says when a task is
        done. The same zones as the app's Add menu › Zones.

        Args:
            name: Its name in the Scene Tree. Defaults to "Spawn area" or "Goal".
            at: Where its floor is: ``(x, y)`` on the floor, ``(x, y, z)``, or
                ``(x, y)`` on top of ``on``.
            on: Stand it on this object (a table), centred unless ``at`` says where.
            around: A goal only: wrap this object (a basket) and move with it.
            size: Width, depth and height in metres. Defaults to 0.3 × 0.3 × 0.12
                for a spawn area, 0.2 × 0.2 × 0.15 for a goal, or the object's
                own size with ``around``.
            spawn: The objects to lay out. Defaults to the free objects standing
                where the zone goes.
            done_when: Makes it a goal: the object that must be inside. A tuple
                ``(obj, "inside")`` reads the same.
            hold: A goal: seconds the object must stay inside.
            turn: A spawn area: how much an object may turn about the vertical:
                ``"any"`` (the default), ``"keep"``, or at most this many degrees
                either way.
            seed: A spawn area: the same layout at every reset. Leave it out for
                a new layout each time, from the reset's seed.
            yaw_deg: Turn the box about the vertical.

        Returns:
            The [`Zone`][sim2bot.scene.Zone].

        Raises:
            SceneError: An object that cannot be laid out (a table, a fixed
                object), an unknown object, or a zone name already taken.

        Example:
            ```python
            area = scene.add_zone("spawn area", on="table", spawn=["apple", "can"])
            goal = scene.add_zone("basket goal", around="basket", done_when="apple", hold=0.5)
            for trial in range(50):
                sim.reset(seed=trial)
                run_policy(sim)
                print(trial, goal.met)
            ```
        """
        if isinstance(done_when, (tuple, list)) and len(done_when) == 2 and done_when[1] == "inside":
            done_when = done_when[0]
        if around is not None and done_when is None:
            raise ValueError("around makes a goal: say which object must be inside with done_when=")
        params = {
            "role": "goal" if done_when is not None else "spawn",
            "name": name,
            "at": _vector(at, "at"),
            "on": _ref(on),
            "around": _ref(around),
            "size": _vector(size, "size"),
            "objects": [_ref(item) for item in spawn] if spawn is not None else None,
            "done_when": _ref(done_when),
            "hold": float(hold) if done_when is not None else None,
            "turn": turn if isinstance(turn, str) or turn is None else float(turn),
            "seed": int(seed) if seed is not None else None,
            "yaw_deg": float(yaw_deg) if yaw_deg is not None else None,
        }
        result = self._sim.request("zone.add", {key: value for key, value in params.items() if value is not None}).result
        return Zone(self, result.get("zone") or {})

    def _zone_list(self) -> list[dict]:
        return list(self._sim.request("zone.list", {}).result.get("zones") or [])

    def zones(self) -> list[Zone]:
        """Every zone in the scene, goals with their state now."""
        return [Zone(self, item) for item in self._zone_list()]

    def zone(self, ref: str) -> Zone:
        """One zone by name or id."""
        for item in self._zone_list():
            if ref in (item.get("id"), item.get("name")):
                return Zone(self, item)
        raise SceneError(f"There is no zone called {ref!r}.", code="unknown_ref")

    def remove(self, *items: Ref) -> SceneReport:
        """Remove items (handles, ids or names)."""
        return self._submit([{"op": "remove", "ref": _ref(item)} for item in items])

    # -- reading ------------------------------------------------------------------

    def _get(self) -> dict:
        return self._sim.request("scene.get", {}, timeout=30.0).result

    def _item(self, ref: Any) -> dict:
        target = _ref(ref)
        data = self._get()
        for group in ("objects", "robots", "cameras", "lights"):
            for item in data.get(group) or []:
                if target in (item.get("id"), item.get("name")):
                    return item
        raise SceneError(f"Nothing called {target!r} is in the scene.", code="unknown_ref")

    def spec(self) -> dict:
        """The current scene as a document that [`apply`][sim2bot.scene.Scene.apply] accepts.

        Positions are where things are now, so a scene that has settled reads
        back as it settled.
        """
        return dict(self._get().get("spec") or {})

    def objects(self) -> list[ObjectHandle]:
        """Every object, with live poses."""
        return [ObjectHandle(self, item) for item in self._get().get("objects") or []]

    def object(self, ref: str) -> ObjectHandle:
        """One object by name or id."""
        return ObjectHandle(self, self._item(ref))

    def cameras(self) -> list[CameraHandle]:
        return [CameraHandle(self, item) for item in self._get().get("cameras") or []]

    def lights(self) -> list[LightHandle]:
        return [LightHandle(self, item) for item in self._get().get("lights") or []]

    def describe(self) -> str:
        """A short text summary, one line per thing, for people and agents."""
        return describe_scene(self._get())

    def contacts(self, ref: Optional[Ref] = None) -> list[Contact]:
        """Pairs of things touching now, optionally only those involving ``ref``."""
        params = {"object": _ref(ref)} if ref is not None else {}
        result = self._sim.request("scene.contacts", params).result
        return [Contact.from_json(item) for item in result.get("contacts") or []]

    def settle(self, seconds: float = 1.0, threshold: float = 0.01) -> SettleReport:
        """Run the physics briefly and report what moved, fell or tipped.

        Args:
            seconds: Simulation time to run (0.05 to 10).
            threshold: Ignore movement smaller than this, in metres.

        Returns:
            A [`SettleReport`][sim2bot.scene.SettleReport]; ``report.ok`` is
            ``False`` when something fell or tipped over.

        Notes:
            If the physics was paused it is paused again afterwards.
        """
        seconds = float(seconds)
        if not math.isfinite(seconds) or not 0.05 <= seconds <= 10:
            raise ValueError("seconds must be between 0.05 and 10")
        wait = 30.0 + seconds * 20.0
        result = self._sim.request(
            "scene.settle", {"seconds": seconds, "threshold": float(threshold), "timeout": wait}, timeout=wait + 5.0
        ).result
        return SettleReport(
            seconds=float(result.get("seconds") or seconds),
            items=[
                SettledItem(
                    id=str(item.get("id") or ""),
                    name=str(item.get("name") or ""),
                    moved=float(item.get("moved") or 0.0),
                    fell=bool(item.get("fell")),
                    tipped=bool(item.get("tipped")),
                )
                for item in result.get("items") or []
            ],
        )

    def look(self, view: str = "three-quarter", width: int = 960, height: int = 600, path: Optional[str] = None) -> bytes:
        """A PNG of the whole scene from ``view``; see [`Sim.screenshot`][sim2bot.client.Sim.screenshot]."""
        return self._sim.screenshot(view=view, width=width, height=height, path=path)

    # -- saving --------------------------------------------------------------------

    def save(self, name: str) -> dict:
        """Save the scene to your account under ``name`` (a new version if it exists).

        Returns:
            ``{"name": ..., "id": ...}`` for the saved scene.
        """
        return dict(self._sim.request("scene.save", {"name": str(name)}, timeout=120.0).result)

    def open(self, name: str) -> dict:
        """Open a scene saved in your account, replacing the one on screen.

        If the scene on screen has unsaved changes, the Sim2Bot tab asks first,
        as it does when you open a scene by hand; this call waits for the
        answer and raises ``SceneError`` (``not_saved``) if it is no.
        """
        result = dict(self._sim.request("scene.open", {"name": str(name)}, timeout=120.0).result)
        self._sim._scene = None
        return result

    def saved(self) -> list[dict]:
        """Scenes saved in your account: ``name``, ``id``, ``updated``."""
        return list(self._sim.request("scene.list_saved", {}, timeout=30.0).result.get("scenes") or [])

    def export_mujoco(self, path: str) -> list[dict]:
        """Write the scene as a stock MuJoCo folder, zipped, to ``path``.

        The zip holds ``scene.xml`` and every robot package, the same as the
        app's Export for MuJoCo. Run it with
        ``python -m mujoco.viewer --mjcf="$PWD/scene.xml"`` after unzipping.

        Returns:
            Notes on anything that could not be carried over (a splat
            capture, the lighting rig); empty when everything was.
        """
        reply = self._sim.request("scene.export_mujoco", {}, timeout=180.0)
        if reply.data is None:
            raise SceneError("Sim2Bot answered the export without a file.", code="incomplete_reply")
        with open(path, "wb") as handle:
            handle.write(reply.data)
        return [dict(item) for item in reply.result.get("missing") or []]


def _fmt(values: Any) -> str:
    if not isinstance(values, list):
        return "?"
    return "(" + ", ".join(f"{float(v):.2f}" for v in values) + ")"


def describe_scene(data: dict) -> str:
    """Format a ``scene.get`` result as one line per thing."""
    lines = [f"environment: {data.get('environment') or '?'}"]
    robots = data.get("robots") or []
    lines.append(f"robots ({len(robots)}):")
    for robot in robots:
        lines.append(
            f"  {robot.get('name')}  [{robot.get('model') or '?'}]  at {_fmt(robot.get('at'))}"
            f"  yaw {float(robot.get('yaw') or 0):.0f}°  id {robot.get('id')}"
        )
    objects = data.get("objects") or []
    names = {item.get("id"): item.get("name") or item.get("label") or item.get("id") for item in objects}
    lines.append(f"objects ({len(objects)}):")
    for item in objects:
        size = item.get("size")
        parts = [
            f"  {item.get('name') or item.get('label') or item.get('id')}",
            f"[{item.get('kind')}]",
            f"at {_fmt(item.get('at'))}",
        ]
        if isinstance(size, list):
            parts.append(" × ".join(f"{float(v):.3f}" for v in size) + " m")
        if item.get("fixed"):
            parts.append("fixed")
        elif isinstance(item.get("mass"), (int, float)):
            parts.append(f"{float(item['mass']):.3g} kg")
        if item.get("on"):
            parts.append(f"on {names.get(item['on'], item['on'])}")
        parts.append(f"id {item.get('id')}")
        lines.append("  ".join(parts))
    cameras = data.get("cameras") or []
    if cameras:
        lines.append(f"cameras ({len(cameras)}):")
        for camera in cameras:
            lines.append(
                f"  {camera.get('name')}  at {_fmt(camera.get('at'))}  fov {float(camera.get('fov') or 0):.0f}°"
                f"  stream {camera.get('stream_id')}"
            )
    lights = data.get("lights") or []
    if lights:
        lines.append(f"lights ({len(lights)}):")
        for light in lights:
            lines.append(f"  {light.get('name')}  ({light.get('kind')})  at {_fmt(light.get('at'))}")
    return "\n".join(lines)


__all__ = [
    "Scene",
    "SceneReport",
    "SettleReport",
    "SettledItem",
    "Contact",
    "ObjectHandle",
    "CameraHandle",
    "LightHandle",
    "describe_scene",
]
