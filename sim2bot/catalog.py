"""The catalogue: everything a scene can be built from."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional


@dataclass
class CatalogItem:
    """One thing that can be added to a scene.

    Attributes:
        id: What to pass to ``add_object``, ``add_robot``, ``add_light`` or
            ``clear(environment=...)``, for example ``"apple"``.
        kind: ``"object"``, ``"robot"``, ``"environment"``, ``"light"`` or
            ``"camera"``.
        name: Display name.
        categories: Gallery categories, such as ``["Food", "Fruit"]``.
        description: One line about it.
        size: Full width, depth and height in metres, for objects whose size is
            known; ``None`` otherwise.
        mass: Mass in kilograms for free objects; ``0`` or ``None`` for fixed ones.
        fixed: The object is welded to the world (a table) rather than free to fall.
        placement: Where it sensibly goes: ``"floor"``, ``"surface"``, and
            ``"container"`` when other objects can go inside it.
        source: ``"built-in"`` or ``"yours"`` (uploaded to your library).
        license: SPDX licence id, when recorded.
    """

    id: str
    kind: str
    name: str = ""
    categories: list[str] = field(default_factory=list)
    description: str = ""
    size: Optional[tuple[float, float, float]] = None
    mass: Optional[float] = None
    fixed: bool = False
    placement: list[str] = field(default_factory=list)
    source: str = "built-in"
    license: str = ""
    raw: dict = field(default_factory=dict, repr=False)

    @classmethod
    def from_json(cls, data: dict) -> "CatalogItem":
        size = data.get("size")
        return cls(
            id=str(data.get("id") or ""),
            kind=str(data.get("kind") or ""),
            name=str(data.get("name") or ""),
            categories=[str(item) for item in data.get("categories") or []],
            description=str(data.get("description") or ""),
            size=tuple(float(v) for v in size) if isinstance(size, list) and len(size) == 3 else None,  # type: ignore[arg-type]
            mass=float(data["mass"]) if isinstance(data.get("mass"), (int, float)) else None,
            fixed=bool(data.get("fixed")),
            placement=[str(item) for item in data.get("placement") or []],
            source=str(data.get("source") or "built-in"),
            license=str(data.get("license") or ""),
            raw=dict(data),
        )

    def describe(self) -> str:
        """One line: id, size and mass, as an agent would want to read it."""
        parts = [f"{self.id} ({self.kind})"]
        if self.size:
            parts.append(" × ".join(f"{v:.3f}" for v in self.size) + " m")
        if self.mass:
            parts.append(f"{self.mass:.3g} kg")
        if self.fixed:
            parts.append("fixed")
        if self.placement:
            parts.append("/".join(self.placement))
        return "  ".join(parts)


__all__ = ["CatalogItem"]
