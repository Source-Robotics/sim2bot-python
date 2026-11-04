"""Depth and segmentation frames.

Both come from the browser's renderer, from the same viewpoint a screenshot or
a scene camera would use::

    depth = sim.depth("three-quarter")
    distances = depth.array()             # (height, width) float32, metres; 0 = nothing hit
    cloud = depth.points()                # (N, 3) camera-frame points

    seg = sim.segmentation(camera=overhead.stream_id)
    labels = seg.array()                  # (height, width) uint16; 0 = background
    apple_mask = seg.mask("apple")        # True where the apple is

``array()`` and friends need NumPy (``pip install numpy``); the raw bytes are
always available as ``data``.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Any, Optional


def _numpy() -> Any:
    try:
        import numpy  # type: ignore
    except ImportError as exc:  # pragma: no cover - dependency hint
        raise RuntimeError("This needs NumPy: pip install numpy") from exc
    return numpy


@dataclass
class DepthFrame:
    """Distance from the camera along its view axis, per pixel.

    Attributes:
        width: Pixels.
        height: Pixels.
        data: ``width × height`` little-endian float32 values in metres, row by
            row from the top; ``0.0`` where nothing was hit (sky).
        fx: Focal length in pixels (x).
        fy: Focal length in pixels (y).
        cx: Principal point x, in pixels.
        cy: Principal point y, in pixels.
    """

    width: int
    height: int
    data: bytes = field(repr=False)
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0

    def at(self, x: int, y: int) -> float:
        """Depth in metres at pixel column ``x``, row ``y`` (no NumPy needed)."""
        if not (0 <= x < self.width and 0 <= y < self.height):
            raise IndexError(f"pixel ({x}, {y}) is outside {self.width} × {self.height}")
        return struct.unpack_from("<f", self.data, 4 * (y * self.width + x))[0]

    def array(self) -> Any:
        """The frame as a ``(height, width)`` float32 NumPy array in metres."""
        np = _numpy()
        return np.frombuffer(self.data, dtype="<f4").reshape(self.height, self.width)

    def points(self, max_depth: Optional[float] = None) -> Any:
        """Camera-frame 3-D points for every pixel that hit something.

        Axes follow the usual camera convention: x right, y down, z forward,
        metres. Returns an ``(N, 3)`` float32 array.

        Args:
            max_depth: Drop points farther than this, in metres.
        """
        np = _numpy()
        depth = self.array()
        rows, cols = np.nonzero(depth > 0)
        z = depth[rows, cols]
        if max_depth is not None:
            keep = z <= max_depth
            rows, cols, z = rows[keep], cols[keep], z[keep]
        x = (cols - self.cx) * z / self.fx
        y = (rows - self.cy) * z / self.fy
        return np.stack([x, y, z], axis=1).astype("float32")


@dataclass
class SegmentationFrame:
    """Which scene item each pixel shows.

    Attributes:
        width: Pixels.
        height: Pixels.
        data: ``width × height`` little-endian uint16 labels, row by row from
            the top; ``0`` is background (floor, sky, room).
        legend: One entry per label: ``label``, ``type`` (``object`` or
            ``robot``), ``id`` and ``name``.
    """

    width: int
    height: int
    data: bytes = field(repr=False)
    legend: list[dict] = field(default_factory=list)
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0

    def label_of(self, ref: Any) -> Optional[int]:
        """The label of an item (a handle, an id or a name), or ``None`` if not in view."""
        key = getattr(ref, "id", None) or str(ref)
        for entry in self.legend:
            if key in (entry.get("id"), entry.get("name")):
                return int(entry["label"])
        return None

    def array(self) -> Any:
        """The labels as a ``(height, width)`` uint16 NumPy array."""
        np = _numpy()
        return np.frombuffer(self.data, dtype="<u2").reshape(self.height, self.width)

    def mask(self, ref: Any) -> Any:
        """A boolean ``(height, width)`` array, True where ``ref`` is visible."""
        label = self.label_of(ref)
        array = self.array()
        if label is None:
            return array != array  # all False
        return array == label

    def counts(self) -> dict[str, int]:
        """Visible pixels per item name (no NumPy needed)."""
        totals: dict[int, int] = {}
        for (value,) in struct.iter_unpack("<H", self.data):
            totals[value] = totals.get(value, 0) + 1
        names = {int(entry["label"]): str(entry.get("name") or entry.get("id")) for entry in self.legend}
        return {names.get(label, "background" if label == 0 else str(label)): count for label, count in sorted(totals.items())}


__all__ = ["DepthFrame", "SegmentationFrame"]
