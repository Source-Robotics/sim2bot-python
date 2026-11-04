"""Name matching for "did you mean" suggestions."""

from __future__ import annotations

from typing import Iterable


def _distance(a: str, b: str) -> int:
    """Edit distance where swapping two neighbouring letters counts as one edit."""
    if a == b:
        return 0
    if not a:
        return len(b)
    if not b:
        return len(a)
    rows = [[j if i == 0 else i if j == 0 else 0 for j in range(len(b) + 1)] for i in range(len(a) + 1)]
    for i in range(1, len(a) + 1):
        for j in range(1, len(b) + 1):
            cost = 0 if a[i - 1] == b[j - 1] else 1
            best = min(rows[i - 1][j] + 1, rows[i][j - 1] + 1, rows[i - 1][j - 1] + cost)
            if i > 1 and j > 1 and a[i - 1] == b[j - 2] and a[i - 2] == b[j - 1]:
                best = min(best, rows[i - 2][j - 2] + 1)
            rows[i][j] = best
    return rows[-1][-1]


def closest(name: str, candidates: Iterable[str], limit: int = 3) -> list[str]:
    """Candidates that look like ``name``, best first.

    A candidate qualifies when it contains the name (or the other way round), or
    is within an edit distance of about a third of its length.
    """
    needle = name.strip().lower()
    scored: list[tuple[int, str]] = []
    seen: set[str] = set()
    for candidate in candidates:
        if candidate in seen:
            continue
        seen.add(candidate)
        hay = candidate.lower()
        if not needle:
            continue
        # A fragment counts ("panda" finds franka-emika-panda), not a scrap.
        shorter, longer = min(len(hay), len(needle)), max(len(hay), len(needle))
        if (needle in hay or hay in needle) and (shorter >= 4 or (shorter >= 3 and shorter / longer >= 0.5)):
            scored.append((0, candidate))
            continue
        distance = _distance(needle, hay)
        if distance <= max(1, -(-len(hay) // 3)):
            scored.append((distance, candidate))
    scored.sort(key=lambda item: (item[0], len(item[1])))
    return [candidate for _, candidate in scored[:limit]]


__all__ = ["closest"]
