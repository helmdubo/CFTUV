"""
Layer: pipeline

Rules:
- A through opening is a closed belt of reveals with a bevel strip between every two of them. Over the strips laid
  along them its two rims face two whole inner contours of different patches. Observation only, no join policy.
"""

from dataclasses import dataclass

from scaffold_core.layer_1_topology.model import Patch, PatchChain
from scaffold_core.layer_3_relations.belts import Belt


@dataclass(frozen=True)
class BeltOpening:
    """In belt order, each reveal connects the two facing uses of its pair of sides."""

    belt: Belt
    status: str
    centers: tuple[str, ...] = ()
    reveals: tuple[Patch, ...] = ()
    sides: tuple[tuple[PatchChain, PatchChain], ...] = ()


def _facing(panels, rim, strips):
    """The uses a rim faces over the strips laid along it, when they are one whole loop."""
    uses = []
    for use in rim:
        rail = panels.twin.get(use.id)
        far = rail is not None and rail.patch_id in strips and panels.twin.get(panels.side(rail, 2).id)
        if not far:
            return ()
        uses.append(far)
    loop = panels.topology.loops[uses[0].loop_id].patch_chain_ids
    return tuple(uses) if len(uses) == len(loop) and {u.id for u in uses} == set(loop) else ()


def belt_openings(panels, belts, strips, enclosures) -> tuple[BeltOpening, ...]:
    """One observation per closed belt that alternates reveals and strips. enclosures: the inner contours by rim."""
    found, inner = [], {loop for loops in enclosures.values() for loop in loops}
    for belt in belts:
        laid = [r.first.patch_id in strips for r in belt.rows]
        if not belt.closed or any(a == b for a, b in zip(laid, laid[1:] + laid[:1])):
            continue
        rows = [r for r, strip in zip(belt.rows, laid) if not strip]
        rims = [_facing(panels, rim, strips) for rim in zip(*((r.first, r.second) for r in rows))]
        if not all(rims):
            found.append(BeltOpening(belt, "NO_FACING_CONTOUR"))
            continue
        centers = tuple(rim[0].loop_id for rim in rims)
        if rims[0][0].patch_id == rims[1][0].patch_id or not inner.issuperset(centers):
            found.append(BeltOpening(belt, "NOT_INNER_CONTOUR", centers))
            continue
        found.append(BeltOpening(belt, "THROUGH_OPENING", centers,
                                 tuple(panels.topology.patches[r.first.patch_id] for r in rows), tuple(zip(*rims))))
    return tuple(found)
