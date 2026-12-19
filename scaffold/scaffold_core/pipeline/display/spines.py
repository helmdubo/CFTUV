"""
Layer: pipeline display

Rules:
- A spine goes on where the line of the lattice does (MeshLattice.following) across a straight hinge with an exact
  closure, and, as the line does not, where the patch behind the two sides turns: a spine is a row of patches, and
  the row of a window reveal returns whatever wall lies behind it.
- A perpendicular side can be a rib of another path and have its own path.
- Keep cycles and surface lines without a common plane. Choose no cut or UV axis.
"""

from collections import defaultdict
from dataclasses import dataclass

from scaffold_core.layer_1_topology.model import PatchChain
from scaffold_core.layer_3_relations.chain_plane import ChainPlane, measure_chain_plane
from scaffold_core.layer_3_relations.chain_refinement import BoundaryLines
from scaffold_core.layer_3_relations.model import PatchChainSpan, RunCornerKind


@dataclass(frozen=True)
class SurfaceSpine:
    uses: tuple[PatchChain, ...]
    ribs: tuple[PatchChain, ...]
    plane: ChainPlane
    status: str
    member_spans: tuple[PatchChainSpan | None, ...] = ()
    rib_spans: tuple[PatchChainSpan | None, ...] = ()

    def portions(self, ribs=False):
        uses, spans = (self.ribs, self.rib_spans) if ribs else (self.uses, self.member_spans)
        return zip(uses, spans or (None,) * len(uses), strict=True)

    @property
    def straighten_candidate(self) -> bool:
        """An open common-plane path. A cut or a solver constraint is a later decision."""
        return (self.status in ("SINGLE", "OPEN") and self.plane.status in ("PLANAR", "COLLINEAR")
                and (bool(self.member_spans) or self.uses[0].start_vertex_id != self.uses[-1].end_vertex_id))


def _perpendicular(border, use, span):
    """Only adjacent measured intervals can form a rib inside one border."""
    spans = border.spans[use.id]
    for a, b in zip(spans, spans[1:]):
        if not a.directional_evidence_ids or not b.directional_evidence_ids:
            continue
        corner = border.corners.get((a.directional_evidence_ids[-1], b.directional_evidence_ids[0]))
        if not corner or corner.kind is not RunCornerKind.RIGHT:
            continue
        if a.directional_evidence_ids[-1] == span.directional_evidence_ids[-1]:
            other = border.line(use, b, 0, True)
        elif b.directional_evidence_ids[0] == span.directional_evidence_ids[0]:
            other = border.line(use, a, -1, True)
        else:
            continue
        if other:
            yield other[0]


def surface_spines(context, structure) -> tuple[SurfaceSpine, ...]:
    """Maximal one-to-one walks over the links of the structure."""
    linear = {u.id: u for loop in structure.loops for u, line in zip(loop.uses, loop.surface_lines) if line}
    border = BoundaryLines(context.relation_snapshot)
    following, ribs = {}, defaultdict(dict)
    # The graph is over intervals. Two ends of a mixed border must never
    # connect just because their parent occurrence is the same.
    lines = {(u.id, ()): (u, None) for u in linear.values()}

    def key(use, span):
        return use.id, span.key if span else ()

    for link in structure.links:
        a, b = link.before, link.after
        x, y = key(a, link.before_span), key(b, link.after_span)
        if link.status == "CONTINUES":
            following[x] = y
            lines[x], lines[y] = (a, link.before_span), (b, link.after_span)
        elif link.status == "ORTHOGONAL" and link.hinge is None:
            ribs[x][y] = b, link.after_span
            ribs[y][x] = a, link.before_span

    spines, seen = [], set()
    followed = set(following.values())
    # Source order only rotates the presentation of a closed path. It cannot open it.
    for start in (*(k for k in lines if k not in followed), *lines):
        if start in seen:
            continue
        ids = []
        cursor = start
        while cursor not in seen:
            seen.add(cursor)
            ids.append(cursor)
            cursor = following.get(cursor)
            if cursor is None:
                break
        path, parts = zip(*(lines[uid] for uid in ids))
        members = set(ids)
        sides = {k: side for uid in ids for k, side in ribs[uid].items() if k not in members}
        for use, span in zip(path, parts):
            if span:
                for rib in _perpendicular(border, use, span):
                    if key(use, rib) not in members:
                        sides[key(use, rib)] = use, rib
        closed = cursor == start or (len(path) == 1 and path[0].start_vertex_id == path[0].end_vertex_id)
        status = "CLOSED" if closed else "SINGLE" if len(ids) == 1 else "OPEN"
        rib_uses = tuple(u for u, _ in sides.values())
        rib_parts = tuple(z for _, z in sides.values())
        spines.append(SurfaceSpine(path, rib_uses, measure_chain_plane(context, path, parts), status,
                                   member_spans=parts if any(parts) else (),
                                   rib_spans=rib_parts if any(rib_parts) else ()))
    return tuple(spines)
