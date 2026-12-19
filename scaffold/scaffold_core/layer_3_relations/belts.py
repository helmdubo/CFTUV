"""
Layer: 3 - Relations

Rules:
- One walk for every belt of panels (G0 DD-56). A rim side ends at a hinge; over it the same rim goes on into the
  next panel. What makes the steps a wall ring, a wall belt or a bevel belt is the condition of the reader.
- A line of the lattice goes on by MeshLattice.following. A row of panels also goes on where the patch behind its
  rim turns: it asks only that the pair over the hinge is STRAIGHT. How exactly a pair closes is not asked.
- A walk that does not return stays open. Choose no cut, no UV axis and no winner.
"""

from __future__ import annotations

from typing import NamedTuple

from scaffold_core.layer_1_topology.model import PatchChain
from scaffold_core.layer_3_relations.line_lattice import walks
from scaffold_core.layer_3_relations.model import RunCornerKind


class Row(NamedTuple):
    """One four-sided panel of a belt: its sides on the two rims and the hinges the walk enters and leaves by."""

    first: PatchChain
    second: PatchChain
    start: PatchChain
    end: PatchChain


class Belt(NamedTuple):
    rows: tuple[Row, ...]
    closed: bool


class Panels:
    """The sides of every loop in its order and the other side of every hinge between two patches."""

    def __init__(self, topology, relations):
        self.topology, self.twin = topology, {}
        self._lattice = relations.line_lattice
        self._use = {e.id: e.patch_chain_id for e in relations.patch_chain_directional_evidence}
        for seam in relations.patch_adjacencies.values():
            a, b = (topology.patch_chains[u] for u in (seam.first_patch_chain_id, seam.second_patch_chain_id))
            if a.orientation_sign != b.orientation_sign:
                self.twin[a.id], self.twin[b.id] = b, a

    def side(self, use: PatchChain, offset: int) -> PatchChain:
        loop = self.topology.loops[use.loop_id].patch_chain_ids
        return self.topology.patch_chains[loop[(use.position_in_loop + offset) % len(loop)]]

    def over(self, use: PatchChain) -> PatchChain | None:
        """The side this rim meets past the hinge at its end: the next side of the next panel."""
        hinge = self.twin.get(self.side(use, 1).id)
        return hinge and self.side(hinge, 1)

    def line_steps(self) -> set[tuple[str, str, str]]:
        """A side, the side its line goes on into and the hinge between them."""
        return {(self._use[a], self._use[b], hinge)
                for a, (b, hinge) in self._lattice.following.items() if hinge is not None}

    def belts(self, rails=frozenset()) -> tuple[Belt, ...]:
        """Maximal rows of distinct four-sided panels, each once. A row goes on over a hinge where both its rims go
        straight over it, and over a rail of a confirmed bevel strip, where a rim may turn."""
        top = self.topology
        straight = {(self._use[a], self._use[b], r.hinge_chain_id)
                    for found in self._lattice.node_relations.values() for r in found
                    if r.hinge_chain_id is not None and r.angle_kind is RunCornerKind.STRAIGHT
                    for a, b in ((r.first_run_id, r.second_run_id), (r.second_run_id, r.first_run_id))}
        sides = [top.patch_chains[u] for loop in top.loops.values() if len(loop.patch_chain_ids) == 4
                 for u in loop.patch_chain_ids]
        four, following = {u.id for u in sides}, {}
        for use in sides:
            onto, hinge = self.over(use), self.side(use, 1).chain_id
            if onto and onto.id in four and (hinge in rails or {
                    (use.id, onto.id, hinge), (self.side(onto, 2).id, self.side(use, 2).id, hinge)} <= straight):
                following[use.id] = onto.id
        belts, rims = [], set()
        for ids, closed in walks([u.id for u in sides], following):
            rows = tuple(Row(u, self.side(u, 2), self.side(u, -1), self.side(u, 1))
                         for u in map(top.patch_chains.get, ids))
            # The other rim of a belt walks the same panels backwards.
            if rows[0].second.id not in rims and len({r.first.patch_id for r in rows}) == len(rows) > 1:
                rims.update(ids)
                belts.append(Belt(rows, closed))
        return tuple(belts)
