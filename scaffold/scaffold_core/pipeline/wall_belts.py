"""
Layer: pipeline

Rules:
- Walk the walls over the exterior contacts with a line that goes on over both ends.
- Measure interior stations of paired wall cycles before constructing any quilt.
- A user's cut of a hinge or a contact opens that seam too. The rest of the belt stays as it is without it.
- Verify the chosen opening, the user's cuts and both wall paths on the assembled tree. The inner ring
  has one opening of its own, or may have none where the user cuts it.
"""

from collections import defaultdict
from dataclasses import dataclass
from math import isclose, isfinite

from scaffold_core.constants import DEFAULT_FLOAT_EPSILON
from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.layer_2_geometry.measures import RESIDUAL_TOLERANCE_PER_SPAN, dot
from scaffold_core.layer_3_relations.belts import Panels
from scaffold_core.layer_3_relations.line_lattice import walks
from scaffold_core.layer_3_relations.model import DihedralKind
from scaffold_core.layer_5_runtime.islands import seam_rigidity
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.pipeline.loop_outline import projected_winding
from scaffold_core.pipeline.seam_plan import SeamProposal, framed_patch_ids, proposal_scope
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.user_filters.model import PatchClass, SeamDirective, SeamDirectiveKind


@dataclass(frozen=True)
class WallBelt:
    members: frozenset[str]
    rails: frozenset[str]
    cut: str
    contacts: frozenset[str]
    inner_members: frozenset[str]
    inner_rails: frozenset[str]


def _cycles(context, vertical, winding, structure):
    """Closed belts of walls over upright hinges with a line of the lattice going on over both their ends."""
    top, relations = context.topology_snapshot, context.relation_snapshot
    panels = Panels(top, relations)
    steps = panels.line_steps()
    # Only a single, complete surface line on *both* occurrences can
    # bridge a local angular defect. Chord straightness alone is insufficient.
    lines = {use.id for loop in structure.loops for use, line in zip(loop.uses, loop.surface_lines) if line
             and use.patch_id in vertical and winding[use.loop_id] == "POSITIVE"}

    def upright(u):
        v = panels.twin.get(u.id)
        if v is None or not {u.id, v.id} <= lines or u.start_vertex_id == u.end_vertex_id or not all(
                (panels.side(a, -1).id, panels.side(b, 1).id, u.chain_id) in steps for a, b in ((u, v), (v, u))):
            return False
        up = context.filter_snapshot.options.world_up
        rises = [dot(up, s.direction) for s in context.geometry_facts.chain_facts[u.chain_id].segments]
        return all(x > 0 for x in rises) or all(x < 0 for x in rises)

    doors = defaultdict(list)
    for seam in relations.patch_adjacencies.values():
        u = top.patch_chains[seam.first_patch_chain_id]
        if upright(u):
            for door in (u, panels.twin[u.id]):
                doors[door.patch_id].append(door.id)
    # A wall is left by the one of its two hinges it was not entered by, however many sides its rims have.
    into = {a: b for pair in doors.values() if len(pair) == 2 for a, b in (pair, pair[::-1])}
    following = {a: out for a in into if (out := into.get(panels.twin[a].id))}
    found = set()
    for ids, closed in walks(into, following):
        belt = [top.patch_chains[u] for u in ids]
        if closed and len(belt) > 2 and (rails := frozenset(u.chain_id for u in belt)) not in found:
            found.add(rails)  # both directions around one belt cross the same hinges
            yield frozenset(u.patch_id for u in belt), rails


def _defects(context, seams):
    """G2 angle defects at internal stations only. Never infer one from an end corner."""
    samples = {}
    for vid, facts in context.geometry_facts.vertex_facts.items():
        for source in context.topology_snapshot.vertices[vid].source_vertex_ids:
            if facts.is_boundary or source in samples or not isfinite(facts.angle_defect):
                samples[source] = None
            else:
                samples[source] = abs(facts.angle_defect)
    defects = {}
    for k in seams:
        run = context.geometry_facts.chain_facts[k].source_vertex_run
        values = [samples.get(v) for v in run[1:-1]]
        if None not in values:
            defects[k] = max(values, default=0.)
    return defects


def _reveals(top, seams, winding, members, inner):
    """A reveal on two opposing window contours must not bridge their rings."""
    edges = defaultdict(lambda: defaultdict(set))
    walls = members | inner
    for k, a in seams.items():
        u, v = top.patch_chains[a.first_patch_chain_id], top.patch_chains[a.second_patch_chain_id]
        for wall, peer in ((u, v), (v, u)):
            if (peer.patch_id not in walls and winding.get(wall.loop_id) == "NEGATIVE"
                    and winding.get(peer.loop_id) == "POSITIVE"):
                edges[peer.loop_id][wall.patch_id].add(k)
    return {k for neighbours in edges.values() if members.intersection(neighbours)
            for p in inner.intersection(neighbours) for k in neighbours[p]}


def wall_proposals(context: PipelineContext, *, structure=None, rigidity=None):
    """Pair convex and concave rings independently at their opening contacts."""
    fs, top = context.filter_snapshot, context.topology_snapshot
    if not fs or not fs.patch_classes:
        return
    vertical = {p.patch_id for p in fs.patch_classes if p.patch_class is PatchClass.VERTICAL and not p.is_bevel}
    seams = {a.chain_id: a for a in context.relation_snapshot.patch_adjacencies.values()}
    existing = {d.chain_id for d in fs.directives}
    taken = {d.chain_id for d in fs.directives if not d.by_user}  # a user's cut takes no belt away
    bridges = [a for k, a in seams.items() if k not in taken and {a.first_patch_id, a.second_patch_id} <= vertical
               and all(len(top.patches[p].loop_ids) > 1 for p in (a.first_patch_id, a.second_patch_id))]
    if not bridges:
        return
    defects = _defects(context, seams)
    noisy = {k for k, value in defects.items() if value > RESIDUAL_TOLERANCE_PER_SPAN}
    if not noisy:
        return
    winding = {l.id: projected_winding(context, l) for l in top.loops.values() if l.patch_id in vertical}
    contacts = [(a.first_patch_id, a.second_patch_id) for a in bridges if a.chain_id in defects and a.chain_id not in noisy
                if all(winding[top.patch_chains[u].loop_id] == "NEGATIVE"
                       for u in (a.first_patch_chain_id, a.second_patch_chain_id))]
    if not contacts:
        return
    unique = {p for p in vertical if sum(winding[k] == "POSITIVE" for k in top.patches[p].loop_ids) == 1}
    outer, inner = [], []
    if structure is None:
        structure = inspect_chain_structure(context)
    for ps, ks in _cycles(context, unique, winding, structure):
        if not ks <= defects.keys() or ks & taken:
            continue
        kinds = {seams[k].dihedral_kind for k in ks}
        if kinds == {DihedralKind.CONVEX} and ks & noisy:
            outer.append((ps, ks))
        if kinds == {DihedralKind.CONCAVE} and not ks & noisy:
            inner.append((ps, ks))
    candidates = [(ps, ks, target, other) for ps, ks in outer for target, other in inner
                  if any((a in ps and b in target) or (b in ps and a in target) for a, b in contacts)]
    requested = {d.chain_id for d in fs.directives if d.kind is SeamDirectiveKind.JOIN}
    for members, rails, target, other in candidates:
        peak = max(defects[k] for k in rails)
        openings = [k for k in rails if isclose(defects[k], peak, rel_tol=DEFAULT_FLOAT_EPSILON)]
        if len(openings) != 1:
            continue
        cut, = openings
        incident = {k for k, a in seams.items() if members.intersection((a.first_patch_id, a.second_patch_id))}
        # A reveal already blocked by interior curvature has no alternative attachment.
        incident.update(k for k in _reveals(top, seams, winding, members, target)
                        if k in defects and k not in noisy)
        if requested & incident:
            continue
        belt = WallBelt(members, rails, cut, frozenset(incident - rails), target, other)
        scope = proposal_scope(top, "WALL_BELT", members | target, incident | other)
        joins = rails - {cut}
        directives = tuple(SeamDirective(k, a.first_patch_id, a.second_patch_id,
                                         SeamDirectiveKind.JOIN if k in joins else SeamDirectiveKind.SPLIT,
                                         "Paired wall belt")
                           for k, a in seams.items() if k in incident and k not in existing)
        # Joining separate frames across a damaged hinge cannot depend on
        # whether a flexible neighbour has already acquired a frame. A fully
        # flexible wall still requires the post-fill wall-belt verification.
        failed = tuple(sorted(joins & noisy))
        if failed:
            if len(members & framed_patch_ids(seam_rigidity(context) if rigidity is None else rigidity, structure)) < 2:
                failed = ()
        refusal = Diagnostic(
            "WALL_BELT_ANGLE_DEFECT", DiagnosticSeverity.INFO,
            "The proposed opening leaves an angular defect on a required stitch.",
            "pipeline.wall_belts", tuple(sorted(members)),
            {"cut": cut, "blocked_rails": failed, "defects": tuple(defects[k] for k in failed)},
        ) if failed else None
        yield SeamProposal(scope, directives, belt, refusal=refusal)


def _arcs(assembly, members, rails, cuts):
    """The quilts of a ring cut at these hinges, or none where a wall is in no quilt, or the quilts are not sewn at
    exactly the other hinges, each in the quilt of both its walls. Patches outside the ring may join two arcs."""
    quilts = [q for q in assembly.islands if members.intersection(q.patch_ids)]
    sewn = {k: q.patch_ids for q in quilts for k in q.stitched_chain_ids if k in rails}
    if not members <= assembly.island_by_patch_id.keys() or sewn.keys() != rails - cuts or any(
            not {d.first_patch_id, d.second_patch_id}.issubset(sewn[d.chain_id])
            for d in assembly.decisions if d.chain_id in sewn):
        return []
    return quilts


def wall_belt_islands(belts, assembly) -> frozenset[str]:
    if not belts:
        return frozenset()
    accepted = {d.chain_id for d in assembly.decisions if d.accepted}
    refused = {d.chain_id for d in assembly.decisions if not d.accepted}
    asked = {d.chain_id for d in assembly.decisions if d.directive and d.directive.by_user}
    ids = set()
    for belt in belts:
        cuts = belt.rails & asked | {belt.cut}
        joins = belt.rails - cuts
        quilts = _arcs(assembly, belt.members, belt.rails, cuts)
        if len(quilts) != len(cuts) or any(not belt.members.issuperset(q.patch_ids)
                                           or not joins.issuperset(q.stitched_chain_ids) for q in quilts):
            raise ValueError("WALL_BELT_MEMBERSHIP")
        if (accepted & belt.rails != joins or accepted & belt.contacts
                or not belt.contacts <= refused or not cuts <= refused):
            raise ValueError("WALL_BELT_STITCH_DELTA")
        wanted, opened = belt.inner_rails & asked, belt.inner_rails - accepted
        if (not opened or not wanted <= opened or len(opened - wanted) > 1
                or not _arcs(assembly, belt.inner_members, belt.inner_rails, opened)):
            raise ValueError("WALL_BELT_PARTNER")
        ids.update(q.id for q in quilts)
    return frozenset(ids)
