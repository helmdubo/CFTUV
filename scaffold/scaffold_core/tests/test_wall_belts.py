"""
Layer: tests

Rules:
- Two shells with a common sill test both G3 ring evidence and actual G5 stitches.
- Exercise rejection without depending on a field capture.
"""

from collections import Counter
from dataclasses import replace
from itertools import combinations, product
from math import cos, pi, sin
from unittest.mock import patch

import pytest

from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
from scaffold_core.layer_3_relations.model import DihedralKind
from scaffold_core.layer_5_runtime.islands import Island, build_islands
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.loop_outline import projected_winding
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.pipeline.wall_belts import _cycles, wall_belt_islands, wall_proposals
from scaffold_core.tests.fixtures.planning import measured, plan_quilts, plan_wall_belts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_lattice_invariance import without_step
from scaffold_core.tests.test_seam_plan import _belt
from scaffold_core.user_filters.model import RULE_USER_CUT, FilterOptions, SeamDirective, SeamDirectiveKind


def _walls(*, offsets=(.01, .02, .03, .04), bridge=True, recess=True, reverse=False, reveal=False, stack=False,
           lip=()):
    points, faces, seams = {}, [], []
    for side, size in (("a", 4.), ("b", 3.)):
        for i, (x, y) in enumerate(((-1, -1), (1, -1), (1, 1), (-1, 1))):
            for j in range(3):
                r = size + (offsets[i] if side == "a" and j == 1 else 0.)
                points[f"{side}{i}{j}"] = (r * x, r * y, 2. * j)
                if j:
                    seams.append((f"{side}{i}{j-1}", f"{side}{i}{j}"))
        for i in range(4):
            a, b = side + str(i), side + str((i + 1) % 4)
            rows = [(a+"0", b+"0", b+"1", a+"1"), (a+"1", b+"1", b+"2", a+"2")]
            if lip and a == "a2":
                keys = tuple(f"lip{j}" for j in range(len(lip)))
                points.update((key, (x, size, z)) for key, (x, z) in zip(keys, lip))
                rows[1] = (*rows[1][:-1], *keys, a+"2")
            if i == 0 or (recess and i == 2 and side == "a"):
                boundary = (a+"0", b+"0", b+"1", b+"2", a+"2", a+"1")
                rim = [side + ("w" if i == 0 else "x") + str(j) for j in range(6)]
                for k, (x, z) in zip(rim, ((-1, 1), (1, 1), (1, 2), (1, 3), (-1, 3), (-1, 2))):
                    points[k] = (x, -size, z) if i == 0 else (-x, size + .5, z)
                rows = [(boundary[j-1], boundary[j], rim[j], rim[j-1]) for j in range(6)]
            faces.extend(f if side == "a" else f[::-1] for f in rows)
    if bridge:
        faces.append(("aw0", "aw1", "bw1", "bw0"))
        seams.append(("bw0", "bw1"))
    if reveal:
        faces.append(("aw1", "aw2", "bw2", "bw1"))
        seams.extend((("aw1", "aw2"), ("bw1", "bw2"), ("aw1", "bw1")))
    if stack:  # four more walls on top of the inner ring
        for i in range(4):
            a, b, c, d = f"b{i}2", f"b{(i + 1) % 4}2", f"c{(i + 1) % 4}", f"c{i}"
            points[d] = (*points[a][:2], 6.)
            faces.append((d, c, b, a))
            seams.extend(((a, d), (a, b)))
    if reverse:
        faces.reverse()
    source = _mesh("rings", points, faces, seams)
    features = run_pass_2_features(run_pass_1_relations(run_pass_0(source)))
    return run_pass_3_filters(features, FilterOptions((0., 0., 1.)))


def _single_defect(**options):
    # A cut through the only damaged hinge leaves a checkable three-seam path.
    return _walls(offsets=(.04, 0., 0., 0.), recess=False, **options)


@pytest.mark.parametrize("reverse", [False, True])
def test_separate_the_damaged_ring_only(reverse):
    c = _single_defect(reverse=reverse)
    trial, belts = plan_wall_belts(c)
    belt, = belts
    assert c.topology_snapshot is trial.topology_snapshot
    assert not c.filter_snapshot.directives
    assert len(belt.members) == len(belt.rails) == 4
    assert c.geometry_facts.chain_facts[belt.cut].source_vertex_run[1] == "a01"
    assert len(belt.contacts) == 1
    assert {d.chain_id for d in trial.filter_snapshot.directives} == belt.rails | belt.contacts
    assert {d.chain_id for d in trial.filter_snapshot.directives
            if d.kind is SeamDirectiveKind.JOIN} == belt.rails - {belt.cut}
    result = build_islands(trial, *measured(trial))
    assert len(result.islands) == 2
    accepted = {d.chain_id for d in result.decisions if d.accepted}
    assert accepted & belt.rails == belt.rails - {belt.cut}
    assert not accepted & belt.contacts
    assert len(belt.inner_rails - accepted) == 1
    island, = wall_belt_islands(belts, result)
    assert set(result.island_by_patch_id[p] for p in belt.members) == {island}
    assert wall_belt_islands((), result) == frozenset()


@pytest.mark.parametrize("options", [{"bridge": False}, {"offsets": (0.,) * 4}])
def test_no_opening_or_an_intact_ring_needs_no_inspection(options):
    c = _walls(**options)
    assert plan_wall_belts(c) == (c, ()) and not list(wall_proposals(c, None))  # the structure is not read


def test_no_arbitrary_cut_when_defects_tie():
    c = _walls(offsets=(.01,) * 4)
    assert plan_wall_belts(c) == (c, ())


def test_a_line_that_stops_at_the_cut_hinge_or_protecting_a_contact_abstains():
    c = _single_defect()
    trial, (belt,) = plan_wall_belts(c)
    following = c.relation_snapshot.line_lattice.following
    missing = without_step(c, next(a for a, (_, hinge) in following.items() if hinge == belt.cut))
    assert plan_wall_belts(missing) == (missing, ())
    d = next(d for d in trial.filter_snapshot.directives if d.chain_id in belt.contacts)
    protected = replace(d, kind=SeamDirectiveKind.JOIN, rule="explicit attachment")
    directed = replace(c, filter_snapshot=replace(c.filter_snapshot, directives=(protected,)))
    assert plan_wall_belts(directed) == (directed, ())


@pytest.mark.parametrize("offsets", [(.01, .02, .03, .04), (.002, .004, 0., .006)])
def test_opening_must_remove_all_required_hinge_defects(offsets):
    c = _walls(offsets=offsets)
    plan, belts = plan_wall_belts(c)
    assert not belts and plan.filter_snapshot.directives == c.filter_snapshot.directives
    refusal, = [d for d in plan.filter_snapshot.diagnostics if d.code == "WALL_BELT_ANGLE_DEFECT"]
    assert c.geometry_facts.chain_facts[refusal.evidence["cut"]].source_vertex_run[1] == "a31"
    assert len(refusal.evidence["blocked_rails"]) == sum(v > 0 for v in offsets) - 1
    decisions = {d.chain_id: d for d in build_islands(plan, *measured(plan)).decisions}
    assert all(not decisions[k].accepted for k in refusal.evidence["blocked_rails"])
    if 0. in offsets:
        clean, = (k for k in decisions if c.geometry_facts.chain_facts[k].source_vertex_run[1] == "a21")
        assert decisions[clean].accepted


def test_a_broken_ring_cannot_turn_a_curved_use_into_a_straight_support():
    from scaffold_core.layer_3_relations.model import PatchChainShapeKind
    c = _single_defect()
    _, (belt,) = plan_wall_belts(c)
    rel = c.relation_snapshot
    shapes = list(rel.patch_chain_shape_relations)
    i = next(i for i, s in enumerate(shapes) if s.chain_id in belt.rails and s.chain_id != belt.cut)
    shapes[i] = replace(shapes[i], kind=PatchChainShapeKind.SURFACE_CURVE)
    c = replace(c, relation_snapshot=replace(rel, patch_chain_shape_relations=tuple(shapes)))
    assert plan_wall_belts(c) == (c, ())


def test_an_actual_rigid_overlap_refusal_prevents_acceptance():
    # A genuinely straight hinge at a2. Carry the same proposed joins onto
    # a panel whose top lip wraps around the hinge into its neighbour.
    options = dict(recess=False, offsets=(.04, 0., 0., 0.))
    c = _walls(**options, lip=tuple((i - 3.5, 4.) for i in range(8)))
    trial, belts = plan_wall_belts(c)
    assert wall_belt_islands(belts, build_islands(trial, *measured(trial)))
    altered = _walls(**options, lip=((2., 4.), (2., 5.), (5., 5.), (5., 3.),
                                     (4.5, 3.), (4.5, 4.5), (3., 4.5), (3., 4.)))
    assert altered.topology_snapshot.chains == trial.topology_snapshot.chains
    solved = build_islands(replace(altered, filter_snapshot=trial.filter_snapshot), *measured(altered))
    refused, = (d for d in solved.decisions if d.reason == "would overlap the island")
    assert refused.directive.kind is SeamDirectiveKind.JOIN and refused.overlap_checked
    assert set(refused.overlap_patch_ids) == {refused.first_patch_id, refused.second_patch_id}
    with pytest.raises(ValueError, match="WALL_BELT_MEMBERSHIP"):
        wall_belt_islands(belts, solved)


def test_inconsistent_assembly_or_a_broken_partner_rejects_the_trial():
    trial, belts = plan_wall_belts(_single_defect())
    belt, = belts
    assembly = build_islands(trial, *measured(trial))
    contact = next(iter(belt.contacts))
    changed = tuple(replace(d, accepted=True) if d.chain_id == contact else d for d in assembly.decisions)
    with pytest.raises(ValueError, match="WALL_BELT_STITCH_DELTA"):
        wall_belt_islands(belts, replace(assembly, decisions=changed))
    changed = tuple(replace(d, accepted=False) if d.chain_id in belt.inner_rails else d for d in assembly.decisions)
    with pytest.raises(ValueError, match="WALL_BELT_PARTNER"):
        wall_belt_islands(belts, replace(assembly, decisions=changed))


def test_recognition_uses_g2_internal_stations_before_assembly():
    context = _walls()
    with patch("scaffold_core.layer_5_runtime.islands.build_islands", side_effect=AssertionError), \
            patch("scaffold_core.layer_5_runtime.pins.run_skeleton_solve", side_effect=AssertionError):
        band = next(wall_proposals(context, inspect_chain_structure(context))).evidence
    geometry = context.geometry_facts
    vertices = dict(geometry.vertex_facts)
    key, = (vid for vid, v in context.topology_snapshot.vertices.items() if "a31" in v.source_vertex_ids)
    vertices[key] = replace(vertices[key], angle_defect=0.)
    revised = replace(context, geometry_facts=replace(geometry, vertex_facts=vertices))
    other = next(wall_proposals(revised, inspect_chain_structure(revised))).evidence
    assert band.cut != other.cut
    assert geometry.chain_facts[other.cut].source_vertex_run[1] == "a21"


def test_two_convex_cycles_do_not_prove_an_inner_and_outer_wall():
    c = _single_defect()
    rel = c.relation_snapshot
    seams = {k: replace(a, dihedral_kind=DihedralKind.CONVEX) for k, a in rel.patch_adjacencies.items()}
    revised = replace(c, relation_snapshot=replace(rel, patch_adjacencies=seams))
    assert plan_wall_belts(revised) == (revised, ())


def test_an_explicit_cut_of_the_only_opening_prevents_a_proposal():
    c = _single_defect()
    plan, (belt,) = plan_wall_belts(c)
    cut, = (d for d in plan.filter_snapshot.directives if d.chain_id in belt.contacts)
    explicit = replace(c, filter_snapshot=replace(c.filter_snapshot, directives=(cut,)))
    assert plan_wall_belts(explicit) == (explicit, ())


OUTER, INNER = ("a0", "a1", "a2", "a3"), ("b0", "b1", "b2", "b3")
# The damaged hinge is a0: there the outer ring opens by itself.
USER_CUTS = (*((k,) for k in OUTER + INNER), OUTER, INNER, *product(OUTER, INNER))


def _names(context):
    """The seams by the corner they stand on, the bridge as "bw". The wall a1 runs from the hinge a1 to the hinge a2."""
    runs, sides = context.geometry_facts.chain_facts, context.relation_snapshot.patch_adjacencies.values()
    seams = {runs[a.chain_id].source_vertex_run[0][:2]: a for a in sides}
    assert seams.keys() == {*OUTER, *INNER, "bw"}
    ends = {name: {a.first_patch_id, a.second_patch_id} for name, a in seams.items()}
    walls = {p: ring[i] for ring in (OUTER, INNER) for i in range(4) for p in ends[ring[i]] & ends[ring[(i + 1) % 4]]}
    assert len(walls) == 8
    return {name: a.chain_id for name, a in seams.items()}, walls


def _asked(context, chains, kind=SeamDirectiveKind.SPLIT, rule=RULE_USER_CUT):
    seams = {a.chain_id: a for a in context.relation_snapshot.patch_adjacencies.values()}
    word = tuple(SeamDirective(k, seams[k].first_patch_id, seams[k].second_patch_id, kind, rule) for k in chains)
    return replace(context, filter_snapshot=replace(context.filter_snapshot, directives=word))


def _planned(context):
    plan = plan_quilts(context)
    solve_quilts(plan, structural_rows=True)
    belt, = (p.evidence for p in plan.accepted if p.scope.kind == "WALL_BELT")
    word = context.filter_snapshot.directives
    assert tuple(d for d in plan.context.filter_snapshot.directives if d.chain_id in {w.chain_id for w in word}) == word
    return plan, belt, {d.chain_id: d for d in plan.topology.assembly.decisions}


def _arcs(ring, cuts):
    """The walls between one cut of a ring and the next."""
    at = [i for i, name in enumerate(ring) if name in cuts]
    return {frozenset(ring[j % 4] for j in range(a, b)) for a, b in zip(at, at[1:] + [at[0] + 4])}


@pytest.mark.parametrize("reverse", [False, True])
def test_a_cut_of_the_user_opens_its_hinge_and_changes_nothing_else_of_the_belt(reverse):
    context = _single_defect(reverse=reverse)
    seams, walls = _names(context)
    _, own_belt, own = _planned(context)
    own_inner, = (name for name in INNER if not own[seams[name]].accepted)
    assert len(USER_CUTS) == 26
    for names in USER_CUTS:
        plan, belt, decisions = _planned(_asked(context, map(seams.get, names)))
        assert belt == own_belt and decisions.keys() == own.keys()
        inner = set(names) & set(INNER)  # there the inner ring is open, else where it opens by itself
        cuts = {"a0", *names} | (inner or {own_inner})
        assert {name for name, k in seams.items() if not decisions[k].accepted} == cuts | {"bw"}
        for name in seams.keys() - {*names, *(INNER if inner else ())}:
            # But for the note that two equal seams tie: the user's cut leaves one of them without its equal.
            assert replace(decisions[seams[name]], priority_tie=False) == replace(own[seams[name]], priority_tie=False)
        quilts = {q.id: frozenset(map(walls.get, q.patch_ids)) for q in plan.topology.assembly.islands}
        assert set(quilts.values()) == _arcs(OUTER, cuts) | _arcs(INNER, cuts) and len(quilts) == len(cuts)
        assert plan.walls == {q for q, members in quilts.items() if members <= {*OUTER}}


@pytest.mark.parametrize("options, contacts", [({}, 1), ({"reveal": True}, 3)])
def test_a_cut_of_the_user_on_a_contact_keeps_the_belt(options, contacts):
    context = _single_defect(**options)
    plan, belt, own = _planned(context)
    assert len(belt.contacts) == contacts
    for k in belt.contacts:
        other, same, decisions = _planned(_asked(context, [k]))
        assert same == belt and other.walls == plan.walls
        assert {j: d.accepted for j, d in decisions.items()} == {j: d.accepted for j, d in own.items()}
        assert other.topology.assembly.islands == plan.topology.assembly.islands


def test_walls_above_the_inner_ring_hold_its_cut_arcs_in_one_quilt():
    context = _single_defect(stack=True)
    _, own_belt, _ = _planned(context)
    hinges = sorted(own_belt.inner_rails)
    asked = [c for n in (1, 2, 4) for c in combinations(hinges, n)]
    assert len(asked) == 11
    for chains in asked:
        plan, belt, decisions = _planned(_asked(context, chains))
        assert belt == own_belt and {k for k in hinges if not decisions[k].accepted} == set(chains)
        assert set(chains) <= set(plan.topology.uv_cut_chain_ids)
        wall, = (q for q in plan.topology.assembly.islands if q.id in plan.walls)
        inner, = (q for q in plan.topology.assembly.islands if q is not wall)
        assert set(wall.patch_ids) == belt.members and belt.inner_members < set(inner.patch_ids)


def test_only_a_split_by_the_rule_of_the_user_opens_a_hinge():
    context = _single_defect()
    split, join = SeamDirectiveKind.SPLIT, SeamDirectiveKind.JOIN
    words = (split, "user-selected wall cut"), (split, RULE_USER_CUT + " elsewhere"), (join, RULE_USER_CUT)
    for k, word in product(_names(context)[0].values(), words):
        directed = _asked(context, [k], *word)
        assert plan_wall_belts(directed) == (directed, ())


def test_a_belt_refused_for_its_damage_stays_refused_when_the_user_cuts_there():
    """The user's cuts take the damage off every stitch. The other seams still stay as they are without them."""
    context = _walls(recess=False)
    seams, _ = _names(context)
    asked = _asked(context, (seams["a0"], seams["a1"], seams["a2"]))
    plan, other = plan_quilts(context), plan_quilts(asked)
    refusal, = (d for d in plan.context.filter_snapshot.diagnostics if d.code == "WALL_BELT_ANGLE_DEFECT")
    assert refusal.evidence["cut"] == seams["a3"] and len(refusal.evidence["blocked_rails"]) == 3
    assert refusal in other.context.filter_snapshot.diagnostics and not other.walls
    assert other.context.filter_snapshot.directives == asked.filter_snapshot.directives
    assert other.topology.assembly.islands == plan.topology.assembly.islands


def _turned(assembly, chains, regroup):
    """The assembly with these decisions turned over, its quilts sewn to match them or left as they were."""
    decisions = tuple(replace(d, accepted=not d.accepted) if d.chain_id in chains else d for d in assembly.decisions)
    if not regroup:
        return replace(assembly, decisions=decisions)
    groups = {p: frozenset((p,)) for p in assembly.island_by_patch_id}
    sewn = [d for d in decisions if d.accepted]
    for d in sewn:
        joined = groups[d.first_patch_id] | groups[d.second_patch_id]
        groups.update(dict.fromkeys(joined, joined))
    islands = tuple(Island(f"quilt:{i}", tuple(group), tuple(d.chain_id for d in sewn if d.first_patch_id in group))
                    for i, group in enumerate(set(groups.values())))
    return replace(assembly, islands=islands, decisions=decisions)


def test_the_assembly_is_cut_where_the_belt_and_the_user_say_and_nowhere_else():
    context = _single_defect()
    seams, _ = _names(context)
    decisions = _planned(context)[2]
    own_inner, spare, *_ = sorted(INNER, key=lambda name: decisions[seams[name]].accepted)
    outer, partner = "WALL_BELT_(MEMBERSHIP|STITCH_DELTA)", "WALL_BELT_PARTNER"
    for names, turned, error in (
        (("a2",), ("a2",), outer),  # sewn after all
        (OUTER, ("a1",), outer),
        (("a2",), ("a0",), outer),  # the damaged hinge is sewn since the user cut another one
        (("a2",), ("a1",), outer),  # a third cut nobody asked for
        (("a2",), ("a2", "a1"), outer),  # two cuts, one of them in the wrong place
        ((), ("a1",), outer),
        (("b1",), ("b1",), partner),
        (INNER, ("b0",), partner),
        (("b1",), ("b1", "b2"), partner),  # one cut, in the wrong place
        (("b1",), ("b0", "b2"), partner),  # two openings nobody asked for
        ((), (spare,), partner),
        ((), (own_inner,), partner),
    ):
        plan, belt, _ = _planned(_asked(context, map(seams.get, names)))
        assembly, chains = plan.topology.assembly, [seams[name] for name in turned]
        assert len(wall_belt_islands((belt,), _turned(assembly, (), True))) == len(plan.walls)
        for regroup in (False, True):
            with pytest.raises(ValueError, match=error):
                wall_belt_islands((belt,), _turned(assembly, chains, regroup))


def test_beside_the_cuts_of_the_user_the_inner_ring_opens_at_most_once_by_itself():
    context = _single_defect()
    seams, _ = _names(context)
    seen = Counter()
    for count in (0, 1, 2, 3):
        for names in combinations(INNER, count):
            plan, belt, decisions = _planned(_asked(context, map(seams.get, names)))
            own = {name for name in INNER if not decisions[seams[name]].accepted} - {*names}
            assert len(own) == (not names)
            for more in (c for n in range(5 - count) for c in combinations(set(INNER) - {*names}, n)):
                changed = _turned(plan.topology.assembly, {seams[name] for name in own ^ {*more}}, True)
                if len(more) == 1 or names and not more:
                    assert wall_belt_islands((belt,), changed) == {changed.island_by_patch_id[p] for p in belt.members}
                    seen["passed", bool(names)] += 1
                else:
                    with pytest.raises(ValueError, match="WALL_BELT_PARTNER"):
                        wall_belt_islands((belt,), changed)
                    seen["refused", bool(names)] += 1
    # Without a cut the ring opens at one of four hinges. With n cuts it stays so, or opens at one of the other 4 - n.
    assert seen == {("passed", False): 4, ("passed", True): 4 * 4 + 6 * 3 + 4 * 2, ("refused", False): 12,
                    ("refused", True): 4 * 4 + 6 * 1}


@pytest.mark.parametrize("options", [{}, {"reverse": True}, {"reveal": True}, {"stack": True}])
def test_each_detached_wall_of_both_rings_leaves_the_belt(options):
    """The word on faces: the opening the inner ring has by itself stays, beside the two hinges of a detached wall."""
    context = _single_defect(**options)
    _, own_belt, own = _planned(context)
    opening, = (k for k in own_belt.inner_rails if not own[k].accepted)
    for ring, rails in ((own_belt.members, own_belt.rails), (own_belt.inner_members, own_belt.inner_rails)):
        openings = Counter()
        for wall in ring:
            marks = tuple(SourceMark(SourceMarkKind.APART, f, 1) for f in context.topology_snapshot.patches[wall].source_face_ids)
            word = run_pass_3_filters(run_pass_2_features(run_pass_1_relations(run_pass_0(
                replace(context.source_snapshot, marks=context.source_snapshot.marks + marks)))), context.filter_snapshot.options)
            cuts = {d.chain_id for d in word.filter_snapshot.directives if d.by_user}
            plan, belt, decisions = _planned(word)
            assert belt == own_belt and plan.walls and len(cuts & rails) == 2
            opened = {k for k in own_belt.inner_rails if not decisions[k].accepted}
            assert opened == cuts & own_belt.inner_rails | {opening}
            openings[len(opened)] += 1
        assert openings == ({1: 4} if ring is own_belt.members else {2: 2, 3: 2})


@pytest.mark.parametrize("ring, error", [(OUTER, "WALL_BELT_MEMBERSHIP"), (INNER, "WALL_BELT_PARTNER")])
def test_the_quilts_of_a_cut_ring_hold_every_wall_and_every_stitch(ring, error):
    context = _single_defect()
    seams, walls = _names(context)
    plan, belt, _ = _planned(_asked(context, (seams[ring[0]], seams[ring[1]])))
    assembly = plan.topology.assembly
    # One wall alone, a row of three, and the other ring.
    alone, row, other = sorted(assembly.islands, key=lambda q: (not {*ring}.issuperset(map(walls.get, q.patch_ids)),
                                                               len(q.patch_ids)))
    end, = (p for p in row.patch_ids if walls[p] == ring[1])
    wrong = [
        (row, other),
        (alone, replace(row, stitched_chain_ids=row.stitched_chain_ids[:1]), other),
        # As many quilts, walls and stitches as before, one wall apart from its stitch.
        (replace(alone, patch_ids=(*alone.patch_ids, end)),
         replace(row, patch_ids=tuple(p for p in row.patch_ids if p != end)), other),
    ]
    if ring is OUTER:
        wrong += [
            (replace(row, patch_ids=row.patch_ids + alone.patch_ids), other),
            (alone, replace(row, patch_ids=row.patch_ids + other.patch_ids)),
            (alone, replace(row, stitched_chain_ids=(*row.stitched_chain_ids, seams["bw"])), other),
        ]
    assert wall_belt_islands((belt,), assembly) == plan.walls
    for islands in wrong:
        with pytest.raises(ValueError, match=error):
            wall_belt_islands((belt,), replace(assembly, islands=islands))


def test_a_reveal_between_apertures_stays_off_both_wall_paths():
    c = _single_defect(reveal=True)
    trial, belts = plan_wall_belts(c)
    belt, = belts
    assembly = build_islands(trial, *measured(trial))
    assert wall_belt_islands(belts, assembly)
    reveal = set(c.topology_snapshot.patches) - belt.members - belt.inner_members
    assert len(reveal) == 1
    assert any(set(q.patch_ids) == reveal for q in assembly.islands)
    assert any(set(q.patch_ids) == belt.inner_members for q in assembly.islands)


def test_reveal_already_ineligible_for_stitching_is_not_reclassified_as_a_belt_cut():
    from scaffold_core.pipeline import wall_belts
    c = _single_defect(reveal=True)
    plan, (belt,) = plan_wall_belts(c)
    contact, = (d.chain_id for d in plan.filter_snapshot.directives
                if d.chain_id in belt.contacts and belt.inner_members.intersection((d.first_patch_id, d.second_patch_id))
                and not belt.members.intersection((d.first_patch_id, d.second_patch_id)))
    defects = wall_belts._defects(c, c.topology_snapshot.chains)
    defects[contact] = 2 * wall_belts.RESIDUAL_TOLERANCE_PER_SPAN
    with patch.object(wall_belts, "_defects", return_value=defects):
        amended, (other,) = plan_wall_belts(c)
    assert other.contacts == belt.contacts - {contact}
    assert all(d.chain_id != contact for d in amended.filter_snapshot.directives)


def test_a_wall_belt_returns_over_upright_hinges():
    """Six walls around a hall. Where the lines stop at one hinge four walls still have two hinges each: a row, no belt."""
    context, _, _ = _belt([(f"wall{i}", [(cos(i * pi / 3), sin(i * pi / 3))]) for i in range(6)], False)
    top, structure = context.topology_snapshot, inspect_chain_structure(context)
    winding = {loop.id: projected_winding(context, loop) for loop in top.loops.values()}

    def found(context):
        return list(_cycles(context, set(top.patches), winding, structure))

    (members, rails), = found(context)
    assert members == set(top.patches) and len(rails) == 6
    following = context.relation_snapshot.line_lattice.following
    assert found(without_step(context, next(a for a, (_, hinge) in following.items() if hinge))) == []
    filters = context.filter_snapshot
    lying = replace(context, filter_snapshot=replace(filters, options=FilterOptions((1., 0., 0.))))
    assert found(lying) == []
