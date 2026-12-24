"""
Layer: tests

Rules:
- Beside a detached patch the rest stays (G0 DD-55): it lies in exactly the pieces that its accepted stitches leave.
- The pieces are counted here from the plan without the word, never by the code under test.
- What the plan sews without the held seams is shown beside every claim that the rest did not change.
- No production logic here.
"""

from collections import Counter
from contextlib import contextmanager
from dataclasses import replace
from itertools import product

import pytest

from scaffold_core.layer_5_runtime import islands
from scaffold_core.layer_5_runtime.islands import StitchOutcome, build_islands, seam_rigidity
from scaffold_core.pipeline import quilt_plan
from scaffold_core.pipeline.bevel_joins import bevel_proposals
from scaffold_core.pipeline.display.inspection import inspect_joints
from scaffold_core.pipeline.display.uv_graph import build_uv_graph
from scaffold_core.pipeline.quilt_plan import assemble_quilts, prepare_quilts, solve_quilts
from scaffold_core.pipeline.seam_plan import resolve_seams
from scaffold_core.pipeline.slope_bands import slope_proposals
from scaffold_core.tests.fixtures.capped_prism import make_capped_square_prism_all_seams_source
from scaffold_core.tests.fixtures.lattice_meshes import make_window_reveal_source
from scaffold_core.tests.fixtures.planning import measured
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_apart_word import _meshes, _quilts, _row, _sheets, _walls, _word
from scaffold_core.tests.test_filter_switches import PLACES, UP, _bevelled_room, _filtered, _planned, _thick_room
from scaffold_core.tests.test_lattice_invariance import moved, turned
from scaffold_core.tests.test_slope_bands import _pitch
from scaffold_core.tests.test_wall_belts import _single_defect
from scaffold_core.user_filters.build import with_apart_directives
from scaffold_core.user_filters.model import RULE_WALL_FRAME, FilterSnapshot, SeamDirective, SeamDirectiveKind


# --------------------------------------------------------------------------- the meshes and what the plan says


def _ring():
    """Four walls around a square."""
    plan = ((0, 0), (4, 0), (4, 4), (0, 4), (0, 0))
    return _sheets({name: ([a, ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), b], [0, 1, 2]) for name, a, b in zip("abcd", plan, plan[1:])})


def _grid():
    """A flat wall of three by three panels: eight stitches of its tree and four closures."""
    return _sheets({name: ([(2 * i, 0), (2 * i + 2, 0)], [2 * j, 2 * j + 2])
                    for name, (i, j) in zip("abcdefghi", product(range(3), repeat=2))})


def _arm():
    """The walls d and q with r above q, and the walls a and e. High up a runs on before q, over the place of r in UV.

    So q and a are cut because they would overlap, and only because r is there.
    """
    points = dict(d0=(0, 2, 0), d1=(0, 2, 2), q0=(0, 0, 0), q1=(0, 0, 2), q2=(3, 0, 0), q3=(3, 0, 2), r0=(.5, 0, 4), r1=(2.5, 0, 4),
                  a0=(3, 1, 0), a1=(3, 1, 2), a2=(3, 1, 2.5), a3=(3, 1, 3.5), a4=(3, 0, 2.5), a5=(3, 0, 3.5),
                  a6=(3, -2, 2.5), a7=(3, -2, 3.5), e0=(5, 1, 0), e1=(5, 1, 2))
    faces = dict(d_0="d0 q0 q1 d1", q_0="q0 q2 q3 q1", r_0="q1 q3 r1 r0", a_0="q2 a0 a1 q3", a_1="q3 a1 a2 a4",
                 a_2="a4 a2 a3 a5", a_3="a6 a4 a5 a7", e_0="a0 e0 e1 a1")
    return _mesh("arm", {name: tuple(map(float, place)) for name, place in points.items()},
                 {name: tuple(ring.split()) for name, ring in faces.items()},
                 [("q0", "q1"), ("q1", "q3"), ("q2", "q3"), ("a0", "a1")])


def _free(context, binding=None):
    """The plan with the word that holds no seam: how the rest was sewn before."""
    plan = assemble_quilts(replace(prepare_quilts(context, binding), unsaid=None))
    solve_quilts(plan, structural_rows=True)
    return plan


def _pieces(plan, was, apart):
    """The faces that hang together by the accepted stitches, but for those between a detached patch and another one."""
    patches = plan.context.topology_snapshot.patches
    piece = {p: frozenset(was[f] for f in patch.source_face_ids) for p, patch in patches.items()}
    detached = {p for p, faces in piece.items() if faces <= apart}
    for d in plan.topology.assembly.decisions:
        if d.accepted and (d.first_patch_id in detached) == (d.second_patch_id in detached):
            whole = piece[d.first_patch_id] | piece[d.second_patch_id]
            piece.update({p: whole for p, faces in piece.items() if faces <= whole})
    return set(piece.values())


def _taken_off(source, was, faces, up=UP, **switches):
    """The context with these faces of the mesh as built detached as one group."""
    return _filtered(_word(source, {f: 1 for f in source.faces if was[f] in faces}), up, **switches)[0]


def _by_patch(source, up=UP, **switches):
    """The faces of every patch, and the plan without the word."""
    context = _filtered(source, up, **switches)[0]
    return [frozenset(p.source_face_ids) for p in context.topology_snapshot.patches.values()], _planned(context)


# --------------------------------------------------------------------------- the rest stays


@pytest.mark.parametrize("make, whole, apart, otherwise", [
    # A ring opens at one hinge. Beside a wall that does not stand there the opening was sewn: the rest was one piece.
    (_ring, "abcd", None, 2),
    (_arm, "ae dqr", dict(d="ae d qr", q="ae d q r", r="ae dq r", a="a dqr e", e="a dqr e"), 1),
    (_row, "abcde", dict(a="a bcde", b="a b cde", c="ab c de", d="abc d e", e="abcd e"), 0),
    # Without its centre the grid hangs together by its closures.
    (_grid, "abcdefghi", {x: " ".join(sorted((x, "abcdefghi".replace(x, "")))) for x in "abcdefghi"}, 0),
], ids=("ring", "arm", "row", "grid"))
def test_a_detached_wall_leaves_the_pieces_that_were_sewn(make, whole, apart, otherwise):
    source, seen = make(), 0
    places = [(moved(still, *place), was, turned(UP, place[0])) for place in PLACES for still, was in _meshes(source)]
    for still, was, up in (*places, (source, {f: f for f in source.faces}, None)):
        plain = _planned(_filtered(still, up)[0])
        assert _walls(_quilts(plain, was)) == whole
        free = 0
        for name in dict.fromkeys(f[0] for f in source.faces):
            faces = {f for f in source.faces if f[0] == name}
            context = _taken_off(still, was, faces, up)
            quilts = _quilts(_planned(context), was)
            assert quilts == _pieces(plain, was, faces) and frozenset(faces) in quilts
            assert apart is None or _walls(quilts) == apart[name]
            free += _quilts(_free(context), was) != quilts
            seen += 1
        assert free == otherwise
    assert seen == 19 * len({f[0] for f in source.faces})


@pytest.mark.parametrize("make, up, switches, otherwise", [
    (make_capped_square_prism_all_seams_source, None, {}, (2, 4)),
    (make_capped_square_prism_all_seams_source, UP, {}, (2, 1)),
    (make_window_reveal_source, UP, {}, (0, 0)),
    (_thick_room, UP, {}, (8, 9)),
    (_thick_room, UP, dict(cut_inner_corners=True), (0, 0)),
    (_thick_room, UP, dict(walls_apart=False), (9, 12)),
    (lambda: _single_defect(reveal=True, stack=True).source_snapshot, UP, {}, (0, 2)),
], ids=("cube", "prism", "window", "thick room", "inner corners", "walls with floors", "belts"))
def test_every_patch_of_a_mesh_leaves_the_rest_as_it_was(make, up, switches, otherwise):
    """Each patch by itself, then with the next one as one group. `otherwise`: how often the rest was sewn anew before."""
    source, free = make(), Counter()
    was = {f: f for f in source.faces}
    patches, plain = _by_patch(source, up, **switches)
    for group in (*zip(patches), *zip(patches, patches[1:])):
        faces = frozenset().union(*group)
        context = _taken_off(source, was, faces, up, **switches)
        plan = _planned(context)
        assert _quilts(plan) == _pieces(plain, was, faces)
        assert bool(plan.walls) == bool(plain.walls)  # a belt of walls stays one
        free[len(group)] += _quilts(_free(context)) != _quilts(plan)
    assert (free[1], free[2]) == otherwise


def test_a_slope_band_goes_with_a_patch_of_it():
    """Stated limit: with a patch of it detached there is no band. The seams it sewed over the filter are cut by the
    filter again, and those it cut stay cut."""
    source = _pitch().source_snapshot
    was = {f: f for f in source.faces}
    patches, plain = _by_patch(source)
    band, = plain.slopes
    assert len(patches) == 7
    for faces in patches:
        plan = _planned(_taken_off(source, was, faces))
        assert not plan.slopes and _quilts(plan) != _pieces(plain, was, faces) and faces in _quilts(plan)
        assert plan.topology.stitched_chain_ids < plain.topology.stitched_chain_ids
        assert _free(_taken_off(source, was, faces)).topology.stitched_chain_ids & set(band.split_chain_ids)


def test_the_word_opens_no_band_that_two_bands_refused_each_other():
    """Two pitched bands share their end, so neither is built. With a patch of one detached the other stays unbuilt."""
    source = _pitch(double=True).source_snapshot
    was = {f: f for f in source.faces}
    patches, plain = _by_patch(source)
    assert len(patches) == 13 and not plain.slopes
    offered = 0
    for faces in patches:
        context = _taken_off(source, was, faces)
        plan = _planned(context)
        assert not plan.slopes and _quilts(plan) == _pieces(plain, was, faces)
        offered += len(resolve_seams(context, slope_proposals(context))[1])
    assert offered == 12


# --------------------------------------------------------------------------- how often the plan is assembled


_ONCE = ("inspect_chain_structure", "form_relations", "_planar_patch_ids")  # the last: every reading of the rigidity
_PLANNERS = ("slope_proposals", "wall_proposals", "cycle_proposals", "build_islands")


@contextmanager
def _counted():
    """How often the plan calls each of its steps, and the assemblies it builds."""
    calls, built = Counter(), []

    def count(name, step):
        def run(*args, **kwargs):
            calls[name] += 1
            found = step(*args, **kwargs)
            if name == "build_islands":
                built.append(found)
            return found
        return run

    with pytest.MonkeyPatch.context() as patched:
        for name in _ONCE + _PLANNERS:
            home = islands if name == "_planar_patch_ids" else quilt_plan
            patched.setattr(home, name, count(name, getattr(home, name)))
        yield calls, built


def _inner_corner():
    """Two walls with an inner corner between them."""
    return _sheets({"a": ([(2, 0), (0, 0)], [0, 2]), "b": ([(0, 0), (0, 2)], [0, 2])})


@pytest.mark.parametrize("make, switches, groups, times", [
    (_ring, {}, {}, 1),
    (_ring, {}, {"a": 0, "b": 0}, 1),  # zeros are no word
    (_ring, {}, dict.fromkeys("abcd", 3), 1),  # nothing to cut between
    (_ring, {}, {"b": 1}, 2),
    (_ring, {}, {"a": 1, "b": 2, "c": 3, "d": 4}, 2),
    (_thick_room, dict(cut_inner_corners=True), {}, 1),  # the same rule as the word, and no word
    (_thick_room, dict(cut_inner_corners=True), {"f0": 1}, 2),
    (_inner_corner, dict(cut_inner_corners=True), {"a": 1}, 1),  # the switch cuts it already
    (_inner_corner, {}, {"a": 1}, 2),
], ids=("no word", "zeros", "one group", "word", "four groups", "switch", "switch and word", "word on the switch", "corner"))
def test_only_a_mesh_with_the_word_is_assembled_twice(make, switches, groups, times):
    source = make()
    own = _filtered(source, **switches)[0]
    context = _filtered(_word(source, {f: groups.get(f, groups.get(f[0], 0)) for f in source.faces}), **switches)[0]
    assert any(d.by_user for d in own.filter_snapshot.directives) == bool(switches)
    with _counted() as (calls, _):
        plan = _planned(context)
        solve_quilts(plan, structural_rows=True)
    assert calls == {**dict.fromkeys(_ONCE, 1), **dict.fromkeys(_PLANNERS, times)}
    assert (replace(context, source_snapshot=source) == own) == (times == 1)
    assert (plan.topology == _planned(own).topology) == (times == 1)


@pytest.mark.parametrize("make, switches", [
    (_ring, {}), (_arm, {}), (_thick_room, {}), (_thick_room, dict(cut_inner_corners=True)), (_thick_room, dict(walls_apart=False)),
    (lambda: _pitch().source_snapshot, {}), (lambda: _single_defect().source_snapshot, {}),
], ids=("ring", "arm", "thick room", "inner corners", "walls with floors", "pitch", "belts"))
def test_the_first_of_the_two_is_the_plan_without_the_word(make, switches):
    source = make()
    was = {f: f for f in source.faces}
    patches, plain = _by_patch(source, **switches)
    assert any(d.by_user for d in plain.context.filter_snapshot.directives) == ("cut_inner_corners" in switches)
    for faces in patches:
        with _counted() as (_, built):
            plan = _planned(_taken_off(source, was, faces, **switches))
        first, second = built
        assert first == plain.topology.assembly != second and second is plan.topology.assembly
        # What was not sewn is sewn only where a directive decides it.
        before = {d.chain_id: d for d in first.decisions}
        assert all(d.directive or before[d.chain_id].accepted for d in second.decisions if d.accepted)
    # The word taken back is the plan as if it had never been said.
    assert _planned(_filtered(_word(source, dict.fromkeys(source.faces, 0)), **switches)[0]) == plain


def test_a_held_seam_stays_cut_unless_a_directive_decides_it():
    context = replace(_filtered(_arm(), None)[0], filter_snapshot=None)
    seams = {frozenset(f[0] for p in (a.first_patch_id, a.second_patch_id) for f in context.topology_snapshot.patches[p].source_face_ids): a
             for a in context.relation_snapshot.patch_adjacencies.values()}
    sewn, refused = seams[frozenset("dq")], seams[frozenset("aq")]

    def outcome(seam, *held, kind=None):
        said = (SeamDirective(seam.chain_id, seam.first_patch_id, seam.second_patch_id, kind, "TEST"),) if kind else ()
        decisions = build_islands(replace(context, filter_snapshot=FilterSnapshot(directives=said)), *measured(context), held=held).decisions
        found, = (d for d in decisions if d.chain_id == seam.chain_id)
        assert all(d.outcome is not StitchOutcome.CUT_BEFORE_DETACH for d in decisions if d.chain_id not in held)
        return found.outcome.value

    assert (outcome(sewn), outcome(refused)) == ("TREE", "OVERLAP")
    assert (outcome(sewn, sewn.chain_id), outcome(refused, refused.chain_id)) == ("CUT_BEFORE_DETACH",) * 2
    assert outcome(sewn, sewn.chain_id, kind=SeamDirectiveKind.JOIN) == "TREE"
    assert outcome(sewn, sewn.chain_id, kind=SeamDirectiveKind.SPLIT) == "SPLIT"
    # A closure inside one quilt is held too, and nothing but it.
    grid = replace(_filtered(_grid(), None)[0], filter_snapshot=None)
    closed = [d.chain_id for d in build_islands(grid, *measured(grid)).decisions if d.outcome is StitchOutcome.CLOSURE]
    assert len(closed) == 4
    for chain in closed:
        assembly = build_islands(grid, *measured(grid), held=(chain,))
        assert {d.chain_id: d.outcome for d in assembly.decisions if not d.accepted} == {chain: StitchOutcome.CUT_BEFORE_DETACH}
        assert len(assembly.islands) == 1


# --------------------------------------------------------------------------- what Inspect says


def test_inspect_names_why_a_held_seam_is_cut():
    source = _arm()
    context = _taken_off(source, {f: f for f in source.faces}, {"r_0"})
    plan = _planned(context)
    result, _ = solve_quilts(plan, structural_rows=True)
    joints = {chain: line for chain, *line in inspect_joints(plan.context, plan.topology.assembly, plan.accepted)}
    assert joints == {"chain:e_q0_q1": ["Sewn", "line | line"], "chain:e_a0_a1": ["Sewn", "line | line"],
                      "chain:e_q1_q3": ["Cut by rule", "line | line · cut by the user"],
                      "chain:e_q2_q3": ["Cut by layout", "line | line · cut before detach"]}
    graph = build_uv_graph(plan.context, None, result, quilt_plan=plan)
    stitches = {n["attrs"]["chain_id"]: n for n in graph["nodes"] if n["kind"] == "Stitch"}
    held = stitches["chain:e_q2_q3"]
    assert held["state"] == "CUT" and held["detail"] == "cut before the user detached a patch, and stays cut"
    assert held["attrs"]["outcome"] == "CUT_BEFORE_DETACH" and held["attrs"]["final"] is None and not held["attrs"]["changes"]


# --------------------------------------------------------------------------- a refusal of the plan without the word


def _refusal(step, *args, **kwargs):
    with pytest.raises(ValueError) as error:
        step(*args, **kwargs)
    return str(error.value)


def _word_on(context, patch_id):
    """The context of pass 3 with this patch detached over the directives it has."""
    faces = context.topology_snapshot.patches[patch_id].source_face_ids
    source = _word(context.source_snapshot, dict.fromkeys(faces, 1))
    return replace(context, source_snapshot=source, filter_snapshot=with_apart_directives(
        context.filter_snapshot, source, context.topology_snapshot, context.geometry_facts, context.relation_snapshot,
        context.bound_bevel_roles))


def test_a_refusal_of_the_plan_without_the_word_comes_before_the_assembly():
    """The add-on reviews by bevel networks what prepare_quilts refuses (RoleReview), and nothing of assemble_quilts."""
    own, binding = _filtered(_bevelled_room(), infer=True)
    seams = {a.chain_id: a for a in own.relation_snapshot.patch_adjacencies.values()}
    assert len(binding.strips) == 12
    for strip in binding.strips:
        rail = strip.rail_a[0].use.chain_id
        a = seams[rail]
        # The filter cuts this rail for the axes of two walls. The support preference may not go over that.
        rules = {d.chain_id: d for d in own.filter_snapshot.directives}
        rules[rail] = SeamDirective(rail, a.first_patch_id, a.second_patch_id, SeamDirectiveKind.SPLIT, RULE_WALL_FRAME)
        cut = replace(own, filter_snapshot=replace(own.filter_snapshot, directives=tuple(rules.values())))
        wall, = {a.first_patch_id, a.second_patch_id} - {strip.patch.id}
        word = _word_on(cut, wall)
        assert _refusal(prepare_quilts, word, binding) == _refusal(prepare_quilts, cut, binding) == f"BEVEL_JOIN_CONFLICT {rail}"
        # The same cuts with nothing to take back are planned: the refusal is of the plan without the word.
        _planned(replace(word, filter_snapshot=replace(word.filter_snapshot, directive_changes=())), binding)


def test_the_check_of_one_bevel_network_reads_no_word():
    """So the review finds the network that the plan without the word refuses, though it asks with the word."""
    own, binding = _filtered(_bevelled_room(), infer=True)
    last = len(binding.strips) - 1
    broken = replace(binding, strips=binding.strips[:last], contacts=tuple(c for c in binding.contacts if c.strip_index < last))
    refused = "BEVEL_JOIN_INCOMPLETE uncovered contacts or seams"
    assert _refusal(prepare_quilts, own, broken) == refused
    for patch_id in own.topology_snapshot.patches:
        word = _word_on(own, patch_id)
        assert _refusal(prepare_quilts, word, broken) == _refusal(bevel_proposals, word, broken, seam_rigidity(word)) == refused
