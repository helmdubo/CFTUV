"""Only a speculative, disconnected role network may lose its virtual seams."""

from array import array
from dataclasses import make_dataclass, replace
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock, call, create_autospec

import pytest

from cftuv import bevel_faces as bf, bevel_native, scaffold_bevel


GONE = "Bevels not read, laid as plain faces: "
MARKED = frozenset(range(4))  # Blender marked every bevel of the mesh
PLAN = NS(proposals=(), context=NS(filter_snapshot=NS(diagnostics=())), unsaid=None)  # nothing was given up


def test_graph_trace_keeps_height_outcomes_for_every_quilt():
    capture = {}
    trace = scaffold_bevel.UVTrace(capture)
    trace.start("SCAFFOLD")
    trace.accept(None, None, NS(diagnostics=[]), "OK")
    messages = [f"HEIGHT_MIXED_UPRIGHTS island:{i}" for i in range(66)]
    trace.publish({"layout": {"diagnostics": messages}}, (), (), "")
    assert capture["meta"]["layout"]["diagnostics"] == messages


@pytest.fixture
def host(monkeypatch):
    import bpy

    monkeypatch.setattr(bpy, "props", NS(BoolProperty=Mock(), EnumProperty=Mock()), raising=False)
    monkeypatch.setattr(bpy, "types", NS(Operator=object), raising=False)
    from cftuv import scaffold_uv_operator as uv

    polygons, loops = [], []
    for edges in ((0, 1, 2, 3), (3, 4, 5), (6, 7, 8, 9), (9, 10, 11), (12, 13, 14)):
        polygons.append(NS(loop_indices=range(len(loops), len(loops) + len(edges))))
        loops.extend(NS(edge_index=e) for e in edges)
    mesh = NS(polygons=polygons, loops=loops)
    ctx = NS(active_object=NS(data=mesh))
    topo = bf.BevelTopology(
        chains=(frozenset({0}), frozenset({2})), junctions=(frozenset({1}), frozenset({3})),
        contacts=((0, 0, (3,)), (1, 1, (9,))), interrupted=(),
        rails=(("OPEN", (0,), (2,), (1,), (3,)), ("OPEN", (6,), (8,), (7,), (9,))),
    )
    split = bf.BevelSplitV1(frozenset({0, 2}), frozenset({1, 3}), frozenset(), bf.BEVEL_SPLIT_GEOMETRIC,
                            topology=topo)
    roles = bevel_native.WholeMeshRoles(split, frozenset(range(12)) - {3, 9}, frozenset({3, 9}), frozenset(),
                                       bf.BEVEL_SELECT_GEOMETRIC, {})
    read = Mock(return_value=roles)
    monkeypatch.setattr(bevel_native, "whole_mesh_roles", read)
    monkeypatch.setattr(bevel_native, "_attributes", lambda _: (b"", b""))  # the marks of the faces, the roles of the user
    return uv, ctx, roles, read


@pytest.mark.parametrize("confirmed", [False, True])
@pytest.mark.parametrize("reason", ["BEVEL_BIND_PATCH_SPLIT", "BEVEL_JOIN_INCOMPATIBLE_SIDE"])
def test_reject_only_the_bad_inferred_network_before_planning(host, confirmed, reason):
    uv, ctx, roles, read = host
    read.return_value = replace(roles, overrides={2: 1} if confirmed else {})

    snapshots = []

    def bind(snapshot, *, strips, **kwargs):
        if reason.startswith("BEVEL_BIND") and frozenset({"f0"}) in strips:
            raise ValueError(reason)
        return NS(strips=strips)

    def join(pipeline, binding, rigidity=None):
        if reason.startswith("BEVEL_JOIN") and frozenset({"f0"}) in binding.strips:
            raise ValueError(reason)
        return PLAN

    def inspect(part, inferred, warnings):
        assert part is not None
        snapshots.append(object())
        review = scaffold_bevel.RoleReview(ctx.active_object.data, part)
        passes = NS(run_pass_0=lambda source: source, prepare_inferred_joins=lambda source, parts: (source, ()))
        api = NS(passes=passes, bevel_index=lambda snapshot: snapshot, bind_bevels=bind,
                 prepare_quilts=join, check_bevel_scope=join, rigidity=lambda pipeline: pipeline)
        assert review.prepare(api, snapshots[-1]) is snapshots[-1]
        bound = review.bind(api, snapshots[-1])
        review.prepare_quilts(api, snapshots[-1], bound)
        return part, inferred, warnings

    trace = scaffold_bevel.UVTrace({})
    kept, inferred, warnings = uv.with_bevel_roles(ctx, inspect, trace=trace)
    assert inferred is not confirmed and any(reason in m for m in warnings)
    assert [a["reason"] for a in trace.attempts] == [reason]
    assert kept.split.strip == {2} and kept.split.node == {3}
    assert kept.cuts == {9} and kept.boundary == {6, 7, 8, 10, 11}
    assert kept.split.topology.contacts == ((0, 0, (9,)),)
    assert kept.split.topology.rails == roles.split.topology.rails[1:]
    read.assert_called_once_with(ctx.active_object)
    assert len(snapshots) == 2


@pytest.mark.parametrize("stage, parts", [("PLAN", 3), ("BIND", 2), ("NO STRIPS", 0)])
def test_a_refusal_reads_the_rigidity_of_the_seams_once_for_all_the_parts_it_checks(host, stage, parts):
    """PLAN refuses three networks together. BIND loses one of them before the plan, NO STRIPS leaves none to check."""
    uv, ctx, roles, _ = host
    t = roles.split.topology
    t = replace(t, chains=(*t.chains, frozenset({4})), rails=(*t.rails, ("OPEN", (12,), (13,), (14,), ())))
    roles = replace(roles, split=replace(roles.split, strip=frozenset({0, 2, 4}), topology=t),
                    boundary=roles.boundary | {12, 13, 14})

    def bind(snapshot, *, strips, **kwargs):
        if stage != "PLAN" and frozenset({"f0"}) in strips:
            raise ValueError("BEVEL_BIND_PATCH_SPLIT")
        return NS(strips=() if stage == "NO STRIPS" else strips)

    refusal = ValueError("BEVEL_JOIN_OWNER")
    api = uv.bridge._scaffold(bevels=True)  # the names and the signatures are those of the core
    vars(api).update(bevel_index=Mock(), bind_bevels=bind, prepare_quilts=Mock(side_effect=refusal),
                     rigidity=create_autospec(api.rigidity),
                     check_bevel_scope=create_autospec(api.check_bevel_scope, side_effect=[refusal, None, None]))
    review = scaffold_bevel.RoleReview(ctx.active_object.data, roles)
    bound = review.bind(api, "base")
    api.rigidity.assert_not_called()  # without a pipeline no part is checked
    with pytest.raises(scaffold_bevel.LocalRefusals):
        review.prepare_quilts(api, "pipeline", bound)
    assert api.rigidity.call_args_list == [call("pipeline")] * bool(parts)
    assert [c.args[::2] for c in api.check_bevel_scope.call_args_list] == [("pipeline", api.rigidity.return_value)] * parts


@pytest.mark.parametrize("reason", ["BEVEL_JOIN_CONFLICT chain:e69", "BEVEL_JOIN_DETACHED patch:seed:f17"])
def test_a_refusal_no_network_owns_drops_the_whole_guess(host, reason):
    """Two networks are sound apart, the plan refuses them together: the guess goes, the unwrap stays."""
    uv, ctx, roles, _ = host
    seen = []

    def inspect(part, inferred, warnings):
        seen.append(part)
        if part is not None:
            raise ValueError(reason)
        return inferred, warnings

    trace = scaffold_bevel.UVTrace({})
    assert uv.with_bevel_roles(ctx, inspect, trace=trace) == (False, [reason])
    assert seen == [roles, None] and [a["reason"] for a in trace.attempts] == [reason]


def test_authored_and_face_strength_failures_are_never_silently_dropped(host):
    uv, ctx, roles, read = host
    read.return_value = replace(roles, overrides={0: 1})
    with pytest.raises(ValueError, match="BEVEL_JOIN_OWNER"):
        uv.with_bevel_roles(ctx, Mock(side_effect=ValueError("BEVEL_JOIN_OWNER")))
    strength = replace(roles, source=bf.BEVEL_SELECT_FACE_STRENGTH, marked=MARKED)
    read.return_value = strength
    inspect = Mock(side_effect=ValueError("BEVEL_BIND_PATCH_PARTIAL"))
    with pytest.raises(ValueError, match="BEVEL_BIND_PATCH_PARTIAL"):
        uv.with_bevel_roles(ctx, inspect)
    inspect.assert_called_once_with(strength, False, [])


def _reviewed(uv, ctx, refuse, plan=lambda binding: PLAN):
    """A press up to its plan. refuse: the reason for these strips at this stage of this step; every reading is kept."""
    seen = []

    def inspect(part, inferred, warnings):
        seen.append(part)
        review = part and scaffold_bevel.RoleReview(ctx.active_object.data, part)
        if not review:
            return part, inferred, warnings

        def check(stage):
            def checked(base, binding=None, rigidity=None, *, strips=None, **kwargs):
                strips = strips if binding is None else binding.strips
                if reason := refuse(stage, {int(f[1:]) for strip in strips for f in strip}, len(seen)):
                    raise ValueError(reason)
                return NS(strips=strips, **kwargs) if binding is None else plan(binding)
            return checked

        api = NS(bevel_index=lambda base: base, bind_bevels=check("BIND"), rigidity=lambda pipeline: None,
                 prepare_quilts=check("PLAN"), check_bevel_scope=check("PLAN"))
        review.prepare_quilts(api, "pipeline", review.bind(api, "base"))
        return part, inferred, warnings

    trace = scaffold_bevel.UVTrace({})
    return uv.with_bevel_roles(ctx, inspect, trace=trace), seen, trace


@pytest.mark.parametrize("reason", ["BIND BEVEL_BIND_RAILS patch=p", "PLAN BEVEL_JOIN_CLOSED p", "PLAN BEVEL_JOIN_INCOMPLETE"])
@pytest.mark.parametrize("marks", ["role", "strength", "strength on its junction"])
def test_a_refused_network_the_user_marked_leaves_by_name_with_its_borders_and_the_others_stay(host, capsys, marks, reason):
    uv, ctx, roles, read = host
    read.return_value = roles = replace(roles, **dict(overrides={1: 2}) if marks == "role" else dict(
        source=bf.BEVEL_SELECT_FACE_STRENGTH, marked=MARKED) if marks == "strength" else dict(
        source=bf.BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS, marked=frozenset({1})))
    stage, reason = reason.split(" ", 1)
    (kept, inferred, warnings), seen, trace = _reviewed(uv, ctx, lambda at, strips, _: reason if at == stage and 0 in strips else "")
    assert not inferred and len(seen) == 2 and seen[0] is roles
    assert (kept.split.strip, kept.split.node, kept.cuts) == ({2}, {3}, {9})
    assert kept.split.topology.contacts == ((0, 0, (9,)),)
    assert kept.boundary == set(range(12)) - {9}  # also the contact of the strip and the junction that left
    assert {f: role for f, role in kept.overrides.items() if role < 0} == {0: -1, 1: -1}
    named = "f0, f1" if marks == "strength" else "f1, f0"  # the face with the role first
    line, = warnings
    assert line.startswith(f"{GONE}{named} (") and "BEVEL" not in line and trace.told == warnings
    assert f"Skipped marked bevels {named.replace(',', '')}: {reason}\n" in capsys.readouterr().out


@pytest.mark.parametrize("overrides", [{}, {0: 1, 2: 1}, {0: 1}, {2: 1}], ids=("found", "marked", "the first marked", "the second"))
def test_a_second_refusal_takes_the_next_network_and_not_the_object(host, overrides):
    """The first is refused in the plan, the second only without it: each step takes one away, and so the loop ends."""
    uv, ctx, roles, read = host
    read.return_value = replace(roles, overrides=overrides)

    def refuse(stage, strips, step):
        return "BEVEL_JOIN_CLOSED" if stage == "PLAN" and 0 in strips else "BEVEL_BIND_RAILS" if step == 2 and 2 in strips else ""

    (kept, inferred, warnings), seen, _ = _reviewed(uv, ctx, refuse)
    assert [part and part.split.strip for part in seen[:2]] == [{0, 2}, {2}] and len(seen) == 3
    assert len(warnings) == 2 and not inferred
    if 0 in overrides or 2 in overrides:
        assert not kept.split.strip and not kept.split.node and not kept.cuts
        assert kept.boundary == set(range(0 if 0 in overrides else 6, 12 if 2 in overrides else 6))
    else:
        assert kept is None


@pytest.mark.parametrize("refused, kept, told", [(0, {2}, GONE + "f0, f1 ("), (2, {0}, "BEVEL_JOIN_CLOSED")])
def test_the_marks_of_blender_speak_for_their_own_network_and_the_other_one_is_a_guess(host, refused, kept, told):
    """A second bevel with Face Strength takes the marks of the first: f0 and f1 have them, f2 and f3 lost them."""
    uv, ctx, roles, read = host
    read.return_value = roles = replace(roles, source=bf.BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS, marked=frozenset({0, 1}))
    assert scaffold_bevel.query(ctx.active_object, []) == (roles, False)
    review = scaffold_bevel.RoleReview(ctx.active_object.data, roles)
    assert review.marked == [({0}, {0})] and scaffold_bevel._binding_arguments(roles)["authored_faces"] == {"f0", "f1"}
    (part, _, warnings), _, _ = _reviewed(uv, ctx, lambda _, strips, __: "BEVEL_JOIN_CLOSED" if refused in strips else "")
    assert part.split.strip == kept and len(warnings) == 1 and warnings[0].startswith(told)
    assert part.boundary == (set(range(12)) - {9} if refused == 0 else {0, 1, 2, 4, 5})  # a guess leaves no border
    # Strips that meet no junction: the marked one is asked about, the other has only the seams to speak for it.
    t = replace(roles.split.topology, junctions=(), contacts=())
    apart = replace(roles, split=replace(roles.split, node=frozenset(), topology=t), cuts=frozenset(), marked=frozenset({0}),
                    boundary=frozenset({*range(4), *range(6, 10)}))
    for source, marked, strips in ((roles.source, {0}, {0}), (roles.source, (), None), (bf.BEVEL_SELECT_GEOMETRIC, (), None)):
        read.return_value = replace(apart, source=source, marked=frozenset(marked))
        warnings = []
        part, inferred = scaffold_bevel.query(ctx.active_object, warnings)
        assert part.split.strip == strips if strips else part is None or not part.split.strip
        assert warnings == ["Skipped unconfirmed bevel strips"] * bool(strips) and (not inferred or not strips)


@pytest.mark.parametrize("unread", [False, True])  # the wall touches the end of the marked strip too: it is named as not read
@pytest.mark.parametrize("junction, role", [(True, {}), (False, {}), (False, {2: 1})])
def test_a_mark_refuses_no_object_the_answer_is_that_without_marks(host, monkeypatch, junction, role, unread):
    """Strong on some walls by hand can leave a wall that is read as neither, with no border to the marked strip beside it.
    Without its junction that strip is no guess, so without marks the other bevel is still asked about."""
    uv, ctx, roles, read = host
    mesh, t = ctx.active_object.data, roles.split.topology
    mesh.loops[mesh.polygons[4].loop_indices[0]].edge_index = 0
    if unread:
        mesh.loops[mesh.polygons[4].loop_indices[1]].edge_index = 1
        monkeypatch.setattr(bevel_native, "_attributes", lambda _: (array("i", [0] * 5).tobytes(), b""))
    roles = replace(roles, source=bf.BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS, boundary=roles.boundary - {0}, overrides=role,
                    split=replace(roles.split, unresolved=frozenset({4})))
    if not junction:
        t = replace(t, junctions=t.junctions[1:], contacts=((1, 0, (9,)),))
        roles = replace(roles, cuts=frozenset({9}), split=replace(roles.split, node=frozenset({3}), topology=t))
    read.return_value, before, warnings, trace = roles, [], [], scaffold_bevel.UVTrace({})
    without = scaffold_bevel.query(ctx.active_object, before)
    assert (without[0] and without[0].split.strip) == (None if junction else {2})
    read.return_value = replace(roles, marked=frozenset({0}))
    assert bool(scaffold_bevel._unread(ctx.active_object, read.return_value)) is unread
    assert scaffold_bevel.query(ctx.active_object, warnings, trace=trace) == without
    assert trace.told == ["The bevel marks are not used, a marked bevel has no border to a face beside it"]
    assert warnings == trace.told + before
    read.return_value = replace(roles, marked=frozenset({0}), overrides={**role, 0: 1})
    with pytest.raises(ValueError, match="BEVEL_BIND_AUTHORED_SCOPE"):
        scaffold_bevel.query(ctx.active_object, [])


def test_a_network_of_the_user_that_takes_a_pair_of_walls_leaves_and_an_inferred_one_does_not(host):
    """The plan joins every bevel and gives the belt up. The panel beside both networks is of the belt, the scope says whose.
    The pair lies as without the word then, so no border of the network stays. A guess beside the same pair stays as before."""
    uv, ctx, roles, read = host
    patches = {f"p{i}": NS(source_face_ids=(f"f{i}",)) for i in range(5)}

    def plan(binding):
        near = {next(iter(strip)) for strip in binding.strips}
        belt = NS(code="WALL_BELT_SCOPE_CONFLICT", entity_ids=("p4",))
        scopes = [NS(scope=NS(kind="JOIN_BEVELS", patch_ids={"p" + f[1:]} | ({"p4"} if f in beside else set()))) for f in sorted(near)]
        scopes.append(NS(scope=NS(kind="BELT_CUT", patch_ids=set(patches))))
        found = NS(proposals=scopes, unsaid=None, context=NS(topology_snapshot=NS(patches=patches),
                                                             filter_snapshot=NS(diagnostics=(belt,) if near & beside else ())))
        return NS(**{**vars(PLAN), "unsaid": found}) if detached else found  # with a word the plan before it gives the pair up

    for overrides, strips, beside, detached in (
            ({0: 1}, {2}, {"f0"}, False), ({2: 1}, {0, 2}, {"f0"}, False), ({0: 1, 2: 1}, {2}, {"f0"}, False), ({}, {0, 2}, {"f0"}, False),
            ({0: 1}, {2}, {"f0", "f2"}, False), ({0: 1}, {2}, {"f0"}, True), ({2: 1}, {0, 2}, {"f0"}, True)):
        read.return_value = replace(roles, overrides=overrides)
        (kept, _, warnings), seen, _ = _reviewed(uv, ctx, lambda *_: None, plan)
        assert kept.split.strip == strips and len(seen) == len(warnings) + 1 == (2 if 0 in overrides else 1), overrides
        assert kept.boundary == (roles.boundary if strips == {0, 2} else {6, 7, 8, 10, 11}) and min(kept.overrides.values(), default=1) == 1
        assert not warnings or warnings == [f"{GONE}f0, f1 (with them the outer and the inner walls would lie on each other)"]


@pytest.mark.parametrize("overrides, asked, strips", [({}, [{0}, {2}], None), ({2: 1}, [{0}], {2}), ({0: 1, 2: 1}, [], {0, 2})])
def test_the_networks_without_a_word_are_refuted_before_pass_1_and_a_marked_one_waits_for_its_reason(host, overrides, asked, strips):
    _, ctx, roles, _ = host
    review, source, seen = scaffold_bevel.RoleReview(ctx.active_object.data, replace(roles, overrides=overrides)), object(), []

    def refute(given, parts):
        seen.extend({int(f[1:]) for strip in part["strips"] for f in strip} for part in parts)
        return given, [ValueError("BEVEL_JOIN_PARTIAL_SIDE")] * len(parts)

    api = NS(passes=NS(prepare_inferred_joins=refute))
    if not asked:
        assert review.prepare(api, source) is source
        alone = scaffold_bevel._subset(ctx.active_object.data, review.roles, {0}, {0})
        assert scaffold_bevel.RoleReview(ctx.active_object.data, alone).prepare(api, source) is source and not seen
        return
    with pytest.raises(scaffold_bevel.LocalRefusals) as refused:
        review.prepare(api, source)
    kept = refused.value.subset
    assert seen == asked and len(refused.value.failures) == len(asked) and not refused.value.left
    assert (kept and kept.split.strip) == strips


@pytest.mark.parametrize("stage", ["BIND", "PLAN"])
@pytest.mark.parametrize("overrides, owner, strips", [
    ({0: 1}, "p0", [{0, 2}, {2}]), ({0: 1}, "p2", [{0, 2}, {0}]), ({0: 1}, None, [{0, 2}]), ({}, "p0", [{0, 2}, None])])
def test_a_refusal_of_the_plan_that_says_whose_seam_it_is_takes_that_network_and_one_that_does_not_takes_the_object(
        host, overrides, owner, strips, stage):
    """Each network is sound alone, before the plan too: a strip that the artist cut along is two of them side by side. Without
    a word of the user the whole guess goes, as before."""
    uv, ctx, roles, read = host
    read.return_value = replace(roles, overrides=overrides)
    base = NS(topology_snapshot=NS(patches={f"p{i}": NS(source_face_ids=(f"f{i}",)) for i in range(5)}))
    refusal, seen = ValueError("BEVEL_JOIN_CONFLICT chain:e48"), []
    if owner:
        refusal.patch_ids = frozenset({owner, "p4"})

    def bind(_, *, strips, **__):
        if stage == "BIND" and len(strips) == 2:
            raise refusal
        return NS(strips=strips)

    def inspect(part, inferred, warnings):
        seen.append(part and part.split.strip)
        if part:
            review = scaffold_bevel.RoleReview(ctx.active_object.data, part)
            api = NS(bevel_index=lambda _: None, bind_bevels=bind, rigidity=Mock(),
                     check_bevel_scope=Mock(), prepare_quilts=Mock(side_effect=[PLAN if len(seen) > 1 else refusal]))
            review.prepare_quilts(api, base, review.bind(api, base))
        return warnings

    if owner:
        assert len(uv.with_bevel_roles(ctx, inspect)) == 1
    else:
        with pytest.raises(ValueError, match="^BEVEL_JOIN_CONFLICT chain:e48$"):
            uv.with_bevel_roles(ctx, inspect)
    assert seen == strips


@pytest.mark.parametrize("alone", [False, True], ids=("every strip is asked about", "one is not"))
@pytest.mark.parametrize("overrides, strips, told", [
    ({0: 1}, {2}, GONE + "f0, f1 ("), ({2: 1}, {2}, "BEVEL_BIND_INTERRUPTED edge=e0"), ({1: 2, 2: 1}, {2}, GONE + "f1, f0 (")])
def test_beside_a_word_a_strip_that_is_cut_through_leaves_with_its_own_network(host, overrides, strips, told, alone):
    """The strip f0 runs on behind its edge e0, where no bevel is read. The word stands on it or on the other network. A third
    strip without a word and without a junction is not asked about at all, and that takes neither of the two."""
    uv, ctx, roles, read = host
    t = replace(roles.split.topology, interrupted=(0,))
    split = replace(roles.split, topology=t)
    if alone:
        split = replace(split, strip=split.strip | {4}, topology=replace(
            t, chains=(*t.chains, frozenset({4})), rails=(*t.rails, ("OPEN", (12,), (13,), (14,), ()))))
    read.return_value = replace(roles, split=split, overrides=overrides, boundary=roles.boundary | ({12, 13, 14} if alone else set()))
    source = NS(marks=[NS(target_id=f"e{i}", value=1, kind="USER") for i in range(15)], edges={})
    assert scaffold_bevel.prepare(NS(mark_kind=NS(SEAM="SEAM", USER="USER")), source, scaffold_bevel.query(ctx.active_object, [])[0]) == (source, 0)
    assert len(scaffold_bevel.asked(ctx.active_object)) == 4  # Pick and Detach
    (part, _, warnings), seen, _ = _reviewed(uv, ctx, lambda *_: "")
    assert part.split.strip == strips and not part.split.topology.interrupted and len(seen) == 2
    assert warnings[:-1] == ["Skipped unconfirmed bevel strips"] * alone and warnings[-1].startswith(told)
    assert part.boundary >= set(range(6)) if told.startswith(GONE) else part.boundary == {6, 7, 8, 10, 11}
    # Without a word the seams answer for the whole mesh, also where the strip cut through is the one that is not asked about.
    cut = replace(split, topology=replace(split.topology, interrupted=(12 if alone else 0,)))
    read.return_value = replace(read.return_value, overrides={}, split=cut)
    assert scaffold_bevel.query(ctx.active_object, []) == (None, False)


def test_a_face_that_is_read_as_nothing_beside_an_excluded_strip_takes_no_marked_bevel_with_it(host):
    """The strip at a junction is excluded, so the junction is read as neither. The marked bevels are asked about without it."""
    uv, ctx, roles, read = host
    marked = replace(roles, source=bf.BEVEL_SELECT_FACE_STRENGTH, marked=MARKED, boundary=roles.boundary | {12, 13, 14}, overrides={4: -1})
    read.return_value = replace(marked, split=replace(roles.split, unresolved=frozenset({4})))
    part, inferred, _ = uv.with_bevel_roles(ctx, lambda *args: args)
    assert part == replace(marked, ambiguous=frozenset({4})) and not inferred
    assert bevel_native.selection_problem(part.split) is None


def test_a_marked_face_that_is_read_as_no_bevel_is_named_and_counts_as_excluded(host, monkeypatch):
    """f4 has the mark of a bevel and stands at the end of f0 or at a side of the junction f1. f5 has it too, but a plain wall
    far from a bevel can have it, and so can one along the side of a strip."""
    uv, ctx, roles, read = host
    mesh = ctx.active_object.data
    for edges in ((14, 12, 13), (0, 15, 16)):
        mesh.polygons.append(NS(loop_indices=range(len(mesh.loops), len(mesh.loops) + len(edges))))
        mesh.loops.extend(NS(edge_index=e) for e in edges)
    del mesh.polygons[4]
    marks = [0, -16384, 0, -16384, 0, 0]
    one, other = frozenset({0, 1}), frozenset({2, 3})  # f4 lies beside the first network, the second can be marked alone
    for marked, end, excluded, named, side in (
            (MARKED, 0, {}, True, 1), (MARKED, 0, {}, True, 4), (MARKED, 0, {}, False, 14), (MARKED, 16384, {}, False, 1),
            (MARKED, 0, {4: -1}, False, 1), (frozenset(), 0, {}, False, 1), (one, 0, {}, True, 1), (one, 0, {}, True, 4),
            (other, 0, {}, False, 1), (other, 0, {}, False, 4), (other, 0, {0: 1}, False, 1)):  # the last by a role of the user
        source = bf.BEVEL_SELECT_FACE_STRENGTH if marked == MARKED else bf.BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS
        marks[4], mesh.loops[mesh.polygons[4].loop_indices[0]].edge_index = end, side
        monkeypatch.setattr(bevel_native, "_attributes", lambda _: (array("i", marks).tobytes(), b""))
        read.return_value = replace(roles, source=source, marked=marked, overrides=excluded)
        part, _, warnings = uv.with_bevel_roles(ctx, lambda *args: args)
        assert warnings == [GONE + "f4"] * named
        assert part.overrides == ({4: -1} if named else excluded) and part.split == roles.split


def test_a_failure_of_the_program_in_one_network_is_no_refusal_of_a_bevel(host):
    uv, ctx, roles, read = host
    reasons = {frozenset({0, 2}): "BEVEL_BIND_RAILS", frozenset({0}): "UNRELATED_FAILURE"}
    for read.return_value in (roles, replace(roles, overrides={0: 1})):
        with pytest.raises(ValueError, match="^UNRELATED_FAILURE$"):
            _reviewed(uv, ctx, lambda stage, strips, step: reasons.get(frozenset(strips)))


def test_only_a_problem_that_no_network_owns_refuses_the_object(host):
    """A strip that branches has its network: that one is refused by name when it is bound."""
    _, _, roles, _ = host
    t = roles.split.topology
    api = NS(mark_kind=NS(SEAM="SEAM", USER="USER"))
    source = NS(marks=[NS(target_id=f"e{i}", value=1, kind="USER") for i in range(15)], edges={})
    branched, interrupted = (replace(roles, split=replace(roles.split, topology=topology)) for topology in (
        replace(t, rails=(("BRANCHED", (), (), (), ()), t.rails[1])), replace(t, interrupted=(0,))))
    assert scaffold_bevel.prepare(api, source, branched) == (source, 0)
    with pytest.raises(ValueError, match="^BEVEL_INTERRUPTED_STRIP"):
        scaffold_bevel.prepare(api, source, interrupted)


def test_the_core_hears_of_the_whole_network_and_the_status_of_the_face_with_the_role(host, capsys):
    _, _, roles, _ = host
    split = replace(roles.split, strip=frozenset({0, 2, 4}),
                    topology=replace(roles.split.topology, chains=(frozenset({0, 4}), frozenset({2}))))
    roles = replace(roles, split=split, overrides={4: 1})
    assert scaffold_bevel._binding_arguments(roles)["authored_faces"] == {"f0", "f1", "f4"}
    refusal = scaffold_bevel.LocalRefusals(None, (), [(({0}, {0}), ValueError("BEVEL_BIND_RAILS"))])
    _, _, warnings = scaffold_bevel.retry_local(roles, False, [], refusal, None)
    assert warnings[0].startswith(GONE + "f4, f1 (")


def test_a_role_on_one_bevel_says_how_many_more_it_speaks_for(host):
    uv, ctx, roles, read = host
    t = roles.split.topology
    t = replace(t, contacts=((0, 0, (3,)), (1, 0, (9,)), (1, 1, (9,))))  # one network
    for overrides, marked, more in (({0: 1}, (), 1), ({1: 2}, (), 2), ({0: 1, 2: 1}, (), 0), ({}, (), 0), ({}, MARKED, 0), ({}, {0, 1}, 1)):
        part = replace(roles, split=replace(roles.split, topology=t), overrides=overrides, marked=frozenset(marked))
        assert scaffold_bevel.RoleReview(ctx.active_object.data, part).unsaid() == more


def test_a_step_that_is_refused_leaves_no_warning_of_its_own(host):
    uv, ctx, _, _ = host

    def inspect(part, inferred, warnings):
        warnings.append("this step")
        if part:
            raise ValueError("BEVEL_JOIN_DETACHED p")
        return warnings

    assert uv.with_bevel_roles(ctx, inspect) == ["BEVEL_JOIN_DETACHED p", "this step"]


def test_the_patches_are_related_once_while_the_borders_stay(host):
    """A marked network that left keeps its borders, so the second step takes the relations of the first."""
    uv, ctx, roles, _ = host
    base = _record(diagnostics=NS(has_blocking=False), bound_bevel_roles=())
    source = _record(edges=dict.fromkeys(f"e{i}" for i in range(15)), faces={"f0": 0}, selected_face_ids=("f0",), marks=())
    api = uv.bridge._scaffold(bevels=True)  # the names and the signatures are those of the core
    vars(api).update(passes=NS(run_pass_0=lambda s: base, run_pass_1_relations=Mock(return_value=base)),
                     bind_bevels=lambda _, **__: NS(strips=(), junctions=(), contacts=(), feature_roles=()))
    known, borders, warnings = {}, roles.boundary, []
    review = NS(existing_network=lambda *_: None, prepare=lambda api, source: base, bind=lambda *_: api.bind_bevels(None), unsaid=lambda: 3)
    for boundary, times, who in ((borders, 1, None), (borders, 1, review), (borders - {0}, 2, review), (borders, 2, None)):
        uv._relations(ctx, api, replace(roles, boundary=boundary), warnings, who, source, known)
        assert api.passes.run_pass_1_relations.call_count == times
    assert warnings == ["A bevel role or mark speaks for its whole network, 3 more bevels"] * 2


def test_without_roles_the_mesh_is_read_once_and_without_face_strength(host):
    uv, ctx, _, read = host
    read.side_effect = RuntimeError("BEVEL_NATIVE_UNAVAILABLE")
    source = NS(faces={"f0": object()}, selected_face_ids=("f0",))
    base = NS(diagnostics=NS(has_blocking=False))
    passes = NS(run_pass_0=lambda src: base, run_pass_1_relations=lambda p: p)
    api = NS(read=Mock(return_value=source), passes=passes)
    result = uv.with_bevel_roles(ctx, lambda r, _, w: uv._relations(ctx, api, r, w))
    assert result == (base, "", None)
    api.read.assert_called_once_with(ctx, include_face_strength=False)
    read.assert_called_once_with(ctx.active_object)
    read.side_effect = RuntimeError("BEVEL_NATIVE_BROKEN")
    with pytest.raises(RuntimeError, match="BEVEL_NATIVE_BROKEN"):
        uv.with_bevel_roles(ctx, Mock())


def _record(**fields):
    """A record of the core: `replace` answers it with a copy."""
    return make_dataclass("Record", fields)(**fields)


@pytest.mark.parametrize("confirmed, cut, refused, laid, told", [
    ({}, (), (), [range(12)], None), ({}, (), ("f0",), [range(12), range(6, 12)], None),
    ({}, (), ("f0", "f2"), [range(12), ()], None),
    ({0: 1}, (), ("f0",), [range(12), range(12)], GONE + "f0, f1 ("),
    ({0: 1}, (0,), ("f0",), [range(12), range(12)], GONE + "f0, f1 ("),
    ({0: 1}, (), ("f0", "f2"), [range(12), range(6)], GONE + "f0, f1 ("),
    ({0: 2}, (), (), [range(12)], "Not a bevel, its role is not used: f0"),
], ids=("bound", "one is refused", "all are refused", "a marked one is refused", "a marked one is cut through",
        "one of two refused ones is marked", "a mark on no such bevel"))
def test_select_corners_binds_the_bevels_and_asks_nothing_about_joins(host, confirmed, cut, refused, laid, told):
    """The whole mesh is read, also a part of it that Unwrap refuses. A refused bevel leaves no border in the last reading,
    but for one that the user marked: it is named, its borders stay and the others are read."""
    from cftuv import scaffold_corners as corners

    uv, ctx, roles, read = host
    split = replace(roles.split, topology=replace(roles.split.topology, interrupted=cut))
    read.return_value = replace(roles, split=split, overrides=confirmed)
    faces = dict.fromkeys(f"f{i}" for i in range(5))
    mesh = _record(edges=dict.fromkeys(f"e{i}" for i in range(15)), faces=faces, selected_face_ids=("f4",), marks=())
    blocked = NS(has_blocking=True, diagnostics=(NS(severity="BLOCKING", code="CLOSED", message="a part without seams"),))

    def topology(source):
        return _record(source_snapshot=source, topology_snapshot=NS(patches={}), geometry_facts=NS(chain_facts={}),
                       relation_snapshot=None, bound_bevel_roles=(), diagnostics=blocked)

    def bind(base, *, strips, **_):
        if any(frozenset({f}) in strips for f in refused):
            raise ValueError("BEVEL_BIND_PATCH_SPLIT")
        return NS(strips=strips, junctions=(), contacts=(), feature_roles=())

    api = uv.bridge._scaffold(bevels=True)  # the names and the signatures are those of the core
    vars(api).update(read=Mock(return_value=mesh), bevel_index=Mock(), bind_bevels=bind, prepare_quilts=Mock(),
                     passes=create_autospec(api.passes), corners=create_autospec(api.corners, return_value=()),
                     bevel_corners=create_autospec(api.bevel_corners, return_value=()),
                     adjacencies=create_autospec(api.adjacencies, return_value=("adjacencies",)),
                     ladders=create_autospec(api.ladders, return_value=("ladders",)))
    api.passes.run_pass_0.side_effect = topology
    obj = ctx.active_object
    obj.name, obj.matrix_world = "shape", NS(to_3x3=lambda: NS(determinant=lambda: 1.))

    rows, unread, notes = corners._read(api, obj, corners.Counter())
    assert (rows, unread, len(notes)) == ([], 2, bool(told)) and all(note.startswith(f"shape: {told}") for note in notes)
    assert not any("BEVEL_" in note for note in notes)
    read.assert_called_once_with(obj)
    api.read.assert_called_once()
    sources = [c.args[0] for c in api.passes.run_pass_0.call_args_list]
    assert [{int(m.target_id[1:]) for m in source.marks} for source in sources] == [set(edges) for edges in laid]
    assert all(source.selected_face_ids == tuple(faces) for source in sources)
    assert api.corners.call_args == api.bevel_corners.call_args  # one reading and the bevels bound on it
    assert [b.strips for b in api.corners.call_args.args[2:]] == [tuple(
        frozenset({f}) for f in ("f0", "f2") if f not in refused)] * bool(laid[-1])
    assert api.corners.call_args.args[0].source_snapshot is sources[-1]
    assert vars(api.corners.call_args.args[0].relation_snapshot) == {  # a reader of another relation fails, it is not empty
        "patch_adjacencies": ("adjacencies",), "patch_quad_ladder_relations": ("ladders",)}
    for joins in (api.passes.prepare_inferred_joins, api.passes.run_pass_1_relations, api.prepare_quilts):
        joins.assert_not_called()


def test_pick_and_detach_take_the_bevels_that_unwrap_asks_about(host, capsys):
    """Every strip and junction of the query, one that Unwrap refuses too; none where nothing was found or the roles are stale."""
    _, ctx, roles, read = host
    topology = roles.split.topology
    assert scaffold_bevel.asked(ctx.active_object) == (*topology.chains, *topology.junctions)
    branched = replace(topology, rails=(topology.rails[0], ("BRANCHED", *topology.rails[1][1:])))  # Unwrap does not ask about these
    read.return_value = replace(roles, split=replace(roles.split, topology=branched))
    assert scaffold_bevel.asked(ctx.active_object) == (topology.chains[0], topology.junctions[0])
    marked = replace(roles, split=replace(roles.split, topology=branched), overrides={2: 1})  # but about this one it does
    for read.return_value in (replace(roles, overrides={1: 1}), marked):
        assert scaffold_bevel.asked(ctx.active_object) == (*topology.chains, *topology.junctions)
    read.side_effect = ValueError("BEVEL_ROLE_STALE")
    capsys.readouterr()
    assert scaffold_bevel.asked(ctx.active_object) == ()
    assert "BEVEL_ROLE_STALE using mesh seams" in capsys.readouterr().out
    read.side_effect = RuntimeError("BEVEL_NATIVE_UNAVAILABLE")
    assert scaffold_bevel.asked(ctx.active_object) == ()
    read.side_effect = RuntimeError("BEVEL_NATIVE_BROKEN")
    with pytest.raises(RuntimeError, match="BEVEL_NATIVE_BROKEN"):
        scaffold_bevel.asked(ctx.active_object)


@pytest.fixture
def whole(host, monkeypatch):
    """The rule of a press on a plan of three patches: two of three faces, and a face alone."""
    monkeypatch.setitem(sys.modules, "mathutils.bvhtree", NS(BVHTree=None))
    from cftuv import scaffold_apart
    rows = ("f0", "f1", "f2"), ("f3", "f4", "f5"), ("f6",)
    plan = NS(topology_snapshot=NS(patches={f"patch:{i}": NS(source_face_ids=row) for i, row in enumerate(rows)}))
    return lambda *word: scaffold_apart._whole(plan, *word)


@pytest.mark.parametrize("numbers, said, alone, word", [
    ({}, {0: 1}, (), {0: 1, 1: 1, 2: 1}),  # a wall takes the bevels that Unwrap leaves in its patch, and no other patch
    ({}, {0: 1, 6: 1}, {6}, {0: 1, 1: 1, 2: 1, 6: 1}),  # beside it a bevel that is a patch of its own
    ({}, {0: 1, 3: 1}, (), dict.fromkeys(range(6), 1)),  # walls of two patches
    ({}, {0: 1, 1: 1, 2: 1}, {1}, {0: 1, 1: 1, 2: 1}),  # the whole patch was selected
    ({4: 1, 5: 2, 6: 3}, {0: 4, 1: 4, 2: 4}, (), {0: 4, 1: 4, 2: 4, 4: 1, 5: 2, 6: 3}),  # old words of other patches stay
    ({3: 1, 4: 2, 6: 3}, {3: 0}, (), {3: 0, 4: 0, 5: 0, 6: 3}),  # Attach leaves no word in a patch
])
def test_a_word_goes_on_whole_patches(whole, numbers, said, alone, word):
    assert whole(numbers, said, alone) == word


@pytest.mark.parametrize("said, alone", [
    ({0: 1}, {0}), ({0: 1, 1: 1}, {1}),  # inside a patch, by itself and with its wall
    ({0: 1, 4: 1}, {4}), ({1: 1, 3: 1}, {1}), ({1: 1, 4: 1}, {1, 4}),  # in one of two patches, in both
    ({1: 1, 6: 1}, {1, 6}),  # beside a bevel that Unwrap cuts out
])
def test_a_bevel_left_in_a_patch_is_refused(whole, said, alone):
    with pytest.raises(ValueError) as refused:
        whole({}, said, alone)
    assert str(refused.value) == "APART_BEVEL_SEWN Unwrap does not cut this bevel out yet. Draw a seam around it"


def test_only_unmarked_automatic_queries_can_request_an_original_seam_network(host):
    uv, ctx, roles, read = host
    split = replace(roles.split, node=frozenset(), strip=frozenset(), topology=bf.BevelTopology((), (), (), (), ()))
    empty = replace(roles, split=split, boundary=frozenset(), cuts=frozenset())
    read.return_value = empty
    request, inferred = uv.with_bevel_roles(ctx, lambda r, i, _: (r, i))
    assert inferred and not request.boundary and not request.cuts
    api = NS(bind_bevels=Mock())
    scaffold_bevel.bind(api, None, request)
    assert api.bind_bevels.call_args.kwargs["infer_from_seams"]
    for change in (dict(overrides={1: -1}), dict(source=bf.BEVEL_SELECT_FACE_STRENGTH),
                   dict(ambiguous=frozenset({2}))):
        read.return_value = replace(empty, **change)
        assert uv.with_bevel_roles(ctx, lambda r, i, _: (r, i)) == (None, False)


def test_incomplete_native_network_can_only_be_extended_on_its_same_original_roles(host):
    _, ctx, roles, _ = host
    review = scaffold_bevel.RoleReview(ctx.active_object.data, roles)
    source = NS(marks=[NS(kind="SEAM", target_id=e, value=True) for e in ("e3", "e9")])
    base = NS(diagnostics=NS(has_blocking=False))
    binding = NS(strips=[NS(patch=NS(source_face_ids=("f0", "f2")))],
                 junctions=[NS(source_face_ids=("f1", "f4"))], contacts=(), feature_roles=())
    api = NS(mark_kind=NS(USER="USER", SEAM="SEAM"), bind_bevels=Mock(return_value=binding),
             passes=NS(run_pass_0=Mock(return_value=base), run_pass_1_relations=Mock(return_value=base)))
    assert review.existing_network(api, source) is None
    assert review.roles is roles
    source.marks.pop()
    assert review.existing_network(api, source) is None
    api.passes.run_pass_0.assert_called_once()


def test_a_rust_module_older_than_the_addon_is_named_in_one_way(monkeypatch):
    """Blender keeps the module it loaded at its start, so a new add-on can meet an old one until the restart."""
    import numpy as np

    old = ((0,), (), (), (), (), (), False, ((), (), (), (), ()), "")
    refusal, trusted = "BEVEL_INVALID_REQUEST", ((),)

    def native(data, mode, *_):
        if mode == "PATCHES":
            raise ValueError(refusal)
        return (*old, *trusted)

    monkeypatch.setattr(bevel_native, "_columns", lambda *_: (native, (b"",) * 7, np.zeros(1, np.uint8), b"", None, None))
    words = "NATIVE_REQUIRED Restart Blender with the updated Rust module$"
    with pytest.raises(RuntimeError, match="BEVEL_PATCHES_" + words):
        bevel_native.whole_mesh_roles(NS(mode="OBJECT"))
    with pytest.raises(RuntimeError, match="BEVEL_TURNS_" + words):
        bevel_native._decode_roles(old, strip_borders=True)
    refusal = "BEVEL_NON_MANIFOLD"
    with pytest.raises(ValueError, match="^BEVEL_NON_MANIFOLD$"):
        bevel_native.whole_mesh_roles(NS(mode="OBJECT"))
    trusted = ()  # it tells of the marks for the whole mesh only
    with pytest.raises(RuntimeError, match="BEVEL_MARKS_" + words):
        bevel_native.whole_mesh_roles(NS(mode="OBJECT"))


@pytest.mark.parametrize("rails", [("BRANCHED", (), (), (), ()), ("OPEN", (1,), (7,), (12,), (13,))], ids=("no quads", "short"))
def test_a_piece_that_is_not_read_between_two_seams_takes_no_strip_with_it(host, rails):
    """A short piece can have its sides and its ends the other way round. Its seams are borders, so either strip stands alone."""
    uv, ctx, roles, read = host
    mesh = ctx.active_object.data
    mesh.polygons.append(NS(loop_indices=range(len(mesh.loops), len(mesh.loops) + 4)))
    mesh.loops.extend(NS(edge_index=e) for e in (1, 12, 7, 13))
    t = roles.split.topology
    t = replace(t, chains=(*t.chains, frozenset({5})), rails=(*t.rails, rails))
    split = replace(roles.split, strip=roles.split.strip | {5}, topology=t)
    read.return_value = replace(roles, split=split, boundary=roles.boundary | {12, 13})
    part, inferred, _ = uv.with_bevel_roles(ctx, lambda *args: args)
    assert (part.split.strip, part.split.node, inferred) == ({0, 2}, {1, 3}, True)
    assert part.split.topology.rails == t.rails[:2] and part.boundary == roles.boundary


def test_disconnected_ambiguity_and_branch_keep_the_independent_rail(host):
    uv, ctx, roles, read = host
    t = roles.split.topology
    t = replace(t, rails=(("BRANCHED", (), (), (), ()), t.rails[1]))
    read.return_value = replace(roles, split=replace(roles.split, topology=t), ambiguous=frozenset({4}))
    part, warnings = uv.with_bevel_roles(ctx, lambda r, _, w: (r, w))
    assert part.split.strip == {2} and part.split.node == {3} and part.ambiguous == {4}
    assert "BEVEL_CHAIN_RAILS_UNRESOLVED" in warnings
    read.return_value = replace(read.return_value, overrides={0: 1})  # the user speaks of it: it is asked about and leaves by name
    (part, _, warnings), seen, _ = _reviewed(uv, ctx, lambda stage, strips, _: "BEVEL_BIND_RAILS" if 0 in strips else "")
    assert [p.split.strip for p in seen] == [{0, 2}, {2}] and part.split.node == {3} and part.ambiguous == {4}
    assert part.boundary == set(range(12)) - {9} and warnings[-1].startswith(GONE + "f0, f1 (")


@pytest.mark.parametrize("slot", ["rail", "end"])
def test_a_shared_rail_cannot_let_an_inferred_neighbour_replace_the_artist(host, slot):
    uv, ctx, roles, read = host
    mesh = ctx.active_object.data
    mesh.loops[mesh.polygons[2].loop_indices[0]].edge_index = 0
    t = roles.split.topology
    a = t.rails[0] if slot == "rail" else ("OPEN", (1,), (2,), (0,), (3,))
    t = replace(t, rails=(a, ("OPEN", (0,), (8,), (7,), (9,))))
    read.return_value = replace(roles, split=replace(roles.split, topology=t), overrides={2: 1},
                                boundary=roles.boundary - {6})
    part, inferred, warnings = uv.with_bevel_roles(ctx, lambda *args: args)
    assert not inferred and "BEVEL_BIND_RAIL_NEIGHBOR" in warnings
    assert part.split.strip == {2} and part.split.node == {3}
    assert part.cuts == {9} and part.boundary == {0, 7, 8, 10, 11}


@pytest.mark.parametrize("ends", [((0, 3), (0, 9)), ((3, 0), (0, 9)), ((3, 0), (9, 0))])
def test_two_strips_end_to_end_stand_or_fall_together(host, ends):
    """The seam of the artist between them is an end of both, with no junction there."""
    uv, ctx, roles, read = host
    mesh = ctx.active_object.data
    mesh.loops[mesh.polygons[2].loop_indices[0]].edge_index = 0
    t = roles.split.topology
    rows = zip(((1,), (6,)), ((2,), (8,)), ends)
    t = replace(t, rails=tuple(("OPEN", a, b, (start,), (end,)) for a, b, (start, end) in rows))
    read.return_value = replace(roles, split=replace(roles.split, topology=t))
    part, inferred, warnings = uv.with_bevel_roles(ctx, lambda *args: args)
    assert (part, inferred, warnings) == (read.return_value, True, [])
    review = scaffold_bevel.RoleReview(mesh, part)
    assert review.groups == [({0, 1}, {0, 1})]
    assert scaffold_bevel._subset(mesh, part, *review.groups[0]).split.topology == t


def test_two_inferred_claims_of_one_rail_only_remove_each_other(host):
    uv, ctx, roles, read = host
    mesh = ctx.active_object.data
    mesh.loops[mesh.polygons[2].loop_indices[0]].edge_index = 0
    t = roles.split.topology
    t = replace(t, chains=(*t.chains, frozenset({4})),
                rails=(t.rails[0], ("OPEN", (0,), (8,), (7,), (9,)), ("OPEN", (12,), (13,), (14,), ())))
    split = replace(roles.split, strip=roles.split.strip | {4}, topology=t)
    read.return_value = replace(roles, split=split, overrides={4: 1}, boundary=roles.boundary - {6} | {12, 13})
    part, inferred, warnings = uv.with_bevel_roles(ctx, lambda *args: args)
    assert not inferred and "BEVEL_BIND_RAIL_NEIGHBOR (x2)" in warnings
    assert part.split.strip == {4} and not part.split.node
    assert not part.cuts and part.boundary == {12, 13}


@pytest.mark.parametrize("origin", [bf.BEVEL_SELECT_FACE_STRENGTH, bf.BEVEL_SELECT_GEOMETRIC])
def test_a_role_on_a_face_that_is_no_such_bevel_is_named_and_not_used(host, origin):
    uv, ctx, roles, read = host
    strength = origin == bf.BEVEL_SELECT_FACE_STRENGTH
    roles = replace(roles, marked=MARKED if strength else frozenset())
    for overrides, face in (({4: 2}, 4), ({0: 2}, 0)):
        read.return_value = replace(roles, source=origin, overrides={**overrides, 3: 2})
        part, inferred, warnings = uv.with_bevel_roles(ctx, lambda *args: args)
        assert part == replace(roles, source=origin, overrides={3: 2}) and not inferred
        assert warnings == [f"Not a bevel, its role is not used: f{face}"]
        read.return_value = replace(roles, source=origin, overrides=overrides)
        part, inferred, _ = uv.with_bevel_roles(ctx, lambda *args: args)
        assert part == replace(roles, source=origin) and inferred is not strength  # as without this role


def test_component_review_indexes_polygon_edges_only_once(host):
    _, ctx, roles, _ = host
    mesh = ctx.active_object.data
    seen = []

    class Polygons(list):
        def __getitem__(self, index):
            seen.append(index)
            return super().__getitem__(index)

    mesh.polygons = Polygons(mesh.polygons)
    lookup = scaffold_bevel._scope_index(mesh, roles)
    parts = [scaffold_bevel._subset(mesh, roles, strips, nodes, lookup)
             for strips, nodes in scaffold_bevel._components(roles.split.topology)]
    assert sorted(seen) == [0, 1, 2, 3]
    assert [p.cuts for p in parts] == [{3}, {9}]
    assert scaffold_bevel._subset(mesh, roles, {0}, {1}, lookup) is None
    assert len(seen) == 4


def test_an_excluded_face_reaches_the_core_with_every_part_of_the_network(host):
    """It lies outside the strips. A junction beside it needs the word also when the parts are checked one by one."""
    _, ctx, roles, _ = host
    roles = replace(roles, overrides={4: -1, 2: 1})
    review = scaffold_bevel.RoleReview(ctx.active_object.data, roles)
    parts = [scaffold_bevel._subset(review.mesh, roles, strips, nodes, index)
             for index in (scaffold_bevel._scope_index(review.mesh, roles), None)
             for strips, nodes in scaffold_bevel._components(roles.split.topology)]
    assert [p.overrides for p in parts] == [{4: -1}, {4: -1, 2: 1}] * 2
    for part in (roles, *parts):
        api = NS(bind_bevels=Mock())
        scaffold_bevel.bind(api, None, part)
        assert api.bind_bevels.call_args.kwargs["excluded_faces"] == {"f4"}
