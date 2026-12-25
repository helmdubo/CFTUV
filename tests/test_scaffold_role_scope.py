"""Only a speculative, disconnected role network may lose its virtual seams."""

from dataclasses import make_dataclass, replace
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock, call, create_autospec

import pytest

from cftuv import bevel_faces as bf, bevel_native, scaffold_bevel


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
        return pipeline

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
    strength = replace(roles, source=bf.BEVEL_SELECT_FACE_STRENGTH)
    read.return_value = strength
    inspect = Mock(side_effect=ValueError("BEVEL_BIND_PATCH_PARTIAL"))
    with pytest.raises(ValueError, match="BEVEL_BIND_PATCH_PARTIAL"):
        uv.with_bevel_roles(ctx, inspect)
    inspect.assert_called_once_with(strength, False, [])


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


@pytest.mark.parametrize("confirmed, refused, laid", [
    ({}, (), [range(12)]), ({}, ("f0",), [range(12), range(6, 12)]), ({}, ("f0", "f2"), [range(12), ()]),
    ({0: 1}, ("f0",), [range(12), ()]), ({0: 2}, (), [()]),
], ids=("bound", "one is refused", "all are refused", "a marked one is refused", "a mark on no such bevel"))
def test_select_corners_binds_the_bevels_and_asks_nothing_about_joins(host, confirmed, refused, laid):
    """The whole mesh is read, also a part of it that Unwrap refuses. A refused bevel leaves no border in the last reading."""
    from cftuv import scaffold_corners as corners

    uv, ctx, roles, read = host
    read.return_value = replace(roles, overrides=confirmed)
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
    assert (rows, unread) == ([], 2) and notes == ([f"shape: no bevel is read, {why}" for why in (
        "BEVEL_BIND_AUTHORED_ROLE face=0" if not refused else "BEVEL_BIND_PATCH_SPLIT",)] if confirmed else [])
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
    """Every strip and junction of the query; none where nothing was found, and none, by name, where a marked one is refused."""
    _, ctx, roles, read = host
    topology = roles.split.topology
    assert scaffold_bevel.asked(ctx.active_object) == (*topology.chains, *topology.junctions)
    branched = replace(topology, rails=(topology.rails[0], ("BRANCHED", *topology.rails[1][1:])))  # Unwrap does not ask about these
    read.return_value = replace(roles, split=replace(roles.split, topology=branched))
    assert scaffold_bevel.asked(ctx.active_object) == (topology.chains[0], topology.junctions[0])
    read.return_value = replace(roles, overrides={1: 1})
    capsys.readouterr()
    assert scaffold_bevel.asked(ctx.active_object) == ()
    assert "BEVEL_BIND_AUTHORED_ROLE face=1 using mesh seams" in capsys.readouterr().out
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
    refusal = "BEVEL_INVALID_REQUEST"

    def native(data, mode, *_):
        if mode == "PATCHES":
            raise ValueError(refusal)
        return old

    monkeypatch.setattr(bevel_native, "_columns", lambda *_: (native, (b"",) * 7, np.zeros(1, np.uint8), b"", None, None))
    words = "NATIVE_REQUIRED Restart Blender with the updated Rust module$"
    with pytest.raises(RuntimeError, match="BEVEL_PATCHES_" + words):
        bevel_native.whole_mesh_roles(NS(mode="OBJECT"))
    with pytest.raises(RuntimeError, match="BEVEL_TURNS_" + words):
        bevel_native._decode_roles(old, strip_borders=True)
    refusal = "BEVEL_NON_MANIFOLD"
    with pytest.raises(ValueError, match="^BEVEL_NON_MANIFOLD$"):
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
    read.return_value = replace(read.return_value, overrides={0: 1})
    with pytest.raises(ValueError, match="BEVEL_CHAIN_RAILS_UNRESOLVED"):
        uv.with_bevel_roles(ctx, lambda r, *_: scaffold_bevel.prepare(None, None, r))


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
    read.return_value = replace(roles, split=split, overrides={4: 1}, boundary=roles.boundary | {12, 13})
    part, inferred, warnings = uv.with_bevel_roles(ctx, lambda *args: args)
    assert not inferred and "BEVEL_BIND_RAIL_NEIGHBOR (x2)" in warnings
    assert part.split.strip == {4} and not part.split.node
    assert not part.cuts and part.boundary == {12, 13}


@pytest.mark.parametrize("origin", [bf.BEVEL_SELECT_FACE_STRENGTH, bf.BEVEL_SELECT_GEOMETRIC])
def test_face_strength_cannot_hide_a_missing_or_conflicting_author_override(host, origin):
    uv, ctx, roles, read = host
    read.return_value = replace(roles, source=origin, overrides={4: 2})
    with pytest.raises(ValueError, match="BEVEL_BIND_AUTHORED_SCOPE face=4"):
        uv.with_bevel_roles(ctx, lambda *args: args)
    read.return_value = replace(roles, source=origin, overrides={0: 2})
    with pytest.raises(ValueError, match="BEVEL_BIND_AUTHORED_ROLE face=0"):
        uv.with_bevel_roles(ctx, lambda *args: args)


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
