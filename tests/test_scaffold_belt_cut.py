"""The host selects one quilt plan and either publishes one validated map or removes it."""

from contextlib import contextmanager, nullcontext
import json
import sys
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, Mock

import pytest

from cftuv import scaffold_bevel


class _Layers(list):
    """The artist edits the second map and renders from the first."""

    def __init__(self):
        super().__init__([NS(name="Render", active_render=True, uv=(1., 2.)),
                          NS(name="Artist", active_render=False, uv=(3., 4.))])
        self.active_index = 1
        self.events = []

    def __contains__(self, name):
        return any(layer.name == name for layer in self)

    def __getitem__(self, key):
        if isinstance(key, str):
            return next(layer for layer in self if layer.name == key)
        return super().__getitem__(key)

    @property
    def active(self):
        return self[self.active_index]

    @active.setter
    def active(self, layer):
        self.active_index = self.index(layer)

    def new(self, name, do_init):
        assert name == "Scaffold" and not do_init
        self.events.append("new")
        self[0].active_render = False
        self.append(NS(name=name, active_render=False, uv=()))
        return self[-1]

    def remove(self, layer):
        self.events.append("remove")
        super().remove(layer)
        self.active_index = 0

    def snapshot(self):
        return self.active_index, tuple((id(x), x.name, x.active_render, x.uv) for x in self)


@pytest.fixture
def host(monkeypatch):
    import bpy

    monkeypatch.setattr(bpy, "props", NS(BoolProperty=Mock()), raising=False)
    monkeypatch.setattr(bpy, "types", NS(Operator=object), raising=False)
    from cftuv import scaffold_uv_operator as uv

    marks = NS(ensure_fresh_name=Mock(), seed_grid=Mock(), _names=lambda name, slot: (f"{slot}-{name}",))
    monkeypatch.setitem(sys.modules, "cftuv.envelope_production_operator",
                        NS(_session=lambda ctx: NS(width_drag_active=False, width_live=None)))
    monkeypatch.setitem(sys.modules, "cftuv.scaffold_uv_marks", marks)
    layers = _Layers()
    matrix = MagicMock()
    matrix.to_3x3.return_value.inverted.return_value.__matmul__.side_effect = lambda v: v
    class Mesh(dict):
        uv_layers, users, library = layers, 1, None

    mesh = Mesh()
    obj = NS(mode="OBJECT", library=None, matrix_world=matrix, data=mesh)
    options = NS(uv_respect_bevels=False, uv_constrained_fill=False, uv_structural_rows=False)
    scene = NS(hotspotuv_decal_mesh=options, hotspotuv_settings=NS(straighten_strips=False))
    ctx = NS(active_object=obj, scene=scene)
    monkeypatch.setattr(uv.bridge, "height_settings", lambda _: ("OFF", 1.))
    measure = uv.bridge._scaffold().quality

    def arrange(case, *, inferred=True):
        bevel = case in ("join", "belt")
        binding = NS(strips=("strip",)) if bevel else None
        if case == "missing_native":
            monkeypatch.setattr(scaffold_bevel.bevel_native, "whole_mesh_roles",
                                Mock(side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")))
        else:
            monkeypatch.setattr(scaffold_bevel, "query", Mock(return_value=(binding, bevel and inferred)))
        source = NS(faces={"f0": object()})
        filters = NS(axes={"patch": (1., 0., 0.)})
        raw = NS(source_snapshot=source, diagnostics=NS(has_blocking=False), filter_snapshot=filters)
        joined = NS(source_snapshot=source, diagnostics=raw.diagnostics, joined=True, filter_snapshot=filters)
        read = Mock(side_effect=lambda ctx, api, roles, *_: (raw, "", roles))
        monkeypatch.setattr(uv, "_relations", read)
        belt = NS(anchors=(("p", "a", "b"),)) if case == "belt" else None
        walls = frozenset({"wall"} if case == "wall" else ())
        checked = {"join": {"main"}, "belt": {"main", "end"}, "slope": {"band", "centre"}}.get(case, set())
        axes = (("band", ("e5", "e7")),) if case == "slope" else ()
        route = {"join": "JOIN_BEVELS", "belt": "BELT_CUT", "profile": "STRUCTURAL_BANDS",
                 "slope": "STRUCTURAL_BANDS", "wall": "STRUCTURAL_BANDS"}.get(case, "PASS_3")
        plan = NS(context=joined if binding else raw, binding=binding, belt=belt, route=route, axes=axes, walls=walls,
                  belt_cuts=(belt,) if belt else (), belt_anchors=belt.anchors if belt else (),
                  belt_islands=("main", "end") if belt else (), checked=frozenset(checked))
        constraints = (NS(island_id="profile", profile_rows=("row",) if case == "profile" else ()),)
        result = NS(diagnostics=("PIN",), row_diagnostics=("ROW_ALIGNED",), patch_by_source_face={"f0": "p"},
                    constraints=constraints)
        charts = {key: {"aligned": True} for key in (*plan.belt_islands, *walls)}
        for key in walls:
            charts[key]["wall_scales"] = {"outer": 1.}
        layout = dict(mode="NEAREST", charts=charts, diagnostics=[], aligned=len(charts), unsupported=0, max_error=0.)
        info = dict(quilts=2, layout=layout, conformal={"main": "LOCAL"}, strip_marks=("grid",))
        required = checked | ({"profile"} if case == "profile" else set()) | {"plain"}
        result.assembly = NS(islands=[NS(id=k) for k in sorted(required | walls)])
        info["quilts"] = len(result.assembly.islands)
        def report(keys):
            xyz = ((0., 0., 0.), (1., 0., 0.), (0., 1., 0.))
            sample = measure([(0, "f0", xyz, ((0., 0.), (1., 0.), (0., 1.)), 0, (0, 1, 2))])[0]
            return {key: NS(valid=True, source_degenerate=0, stretch_max=2., stretch_p95=1.25,
                            worst_face=sample.worst_face, stretch_report=sample.stretch_report,
                            triangle_count=2, flipped=0, collapsed=0, unresolved=0, overlaps=0, overlap_pairs=()) for key in keys}
        quality = report(required)

        def stage(context, solution, **kwargs):
            assert context is ctx and solution is result and layers.active.name == "Scaffold"
            layers.events.append("write")
            layers.active.uv = (7., 8.)
            return nullcontext(info)

        passes = NS(run_pass_2_features=lambda p, _: p, run_pass_3_filters=lambda p, _: p)
        api = NS(features=NS, filters=NS, passes=passes, prepare_quilts=Mock(return_value=joined),
                 read_self_seams=Mock(return_value=[]),
                 assemble_quilts=Mock(return_value=plan), solve_quilts=Mock(return_value=(result, ("PLAN_NOTE",))),
                 layout=Mock(return_value=layout), stage=Mock(side_effect=stage), measure=Mock(return_value=quality),
                 check_walls=Mock(return_value=(("WALL_VERIFIED",), report(walls), set())), guides=Mock(return_value=({}, ())),
                 refine_joined=Mock(return_value=(("refined",), {"loose": "APPLIED"}, ("STRAIGHTENED",))))
        monkeypatch.setattr(uv.bridge, "_scaffold", lambda **_: api)
        return NS(api=api, raw=raw, joined=joined, read=read, plan=plan, result=result, binding=binding,
                  ctx=ctx, mesh=mesh, layers=layers, before=layers.snapshot(), marks=marks, stage=stage,
                  info=info, charts=charts, quality=quality, measure=measure,
                  build=lambda flag, trace: uv._build(ctx, flag, capture=trace))

    return arrange


@pytest.mark.parametrize("observe", [True, False])
@pytest.mark.parametrize("case", ["plain", "manual", "missing_native", "join", "belt", "wall", "slope", "profile"])
def test_one_plan_one_solve_one_write(host, case, observe):
    h = host(case)
    capture = {} if observe else None
    auto = case != "manual"
    h.build(True if auto else None, capture)
    from cftuv.scaffold_uv_operator import inspection_mode
    assert inspection_mode(h.mesh) is auto
    api, plan = h.api, h.plan
    api.prepare_quilts.assert_called_once_with(h.raw, h.binding, automatic=auto)
    api.assemble_quilts.assert_called_once_with(h.joined)
    api.solve_quilts.assert_called_once_with(plan, structural_rows=auto)
    api.layout.assert_called_once()
    assert api.layout.call_args.args[1] is h.result
    assert api.layout.call_args.kwargs["mode"] == ("NEAREST" if auto else "OFF")
    assert api.layout.call_args.kwargs.get("structural_axes") == ({"patch": (1., 0., 0.)} if auto else None)
    assert api.layout.call_args.kwargs["band_axes"] == dict(plan.axes)
    assert api.layout.call_args.kwargs["belt_anchors"] == (plan.belt.anchors if plan.belt else ())
    expected = dict(preserve_flags=True, layout=h.info["layout"])
    if auto:
        expected.update(constrained=True, strip_rows=True)
    if plan.walls:
        expected.update(wall_islands=plan.walls)
        api.check_walls.assert_called_once_with(h.mesh, h.result, plan.walls, h.info)
    api.stage.assert_called_once_with(h.ctx, h.result, **expected)
    if h.binding:
        api.guides.assert_called_once_with(plan.context, h.binding, h.result)
    if h.quality:
        api.measure.assert_called_once_with(h.mesh, h.result, set(h.quality))
    else:
        api.measure.assert_not_called()
    assert h.layers.events == ["new", "write"]
    assert h.layers.active.uv == (7., 8.) and h.layers.snapshot()[1][:2] == h.before[1]
    h.marks.seed_grid.assert_called_once_with(h.mesh, ("grid",))
    if not observe:
        return
    assert capture["plan"] is plan.context and capture["binding"] is h.binding
    assert capture["result"] is h.result and capture["belt"] is plan.belt
    assert capture["quilt_plan"] is plan
    meta = capture["meta"]
    json.dumps(meta, allow_nan=False)
    assert meta["outcome"] == plan.route and meta["notes"] == ["PIN"]
    assert meta["rows"] == (["ROW_ALIGNED"] if auto else [])
    assert meta["guides"] == (["PLAN_NOTE", "WALL_BELT_HEIGHT_SCALE wall {'outer': 1.0}", "WALL_VERIFIED"] if plan.walls else ["PLAN_NOTE"])
    assert meta["conformal"] == ["main LOCAL"] and "charts" not in meta["layout"]
    assert meta["quality"].keys() == {q.id for q in h.result.assembly.islands}
    assert all(v["verdict"] == "ACCEPTED" for v in meta["quality"].values())
    assert [(a["name"], a["status"]) for a in meta["attempts"] if a["status"] != "SKIPPED"] == [
        (plan.route, "ACCEPTED")]
    if case == "missing_native":
        assert meta["attempts"][0]["reason"] == "BEVEL_NATIVE_UNAVAILABLE"
    if h.quality:
        assert meta["attempts"][-1]["peak"] == 2. and meta["attempts"][-1]["max_island_p95"] == 1.25


def test_base_overlap_and_local_source_defect_are_visible(host):
    h = host("plain")
    q = h.quality["plain"]
    h.result.patch_by_source_face["f1"] = "other"
    h.raw.source_snapshot.faces["f1"] = object()
    q.source_degenerate, q.valid, q.overlaps = 1, False, 2
    q.overlap_pairs = (frozenset(("f0", "f1")), frozenset(("f0",)))
    capture = {}
    message, level = h.build(False, capture)
    assert level == "WARNING" and "across patches: 1" in message and "within patches: 1" in message
    record = capture["meta"]["quality"]["plain"]
    assert record["level"] == "BASE" and record["verdict"] == "WARNING"
    assert record["source_degenerate"] == record["within_patch"] == record["between_patches"] == 1


@pytest.mark.parametrize("case, key", [("plain", "plain"), ("join", "main"), ("wall", "wall"), ("manual", "plain")])
@pytest.mark.parametrize("height, reason", [(1., "STRETCH_AREA_P95"), (1.e-7, "STRETCH_SOURCE_SLIVERS")])
def test_final_stretch_warns_on_the_owning_quilt_without_undoing_the_map(host, case, key, height, reason):
    h = host(case)
    xyz = ((0., 0., 0.), (1., 0., 0.), (0., 1., 0.))
    q = h.measure([
        (key, "f0", xyz, ((0., 0.), (1., 0.), (0., 1.)), 1, (5, 6, 7)),
        (key, "f0", (*xyz[:2], (0., height, 0.)), ((2., 0.), (3., 0.), (2., .25)), 3, (8, 9, 11)),
    ])[key]
    (h.api.check_walls.return_value[1] if case == "wall" else h.quality)[key] = q
    capture = {}
    message, level = h.build(None if case == "manual" else False, capture)
    meta = capture["meta"]
    assert level == "WARNING" and "UV stretch" in message and f"{key}/f0" in message
    assert ("source sliver" in message) == (height < 1)
    assert h.layers.events == ["new", "write"] and h.layers.active.uv == (7., 8.)
    record = meta["quality"][key]
    assert record["verdict"] == "WARNING" and record["stretch_warning"] == reason
    assert record["worst_loop_triangle"] == 3 and record["worst_loops"] == (8, 9, 11)
    assert record["stretch_max"] == pytest.approx(.25 / height if height < 1 else 4.)
    assert meta["attempts"][-1]["quality_warnings"] == 1
    assert all(r["verdict"] == "ACCEPTED" for k, r in meta["quality"].items() if k != key)
    json.dumps(meta, allow_nan=False)


@pytest.mark.parametrize("final", ["MATCH", "MISMATCH", "MISSING_UV", "INVALID_UV"])
def test_final_self_seam_lengths_decide_the_warning_independently_of_pins(host, final):
    h = host("join")
    measured = final in ("MATCH", "MISMATCH")
    h.api.read_self_seams.return_value = [
        dict(island_id="main", source_edge_id="e7", initial="MISMATCH", final="MATCH", relative_error=0.),
        dict(island_id="plain", source_edge_id="e9", initial="PENDING_FILL", final=final,
             relative_error=(.25 if final == "MISMATCH" else 0.) if measured else None),
    ]
    capture = {}
    message, level = h.build(False, capture)
    records = capture["meta"]["quality"]
    assert records["main"]["verdict"] == "ACCEPTED"
    row = records["plain"]
    assert row["self_seam_edges"] == 1 and row["self_seam_mismatches"] == int(final == "MISMATCH")
    assert row["self_seam_unmeasured"] == int(not measured)
    assert row["verdict"] == ("ACCEPTED" if final == "MATCH" else "WARNING")
    assert level == ("INFO" if final == "MATCH" else "WARNING")
    assert ("Self-seam" in message) == (final != "MATCH")
    if final == "MISMATCH":
        assert "plain/e9" in message and "25.000%" in message
    assert h.layers.events == ["new", "write"] and h.api.stage.call_count == 1


def test_only_inferred_roles_can_retry_before_planning(host):
    h = host("join")
    h.api.prepare_quilts.side_effect = [ValueError("BEVEL_JOIN_INVALID"), h.raw]
    h.plan.route, h.plan.binding, h.plan.checked = "PASS_3", None, frozenset()
    capture = {}
    h.build(False, capture)
    assert h.read.call_count == 2 and h.read.call_args.args[2] is None
    h.api.prepare_quilts.assert_called_with(h.raw, None, automatic=True)
    h.api.assemble_quilts.assert_called_once_with(h.raw)
    h.api.solve_quilts.assert_called_once_with(h.plan, structural_rows=True)
    assert h.layers.events == ["new", "write"] and capture["binding"] is None
    rejected, accepted = capture["meta"]["attempts"]
    assert rejected == dict(name="INFERRED_BEVELS", status="REJECTED", reason="BEVEL_JOIN_INVALID")
    assert accepted["status"] == "ACCEPTED" and accepted["name"] == "PASS_3"


@pytest.mark.parametrize("case, step, error", [
    ("join", "prepare_quilts", "BEVEL_JOIN_INVALID"),
    ("join", "assemble_quilts", "BEVEL_JOIN_INVALID"),
    ("belt", "assemble_quilts", "BELT_CUT_CLUSTER_CHANGED"),
    ("slope", "solve_quilts", "SLOPE_BAND_FRAME"),
    ("profile", "solve_quilts", "QUILT_TOPOLOGY_CHANGED"),
    ("belt", "layout", "BELT_HEIGHT_CONFLICT"),
])
def test_failed_planning_or_placement_does_not_allocate_a_map(host, case, step, error):
    h = host(case, inferred=step != "prepare_quilts")
    getattr(h.api, step).side_effect = ValueError(error)
    capture = {}
    with pytest.raises(ValueError, match=error):
        h.build(True, capture)
    assert h.read.call_count == 1 and not capture
    assert h.api.solve_quilts.call_count == int(step in ("solve_quilts", "layout"))
    h.api.stage.assert_not_called()
    assert not h.layers.events and h.layers.snapshot() == h.before


def test_a_triangle_below_the_stored_step_is_a_warning_and_one_more_collapse_is_a_refusal(host):
    h = host("plain")
    q = h.quality["plain"]
    q.collapsed = q.unresolved = 1
    capture = {}
    h.build(True, capture)
    assert h.info["quality"]["plain"]["verdict"] == "WARNING" and h.info["quality"]["plain"]["unresolved"] == 1
    q.collapsed = 2
    with pytest.raises(ValueError, match="QUILT_INVALID_UV"):
        h.build(True, {})


@pytest.mark.parametrize("case, failure, error", [
    ("belt", "unaligned", "QUILT_HEIGHT_UNRESOLVED"),
    ("belt", "degenerate", "QUILT_INVALID_UV"),
    ("join", "bad_stitch", "BEVEL_JOIN_BROKEN_EDGE"),
    ("join", "guides", "BEVEL_JOIN_GUIDE"),
    ("join", "stage", "BEVEL_JOIN_WRITE_ERROR"),
    ("wall", "unaligned", "QUILT_HEIGHT_UNRESOLVED"),
    ("wall", "wall_check", "WALL_BELT_INVALID_UV"),
    ("wall", "inverted", "WALL_BELT_ORIENTATION"),
    ("slope", "missing", "QUILT_INVALID_UV"),
    ("profile", "invalid", "QUILT_INVALID_UV"),
    ("profile", "switched", "SCAFFOLD_UV_LAYER_CHANGED"),
    ("plain", "seed", "MARK_ATTRIBUTE_COLLISION"),
    ("plain", "unmeasured", "QUILT_INVALID_UV"),
    ("plain", "flipped", "QUILT_INVALID_UV"),
    ("plain", "collapsed", "QUILT_INVALID_UV"),
])
def test_late_failure_removes_only_the_new_map_without_retry(host, case, failure, error):
    h = host(case)
    if failure == "unaligned":
        h.charts["end" if h.plan.belt else "wall"]["aligned"] = False
    elif failure == "inverted":
        h.charts["wall"]["wall_scales"]["side"] = -1.
    elif failure == "wall_check":
        h.api.check_walls.return_value[2].add("wall")
    elif failure == "degenerate":
        h.quality["end"].source_degenerate = 1
    elif failure == "missing":
        del h.quality["centre"]
    elif failure == "unmeasured":
        del h.quality["plain"]
    elif failure in ("flipped", "collapsed"):
        setattr(h.quality["plain"], failure, 1)
    elif failure == "invalid":
        h.quality["profile"].valid = False
    elif failure == "stage":
        @contextmanager
        def partial_write(*args, **kwargs):
            with h.stage(*args, **kwargs) as info:
                yield info
                raise ValueError(error)
        h.api.stage.side_effect = partial_write
    elif failure == "switched":
        def switch(*args, **kwargs):
            written = h.stage(*args, **kwargs)
            h.layers.active_index = 0
            return written
        h.api.stage.side_effect = switch
    else:
        failing = dict(bad_stitch=h.api.measure,
                       guides=h.api.guides, seed=h.marks.seed_grid)
        failing[failure].side_effect = ValueError(error)
    capture = {}
    with pytest.raises(ValueError, match=error) as rejected:
        h.build(True, capture)
    if failure in ("inverted", "wall_check", "unmeasured"):
        data = rejected.value.quality
        assert set(data) == {q.id for q in h.result.assembly.islands}
        if failure == "unmeasured":
            assert data["plain"]["verdict"] == "UNMEASURED"
        else:
            assert data["wall"]["reason"] == error and data["wall"]["verdict"] == "REJECTED"
    assert h.read.call_count == h.api.assemble_quilts.call_count == h.api.solve_quilts.call_count == 1
    assert h.api.stage.call_count == 1 and h.layers.events == ["new", "write", "remove"]
    assert h.layers.snapshot() == h.before and not capture
    if failure != "seed":
        h.marks.seed_grid.assert_not_called()


def test_join_refines_only_unaligned_guides_and_publishes_their_marks(host):
    h = host("belt")
    h.api.guides.return_value = ({"end": "aligned", "loose": "unconstrained"}, ("GUIDES",))
    capture = {}
    h.build(True, capture)
    h.api.refine_joined.assert_called_once_with(h.mesh, h.result, {"loose": "unconstrained"}, centered=True)
    h.marks.seed_grid.assert_called_once_with(h.mesh, ("grid", "refined"))
    assert h.info["joined_guides"] == {"end": "REFUSED HEIGHT_ALIGNED", "loose": "APPLIED"}
    assert capture["meta"]["guides"] == ["GUIDES", "JOINED_GUIDES end REFUSED HEIGHT_ALIGNED",
                                          "STRAIGHTENED", "PLAN_NOTE"]
    assert h.layers.events == ["new", "write"]
