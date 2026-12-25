"""The host selects one quilt plan and either publishes it, every bad quilt named, or leaves all as it was."""

from contextlib import contextmanager, nullcontext
from hashlib import blake2s
import json
import sys
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, Mock, patch

import pytest

from cftuv import scaffold_bevel

REF, LAST = ".cftuv_ref_" + "ab12" * 6, ".cftuv_last_" + "ab12" * 6
LONE = ".cftuv_ref_" + "0" * 24
MAPS = [".cftuv_ref_" + "cd34" * 6, ".cftuv_last_" + "cd34" * 6]  # two UV maps under the names of a pair


def _home(name):
    return ".cftuv_home_" + blake2s(name.encode(), digest_size=12).hexdigest()


class _Corner(list):
    """The data of an attribute of a mesh with one face corner. The owner holds it as a plain tuple."""

    def __init__(self, owner):
        super().__init__([NS(vector=owner.uv)])
        self.owner = owner

    def foreach_get(self, key, flat):
        assert key == "vector" and len(flat) == len(self.owner.uv)
        flat[:] = type(flat)(flat.typecode, self.owner.uv)

    def foreach_set(self, key, flat):
        assert key == "vector" and len(flat) == len(self.owner.uv)
        self.owner.uv = tuple(flat)


class _Attributes(list):
    """Blender keeps the active attribute as an index: an entry that comes or goes in front of it moves it.

    The UV maps are attributes too, held by the layers."""

    def __init__(self, names, active, layers):
        super().__init__(NS(name=n, data_type="FLOAT2" if n in MAPS else "FLOAT_VECTOR", domain="CORNER") for n in names)
        self.active_index, self.layers = self.find(active), layers

    def new(self, name, data_type, domain):
        assert name not in self
        self.insert(0, NS(name=name, data_type=data_type, domain=domain, uv=(0.,) * 3))

    def find(self, name):
        return next((i for i, a in enumerate(self) if a.name == name), -1)

    def keys(self):
        return [a.name for a in self]

    def __contains__(self, name):
        return self.find(name) >= 0 or name in self.layers

    def __getitem__(self, key):
        if isinstance(key, str) and self.find(key) < 0:
            return NS(name=key, data=_Corner(self.layers[key]))
        item = super().__getitem__(self.find(key) if isinstance(key, str) else key)
        if hasattr(item, "uv"):
            item.data = _Corner(item)
        return item

    @property
    def active(self):
        return self[self.active_index] if 0 <= self.active_index < len(self) else None


class _Layers(list):
    """The artist edits the second map and renders from the first."""

    def __init__(self):
        super().__init__([NS(name="Render", active_render=True, uv=(1., 2.)),
                          NS(name="Artist", active_render=False, uv=(3., 4.))])
        self.active_index = 1
        self.events = []

    def __contains__(self, name):
        return any(layer.name == name for layer in self)

    def keys(self):
        return [layer.name for layer in self]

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

    monkeypatch.setitem(sys.modules, "cftuv.envelope_production_operator",
                        NS(_session=lambda ctx: NS(width_drag_active=False, width_live=None)))
    layers = _Layers()
    matrix = MagicMock()
    matrix.to_3x3.return_value.inverted.return_value.__matmul__.side_effect = lambda v: v
    class Mesh(dict):
        uv_layers, users, library, override_library, is_editable = layers, 1, None, None, True

    mesh = Mesh()
    mesh.attributes = attrs = _Attributes(["sharp_face", REF, LAST, LONE, "color", *MAPS, "uv_b"], "color", layers)
    mesh.polygons = [NS(index=0, loop_start=0, loop_total=1, area=.5)]
    obj = NS(mode="OBJECT", library=None, override_library=None, is_editable=True, matrix_world=matrix, data=mesh)
    ctx = NS(active_object=obj, scene=NS(hotspotuv_decal_mesh=NS(keep_texel_density=False, walls_apart=True,
                                                           cut_inner_corners=False)))
    monkeypatch.setattr(uv.bridge, "height_settings", lambda _: ("OFF", 1.))
    measure = uv.bridge._scaffold().quality

    def arrange(case, *, inferred=True, working=False):
        if working:
            attrs.new(_home("Artist"), "FLOAT_VECTOR", "CORNER")
            attrs[_home("Artist")].uv, attrs.active_index = (3., 3., 1.), attrs.find("color")
        bevel = case in ("join", "belt")
        binding = NS(strips=("strip",)) if bevel else None
        if case == "missing_native":
            monkeypatch.setattr(scaffold_bevel.bevel_native, "whole_mesh_roles",
                                Mock(side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")))
        else:
            monkeypatch.setattr(scaffold_bevel, "query", Mock(return_value=(binding, bevel and inferred)))
        source = NS(faces={"f0": object()}, marks=())
        raw = NS(source_snapshot=source, diagnostics=NS(has_blocking=False), filter_snapshot=NS(diagnostics=()),
                 topology_snapshot=NS(patches={f"patch:{i}": NS(source_face_ids=(f"f{i}", "f99")) for i in range(9)}))
        joined = NS(**vars(raw), joined=True)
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
        plan.context.filter_snapshot = NS(diagnostics=(), lines=())
        constraints = (NS(island_id="profile", profile_rows=("row",) if case == "profile" else ()),)
        result = NS(form_outcomes=(), diagnostics=("PIN",), row_diagnostics=("ROW_ALIGNED",), patch_by_source_face={"f0": "p"},
                    constraints=constraints, line_outcomes=())
        charts = {key: {"aligned": True} for key in (*plan.belt_islands, *walls)}
        for key in walls:
            charts[key]["wall_scales"] = {"outer": 1.}
        layout = dict(mode="NEAREST", charts=charts, diagnostics=[], aligned=len(charts), unsupported=0, max_error=0.)
        info = dict(quilts=2, layout=layout, conformal={"main": "LOCAL"})
        required = checked | ({"profile"} if case == "profile" else set()) | {"plain"}
        result.assembly = NS(islands=[NS(id=k) for k in sorted(required | walls)])
        info["quilts"] = len(result.assembly.islands)
        def report(keys):
            xyz = ((0., 0., 0.), (1., 0., 0.), (0., 1., 0.))
            sample = measure([(0, "f0", xyz, ((0., 0.), (1., 0.), (0., 1.)))], stretch_report=True)[0]
            return {key: NS(valid=True, source_degenerate=0, stretch_max=2., stretch_p95=1.25,
                            worst_face=sample.worst_face, stretch_report=sample.stretch_report,
                            triangle_count=2, flipped=0, collapsed=0, unresolved=0, overlaps=0, overlap_pairs=(),
                            invalid_faces=frozenset()) for key in keys}
        quality = report(required)

        def stage(context, solution, **kwargs):
            assert context is ctx and solution is result and layers.active.name == "Scaffold"
            layers.events.append("write")
            layers.active.uv = (7., 8.)
            return nullcontext(info)

        passes = NS(run_pass_2_features=lambda p, _: p, run_pass_3_filters=Mock(side_effect=lambda p, _: p))
        api = NS(features=NS, filters=NS, passes=passes, prepare_quilts=Mock(return_value=joined),
                 read_self_seams=Mock(return_value=[]), retain=Mock(side_effect=ValueError("QUILT_UNSAFE_PREVIOUS_UV")),
                 assemble_quilts=Mock(return_value=plan), solve_quilts=Mock(return_value=(result, ("PLAN_NOTE",))),
                 layout=Mock(return_value=layout), stage=Mock(side_effect=stage), measure=Mock(return_value=(quality, {})),
                 place=Mock(return_value=({"f0": ((5., 6.),)}, {"f0": ((9., 10., 2.),)}, ())),
                 check_walls=Mock(return_value=(("WALL_VERIFIED",), report(walls), set(), {})))
        monkeypatch.setattr(uv.bridge, "_scaffold", lambda **_: api)
        return NS(api=api, raw=raw, joined=joined, read=read, plan=plan, result=result, binding=binding,
                  ctx=ctx, mesh=mesh, layers=layers, before=layers.snapshot(), stage=stage,
                  attrs=attrs, attrs_before=(tuple(attrs.keys()), attrs.active_index),
                  info=info, charts=charts, quality=quality, measure=measure,
                  build=lambda flag, trace: uv._build(ctx, flag, capture=trace))

    return arrange


@pytest.mark.parametrize("observe", [True, False])
@pytest.mark.parametrize("straighten", [True, False])
@pytest.mark.parametrize("case", ["plain", "missing_native", "join", "belt", "wall", "slope", "profile"])
def test_one_plan_one_solve_one_write(host, case, straighten, observe):
    h = host(case)
    capture = {} if observe else None
    h.build(straighten, capture)
    from cftuv.scaffold_uv_operator import _MAP_MODES, inspection_mode
    assert h.mesh[_MAP_MODES] == {_home("Scaffold"): "S" if straighten else "U"}
    assert inspection_mode(h.mesh) is straighten
    api, plan = h.api, h.plan
    api.place.assert_not_called()  # a map of the artist: the answer goes into a new one, with its home beside it
    assert h.attrs[_home("Scaffold")].uv == (7., 8., 1.)
    api.prepare_quilts.assert_called_once_with(h.raw, h.binding)
    api.assemble_quilts.assert_called_once_with(h.joined)
    api.solve_quilts.assert_called_once_with(plan, structural_rows=True)
    api.layout.assert_called_once()
    assert api.layout.call_args.args[1] is h.result
    assert api.layout.call_args.kwargs["mode"] == "NEAREST"  # the wall cut's height mode never reaches the buttons
    up, = (call.args[1] for call in api.passes.run_pass_3_filters.call_args_list)
    # both buttons and a script: the vertical of the scene and the switches of the panel, at their defaults
    assert vars(up) == {"world_up": (0., 0., 1.), "walls_apart": True, "cut_inner_corners": False}
    assert api.layout.call_args.kwargs["band_axes"] == dict(plan.axes)
    assert api.layout.call_args.kwargs["belt_anchors"] == (plan.belt.anchors if plan.belt else ())
    expected = dict(preserve_flags=True, layout=h.info["layout"], constrained=True, strip_rows=straighten)
    if plan.walls:
        expected.update(wall_islands=plan.walls)
        api.check_walls.assert_called_once_with(h.mesh, h.result, plan.walls, h.info)
    api.stage.assert_called_once_with(h.ctx, h.result, **expected)
    if h.quality:
        api.measure.assert_called_once_with(h.mesh, h.result, set(h.quality))
    else:
        api.measure.assert_not_called()
    assert h.layers.events == ["new", "write"]
    assert h.layers.active.uv == (7., 8.) and h.layers.snapshot()[1][:2] == h.before[1]
    # The accepted press takes the old pair off the mesh; a lone attribute, a UV map and the active one stay.
    assert h.attrs.keys() == [_home("Scaffold"), "sharp_face", LONE, "color", *MAPS, "uv_b"]
    assert h.attrs.active.name == "color"
    if not observe:
        return
    assert capture["plan"] is plan.context and capture["binding"] is h.binding
    assert capture["result"] is h.result and capture["belt"] is plan.belt
    assert capture["quilt_plan"] is plan
    meta = capture["meta"]
    json.dumps(meta, allow_nan=False)
    assert meta["outcome"] == plan.route and meta["notes"] == ["PIN"]
    assert meta["rows"] == ["ROW_ALIGNED"]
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


@pytest.mark.parametrize("case, key", [("plain", "plain"), ("join", "main"), ("wall", "wall")])
@pytest.mark.parametrize("height, reason", [(1., "STRETCH_AREA_P95"), (1.e-7, "STRETCH_SOURCE_SLIVERS")])
def test_final_stretch_warns_on_the_owning_quilt_without_undoing_the_map(host, case, key, height, reason):
    h = host(case)
    xyz = ((0., 0., 0.), (1., 0., 0.), (0., 1., 0.))
    q = h.measure([
        (key, "f0", xyz, ((0., 0.), (1., 0.), (0., 1.))),
        (key, "f0", (*xyz[:2], (0., height, 0.)), ((2., 0.), (3., 0.), (2., .25))),
    ], stretch_report=True)[key]
    (h.api.check_walls.return_value[1] if case == "wall" else h.quality)[key] = q
    capture = {}
    message, level = h.build(False, capture)
    meta = capture["meta"]
    assert level == "WARNING" and "UV stretch" in message and f"{key}/f0" in message
    assert ("source sliver" in message) == (height < 1)
    assert h.layers.events == ["new", "write"] and h.layers.active.uv == (7., 8.)
    record = meta["quality"][key]
    assert record["verdict"] == "WARNING" and record["stretch_warning"] == reason
    assert record["stretch_max"] == pytest.approx(.25 / height if height < 1 else 4.)
    assert meta["attempts"][-1]["quality_warnings"] == 1
    assert all(r["verdict"] == "ACCEPTED" for k, r in meta["quality"].items() if k != key)
    json.dumps(meta, allow_nan=False)


@pytest.mark.parametrize("count, faces", [(1, "f0"), (5, "f0, f1, f2, f3, f4"), (6, "f0, f1, f2, f3, f4 +1 more"),
                                          (8, "f0, f1, f2, f3, f4 +3 more")])
def test_what_became_of_the_cuts_of_the_user_is_one_warning_for_each_code(host, capsys, count, faces):
    """Five patches at most, each by its first face. The console and the trace keep every note."""
    h = host("join")
    apart = [f"BEVEL_JOIN_APART_BY_USER patch:{i} chain:c OVERLAP" for i in range(count)]
    h.api.solve_quilts.return_value = h.result, ("PLAN_NOTE", *apart)
    h.joined.filter_snapshot.diagnostics = (
        NS(code="FILTER_OTHER", entity_ids=("patch:7",)), NS(code="APART_MIXED", entity_ids=("patch:8",)))
    capture = {}
    message, level = h.build(False, capture)
    lines = ["Patches detached only in part, the larger area decides: f8", f"Bevels beside a cut lie apart: {faces}"]
    assert level == "WARNING" and message.split(" | ")[2:4] == lines and "patch:" not in message
    assert not any(code in message for code in ("PLAN_NOTE", "FILTER_OTHER", "APART_", "BEVEL_JOIN"))
    notes = ["PLAN_NOTE", *apart, "APART_MIXED patch:8"]
    assert capture["meta"]["warnings"] == lines and capture["meta"]["guides"] == notes
    printed = capsys.readouterr().out.splitlines()
    assert all(printed.count(f"[CFTUV][Scaffold] {note}") == 1 for note in notes)


@pytest.mark.parametrize("marked, whole, refused", [((), True, False), (("f1", "f99"), True, True), (("f1", "f99"), False, False),
                                                    (("f1",), True, False), (("f0", "f1", "f99"), True, False)])
def test_sound_bevels_alone_are_no_map_of_a_mesh_with_marks(host, monkeypatch, marked, whole, refused):
    """The one quilt with a wall is broken, the other is a marked bevel. Without the word the object keeps such a map, and so
    does one whose every face the user named: it has no wall that could be broken."""
    h = host("profile")
    from cftuv import scaffold_uv_operator as uv
    real = uv._prepare
    monkeypatch.setattr(uv, "_prepare", lambda *args, **kwargs: (*real(*args, **kwargs)[:-1], set(marked)))
    for quilt, patches in zip(h.result.assembly.islands, (["patch:0"], ["patch:1"] if whole else ["patch:1", "patch:2"])):
        quilt.patch_ids = patches
    assert [q.id for q in h.result.assembly.islands] == ["plain", "profile"]
    _spoil(h, "plain", "flipped")
    if refused:
        with pytest.raises(ValueError, match="^QUILT_INVALID_UV"):
            h.build(False, {})
        assert h.layers.snapshot() == h.before
    else:
        capture = {}
        h.build(False, capture)
        assert _verdicts(capture) == dict(plain="BROKEN", profile="ACCEPTED")


def test_a_junction_without_a_place_and_a_broken_quilt_are_both_named(host):
    """It lies apart as a sound quilt of its own, so the object is written. That must not hide what is broken."""
    h = host("profile")
    h.api.solve_quilts.return_value = h.result, ("BEVEL_JOIN_APART patch:1", "BEVEL_JOIN_APART_BY_USER patch:2 chain:c OVERLAP")
    _spoil(h, "plain", "flipped")
    capture = {}
    message, level = h.build(False, capture)
    lines = message.split(" | ")
    assert level == "WARNING" and _verdicts(capture) == dict(plain="BROKEN", profile="ACCEPTED")
    assert sum(line.startswith("BROKEN plain/") for line in lines) == 1
    assert {"Bevels without a place lie apart: f1", "Bevels beside a cut lie apart: f2"} <= set(lines)


@pytest.mark.parametrize("kind, word, count, named", [
    ("APART", "", 3, "f1, f2, f3"), ("APART", "f1", 3, "f2, f3"), ("SEAM", "f1", 3, "f1, f2, f3"),
    ("APART", "f1 f2 f3", 3, "f3"), ("APART", "f1 f2", 2, None)])
def test_a_bevel_the_artist_detached_is_no_news(host, kind, word, count, named):
    """Not named: with the word, and no seam left that the plan would join. Named: the same without the word, or with the
    word and a seam that did not hold. The console has all of them."""
    h = host("join")
    notes = [f"BEVEL_JOIN_APART_BY_USER patch:{end}" for end in ("1", "2", "3 chain:c OVERLAP")][:count]
    h.api.solve_quilts.return_value = h.result, tuple(notes)
    h.joined.source_snapshot.marks = [NS(kind=NS(value=kind), target_id=face) for face in word.split()]
    capture = {}
    message, _ = h.build(False, capture)
    assert [line.partition(": ")[2] for line in message.split(" | ") if "lie apart" in line] == [named] * (named is not None)
    assert capture["meta"]["guides"] == notes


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
    h.api.prepare_quilts.assert_called_with(h.raw, None)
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
    ("join", "bad_stitch", "BEVEL_JOIN_BROKEN_EDGE"),
    ("join", "stage", "BEVEL_JOIN_WRITE_ERROR"),
    ("slope", "missing", "QUILT_INVALID_UV"),
    ("profile", "every_quilt", "QUILT_INVALID_UV"),
    ("profile", "switched", "SCAFFOLD_UV_LAYER_CHANGED"),
    ("plain", "status", "UV_STATUS_UNAVAILABLE"),
    ("plain", "unmeasured", "QUILT_INVALID_UV"),
    ("plain", "flipped", "QUILT_INVALID_UV"),
    ("plain", "collapsed", "QUILT_INVALID_UV"),
    ("plain", "slit", "SLIT_CROSSED e7 v3"),
])
def test_late_failure_removes_only_the_new_map_without_retry(host, monkeypatch, case, failure, error):
    h = host(case)
    if failure == "missing":
        del h.quality["centre"]
        h.quality["plain"].flipped = 1  # a bad quilt beside one nobody measured
    elif failure == "unmeasured":
        del h.quality["plain"]
    elif failure == "every_quilt":
        h.quality["profile"].valid, h.quality["plain"].flipped = False, 1
    elif failure in ("flipped", "collapsed", "slit"):
        _spoil(h, "plain", failure)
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
    elif failure == "status":  # after _verify, before the trace is published
        from cftuv import scaffold_uv_operator as uv
        monkeypatch.setattr(uv.bridge, "rows_status", Mock(side_effect=ValueError(error)))
    else:
        assert failure == "bad_stitch"
        h.api.measure.side_effect = ValueError(error)
    capture = {}
    with pytest.raises(ValueError, match=error) as rejected:
        h.build(True, capture)
    bad = dict(missing="centre plain", unmeasured="plain", every_quilt="plain profile", flipped="plain", collapsed="plain",
               slit="plain").get(failure)
    if bad:
        data = rejected.value.quality
        assert set(data) == {q.id for q in h.result.assembly.islands}
        assert " ".join(sorted(k for k, r in data.items() if r.get("reason") == error)) == bad
        unmeasured = {"missing": "centre", "unmeasured": "plain"}.get(failure)
        assert {k: r["verdict"] for k, r in data.items()} == {
            k: "UNMEASURED" if k == unmeasured else "REJECTED" if k in bad.split() else "ACCEPTED" for k in data}
    h.api.retain.assert_not_called()  # there is a previous map; without one quilt good by its own fill nobody asks it
    assert h.read.call_count == h.api.assemble_quilts.call_count == h.api.solve_quilts.call_count == 1
    assert h.api.stage.call_count == 1 and h.layers.events == ["new", "write", "remove"]
    assert h.layers.snapshot() == h.before and not capture
    assert (tuple(h.attrs.keys()), h.attrs.active_index) == h.attrs_before and REF in h.attrs and LAST in h.attrs


def _spoil(h, key, failure):
    """One quilt is bad at the final readback."""
    if failure == "unaligned":
        h.charts[key]["aligned"] = False
    elif failure == "inverted":
        h.charts[key]["wall_scales"]["side"] = -1.
    elif failure == "wall_check":
        h.api.check_walls.return_value[2].add(key)
    elif failure == "degenerate":
        h.quality[key].source_degenerate = 1
    elif failure == "invalid":
        h.quality[key].valid = False
    elif failure == "slit":
        (h.api.check_walls if key in h.plan.walls else h.api.measure).return_value[-1][key] = "SLIT_CROSSED e7 v3"
    elif failure == "across":
        h.result.patch_by_source_face["f1"] = "other"
        h.raw.source_snapshot.faces["f1"] = object()
        h.api.check_walls.return_value[1][key].overlap_pairs = (frozenset(("f0", "f1")),)
    else:
        assert failure in ("flipped", "collapsed")
        setattr(h.quality[key], failure, 1)


def _verdicts(capture):
    json.dumps(capture["meta"], allow_nan=False)
    return {k: r["verdict"] for k, r in capture["meta"]["quality"].items()}


@pytest.mark.parametrize("case, key, failure, reason", [
    ("belt", "end", "unaligned", "QUILT_HEIGHT_UNRESOLVED"),
    ("belt", "end", "degenerate", "QUILT_INVALID_UV"),
    ("wall", "wall", "unaligned", "QUILT_HEIGHT_UNRESOLVED"),
    ("wall", "wall", "wall_check", "WALL_BELT_INVALID_UV"),
    ("wall", "wall", "inverted", "WALL_BELT_ORIENTATION"),
    ("wall", "wall", "slit", "SLIT_CROSSED e7 v3"),
    ("wall", "wall", "across", "QUILT_INVALID_UV"),
    ("profile", "profile", "invalid", "QUILT_INVALID_UV"),
    ("profile", "profile", "slit", "SLIT_CROSSED e7 v3"),
    ("join", "plain", "flipped", "QUILT_INVALID_UV"),  # tied to nothing, but the object has bevels
])
def test_a_bad_quilt_is_written_and_named_beside_the_others(host, case, key, failure, reason):
    h = host(case)
    _spoil(h, key, failure)
    capture = {}
    message, level = h.build(True, capture)
    assert level == "WARNING" and h.layers.events == ["new", "write"] and h.api.stage.call_count == 1
    assert h.layers.active.name == "Scaffold" and h.layers.active.uv == (7., 8.) and h.layers.snapshot()[1][:2] == h.before[1]
    verdicts, record = _verdicts(capture), capture["meta"]["quality"][key]
    assert verdicts.pop(key) == "BROKEN" and record["reason"] == reason
    assert verdicts and set(verdicts.values()) == {"ACCEPTED"}
    assert message.split(" | ")[2] == (f"BROKEN {key}/f0 {reason}: {int(failure == 'flipped')} flipped, 0 collapsed, "
                                       f"{int(failure == 'across')} overlapping face pairs"
                                       + ", 1 flat source triangles" * (failure == "degenerate"))
    assert capture["meta"]["attempts"][-1]["reason"] == "Verified with quality warnings"
    h.api.retain.assert_not_called()  # the place of the quilt hangs on others: never its old chart


def test_a_quilt_tied_only_by_its_station_axis_never_takes_its_old_chart(host):
    h = host("profile")
    assert h.plan.binding is None and "plain" not in h.plan.checked
    h.result.constraints += (NS(island_id="plain", profile_rows=(), station_axis=(0., 0., 1.)),)
    _spoil(h, "plain", "flipped")
    capture = {}
    h.build(True, capture)
    assert _verdicts(capture) == dict(plain="BROKEN", profile="ACCEPTED")
    h.api.retain.assert_not_called()


@pytest.mark.parametrize("tied", [False, True])
def test_a_quilt_tied_only_as_a_belt_never_takes_its_old_chart(host, tied):
    h = host("profile")
    assert h.plan.binding is None and "plain" not in h.plan.checked
    if tied:
        h.plan.belt_islands, h.charts["plain"] = ("plain",), {"aligned": True}
    _spoil(h, "plain", "flipped")
    capture = {}
    h.build(True, capture)
    assert _verdicts(capture) == dict(plain="BROKEN", profile="ACCEPTED")
    assert h.api.retain.call_count == int(not tied)


@pytest.mark.parametrize("stray", [None, "measured", "checked", "crossed"])
def test_a_quilt_outside_the_plan_refuses_the_whole_object(host, stray):
    h = host("plain")
    assert [q.id for q in h.result.assembly.islands] == list(h.quality) == ["plain"]
    if stray == "measured":
        h.quality["stray"] = NS(**vars(h.quality["plain"]))
    elif stray == "checked":
        h.plan.checked |= {"stray"}
    elif stray == "crossed":
        h.api.measure.return_value = h.quality, {"stray": "SLIT_CROSSED e7 v3"}
    with pytest.raises(ValueError, match=r"\['stray'\]$") if stray else nullcontext() as refused:
        h.build(True, {})
    if stray:
        assert {key for key, row in refused.value.quality.items() if "reason" in row} == {"stray"}
        assert h.layers.events == ["new", "write", "remove"] and h.layers.snapshot() == h.before
    else:
        assert h.info["quality"]["plain"]["verdict"] == "ACCEPTED" and h.layers.events == ["new", "write"]


@pytest.mark.parametrize("invalid, worst, face", [
    (("f12", "f7"), "f0", "f7"),  # the most stretched face is a sound one: the first bad face of the mesh
    (("f12", "f7"), "f12", "f12"),
    ((), "f12", "f12"),
    ((), None, "f0"),  # every source triangle is flat
])
def test_the_report_starts_with_a_bad_face_of_the_broken_quilt_and_its_counts(host, invalid, worst, face):
    h = host("profile")
    h.result.patch_by_source_face.update(f7="p", f12="q", f3="elsewhere")
    h.result.assembly.island_by_patch_id = dict(p="plain", q="plain", elsewhere="profile")
    h.raw.source_snapshot.faces.update(f7=object(), f12=object(), f3=object())
    h.result.form_outcomes = (NS(patch_id="p2", status="REFUSED", reason="RAIL_COLLAPSES"),)
    q = h.quality["plain"]
    q.flipped, q.collapsed, q.overlaps, q.worst_face, q.invalid_faces = 2, 3, 5, worst, frozenset(invalid)
    q.overlap_pairs = (frozenset(("f7", "f12")), frozenset(("f7",)))
    message, _ = h.build(False, None)
    lines = message.split(" | ")[2:]
    assert lines[:2] == [f"BROKEN plain/{face} QUILT_INVALID_UV: 2 flipped, 3 collapsed, 2 overlapping face pairs",
                         "1 strips not straightened: p2 RAIL_COLLAPSES"]
    assert sum(line.startswith("BROKEN") for line in lines) == 1


@pytest.mark.parametrize("failure", ["flipped", "slit"])
def test_every_bad_quilt_asks_the_previous_map_for_itself(host, capsys, failure):
    h = host("profile")
    good = h.quality["profile"]
    for key in ("fits", "torn"):
        h.quality[key] = NS(**vars(h.quality["plain"]))
        h.result.assembly.islands.append(NS(id=key))
        _spoil(h, key, failure)
    h.charts.update({q.id: {"aligned": True} for q in h.result.assembly.islands})

    def retain(mesh, result, key, previous):
        if key == "torn":
            raise ValueError("BEVEL_JOIN_BROKEN_EDGE e3 f1 f2")
        return good

    h.api.retain.side_effect = retain
    h.api.read_self_seams.return_value = [
        dict(island_id=key, source_edge_id="e9", initial="MATCH", final="MISMATCH", relative_error=.5) for key in ("fits", "torn")]
    capture = {}
    message, level = h.build(False, capture)
    assert [c.args for c in h.api.retain.call_args_list] == [(h.mesh, h.result, key, "Artist") for key in ("fits", "torn")]
    # A slit of two lengths warns on a good quilt and hides neither of the other verdicts.
    assert _verdicts(capture) == dict(plain="ACCEPTED", profile="ACCEPTED", fits="RETAINED", torn="BROKEN")
    row = capture["meta"]["quality"]["fits"]
    reason = "QUILT_INVALID_UV" if failure == "flipped" else "SLIT_CROSSED e7 v3"
    assert row["previous_map"] == "Artist" and row["rejected"] == dict(
        face="f0", flipped=int(failure == "flipped"), collapsed=0, reason=reason)
    assert "reason" not in row and capture["meta"]["quality"]["torn"]["reason"] == reason
    layout = capture["meta"]["layout"]  # an old chart stands on no common height
    assert (layout["aligned"], layout["unsupported"]) == (3, 1)
    assert level == "WARNING" and message.count("BROKEN") == 1 and "RETAINED_PREVIOUS_UV Artist ['fits/f0']" in message
    note = "torn keeps its fill, its chart of Artist does not fit: BEVEL_JOIN_BROKEN_EDGE e3 f1 f2"
    assert note in capture["meta"]["guides"] and f"[CFTUV][Scaffold] {note}\n" in capsys.readouterr().out
    assert h.layers.events == ["new", "write"]


def test_a_quilt_of_flat_source_triangles_alone_is_bad_and_says_so(host):
    h = host("profile")
    h.result.assembly.island_by_patch_id = dict(p="plain")
    line = ((0., 0., 0.), (1., 0., 0.), (2., 0., 0.))
    uv = ((0., 0.), (1., 0.), (0., 1.))
    q = h.quality["plain"] = h.measure([("plain", "f0", line, uv) for _ in (0, 1)], stretch_report=True)["plain"]
    assert q.valid and not (q.flipped or q.collapsed or q.overlaps)  # nothing else speaks against it
    capture = {}
    message, _ = h.build(False, capture)
    assert _verdicts(capture) == dict(plain="BROKEN", profile="ACCEPTED")
    assert message.split(" | ")[2] == ("BROKEN plain/f0 QUILT_INVALID_UV: 0 flipped, 0 collapsed, 0 overlapping face pairs, "
                                       "2 flat source triangles")


def test_a_broken_quilt_without_one_sound_triangle_has_no_stretch_to_add_up(host):
    h = host("profile")
    xyz = ((0., 0., 0.), (1., 0., 0.), (0., 1., 0.))
    h.quality.update(h.measure([
        ("plain", "f0", xyz, ((0., 0.),) * 3),
        ("profile", "f0", xyz, ((0., 0.), (1., 0.), (0., 1.))),
        ("profile", "f0", xyz, ((2., 0.), (3., 0.), (2., .25))),
    ], stretch_report=True))
    assert h.quality["plain"].stretch_report is None and h.quality["profile"].stretch_report.stretch_warning
    capture = {}
    message, _ = h.build(False, capture)
    assert _verdicts(capture) == dict(plain="BROKEN", profile="WARNING")
    assert "BROKEN plain/f0 QUILT_INVALID_UV: 0 flipped, 1 collapsed" in message and "50% of area >1.3" in message


def test_the_key_of_a_map_is_pinned_and_the_recorded_mode_reads_under_it():
    from cftuv.scaffold_uv_operator import _MAP_MODES, home_name, inspection_mode
    key = ".cftuv_home_cf24866ad69bd6c893fbc60a"
    assert home_name("Scaffold") == key != home_name("Scaffold.001")
    for mode in ("S", "U"):
        for slot in (0, 1):  # a map keeps its mode when a map in front of it goes
            class Mesh(dict):
                uv_layers = NS(active=NS(name="Scaffold"), active_index=slot)
            mesh = Mesh({_MAP_MODES: {key: mode}})
            assert inspection_mode(mesh) is (mode == "S")


@pytest.mark.parametrize("straighten", [True, False])
def test_a_press_on_the_working_map_writes_into_it(host, straighten):
    from cftuv.scaffold_uv_operator import _MAP_MODES, inspection_mode
    h = host("profile", working=True)
    h.mesh[_MAP_MODES] = {_home("Artist"): "S" if not straighten else "U", _home("Render"): "S", _home("Gone"): "S"}
    h.api.measure.return_value[0]["plain"].flipped = 1
    h.api.retain.side_effect = lambda *_: NS(**{**vars(h.quality["profile"]), "flipped": 0})
    h.charts.update(plain={"aligned": True}, profile={"aligned": False})
    capture = {}
    message, _ = h.build(straighten, capture)
    assert _verdicts(capture) == dict(plain="RETAINED", profile="ACCEPTED")
    args, options = h.api.place.call_args
    assert args == (h.raw.source_snapshot, h.result, dict(plain=False, profile=False), {"f0": [(7., 8.)]},
                    {"f0": [(3., 4.)]}, {"f0": [(3., 3., 1.)]}, {"f0": .5}, 1.) and options == dict(retained=["plain"], density=False, said=(), word=())
    assert h.layers.events == ["new", "write", "remove"]  # the answer is checked beside the map, never in it
    render, artist = h.layers
    assert (render.name, render.active_render, render.uv) == ("Render", True, (1., 2.))
    assert (artist.name, artist.active_render, artist.uv) == ("Artist", False, (5., 6.)) and h.layers.active is artist
    assert h.attrs[_home("Artist")].uv == (9., 10., 2.) and h.attrs.active.name == "color"
    assert h.mesh[_MAP_MODES] == {_home("Artist"): "S" if straighten else "U", _home("Render"): "S"}
    assert inspection_mode(h.mesh) is straighten and message.startswith("Artist | ")


@pytest.mark.parametrize("walls_apart", [False, True])
@pytest.mark.parametrize("cut_inner_corners", [False, True])
@pytest.mark.parametrize("straighten", [False, True])
def test_the_switches_of_the_filters_reach_the_options(host, walls_apart, cut_inner_corners, straighten):
    h = host("plain")
    switches = h.ctx.scene.hotspotuv_decal_mesh
    switches.walls_apart, switches.cut_inner_corners = walls_apart, cut_inner_corners
    h.build(straighten, None)
    options, = (call.args[1] for call in h.api.passes.run_pass_3_filters.call_args_list)
    assert vars(options) == {"world_up": (0., 0., 1.), "walls_apart": walls_apart, "cut_inner_corners": cut_inner_corners}


@pytest.mark.parametrize("keep", [False, True])
def test_the_switch_of_the_texel_density_reaches_the_place(host, keep):
    h = host("plain", working=True)
    h.ctx.scene.hotspotuv_decal_mesh.keep_texel_density = keep
    h.build(False, None)
    assert h.api.place.call_args.kwargs["density"] is keep


@pytest.mark.parametrize("straighten", [False, True])
def test_the_faces_whose_word_changed_reach_the_place(host, straighten):
    from cftuv import scaffold_uv_operator as uv

    h = host("plain", working=True)
    uv._build(h.ctx, straighten, said=["f0"])
    assert h.api.place.call_args.kwargs["said"] == ["f0"]
    uv._build(h.ctx, straighten)  # Unwrap itself changes no word
    assert h.api.place.call_args.kwargs["said"] == ()


@pytest.mark.parametrize("case, refused", [("plain", ()), ("join", (ValueError("BEVEL_JOIN_INVALID"),))])
def test_the_word_of_a_press_grows_where_the_patches_are_known_and_before_the_filters(host, case, refused):
    """Each reading of the bevels asks for it once. The filters, the plan and the place take what it gave."""
    from cftuv import scaffold_uv_operator as uv

    h, heard, grown = host(case, working=True), [], []

    def grow(plan):
        assert plan is h.raw and h.api.passes.run_pass_3_filters.call_count == len(grown)
        grown.append(NS(**vars(plan)))
        heard[:] = [f"f{len(grown)}"]
        return grown[-1]

    h.api.prepare_quilts.side_effect = [*refused, h.joined]
    uv._build(h.ctx, False, said=heard, grow=grow)
    assert len(grown) == 1 + len(refused)
    for step in (h.api.passes.run_pass_3_filters, h.api.prepare_quilts):
        assert [call.args[0] for call in step.call_args_list] == grown
    assert h.api.place.call_args.kwargs["said"] == [f"f{len(grown)}"]


def test_a_word_refused_on_its_patches_is_refused_at_once(host):
    """No reading without the bevels answers for it: nothing is solved and nothing is written."""
    from cftuv import scaffold_uv_operator as uv

    h, grow = host("join", working=True), Mock(side_effect=ValueError("APART_BEVEL_SEWN here"))
    with pytest.raises(ValueError, match="^APART_BEVEL_SEWN here$"):
        uv._build(h.ctx, False, said=[], grow=grow)
    grow.assert_called_once_with(h.raw)
    for step in (h.api.passes.run_pass_3_filters, h.api.assemble_quilts, h.api.solve_quilts, h.api.stage):
        step.assert_not_called()
    assert h.layers.snapshot() == h.before and not h.layers.events


def test_the_edges_of_every_word_reach_the_place_only_from_a_press_on_a_line(host, monkeypatch):
    from cftuv import scaffold_uv_operator as uv
    h, lines = host("plain", working=True), Mock(return_value=("", []))
    monkeypatch.setattr(uv, "_lines", lines)
    # The filter knows e1 and e4 on Chains, and e5 inside a patch: where the seam under a line went, its corners go back too.
    h.plan.context.filter_snapshot = NS(lines=[NS(source_edge_ids=("e1",)), NS(source_edge_ids=("e4",))], diagnostics=[
        NS(code="LINE_INNER_EDGE", entity_ids=("e5",)), NS(code="ELSE", entity_ids=("e6",))])
    uv._build(h.ctx, False, word={"e1": True, "e2": False})
    assert h.api.place.call_args.kwargs["word"] == {"e1", "e2", "e4", "e5"} and lines.call_args.args[-1] == {"e1"}
    for straighten in (False, True):  # the line lies before and after: its corners vote as all the others
        uv._build(h.ctx, straighten, said=["f0"])
        assert h.api.place.call_args.kwargs["word"] == () and lines.call_args.args[-1] == set()


@pytest.mark.parametrize("notes, level, line", [
    ((), "INFO", ""),
    ((("PLACE_NEW", "plain", None),), "INFO", ""),
    ((("PLACE_NEW", "plain", None), ("PLACE_UNRECORDED", "plain", ("f7", "f12"))), "WARNING",
     " | UVs that Scaffold did not write are replaced on faces f7, f12. Ctrl+Z restores them"),
    ((("PLACE_SCALED", "a", 1 + 2**-23),), "INFO", ""),
    ((("PLACE_SCALED", "plain", 2.), ("PLACE_SCALED", "b", 2.), ("PLACE_SCALED", "c", .5)), "INFO",
     " | scale ×2 on 2 placed islands | scale ×0.5 on 1 placed islands"),
    ((("PLACE_RESHAPED", "plain", ("f7", "f12")),), "WARNING",
     " | UV edits lost on faces f7, f12: an island keeps its place, not its shape. Ctrl+Z restores them"),
    ((("PLACE_RESHAPED", "plain", ("f7", "f12", "f3")), ("PLACE_RESHAPED", "b", ("f0", "f1", "f2", "f4"))), "WARNING",
     " | UV edits lost on faces f7, f12, f3, f0, f1 +2 more: an island keeps its place, not its shape. Ctrl+Z restores them"),
    ((("PLACE_SOLVED_ANEW", "a", ("f0", "f3")), ("PLACE_SOLVED_ANEW", "b", ("f7",))), "WARNING",
     " | Cut or joined, the island has a slightly different shape on faces f0, f3, f7"),
    ((("PLACE_ROUNDED", "plain", "HEIGHT_CUT_COLLISION"),), "WARNING",
     " | Too far from 0,0 for fine detail: plain. Move them closer and unwrap again. Ctrl+Z restores the old UVs"),
])
def test_the_report_of_the_place(host, capsys, notes, level, line):
    h = host("plain", working=True)
    h.api.place.return_value = (*h.api.place.return_value[:2], notes)
    assert h.build(False, None) == ("Artist | 1 island" + line, level)
    printed = capsys.readouterr().out
    for code, key, detail in notes:  # in full, whatever the line of the report cuts off
        assert f"[CFTUV][Scaffold] {code} {key} {detail or ''}" in printed


def test_the_edited_faces_stand_right_behind_the_broken_quilts(host):
    h = host("profile", working=True)
    _spoil(h, "plain", "flipped")
    h.result.form_outcomes = (NS(patch_id="p2", status="REFUSED", reason="RAIL_COLLAPSES"),)
    h.api.place.return_value = (*h.api.place.return_value[:2], (("PLACE_RESHAPED", "profile", ("f0",)),))
    message, level = h.build(False, None)
    assert [line.split()[0] for line in message.split(" | ")[2:]] == ["BROKEN", "UV", "1"] and level == "WARNING"


@pytest.mark.parametrize("step", ["measure", "place", "rows_status", "publish"])
def test_a_refusal_on_the_working_map_writes_nothing_into_it(host, monkeypatch, step):
    from cftuv import scaffold_uv_operator as uv
    h = host("plain", working=True)
    h.mesh[uv._MAP_MODES] = {_home("Artist"): "S"}
    owner = dict(rows_status=uv.bridge, publish=scaffold_bevel.UVTrace).get(step, h.api)
    monkeypatch.setattr(owner, step, Mock(side_effect=ValueError("LATE")))
    writes = Mock()
    monkeypatch.setattr(_Corner, "foreach_set", writes)
    home = h.attrs[_home("Artist")].uv
    with pytest.raises(ValueError, match="LATE"):
        h.build(False, {})
    writes.assert_not_called()  # all is counted before the first write: there is nothing to put back
    assert h.layers.events == ["new", "write", "remove"] and h.layers.snapshot() == h.before
    assert h.attrs[_home("Artist")].uv == home and h.mesh[uv._MAP_MODES] == {_home("Artist"): "S"}
    assert h.attrs.active.name == "color"


def test_a_strip_that_kept_its_shape_is_named_in_the_status(host):
    for outcomes, text in (((), None), ((NS(patch_id="p1", status="APPLIED", reason=""),), None),
                           ((NS(patch_id="p1", status="APPLIED", reason=""), NS(patch_id="p2", status="REFUSED", reason="RAIL_COLLAPSES"),
                             NS(patch_id="p3", status="REPLACED", reason="PROFILE_GRID")),
                            "2 strips not straightened: p2 RAIL_COLLAPSES, p3 PROFILE_GRID")):
        h = host("join")
        h.result.form_outcomes = outcomes
        status, level = h.build(True, {})
        assert ("not straightened" in status) == (text is not None) and (text or "") in status
        assert level == ("WARNING" if text else "INFO")


def _line(edges, *, corners=(), at=((0., 0.), (4., .4)), joint=0.):
    """An outcome of the core on these edges, and the side of the solve that it names."""
    key = f"run:{edges}"
    outcome = NS(source_edge_ids=edges, corner_vertex_ids=corners, run_ids=(key,), joint_change_percent=joint)
    return outcome, NS(run_id=key, start=NS(a=at[0][0], b=at[0][1]), end=NS(a=at[1][0], b=at[1][1]))


ROAD = NS(edges=[NS(vertices=(i, i + 1)) for i in range(9)],  # the edge e3 goes from v3 to v4, and both lie at one place
          vertices=[NS(co=(float(i - (i > 3)), 0., 0.)) for i in range(10)])


@pytest.mark.parametrize("rows, inner, asked, laid, notes", [
    # Nothing was said, and nothing is.
    ((), (), "", "", []),
    # One line, level or on end or oblique: the angle to the nearer axis of the map.
    (((_line(("e1", "e2")), "", ()),), (), "e1 e2", " | 1 straight line, 5.71° off the UV axis", []),
    (((_line(("e1",), at=((4., 9.), (4., 1.))), "", ()),), (), "e1", " | 1 straight line, 0.00° off the UV axis", []),
    # The word on both sides of a sewn seam is one line. Two walls give two, and the larger slope.
    (((_line(("e1", "e2")), "", ()), (_line(("e2", "e1")), "", ())), (), "e1 e2", " | 1 straight line, 5.71° off the UV axis", []),
    (((_line(("e1",)), "", ()), (_line(("e5",), at=((0., 0.), (1., 0.))), "", ())), (), "e1 e5", " | 2 straight lines, 5.71° off the UV axis", []),
    # The joint of two walls that changes most, longer or shorter, of all the lines. What rounds to nothing is not said.
    (((_line(("e1",), joint=2.04), "", ()), (_line(("e5",), joint=-12.36), "", ()), (_line(("e7",), joint=.01), "", ())), (), "e1 e5 e7",
     " | 3 straight lines, 5.71° off the UV axis, a joint -12.4%", []),
    (((_line(("e1",), joint=2.04), "", ()),), (), "e1", " | 1 straight line, 5.71° off the UV axis, a joint +2.0%", []),
    (((_line(("e1",), joint=-.01), "", ()),), (), "e1", " | 1 straight line, 5.71° off the UV axis", []),
    # One word, two lines with a common end. Two words with a common end are no corner of this press.
    (((_line(("e1",)), "", ()), (_line(("e2",)), "", ())), (), "e1 e2", " | 2 straight lines, 5.71° off the UV axis",
     ["LINE_CORNER v2: two lines meet"]),
    (((_line(("e1",)), "", ()), (_line(("e2",)), "", ())), (), "e2", " | 2 straight lines, 5.71° off the UV axis", []),
    # An edge without length between them, that nobody sees: they meet at its place, under its first vertex.
    (((_line(("e4",)), "", ()), (_line(("e2",)), "", ())), (), "e2 e3 e4", " | 2 straight lines, 5.71° off the UV axis", ["LINE_CORNER v3: two lines meet"]),
    # What a line cost, and what it passed over.
    (((_line(("e1",), corners=("v7",)), "LINE_REPAIR_LOST", ("f1", "f2")),), (), "e1", " | 1 straight line, 5.71° off the UV axis",
     ["LINE_REPAIR_LOST f1, f2: straight, but slopes lost their repair", "Straight over v7: a turn as large as a corner"]),
    # A line that stands, with a name or two: no refusal, though the button asked for it.
    (((_line(("e1", "e2")), "LINE_BY_LENGTH", ()), (_line(("e2",)), "", ())), (), "e1 e2", " | 1 straight line, 5.71° off the UV axis",
     ["LINE_BY_LENGTH e1, e2: straight, but the columns at it may lean"]),
    (((_line(("e1",)), "LINE_FILL_KEPT LINE_REPAIR_LOST", ("f1",)),), (), "e1", " | 1 straight line, 5.71° off the UV axis",
     ["LINE_FILL_KEPT LINE_REPAIR_LOST f1: straight, but the rows inside may bend; slopes lost their repair"]),
    # Straight on one side of the seam, and no line on the other.
    (((_line(("e1",)), "", ()), (_line(("e1",)), "LINE_END_FREE", ())), (), "e1", " | 1 straight line, 5.71° off the UV axis",
     ["LINE_END_FREE on one side e1: an end has no fixed place"]),
    # An old word is on the mesh, and no button of this press asked: all its names, and the press goes on.
    (((_line(("e1",)), "LINE_NOT_STRAIGHT", ("RETAINED", "SOURCE_CONTACT_MOVED")),), ("e8",), "", "",
     ["LINE_INNER_EDGE e8: not on the border of a patch", "LINE_NOT_STRAIGHT RETAINED SOURCE_CONTACT_MOVED e1: the island cannot hold it; it keeps its previous UVs"]),
    (((_line(tuple(f"e{i}" for i in range(7))), "LINE_CLOSED", ()),), (), "", "",
     ["LINE_CLOSED e0, e1, e2, e3, e4 +2 more: a ring has no two ends"]),
])
def test_the_status_of_the_lines(host, rows, inner, asked, laid, notes):
    from cftuv import scaffold_uv_operator as uv
    assert _read_lines(uv, rows, inner, asked.split()) == (laid, notes)


def test_the_two_sides_of_a_seam_are_one_line_also_where_neither_has_all_of_it(host):
    from cftuv import scaffold_uv_operator as uv
    rows = [(_line(edges), "", ()) for edges in (("e5", "e6"), ("e1",), ("e6", "e7"))]
    assert _read_lines(uv, rows, (), ["e1", "e5", "e6", "e7"]) == (" | 2 straight lines, 5.71° off the UV axis", [])


def _read_lines(uv, rows, inner, word):
    read = [(line, name, about) for (line, _), name, about in rows]
    result = NS(line_outcomes=[line for (line, _), _, _ in rows], constraints=[NS(runs=[run]) for (_, run), _, _ in rows])
    plan = NS(context=NS(filter_snapshot=NS(diagnostics=[NS(code="LINE_INNER_EDGE", entity_ids=inner), NS(code="ELSE", entity_ids=("e0",))],
                                            lines=result.line_outcomes)))
    return uv._lines(read, ROAD, plan, result, word)


@pytest.mark.parametrize("rows, inner, asked, refusal", [
    ((), ("e8",), "e8", "LINE_INNER_EDGE e8: not on the border of a patch"),
    # One straight edge of two is not enough, and only the other one is named.
    (((_line(("e1",)), "", ()),), ("e7", "e8"), "e1 e8", "LINE_INNER_EDGE e8: not on the border of a patch"),
    (((_line(("e1",)), "", ()), (_line(("e4", "e5")), "LINE_SIDE_FREE", ())), (), "e1 e4 e5",
     "LINE_SIDE_FREE e4, e5: a side beside it has no fixed place"),
    # Every reason of a line is said, in the order of the core.
    (((_line(("e4",)), "LINE_END_FREE LINE_SIDE_BENDS", ()),), (), "e4",
     "LINE_END_FREE LINE_SIDE_BENDS e4: an end has no fixed place; a joint of two walls would turn"),
    (((_line(("e1",)), "LINE_END_FREE", ()), (_line(("e4",)), "LINE_NOT_STRAIGHT", ("BROKEN", "ANCHOR_CONFLICT"))), (), "e1 e4",
     "LINE_END_FREE e1: an end has no fixed place | LINE_NOT_STRAIGHT BROKEN ANCHOR_CONFLICT e4: the island cannot hold it"),
])
def test_an_asked_edge_on_no_line_is_a_refusal_with_its_reason(host, rows, inner, asked, refusal):
    from cftuv import scaffold_uv_operator as uv
    with pytest.raises(ValueError) as caught:
        _read_lines(uv, rows, inner, asked.split())
    assert str(caught.value) == refusal
    _read_lines(uv, rows, inner, ())  # Clear asks for no line


def test_an_edge_the_core_asks_nothing_about_is_neither_refused_nor_named(host):
    from cftuv import scaffold_uv_operator as uv
    line = ((_line(("e1",)), "", ()),)
    assert _read_lines(uv, line, (), ("e1", "e4")) == (" | 1 straight line, 5.71° off the UV axis", [])
    with pytest.raises(ValueError, match="^LINE_NO_EDGES the selected edges have no length$"):
        _read_lines(uv, line, ("e8",), ("e4",))


@pytest.mark.parametrize("error", [ValueError(), AssertionError(), KeyError(), RuntimeError("")])
def test_no_refusal_is_without_a_text(host, error):
    import bmesh
    from cftuv import scaffold_uv_operator as uv, scaffold_word
    said = []
    context = NS(active_object=NS(data=None), objects_in_mode=[1], selected_objects=[])
    button = NS(clear=False, report=lambda level, text: said.append((level, text)))
    with patch.object(scaffold_word, "press_word", side_effect=error), \
            patch.object(bmesh, "from_edit_mesh", create=True, return_value=NS(edges=[NS(select=True)])):
        assert uv.HOTSPOTUV_OT_ScaffoldStraight.execute(button, context) == {"CANCELLED"}
    assert said == [({"ERROR"}, f"Straighten changed nothing. {type(error).__name__}")]


def test_every_name_of_the_core_has_its_words(host):
    from pathlib import Path
    import re
    from cftuv import scaffold_uv_operator as uv
    core = Path(__file__).parents[1] / "scaffold" / "scaffold_core"
    names = {name for path in core.rglob("*.py") if "tests" not in path.parts
             for name in re.findall(r'"(LINE_[A-Z_]+)', path.read_text("utf8"))}
    # The reader says the first in full, and the second is of the surface lattice.
    assert names - uv._LINE_NAMES.keys() == {"LINE_ATTRIBUTE_TAKEN", "LINE_LATTICE_REQUIRES_SOURCE"}
    # Two are said by the button itself, and one is the verdict that LINE_NOT_STRAIGHT brings.
    assert uv._LINE_NAMES.keys() - names == {"LINE_CORNER", "Straight", "RETAINED"}


@pytest.mark.parametrize("name", ["", "LINE_END_FREE"])
def test_the_lines_are_read_from_the_temporary_map_before_the_place(host, name):
    h = host("plain", working=True)
    outcome, run = _line(("e1",))
    h.result.line_outcomes, h.result.constraints = (outcome,), (*h.result.constraints, NS(profile_rows=(), island_id="plain", runs=(run,)))
    h.result.constraints[0].runs = ()

    def read(mesh, result, info):
        assert mesh is h.mesh and result is h.result and info is h.info and "quality" in info
        assert h.layers.active.name == "Scaffold" and h.layers.active.uv == (7., 8.)
        h.api.place.assert_not_called()
        return [(outcome, name, ())]

    h.api.read_lines = Mock(side_effect=read)
    message, level = h.build(False, None)
    h.api.read_lines.assert_called_once()
    assert (message, level) == (("Artist | 1 island | LINE_END_FREE e1: an end has no fixed place", "WARNING") if name else
                                ("Artist | 1 island | 1 straight line, 5.71° off the UV axis", "INFO"))


TORN = "BROKEN plain/f0 QUILT_INVALID_UV: 1 flipped, 0 collapsed, 0 overlapping face pairs"
SPLIT = ("LINE_NOT_STRAIGHT", ("BROKEN", "BASE_FILL")), "LINE_NOT_STRAIGHT BROKEN BASE_FILL"
FREE = ("LINE_END_FREE", ()), "LINE_END_FREE"


@pytest.mark.parametrize("working", [False, True])
@pytest.mark.parametrize("word, behind, sides, refusal", [
    # The line stands on the sound side of the seam; behind it, laid or not, the word is on the broken quilt.
    ({"e1": True}, SPLIT, ("e1", "e1"), ""),
    ({"e1": True}, FREE, ("e1", "e1"), ""),
    # A line on the broken quilt alone is refused with or without a map, so no advice.
    ({"e5": True}, SPLIT, ("e1", "e5"), " | LINE_NOT_STRAIGHT BROKEN BASE_FILL e5: the island cannot hold it"),
    # Not said by this press: an old word on the broken quilt, Clear, and the buttons U and S.
    ({"e1": True}, SPLIT, ("e1", "e5"), None),
    ({"e1": False}, SPLIT, ("e1", "e1"), None),
    ((), SPLIT, ("e1", "e1"), None),
])
def test_a_pressed_word_on_a_broken_quilt_is_refused(host, working, word, behind, sides, refusal):
    from cftuv import scaffold_uv_operator as uv
    h = host("profile", working=working)
    if working:
        h.mesh[uv._MAP_MODES] = {_home("Artist"): "S"}
    _spoil(h, "plain", "flipped")
    h.mesh.edges, h.mesh.vertices = ROAD.edges, ROAD.vertices
    (sound, run), (other, _) = (_line((side,)) for side in sides)
    sound.island_id, other.island_id = "profile", "plain"
    h.result.line_outcomes, h.plan.context.filter_snapshot.lines = (sound, other), (sound, other)
    h.result.constraints[0].runs = (run,)
    h.api.read_lines = Mock(return_value=[(sound, "", ()), (other, *behind[0])])
    if refusal is None:
        message, level = uv._build(h.ctx, False, word=word)
        assert TORN in message and " | 1 straight line, 5.71° off the UV axis" in message and level == "WARNING"
        return
    with pytest.raises(ValueError) as caught:
        uv._build(h.ctx, False, word=word)
    assert str(caught.value) == TORN + (refusal or " | Unwrap first, then Straighten" * (not working))
    assert h.layers.events == ["new", "write", "remove"] and h.layers.snapshot() == h.before
    assert (tuple(h.attrs.keys()), h.attrs.active_index) == (h.attrs_before if not working else (tuple(h.attrs.keys()), h.attrs.find("color")))
