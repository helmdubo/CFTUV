"""
Layer: tests

Rules:
- A stored field of a Layer 0-4 record needs a reader on the path of the U / S button, bevel roles included.
- Tests and the display (pipeline.display) are no readers. Comparing, hashing, printing,
  copying and building a record do not read it either.
- UNREAD names every field without a reader under the slice that removes it or gives it one. The list only
  shrinks: a new field nobody reads fails, and so does a line whose field has a reader or is gone.
- The meshes below read what all 206 runs of the button without Blender read (CUT-0); what only a Tier 3 mesh
  reads is listed with that remark.
- The same for the records above Layer 4 (pipeline, layer_5_runtime, user_filters): there the display is a reader
  too, and the field a reader outside this run reads (the add-on, the Blender write, a plan the run does not make,
  a getattr or a key) is held in KEPT with the line of the reader. UNREAD_TOP names the rest under the slice that
  removes it.
"""

import sys
from dataclasses import fields, is_dataclass, replace
from importlib import import_module
from pkgutil import iter_modules

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.display.uv_graph import build_uv_graph
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.perforated_wall import make_perforated_wall_source
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.test_bevel_belt_loops import _cube
from scaffold_core.tests.test_bevel_binding import REQUEST, _context, _grid
from scaffold_core.tests.test_bevel_joins import _curved_input
from scaffold_core.tests.test_layer_5_runtime import DATA
from scaffold_core.tests.test_mixed_bevels import _infer, _split
from scaffold_core.tests.test_relief_stations import wall
from scaffold_core.tests.test_relief_turn import _returns
from scaffold_core.tests.test_straight_lines import _marked, _three
from scaffold_core.user_filters.model import FilterOptions

LAYERS = ("layer_0_source", "layer_1_topology", "layer_2_geometry", "layer_3_relations", "layer_4_features")
DISPLAY = "scaffold_core.pipeline.display"
GENERATED = {"__eq__", "__hash__", "__repr__", "__init__", "__post_init__"}

UNREAD = {
    # The display alone reads them and they stay (CUT-6). ChainPlane, LoopSides, SurfaceLink: the measurement also
    # gives the status the plan reads, a second one in the display could differ from it. PatchGeometryFacts and
    # RunBridgedCornerRelation: patch traits. PatchChainShapeRelation: the debug add-on draws the piece and its tilt.
    # PatchChainSpan: the key of a spine step.
    # PatchChainDirectionalEvidence: the run a piece comes from, read by tests.
    # PatchLattice.supports: the overlay counts them.
    "DISPLAY": {
        "ChainPlane": "deviation extent normal reason",
        "LoopSides": "angle_errors angles length_errors lengths loop opposites reason rectangular",
        # Held by the tests of where a run comes from, not by the product.
        "PatchChainDirectionalEvidence": "directional_run_id",
        # The three tilt fields: read by dev/tools/scaffold_graph_debug/overlay_v2.py.
        "PatchChainShapeRelation": "end_source_vertex_id start_source_vertex_id surface_turn_max tilt_max "
                                   "tilt_min",
        "PatchChainSpan": "endpoints terminal_edges",
        "PatchGeometryFacts": "centroid",
        "PatchLattice": "supports",
        "RunBridgedCornerRelation": "id patch_id",
        "SurfaceLink": "goes_on plane relation",
    },
    # The lattice the plan does not read yet; the odd cycle and the seed of a support are read by tests alone.
    "CUT-8": {
        "LatticeClosure": "angle residual",
        "LatticeOddCycle": "line_ids relations",
        "LatticeRelation": "dihedral_kind node_id",
        "LatticeSupport": "line_ids odd_cycle seed_line_id",
        "PatchLattice": "relations",
    },
    # Features. The height rules of user_filters read the neighbours of a bevel strip by mark for Move Wall UV Cut;
    # the button reads no mark. The rest is for the overlay, the inspection and the UV graph.
    "FEATURES": {
        "BevelInstance": "corner_kind end_a_patch_chain_ids end_b_patch_chain_ids faces_per_column joined_strips "
                         "rail_a_neighbour_patch_ids rail_b_neighbour_patch_ids suppression_reason",
        "BevelBoundary": "profile_vertex_ids",
        "BevelJunctionContact": "strip_patch_id",
        "FeatureCandidate": "id kind loop_id",
        "FeatureInstance": "id kind patch_id suppression_reason",
        # DD-20: the suppressed candidates are kept; the debug add-on reads them (overlay_v2.py _patch_types, getattr).
        "FeatureSnapshot": "instances",
        "PatchQuadLadderRelation": "face_count",
        "StripSection": "chain_id end source_edge_ids start",
        "StripSide": "chain_id patch_chain_id position_in_loop",
        "Transition": "id target_lengths",
    },
    # Marks: no decision may read one (rule C, test_rule_c_mark). These stay.
    "RULE C": {
        "LatticeClosure": "uncertain",
        "LatticeRelation": "uncertain",
        "LatticeSupport": "uncertain",
        "LoopSides": "uncertain",
        "PatchChainShapeRelation": "uncertain",
    },
    # No slice names them yet: mostly a record repeating the key it is stored under.
    "OPEN": {
        "BoundaryLoop": "loop_index",
        "MeshEdgeRef": "id",
        "MeshFaceRef": "id",
        "MeshVertexRef": "id",
        "PanelTurn": "faces",
        "PatchChainGeometryFacts": "patch_id",
        "SegmentDihedral": "source_edge_id",
        "Shell": "id",
        "SourceMeshSnapshot": "checksum",
        "SurfaceModel": "id",
    },
}
UNREAD_COUNT = 80  # straighten-chain S2: a line of the user reads two; lattice-display S2: the skeleton, rings and defects gone with 17 fields, six more lose their last reader on the button path; dead-unread S2: five fields of layers 3-4 gone, PatchGeometryFacts.patch_id, VertexGeometryFacts.vertex_id, PatchChainGeometryFacts.patch_chain_id gone, FeatureCandidate.id left to the display; 146 of CUT-5; button-s (v6 end rule); CUT-F removed the ladder layout and the feature constraint, CUT-6 the dump with their fields; CUT-8h: Shell.id

TOP = ("pipeline", "layer_5_runtime", "user_filters")

# Read by code this run does not reach: the host (cftuv/), the Blender write, a plan the cases do not make, a
# getattr or the key of a copied record. Each line names where; a reader that is gone must take the field off.
KEPT = {
    # asked layer_5_runtime/axis_solve.py solve_axis
    "AxisFit": "asked",
    # already_aligned pipeline/display/uv_graph.py _constraints; edge_id pipeline/display/uv_graph.py _constraints;
    # extension_edge_id layer_5_runtime/structural_rows.py align_rows; face_id layer_5_runtime/structural_rows.py
    # align_rows; left pipeline/display/uv_graph.py _constraints; patch_id pipeline/display/uv_graph.py
    # _constraints; right pipeline/display/uv_graph.py _constraints; run_id layer_5_runtime/structural_rows.py
    # align_rows; source_vertex_id pipeline/display/uv_graph.py _constraints; vertex_id pipeline/display/uv_graph.py
    # _constraints
    "AxisRow": "already_aligned edge_id extension_edge_id face_id left patch_id right run_id "
        "source_vertex_id vertex_id",
    # unconstrained_components layer_5_runtime/axis_solve.py align_axis_rows
    "AxisSolve": "unconstrained_components",
    # feature_roles cftuv/scaffold_bevel.py existing_network
    "BevelBinding": "feature_roles",
    # context pipeline/bevel_binding.py bind_bevels
    "BevelIndex": "context",
    # reason layer_5_runtime/quilt_fill.py _local; uv layer_5_runtime/quilt_fill.py _local
    "ConformalResult": "reason uv",
    # normal_error rotation_error tree_path: the JSON of the UV graph, pipeline/display/uv_graph.py _seams (asdict of
    # the closure, shown by Inspect UV Graph), decision of the coordinator
    "FrameClosure": "normal_error rotation_error tree_path",
    # axis_edges layer_5_runtime/quilt_fill.py rows; measure layer_5_runtime/quilt_fill.py place; mesh_scale
    # layer_5_runtime/quilt_fill.py rows getattr; place pipeline/height_layout.py __call__
    "HeightLayout": "axis_edges measure mesh_scale place",
    # level_anchors layer_5_runtime/quilt_fill.py _fit getattr; reference_rows pipeline/height_layout.py
    # _profile_levels; station_origin pipeline/height_layout.py uphill
    "IslandConstraints": "level_anchors reference_rows station_origin",
    # cell_stretch layer_5_runtime/quilt_fill.py _stable_slide; collapsed layer_5_runtime/quilt_fill.py _improved;
    # flipped layer_5_runtime/quilt_fill.py _improved; invalid_faces layer_5_runtime/uv_quality.py valid;
    # overlap_pairs layer_5_runtime/quilt_fill.py _improved; overlaps layer_5_runtime/quilt_fill.py _improved;
    # source_degenerate layer_5_runtime/quilt_fill.py _source_domain; stretch_max layer_5_runtime/uv_quality.py
    # exceeds_guide_budget; stretch_p95 layer_5_runtime/uv_quality.py improves_wall; stretch_report
    # cftuv/scaffold_uv_operator.py _verify; stretches layer_5_runtime/quilt_fill.py _precision_target;
    # triangle_count layer_5_runtime/uv_quality.py improves_wall; unresolved cftuv/scaffold_uv_operator.py _verify;
    # worst_face layer_5_runtime/quilt_fill.py _fit
    "IslandQuality": "cell_stretch collapsed flipped invalid_faces overlap_pairs overlaps "
        "source_degenerate stretch_max stretch_p95 stretch_report stretches triangle_count "
        "unresolved worst_face",
    # height layer_5_runtime/relief_fill.py seed_levels; patch_id layer_5_runtime/relief_fill.py seed_levels; source
    # layer_5_runtime/quilt_fill.py _fit p.source; vertex_id layer_5_runtime/relief_fill.py seed_levels
    "LevelAnchor": "height patch_id source vertex_id",
    # island_id layer_5_runtime/lines.py held_sites; reason layer_5_runtime/lines.py standing_lines; run_ids
    # layer_5_runtime/lines.py held_sites: the fill and the check of the written UV
    "LineOutcome": "island_id reason run_ids",
    # openings pipeline/seam_plan.py cycle_proposals
    "PanelRing": "openings",
    # reason: the JSON of the UV graph, pipeline/display/uv_graph.py build_uv_graph (asdict), decision of
    # the coordinator
    "PinChange": "reason",
    # source layer_5_runtime/slit_fill.py slit_targets; source_vertex_id layer_5_runtime/strip_development.py
    # certified_pins
    "PinnedVertex": "source source_vertex_id",
    # island_id pipeline/profile_rails.py apply_profile_rails; reason cftuv/scaffold_uv_operator.py _unwrap
    "ProfileOutcome": "island_id reason",
    # measures pipeline/profile_rails.py apply_profile_rails
    "ProfileRailPlan": "measures",
    # end_chains pipeline/profile_rails.py apply_profile_rails; island_id pipeline/profile_rails.py
    # apply_profile_rails; patch_id pipeline/profile_rails.py apply_profile_rails; profile_steps
    # pipeline/profile_rails.py apply_profile_rails; rail_steps pipeline/profile_rails.py apply_profile_rails; rows
    # pipeline/profile_rails.py apply_profile_rails; shell_id pipeline/profile_rails.py apply_profile_rails;
    # strongest_rail pipeline/profile_rails.py apply_profile_rails
    "ProfileRailProposal": "end_chains island_id patch_id profile_steps rail_steps rows shell_id strongest_rail",
    # axes cftuv/scaffold_uv_operator.py _unwrap; belt_islands cftuv/scaffold_uv_operator.py _verify; checked
    # cftuv/scaffold_uv_operator.py _verify
    "QuiltPlan": "axes belt_islands checked",
    # parent_chain_id layer_5_runtime/slit_fill.py slit_targets
    "RunConstraint": "parent_chain_id",
    # source_vertex_id pipeline/height_layout.py _reverse_tied_supports
    "RunEnd": "source_vertex_id",
    # stage: the JSON of the UV graph, pipeline/display/uv_graph.py _seams (asdict), decision of the coordinator
    "SeamDirectiveChange": "stage",
    # chain_id layer_5_runtime/self_seams.py uv; faces layer_5_runtime/self_seams.py uv; patch_id
    # layer_5_runtime/self_seams.py uv; slit layer_5_runtime/slit_fill.py slit_targets; source_edge_id
    # layer_5_runtime/self_seams.py uv; vertices layer_5_runtime/self_seams.py uv
    "SelfSeamEdge": "chain_id faces patch_id slit source_edge_id vertices",
    # chain_id layer_5_runtime/uv_transfer.py read_self_seams; first_length layer_5_runtime/pins.py
    # _check_self_seam_pins; second_length layer_5_runtime/pins.py _check_self_seam_pins; source_edge_id
    # layer_5_runtime/uv_transfer.py read_self_seams; status layer_5_runtime/pins.py _check_self_seam_pins
    "SelfSeamMeasurement": "chain_id first_length second_length source_edge_id status",
    # axis_source_edge_ids pipeline/slope_bands.py slope_axes; centre_patch_id pipeline/slope_bands.py
    # slope_proposals; patch_ids pipeline/slope_bands.py slope_proposals; rail_paths pipeline/seam_plan.py
    # resolve_seams; released_chain_ids pipeline/slope_bands.py slope_proposals; split_chain_ids
    # pipeline/slope_bands.py slope_proposals; split_source_edge_ids pipeline/slope_bands.py slope_axes;
    # stitch_chain_ids pipeline/slope_bands.py slope_proposals; stitch_source_edge_ids pipeline/slope_bands.py
    # slope_axes
    "SlopeBand": "axis_source_edge_ids centre_patch_id patch_ids rail_paths released_chain_ids "
        "split_chain_ids split_source_edge_ids stitch_chain_ids stitch_source_edge_ids",
    # diagnostics layer_5_runtime/pins.py _open_slits; line_frame_conflicts layer_5_runtime/strip_development.py
    # certified_pins; line_outcomes layer_5_runtime/lines.py standing_lines; node_frame_mismatches
    # layer_5_runtime/strip_development.py certified_pins;
    # patch_by_source_face pipeline/height_layout.py uphill; residual_max layer_5_runtime/strip_development.py
    # certified_pins; row_diagnostics cftuv/envelope_wall_cut.py solve_rows; skeleton_issues layer_5_runtime/pins.py
    # _check_self_seam_pins; skeleton_vertices layer_5_runtime/pins.py _check_self_seam_pins
    "SolveResult": "diagnostics line_frame_conflicts line_outcomes node_frame_mismatches patch_by_source_face "
        "residual_max row_diagnostics skeleton_issues skeleton_vertices",
    # crossings pipeline/relief_stations.py add
    "StationPlan": "crossings",
    # source_area cftuv/scaffold_uv_operator.py _quality_warnings key; stretch_area_over_1_3
    # cftuv/scaffold_uv_operator.py _quality_warnings key; stretch_area_over_2 tools/blender_scaffold_variants.py
    # _run key; stretch_warning cftuv/scaffold_uv_operator.py _quality_warnings key; worst_source_area
    # tools/blender_scaffold_variants.py _run key; worst_source_sliver cftuv/scaffold_uv_operator.py
    # _quality_warnings key
    "StretchReport": "source_area stretch_area_over_1_3 stretch_area_over_2 stretch_warning worst_source_area "
        "worst_source_sliver",
    # chains cftuv/envelope_wall_records.py describe; faces cftuv/envelope_wall_records.py describe; mesh_id
    # cftuv/envelope_wall_records.py describe; patch_chains cftuv/envelope_wall_records.py describe; patches
    # cftuv/envelope_wall_records.py describe
    "StructuralIdentity": "chains faces mesh_id patch_chains patches",
    # contacts pipeline/wall_belts.py wall_belt_islands; cut pipeline/wall_belts.py wall_belt_islands; inner_members
    # pipeline/wall_belts.py wall_belt_islands; inner_rails pipeline/wall_belts.py wall_belt_islands; members
    # pipeline/wall_belts.py wall_belt_islands; rails pipeline/wall_belts.py wall_belt_islands
    "WallBelt": "contacts cut inner_members inner_rails members rails",
    # chain_id cftuv/envelope_wall_records.py describe; context cftuv/envelope_wall_records.py describe; result
    # cftuv/envelope_wall_cut.py _plan; wall_chain_ids cftuv/envelope_wall_records.py describe; wall_patch_ids
    # cftuv/envelope_wall_records.py describe
    "WallCutPlan": "chain_id context result wall_chain_ids wall_patch_ids",
}

UNREAD_TOP = {
    # Nobody reads them, the coordinator keeps them (gate dead-unread), one reason per field.
    "COORDINATOR": {
        # plan: the test fixtures carry the plan on it (fixtures/planning.py plan_belt_cut and about 8 tests).
        "BeltCut": "plan",
        # all five: the recorded diagnosis of a ring of panels, named by G0 DD-55 (gate ring-frame).
        "PanelRing": "cut_off keeper key notes tie",
        # signed_angle_radians: a copy of PatchAdjacency.signed_angle_radians, its only reader; both go together.
        "StitchDecision": "signed_angle_radians",
    },
    # The outcome of every line of the user (G0 DD-57): the button names the patches, the edges and the corners of each,
    # and by how much its worst joint changed.
    "straighten-chain S4": {
        "LineOutcome": "corner_vertex_ids joint_change_percent patch_ids source_edge_ids",
    },
}
UNREAD_TOP_COUNT = 11  # 131 fields the run and the display leave unread; 4 of them until straighten-chain S4
KEPT_COUNT = 120  # of the 131


def _records(layers=LAYERS):
    """The public dataclasses of the packages by name."""
    records = {}
    for layer in layers:
        package = import_module(f"scaffold_core.{layer}")
        for info in iter_modules(package.__path__, f"{package.__name__}."):
            if info.name == DISPLAY:
                continue
            for name, item in vars(import_module(info.name)).items():
                if is_dataclass(item) and item.__module__ == info.name and not name.startswith("_"):
                    assert records.setdefault(name, item) is item, name
    return records


def _watch(monkeypatch, records, not_readers=("scaffold_core.tests", DISPLAY)):
    """Collect (record, field) for every read by the product itself, until the monkeypatch is undone."""
    reads = set()
    for record, kind in records.items():
        def read(self, name, record=record, names=frozenset(f.name for f in fields(kind))):
            if name in names:
                frame = sys._getframe(1)
                reader = frame.f_globals.get("__name__", "")
                if (reader.startswith("scaffold_core.") and not reader.startswith(not_readers)
                        and frame.f_code.co_name not in GENERATED):
                    reads.add((record, name))
            return object.__getattribute__(self, name)

        monkeypatch.setattr(kind, "__getattribute__", read)
    return reads


def _capture(path):
    """The relations of a recorded mesh. The button reads no Face Strength."""
    source = load_source_snapshot(DATA / path)
    faces = {k: replace(f, face_strength=None) for k, f in source.faces.items()}
    return run_pass_1_relations(run_pass_0(replace(source, faces=faces)))


def _press_the_button(show=None):
    """U and S on every case: passes 2 and 3, the plan with its bevel roles, and the solve. show(plan, binding,
    result) is the display of the overlay, called on each solved case."""
    inferred = _context(_split(_cube()[0].source_snapshot, "mixed"))
    grid = _grid()
    captures = ("bevel_cases/c_arch_s2.capture.json", "bevel_cases/g_short.capture.json", "artist_walls_006.json",
                "artist_walls_007.json")
    walls, tops, _ = _three()  # with the word of the user on their tops
    cases = [(_capture(path), None) for path in captures] + [
        (inferred, _infer(inferred)), (grid, bind_bevels(grid, **REQUEST, authored_faces=frozenset(("f1", "f3")))),
        _curved_input(), (wall(), None), (run_pass_1_relations(run_pass_0(_returns().context.source_snapshot)), None),
        (run_pass_1_relations(run_pass_0(make_perforated_wall_source())), None),
        (run_pass_1_relations(run_pass_0(_marked(walls, *tops))), None),
    ]
    for context, binding in cases:
        source = context.source_snapshot
        if binding:
            context = replace(context, bound_bevel_roles=binding.feature_roles)
        for straighten in (False, True):
            features = run_pass_2_features(context, FeatureOptions(straighten_strips=straighten))
            # The rails of the grid are the border of its sheet: nothing is there to join, so its plan gets no roles.
            used = binding if source is not grid.source_snapshot else None
            plan = plan_quilts(run_pass_3_filters(features, FilterOptions(world_up=(0., 0., 1.))), used)
            result, _ = solve_quilts(plan, structural_rows=True)
            if show:
                show(plan, used, result)
    plan_quilts(*_curved_input())  # by its own filters: the inclined belt asks for the links


def test_every_field_of_layers_0_to_4_has_a_reader_or_a_slice_that_removes_it(monkeypatch):
    records = _records()
    reads = _watch(monkeypatch, records)
    _press_the_button()
    monkeypatch.undo()
    unread = {(name, f.name) for name, kind in records.items() for f in fields(kind)} - reads
    listed = [(name, field) for group in UNREAD.values() for name, row in group.items() for field in row.split()]
    assert len(listed) == len(set(listed)) == UNREAD_COUNT
    assert not unread - set(listed), f"nobody reads them: {sorted(unread - set(listed))}"
    assert not set(listed) - unread, f"read or gone, take them off UNREAD: {sorted(set(listed) - unread)}"


def _show(plan, binding, result):
    """The display of the overlay on a solved case: the graph reads the plan, the solve and the stitches."""
    build_uv_graph(plan.context, binding, result, quilt_plan=plan)


def test_every_field_above_layer_4_has_a_reader_or_a_slice_that_removes_it(monkeypatch):
    records = _records(TOP)
    reads = _watch(monkeypatch, records, ("scaffold_core.tests",))  # the display reads for the add-on
    _press_the_button(_show)
    monkeypatch.undo()
    assert len(records) > 40 and len(reads) > 100  # a list or a run that is empty passes nothing
    unread = {(name, f.name) for name, kind in records.items() for f in fields(kind)} - reads
    kept = [(name, field) for name, row in KEPT.items() for field in row.split()]
    listed = [(name, field) for group in UNREAD_TOP.values() for name, row in group.items() for field in row.split()]
    assert len(kept) == len(set(kept)) == KEPT_COUNT and len(listed) == len(set(listed)) == UNREAD_TOP_COUNT
    assert not set(kept) & set(listed), f"held and unread at once: {sorted(set(kept) & set(listed))}"
    assert not unread - set(kept) - set(listed), f"nobody reads them: {sorted(unread - set(kept) - set(listed))}"
    assert not (set(kept) | set(listed)) - unread, \
        f"read or gone, take them off: {sorted((set(kept) | set(listed)) - unread)}"
