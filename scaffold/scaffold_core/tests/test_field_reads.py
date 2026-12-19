"""
Layer: tests

Rules:
- A stored field of a Layer 0-4 record needs a reader on the path of the U / S button, bevel roles included.
- Tests and the display (pipeline.inspection, pipeline.uv_graph) are no readers. Comparing, hashing, printing,
  copying and building a record do not read it either.
- UNREAD names every field without a reader under the slice that removes it or gives it one. The list only
  shrinks: a new field nobody reads fails, and so does a line whose field has a reader or is gone.
- The meshes below read what all 206 runs of the button without Blender read (CUT-0); what only a Tier 3 mesh
  reads is listed with that remark.
"""

import sys
from dataclasses import fields, is_dataclass, replace
from importlib import import_module
from pkgutil import iter_modules

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.bevel_joins import joined_strip_guides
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
from scaffold_core.user_filters.model import FilterOptions

LAYERS = ("layer_0_source", "layer_1_topology", "layer_2_geometry", "layer_3_relations", "layer_4_features")
DISPLAY = ("scaffold_core.pipeline.inspection", "scaffold_core.pipeline.uv_graph")
GENERATED = {"__eq__", "__hash__", "__repr__", "__init__", "__post_init__"}

UNREAD = {
    # Families, rails, the scaffold graph, AlignmentClass, PatchAxes and the records of their modules.
    "CUT-4": {
        "AlignmentClass": "evidence kind",
        "ConnectedDirectionFamily": "branch_records confidence evidence ordered_member_directional_evidence_ids "
                                    "patch_ids",
        "CrossingRecord": "first_patch_chain_id measured_angle_radians patch_adjacency_id second_patch_chain_id "
                          "signed_dihedral_radians transported_normal_dot",
        "PatchAxes": "confidence evidence patch_id primary_direction secondary_alignment_class_id secondary_direction "
                     "source",
        "PatchChainEndpointRelation": "evidence first_directional_evidence_id second_directional_evidence_id",
        "RelationSnapshot": "connected_direction_families scaffold_nodes",
        "ScaffoldEdge": "evidence loop_id",
        "ScaffoldNode": "evidence incident_patch_chain_ids loop_corner_ids patch_chain_endpoint_relation_ids "
                        "patch_chain_endpoint_sample_ids patch_ids",
        "ScaffoldNodeIncidentEdgeRelation": "confidence direction_dot evidence first_endpoint_role "
                                            "first_patch_chain_id first_scaffold_edge_id normal_dot "
                                            "patch_chain_endpoint_relation_id policy "
                                            "second_endpoint_role second_patch_chain_id second_scaffold_edge_id",
        "ScaffoldRailSegment": "diagnostics ordered_station_member_ids ordered_trace_node_ids",
        "SharedChainPatchChainRelation": "evidence first_patch_id first_scaffold_edge_id kind policy second_patch_id "
                                         "second_scaffold_edge_id",
    },
    # The lever of a closure decides nothing. belt_proposal reads the sections, but only on the Tier 3 mesh "rounded".
    "CUT-5": {
        "LatticeClosure": "lever",
        "SpineSection": "end first second start",
    },
    # Read by the display alone, or kept for a dump.
    "CUT-6": {
        "ChainDirectionalRun": "evidence is_closed",
        "ChainGeometryFacts": "plane_deviation",
        "ChainPlane": "deviation extent normal reason use_ids",
        "LocalFaceFanGeometryFacts": "area",
        "LoopCorner": "evidence loop_id position_in_loop",
        "LoopSides": "angle_errors angles length_errors lengths reason rectangular",
        "PatchChainDirectionalEvidence": "directional_run_id evidence",
        "PatchChainGeometryFacts": "tilt_max tilt_min",
        "PatchChainShapeRelation": "confidence end_source_vertex_id evidence is_planar law_error_max "
                                   "start_source_vertex_id surface_turn_max tilt_max tilt_min",
        "PatchGeometryFacts": "centroid",
        "RelationSnapshot": "run_bridged_corner_relations",
        "RunBridgedCornerRelation": "confidence evidence id patch_id",
        "RunCornerRelation": "evidence",
        "SurfaceLink": "plane relation",
        "SurfaceSpine": "plane",
    },
    # The lattice names them (G0 DD-56); the core of CUT-7 keeps no field without a reader.
    "CUT-7": {
        "LatticeLine": "via",
        "PatchLattice": "ungrouped_line_ids",
    },
    # The lattice the plan does not read yet.
    "CUT-8": {
        "LatticeClosure": "angle residual",
        "LatticeOddCycle": "line_ids",
        "LatticeRelation": "angle dihedral_kind node_id",
        "LatticeRing": "line_ids",
        "LatticeSupport": "line_ids odd_cycle",
        "MeshLattice": "defects group_by_line patches regions",
        "NodeDefect": "defect error node_id source_vertex_id",
        "PatchLattice": "relations",
        "SkeletonRegion": "odd_cycle seed_line_id supports",
    },
    # The declared forms of a patch. The button reads no Face Strength, so no strip by mark and no ladder. Move Wall
    # UV Cut does read it (cftuv/envelope_wall_cut.py): look there before one of these goes.
    "CUT-F": {
        "BevelInstance": "column_count corner_kind end_a_patch_chain_ids end_b_patch_chain_ids faces_per_column "
                         "is_closed joined_strips other_neighbour_patch_ids rail_a_neighbour_patch_ids "
                         "rail_a_patch_chain_ids "
                         "rail_b_neighbour_patch_ids rail_b_patch_chain_ids suppression_reason touches_mesh_border",
        "BevelJunctionContact": "strip_patch_id",
        "FeatureCandidate": "kind loop_id",
        "FeatureConstraint": "id instance_id ladder",
        "FeatureInstance": "kind suppression_reason",
        "FeatureSnapshot": "instances",
        "GeometryFactSnapshot": "edge_length_by_source_edge",
        "LadderProfileLine": "across rail_a rail_b u",
        "LadderVertex": "source_vertex_id vertex_id",
        "PatchQuadLadderRelation": "confidence evidence face_count",
        "StraightLadder": "end_a_patch_chain_ids end_b_patch_chain_ids length profile_lines rail_a_patch_chain_ids "
                          "rail_b_patch_chain_ids width",
        "StripSection": "chain_id end source_edge_ids start",
        "StripSide": "chain_id position_in_loop",
        "Transition": "free_end_patch_chain_ids id kind ladder rail_pair side_patch_chain_ids target_lengths",
    },
    # Marks: no decision may read one (rule C, test_rule_c_mark). These stay.
    "RULE C": {
        "LatticeClosure": "uncertain",
        "LatticeRing": "uncertain",
        "LoopSides": "uncertain",
        "PatchChainShapeRelation": "uncertain",
        "SkeletonRegion": "uncertain",
    },
    # No slice names them yet: mostly a record repeating the key it is stored under.
    "OPEN": {
        "BoundaryLoop": "loop_index",
        "MeshEdgeRef": "id",
        "MeshFaceRef": "id",
        "MeshVertexRef": "id",
        "PanelTurn": "faces",
        "PatchChainGeometryFacts": "patch_chain_id patch_id",
        "PatchGeometryFacts": "patch_id",
        "SegmentDihedral": "source_edge_id",
        "SourceMeshSnapshot": "checksum",
        "SurfaceModel": "id",
        "VertexGeometryFacts": "vertex_id",
    },
}
UNREAD_COUNT = 194  # 189 of CUT-2; CUT-3 took the last reader off the families, CUT-4 removes their records


def _records():
    """The public dataclasses of Layers 0-4 by name."""
    records = {}
    for layer in LAYERS:
        package = import_module(f"scaffold_core.{layer}")
        for info in iter_modules(package.__path__, f"{package.__name__}."):
            for name, item in vars(import_module(info.name)).items():
                if is_dataclass(item) and item.__module__ == info.name and not name.startswith("_"):
                    assert records.setdefault(name, item) is item, name
    return records


def _watch(monkeypatch, records):
    """Collect (record, field) for every read by the product itself, until the monkeypatch is undone."""
    reads = set()
    for record, kind in records.items():
        def read(self, name, record=record, names=frozenset(f.name for f in fields(kind))):
            if name in names:
                frame = sys._getframe(1)
                reader = frame.f_globals.get("__name__", "")
                if (reader.startswith("scaffold_core.") and not reader.startswith(("scaffold_core.tests", *DISPLAY))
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


def _press_the_button():
    """U and S on every case: passes 2 and 3, the plan with its bevel roles, the solve and the guides of S."""
    inferred = _context(_split(_cube()[0].source_snapshot, "mixed"))
    grid = _grid()
    captures = ("bevel_cases/c_arch_s2.capture.json", "bevel_cases/g_short.capture.json", "artist_walls_006.json",
                "artist_walls_007.json")
    cases = [(_capture(path), None) for path in captures] + [
        (inferred, _infer(inferred)), (grid, bind_bevels(grid, **REQUEST, authored_faces=frozenset(("f1", "f3")))),
        _curved_input(), (wall(), None), (run_pass_1_relations(run_pass_0(_returns().context.source_snapshot)), None),
        (run_pass_1_relations(run_pass_0(make_perforated_wall_source())), None),
    ]
    for context, binding in cases:
        if binding:
            context = replace(context, bound_bevel_roles=binding.feature_roles)
        for straighten in (False, True):
            features = run_pass_2_features(context, FeatureOptions(straighten_strips=straighten))
            plan = plan_quilts(run_pass_3_filters(features, FilterOptions(intrinsic=True)), binding)
            result, _ = solve_quilts(plan, structural_rows=True)
            if plan.binding and straighten:
                joined_strip_guides(plan.context, plan.binding, result)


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
