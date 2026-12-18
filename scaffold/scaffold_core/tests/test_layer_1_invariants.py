"""
Layer: tests

Rules:
- Layer 1 invariant tests only.
- Tests may import Scaffold Core but must not define production logic.
"""

from __future__ import annotations

from scaffold_core.core.diagnostics import DiagnosticSeverity
from scaffold_core.layer_1_topology.build import build_topology_snapshot
from scaffold_core.layer_1_topology.invariants import (
    validate_chain_cardinality,
    validate_loop_closure,
    validate_patch_outer_loops,
    validate_topology,
)
from scaffold_core.tests.fixtures.non_manifold import make_non_manifold_chain_model
from scaffold_core.tests.fixtures.l_shape import make_two_quad_l_source_with_seam_on_shared_edge
from scaffold_core.tests.fixtures.single_patch import make_single_quad_source


def test_single_quad_has_no_blocking_topology_diagnostics() -> None:
    model = build_topology_snapshot(make_single_quad_source())

    diagnostics = validate_topology(model)

    assert not [d for d in diagnostics if d.severity is DiagnosticSeverity.BLOCKING]


def test_single_quad_border_chains_are_reported_as_info() -> None:
    model = build_topology_snapshot(make_single_quad_source())

    diagnostics = validate_chain_cardinality(model)
    border_codes = [d.code for d in diagnostics]

    assert border_codes.count("TOPOLOGY_CHAIN_BORDER") == 1


def test_loop_closure_passes_for_single_quad() -> None:
    model = build_topology_snapshot(make_single_quad_source())

    assert validate_loop_closure(model) == ()


def test_patch_outer_loop_count_passes_for_single_quad() -> None:
    model = build_topology_snapshot(make_single_quad_source())

    assert validate_patch_outer_loops(model) == ()


def test_non_manifold_chain_is_represented_as_degraded_diagnostic() -> None:
    model = make_non_manifold_chain_model()

    diagnostics = validate_chain_cardinality(model)

    assert any(d.code == "TOPOLOGY_CHAIN_NON_MANIFOLD" for d in diagnostics)
    assert any(d.severity is DiagnosticSeverity.DEGRADED for d in diagnostics)


def test_shared_chain_is_represented_as_info_diagnostic() -> None:
    model = build_topology_snapshot(make_two_quad_l_source_with_seam_on_shared_edge())

    diagnostics = validate_chain_cardinality(model)
    shared = [d for d in diagnostics if d.code == "TOPOLOGY_CHAIN_SHARED"]

    assert len(shared) == 1
    assert shared[0].severity is DiagnosticSeverity.INFO


def test_self_seam_kinds_is_the_one_seam_self_query() -> None:
    # LAT-4: SEAM_SELF has one definition in Layer 1, read by the cardinality diagnostic, the Layer 3 families
    # and junctions and the Layer 5 self seams. A Chain with two sides in one patch is TWO_SIDES; a Chain with
    # one use walking its edges out and back is a SLIT; a shared Chain between two patches is neither.
    from scaffold_core.layer_1_topology.model import SelfSeamKind
    from scaffold_core.layer_1_topology.queries import self_seam_kinds
    from scaffold_core.tests.fixtures.cylinder_tube import (
        make_segmented_cylinder_tube_without_caps_with_one_seam_source,
    )
    from scaffold_core.tests.test_slit_pins import _grid_context

    tube = build_topology_snapshot(make_segmented_cylinder_tube_without_caps_with_one_seam_source())
    assert set(self_seam_kinds(tube).values()) == {SelfSeamKind.TWO_SIDES}
    two_sides = {
        diagnostic.entity_ids[0]
        for diagnostic in validate_chain_cardinality(tube)
        if diagnostic.code == "TOPOLOGY_CHAIN_SEAM_SELF"
    }
    assert two_sides == {str(chain_id) for chain_id in self_seam_kinds(tube)}
    slit = _grid_context(4, 2, False, False).topology_snapshot
    assert set(self_seam_kinds(slit).values()) == {SelfSeamKind.SLIT}
    assert not self_seam_kinds(build_topology_snapshot(make_two_quad_l_source_with_seam_on_shared_edge()))
