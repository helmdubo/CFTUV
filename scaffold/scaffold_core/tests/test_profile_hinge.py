"""
Layer: tests

Rules:
- A paired station proof may resolve measurement uncertainty only.
- Placement and user cuts remain independent vetoes.
"""

from dataclasses import replace

import pytest

from scaffold_core.layer_5_runtime.islands import (
    STITCH_PAIRED_LINE_REASON, StitchOutcome, build_islands,
)
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.planning import measured
from scaffold_core.tests.fixtures.strip_patches import _mesh


def _corner(origin, gap):
    points = [(0, 0, 0), (gap, gap, 1), (0, 0, 2), (2, 0, 0), (2, 0, 1),
              (2, 0, 2), (0, 2, 0), (0, 2, 1), (0, 2, 2)]
    source = _mesh("corner", {k: tuple(origin + n for n in p) for k, p in zip("abcdefghi", points)},
                   dict(left=tuple("adeb"), top=tuple("befc"), right=tuple("abhg"), upper=tuple("bcih")),
                   ("ab", "bc"))
    return run_pass_1_relations(run_pass_0(source))


@pytest.mark.parametrize("origin,gap,passed", [
    (0., .0006, False),     # actual angle exceeds the measurement interval
    (4096., .0006, True),   # both stations agree within the length budget
    (4096., .0013, False),  # inside angle uncertainty, outside station budget
])
def test_both_bounds_are_required_and_a_rigid_frame_can_still_refuse(origin, gap, passed):
    context = _corner(origin, gap)
    decision, = build_islands(context, *measured(context)).decisions
    assert decision.gate_accepted == passed
    assert (decision.gate_reason == STITCH_PAIRED_LINE_REASON) == passed
    assert decision.outcome is (StitchOutcome.FRAME_BARRIER if passed else StitchOutcome.GATE)
    assert not decision.gate_bypassed


def test_no_transfer_when_one_occurrence_lacks_a_station():
    context = _corner(4096., .0006)
    relations = context.relation_snapshot
    spans = dict(relations.patch_chain_spans)
    adjacency, = relations.patch_adjacencies.values()
    uid = adjacency.second_patch_chain_id
    spans[uid] = (replace(spans[uid][0], measured_turns=()),)
    partial = replace(context, relation_snapshot=replace(relations, patch_chain_spans=spans))
    decision, = build_islands(partial, *measured(partial)).decisions
    assert not decision.gate_accepted and decision.outcome is StitchOutcome.GATE
