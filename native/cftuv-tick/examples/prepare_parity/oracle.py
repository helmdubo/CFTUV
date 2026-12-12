"""Collect PREPARE operands and answers from a trusted snapshot_check task archive, outside Blender."""

import argparse
from collections import Counter
import contextlib
from dataclasses import replace
import io
import json
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools"))
from native_snapshot_check_corpus import install_host_stubs, read_tasks

install_host_stubs()

from cftuv.envelope_export_input import TaskInputsV1, task_inputs
from cftuv.envelope_kernel_backend import entered_backend
from cftuv.envelope_prepared_wire import preparation_refusal, snapshot_row, wire_of
from cftuv.envelope_production_task import prepare_for_production
from cftuv_envelope import TurnOrientation, backend
from cftuv_envelope.reference import (
    domain_topology_native as topology,
    evaluation_geometry_native as geometry,
    support_directions_native as supports,
)


def extra(snapshot, alpha):
    return {
        "record_lineage": {
            c.physical_chain_id.value: sorted(record.value for record in c.data_record_lineage)
            for c in snapshot.physical_chains
        },
        "turns": {
            s.owner_sector_id.value: 1 if s.turn_orientation is TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION else -1
            for s in snapshot.angular_owner_sectors
        },
        "triangles": {
            t.triangle_id.value: [v.value for v in t.vertex_ids]
            for t in snapshot.surface_ir.surface_triangles
        },
        "alpha": alpha,
    }


def prepare(inputs):
    return prepare_for_production(
        inputs.snapshot, inputs.request, backend="NATIVE", skeleton_backend="NATIVE",
        embedding_backend="NATIVE", density_backend="NATIVE",
    )


def refused_input(inputs, facts, refusal):
    # A refusal wire holds no graph. Observe the same cold preparation again,
    # recording its operands without replacing any decisions of the oracle.
    with (
        patch.object(backend, "domain_plan_compute", wraps=backend.domain_plan_compute) as source,
        patch.object(geometry, "domain_geometry_compute", wraps=geometry.domain_geometry_compute) as metric,
        patch.object(supports, "_facts", wraps=supports._facts) as directions,
    ):
        again = prepare(inputs)
    if preparation_refusal(again) != refusal:
        raise ValueError("the cold refusal changed on replay")
    if not all(call.call_count == 1 for call in (source, metric, directions)):
        raise ValueError(f"refusal outside a single chart transaction {refusal!r}")
    context = directions.call_args.args[0]
    frame = getattr(context.frame, "metric", context.frame)
    inverse = frame.exact_inverse_gram_matrix

    def vector(v):
        return [geometry._wire(x) for x in (v.x, v.y, v.z)]

    return {
        "source": json.loads(source.call_args.args[0]),
        "geometry": json.loads(metric.call_args.args[0]),
        "supports": supports._facts(context),
        "remainder": topology._snapshot_facts(context, resident_points=True, resident_supports=True),
        "extra": facts,
        "refused": refusal,
        "snapshot": snapshot_row(inputs.snapshot),
        "inverse": [geometry._wire(x) for x in (inverse.m00, inverse.m01, inverse.m10, inverse.m11)],
        "origin": vector(frame.exact_origin),
        "basis_a": vector(frame.exact_basis_a),
        "basis_b": vector(frame.exact_basis_b),
        "kind": type(context.frame).__name__,
        "certificate": type(context.frame.planarity_certificate).__name__,
        "revision": inputs.snapshot.source_revision.value,
    }


def collect(archive, output):
    counts = Counter()
    output.mkdir(parents=True, exist_ok=True)
    for n, (_, task) in enumerate(read_tasks(archive)):
        base = output / f"{n:04}"
        with contextlib.redirect_stdout(io.StringIO()):
            with entered_backend("NATIVE"):
                inputs = task_inputs(replace(task, cold=None))
            if not isinstance(inputs, TaskInputsV1):
                counts[f"export/{inputs.refusal.outcome.value}"] += 1
                continue
            answer = prepare(inputs)
            facts = extra(inputs.snapshot, task.alpha_text)
            refusal = preparation_refusal(answer)
            if refusal is not None:
                data = refused_input(inputs, facts, refusal)
                base.with_suffix(".refused").write_text(json.dumps(data), encoding="utf-8")
                counts[f"prepare/{refusal[0]}"] += 1
                continue
            base.with_suffix(".wire").write_bytes(wire_of(answer))
            base.with_suffix(".json").write_text(json.dumps(facts), encoding="utf-8")
            counts["prepared"] += 1
    return counts


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("archive", type=Path, help="trusted local *.tasks.xz file")
    args.add_argument("output", type=Path, help="directory for this archive's .wire and .refused rows")
    options = args.parse_args()
    print(json.dumps(collect(options.archive, options.output), sort_keys=True))
