"""Export a generated Blender mesh through the real host adapter for differential tests."""
import argparse
from collections import Counter
from contextlib import contextmanager
from dataclasses import replace
import json
from pathlib import Path
import sys

import bmesh
import bpy


@contextmanager
def record_calls(report, stage, enabled):
    if not enabled:
        yield
        return
    calls = Counter()

    def profile(frame, event, arg):
        if event == "call":
            name = frame.f_globals.get("__name__", "")
            if name.partition(".")[0] in {"cftuv", "cftuv_envelope", "cftuv_native", "sympy", "mpmath"}:
                calls[name] += 1

    previous = sys.getprofile()
    sys.setprofile(profile)
    try:
        yield
    finally:
        sys.setprofile(previous)
        report[stage] = dict(sorted(calls.items()))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("--length", type=float, default=8)
    parser.add_argument("--alpha", type=float, default=1)
    parser.add_argument("--opposed", action="store_true")
    parser.add_argument("--dev-modules", type=Path, help="Blender-compatible DEV dependencies for the exporter")
    parser.add_argument("--trace", type=Path, help="Trace this host export and the current production domain operations")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    root = Path(__file__).resolve().parents[1]
    sys.path[:0] = [str(root), str(root / "kernel/src")]
    if args.dev_modules:
        sys.path.append(str(args.dev_modules.resolve()))
    import cftuv_envelope as kernel
    from cftuv.analysis import build_analysis_bundle
    from cftuv.envelope_production_result import MATERIALIZED, PRODUCTION_UV_POLICY
    from cftuv.envelope_request_export import build_envelope_analysis_snapshot, build_envelope_decal_request

    mesh = bpy.data.meshes.new("CFTUV binary kernel sample")
    mesh.from_pydata([(0, 0, 0), (args.length, 0, 0), (args.length, 4, 0), (0, 4, 0)], [], [(0, 1, 2, 3)])
    mesh.update()
    obj = bpy.data.objects.new(mesh.name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        bm.faces.ensure_lookup_table()
        bundle = build_analysis_bundle(bm, (0,), obj)
    finally:
        bm.free()
    patch_id, = bundle.patch_graph.nodes
    edge_pairs = [{0, 1}, {2, 3}] if args.opposed else [{0, 1}]
    selected = frozenset(edge.index for edge in mesh.edges if set(edge.vertices) in edge_pairs)
    calls = {}
    with record_calls(calls, "host_snapshot", args.trace):
        snapshot = build_envelope_analysis_snapshot(bundle, included_patch_ids=frozenset({patch_id}))
    with record_calls(calls, "host_request", args.trace):
        request = build_envelope_decal_request(snapshot, selected, args.alpha)
    # The product selects its UV law at materialization. Carry it across the standalone boundary.
    request = replace(request, uv_policy_id=kernel.PolicyId(PRODUCTION_UV_POLICY))
    issues = (*kernel.validate_analysis_snapshot(snapshot), *kernel.validate_decal_request(request),
              *kernel.validate_snapshot_request_references(snapshot, request))
    if issues:
        raise ValueError(issues)
    payload = {"snapshot": json.loads(kernel.AnalysisSnapshotCodecV1.dumps(snapshot)),
               "request": json.loads(kernel.DecalRequestCodecV1.dumps(request))}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    if args.trace:
        from cftuv.envelope_production_task import prepare_for_production, produce_domain
        domain, = snapshot.patch_domains
        with record_calls(calls, "prepare", True):
            prepared = prepare_for_production(snapshot, request, backend="NATIVE")
        outcomes = {}
        for label, width, lean in [("cold_materialize", args.alpha, False),
                                   ("width_lean_domain", args.alpha * 0.75, True),
                                   ("width_commit_domain", args.alpha * 0.75, False)]:
            with record_calls(calls, label, True):
                result = produce_domain(patch_id, domain.patch_domain_id.value, prepared, str(width), lean=lean, backend="NATIVE")
            outcomes[label] = str(result.outcome)
            if result.outcome != MATERIALIZED:
                raise RuntimeError(f"{label}: {result.outcome} {result.detail}")
        report = {"blender": bpy.app.version_string, "requested_backend": "NATIVE",
                  "outcomes": outcomes, "module_call_counts": calls}
        args.trace.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print("CFTUV_HOST_FIXTURE", bpy.app.version_string, args.output)


if __name__ == "__main__":
    main()
