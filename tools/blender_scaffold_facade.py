"""Layer: external Blender field test for the ARCH-61 facade.

Rules: run the installed operator twice, never save the scene or supply a solve.
blender -b --python-exit-code 1 -P tools/blender_scaffold_facade.py -- facade_ground_floor.blend report.json
"""

import argparse
from collections import Counter, defaultdict
import hashlib
import json
from math import fsum, isfinite
from pathlib import Path
from struct import pack
import sys
from unittest.mock import patch


OBJECT = "ext_decor_bottom_lod_00"
# ARCH-61 labels are local to this fixture. Identify the patch via one source
# face, independently of how the operator numbers islands and patch chains.
MIRRORS = {"P01": "f323", "P02": "f72"}
RETURNS = {"P11": "f823", "P12": "f693", "P13": "f824", "P14": "f755",
           "P15": "f1682", "P16": "f764", "P17": "f825", "P18": "f1445"}
UV_PER_METRE = .25
TOLERANCE_MM = .1
DEFECTS = ("flipped", "collapsed", "within_patch", "between_patches")


def physical_supports(topology, plans):
    return {frozenset(topology.chains[s.chain_id].source_edge_ids[i] for i in s.segment_indices)
            for plan in plans for s in plan.supports}


def relief_heights(plan, result, v_by_corner):
    """Read the final V at the two original side ends on the correct cut bank."""
    top = plan.context.topology_snapshot
    facts = plan.context.geometry_facts.patch_chain_facts
    sides = defaultdict(list)
    for proposal in plan.station_plans:
        intervals = defaultdict(list)
        for span in proposal.spans:
            intervals[span.use].append(span)
        for uid, spans in intervals.items():
            sides[top.patch_chains[uid].patch_id].append((fsum(s.inherited for s in spans), uid, spans))

    def height(label, face):
        owner = result.patch_by_source_face[face]
        candidates = sides[owner]
        if len(candidates) != (1 if label in MIRRORS else 2):
            raise ValueError(f"{label} expected relief sides missing or ambiguous ({len(candidates)})")
        # P18 has two similar spans. Use the shorter inherited interval even
        # when its own mitred path is longer. Never select by final UV height.
        _, uid, spans = min(candidates, key=lambda item: item[0])
        faces = facts[uid].segment_side_face_ids
        if (len(faces) != len(spans)
                or any(result.patch_by_source_face[f] != owner for f in (faces[0], faces[-1]))):
            raise ValueError(f"{label} mismatched side occurrence")
        a = v_by_corner[faces[0], spans[0].start]
        b = v_by_corner[faces[-1], spans[-1].end]
        value = abs(b - a) / UV_PER_METRE
        if not isfinite(value) or value <= 0:
            raise ValueError(f"{label} invalid height")
        return value

    mirrors = {k: height(k, f) for k, f in MIRRORS.items()}
    returns = {k: height(k, f) for k, f in RETURNS.items()}
    return dict(mirrors_m=mirrors, returns_m=returns,
                mirror_delta_mm=1000 * abs(mirrors["P01"] - mirrors["P02"]),
                spread_mm=1000 * (max(returns.values()) - min(returns.values())))


def quality_metrics(records):
    warnings = {k: q["stretch_warning"] for k, q in records.items() if q["stretch_warning"]}
    return dict(quilts=len(records), status=dict(Counter(q["verdict"] for q in records.values())),
                stretch_warning=len(warnings), stretch_by_quilt=warnings,
                source_degenerate=sum(q["source_degenerate"] for q in records.values()),
                max_p95=max(q["stretch_p95"] for q in records.values()),
                **{k: sum(q[k] for q in records.values()) for k in DEFECTS})


def regressions(row):
    errors = [k for k in DEFECTS if row[k]]
    if row["quilts"] != 19 or row["status"].keys() - {"ACCEPTED", "WARNING"}:
        errors.append("quilts")
    if row["supports"] != 36:
        errors.append("supports")
    for k in ("spread_mm", "mirror_delta_mm"):
        if not 0 <= row[k] <= TOLERANCE_MM:
            errors.append(k)
    return errors


def _uv(layer):
    return tuple(tuple(item.vector) for item in layer.uv)


def _source(mesh):
    def pins(name):
        # Reading layer.pin can allocate a missing attribute and invalidate
        # the RNA handles during iteration. Observe only existing flags.
        attr = mesh.attributes.get(".pn." + name)
        return tuple(i for i, p in enumerate(attr.data) if p.value) if attr else ()

    return dict(positions=tuple(tuple(v.co) for v in mesh.vertices),
                edges=tuple((tuple(e.vertices), e.use_seam) for e in mesh.edges),
                faces=tuple(tuple(p.vertices) for p in mesh.polygons),
                maps={layer.name: (_uv(layer), layer.active_render, pins(layer.name)) for layer in mesh.uv_layers})


def _run(bpy, operator, scene, straight, row):
    bpy.ops.wm.open_mainfile(filepath=str(scene), load_ui=False, use_scripts=False)
    ctx = bpy.context
    if ctx.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")
    obj = bpy.data.objects[OBJECT]
    for other in list(ctx.selected_objects):
        other.select_set(False)
    obj.hide_viewport = False
    obj.hide_set(False)
    obj.select_set(True)
    ctx.view_layer.objects.active = obj
    ctx.view_layer.update()
    mesh = obj.data
    working = operator._working(mesh)  # a map of the button with its home: the press writes into it, else into a new one
    original = _source(mesh)
    verify = operator._verify
    captures = []

    def observe(api, target, plan, result, info, *args, **kwargs):
        issues = verify(api, target, plan, result, info, *args, **kwargs)
        captures.append((plan, result, info["quality"], _uv(target.uv_layers.active)))
        return issues

    try:
        with patch.object(operator, "_verify", observe):
            outcome = bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=straight)
        row["outcome"] = sorted(outcome)
    finally:
        current = _source(mesh)
        added = current["maps"].keys() - original["maps"].keys()
        for name in added | {working}:
            current["maps"].pop(name, None)
            original["maps"].pop(name, None)
        row["source_unchanged"] = current == original
        if not row["source_unchanged"]:
            row["errors"].append("source_changed")
    if outcome != {"FINISHED"} or mesh.uv_layers.active.name != (working or next(iter(added), None)) or (
            added != (set() if working else {mesh.uv_layers.active.name})):
        raise ValueError("Expected the working map or one new active map")
    (plan, result, records, verified), = captures
    uv = _uv(mesh.uv_layers.active)
    if (uv != verified and not working) or len(uv) != len(mesh.loops):  # the place of the hand moves a working map
        raise ValueError("Final loop UVs differ from the verified map")
    if records.keys() != {q.id for q in result.assembly.islands}:
        raise ValueError("Incomplete quilt quality readback")
    row.update(quality_metrics(records), loops=len(uv), station_plans=len(plan.station_plans),
               uv_f32le_sha256=hashlib.sha256(b"".join(pack("<ff", *pair) for pair in uv)).hexdigest(),
               supports=len(physical_supports(plan.context.topology_snapshot, plan.station_plans)))
    v_by_corner = {(f"f{face.index}", f"v{mesh.loops[i].vertex_index}"): uv[i][1]
                   for face in mesh.polygons for i in face.loop_indices}
    row.update(relief_heights(plan, result, v_by_corner))
    row["errors"].extend(regressions(row))


def main():
    import bpy
    import cftuv
    from cftuv import scaffold_uv_operator as operator

    parser = argparse.ArgumentParser()
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    scene, output = args.scene.resolve(), args.output.resolve()
    if not bpy.app.background or scene.suffix.lower() != ".blend" or output.suffix.lower() != ".json":
        parser.error("Use background Blender, a .blend source and a separate .json report")
    package = Path(cftuv.__file__).resolve().parent
    manifest = package / "_build.json"
    commit = json.loads(manifest.read_bytes())["commit"] if manifest.exists() else None
    sha = hashlib.sha256(scene.read_bytes()).hexdigest()
    report = dict(blender=bpy.app.version_string, package=str(package), commit=commit, scene=str(scene),
                  sha256=sha, object=OBJECT, tolerance_mm=TOLERANCE_MM, modes=[])
    for straight in (False, True):
        row = dict(straighten_strips=straight, errors=[])
        report["modes"].append(row)
        try:
            _run(bpy, operator, scene, straight, row)
        except Exception as exc:
            row["errors"].append(repr(exc))
        if hashlib.sha256(scene.read_bytes()).hexdigest() != sha:
            row["errors"].append("scene_changed")
        print("SCAFFOLD_FACADE", row, flush=True)
    origins = report["module_origins"] = {}
    for name in ("cftuv.scaffold_uv_operator", "cftuv.scaffold_core.pipeline.relief_stations",
                 "cftuv.scaffold_core.layer_3_relations.relief", "cftuv.scaffold_core.layer_5_runtime.uv_transfer"):
        module = sys.modules.get(name)
        origins[name] = str(Path(module.__file__).resolve()) if module else None
    report["passed"] = (all(not row["errors"] for row in report["modes"])
                        and all(p and Path(p).is_relative_to(package) for p in origins.values()))
    output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    if not report["passed"]:
        raise RuntimeError(f"Scaffold facade regression, see {output}")


if __name__ == "__main__":
    main()
