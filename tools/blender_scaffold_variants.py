"""Layer: ARCH-68 facade field regression. Observe the installed operator, never save.

blender -b --python-exit-code 1 -P tools/blender_scaffold_variants.py -- scene.blend out.json --straighten 0
"""

import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
import hashlib
import json
from math import fsum, hypot, isfinite, radians
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np


OBJECT = "ext_decor_bottom_lod_00"
EQUIVALENT = ("base", "rotC1", "rotC2", "rotC3", "rotC4", "rotQ1",
              "permL1", "permL23", "permL37", "objrotz33")
# Baking rounds the positions to float32. Subdivision changes the corner set.
CASES = EQUIVALENT + ("rotz33", "subdiv")
DEFECTS = ("flipped", "collapsed", "within_patch", "between_patches")
# Facade regression limits, measured in mm after removing quilt translation.
# 6c22878c moved 9.293 mm on quad-only changes and 15.962 mm overall.
EXPECTED_QUILTS = 19
LIMITS_MM = dict(seam_level_and_spread=.2, quad_only=.03, equivalent=.2)


def regressions(tag, row):
    errors = [] if row.get("quilts") == EXPECTED_QUILTS else ["quilts"]
    limits = dict.fromkeys(("max_abs_seam_v_mm", "max_seam_spread_mm"), LIMITS_MM["seam_level_and_spread"])
    if tag in EQUIVALENT:
        limits["max_intra_island_mm"] = LIMITS_MM["quad_only" if tag == "rotQ1" else "equivalent"]
    for key, limit in limits.items():
        if not 0 <= row.get(key, -1) <= limit:
            errors.append(key)
    return errors


@dataclass
class Sample:
    uv: dict  # original (face, vertex) occurrence, including both sides of a cut
    islands: dict  # original face -> local island
    triangles: list
    scale: float


def seam_levels(faces, seams, patches, uv, scale):
    """On this facade each distinct patch pair shares one seam. Keep its signed V offset."""
    sides = defaultdict(list)
    for f, face in enumerate(faces):
        for i, v in enumerate(face):
            edge = tuple(sorted((face[i - 1], v)))
            if edge in seams:
                sides[edge].append(f)
    if sides.keys() != seams:
        raise ValueError("Missing seam edges")
    pairs = defaultdict(list)
    for edge, banks in sides.items():
        if len(banks) == 1:
            continue
        f, g = sorted(banks, key=patches.__getitem__)
        if patches[f] != patches[g]:
            pairs[patches[f], patches[g]].extend((uv[f, v][1] - uv[g, v][1]) * 1000 / scale for v in edge)
    return dict(paired_seams=len(pairs), paired_edges=sum(map(len, pairs.values())) // 2,
                max_abs_seam_v_mm=max(max(map(abs, d)) for d in pairs.values()),
                max_seam_spread_mm=max(max(d) - min(d) for d in pairs.values()))


def _triangulation(faces, triangles):
    if Counter(f for f, _ in triangles) != {f: len(face) - 2 for f, face in enumerate(faces)}:
        raise ValueError("Incomplete loop triangulation")
    if any(len(t) != 3 or len(set(t)) != 3 for _, t in triangles):
        raise ValueError("Invalid triangle vertices")
    # Each oriented edge occurs once. Interior diagonals cancel in pairs,
    # leaving exactly the original boundary in the face's winding.
    boundary = {(f, face[i - 1], v) for f, face in enumerate(faces) for i, v in enumerate(face)}
    edges = {(f, t[i - 1], v) for f, t in triangles for i, v in enumerate(t)}
    interior = edges - boundary
    if (len(edges) != 3 * len(triangles) or not boundary <= edges
            or interior != {(f, b, a) for f, a, b in interior}):
        raise ValueError("Invalid oriented loop triangulation")


def sample(xyz, faces, triangles, uv, islands, face_ids, vertex_ids, scale):
    """Rekey both loop UV and Blender's actual triangle windings before comparisons."""
    keys = [(face_ids[f], vertex_ids[v]) for f, face in enumerate(faces) for v in face]
    if (not keys or len(set(keys)) != len(keys) or not np.isfinite(uv).all()
            or not isfinite(scale) or scale <= 0 or len(set(face_ids)) != len(faces)
            or len(set(vertex_ids)) != len(xyz)):
        raise ValueError("Invalid corner coverage or scale")
    points = dict(zip(keys, uv, strict=True))
    owners = dict(zip(face_ids, islands, strict=True))
    _triangulation(faces, triangles)
    corners = [tuple((face_ids[f], vertex_ids[v]) for v in tri) for f, tri in triangles]
    if {k for tri in corners for k in tri} != points.keys():
        raise ValueError("Triangle corner coverage differs from UV")
    # Use the same relative source-area test as the operator. Degenerate source
    # triangles are counted separately and have no winding to verify.
    p = np.asarray(xyz, dtype=float)[[tri for _, tri in triangles]]
    edges = np.roll(p, -1, axis=1) - p
    area = np.linalg.norm(np.cross(edges[:, 0], -edges[:, 2]), axis=1)
    span2 = (edges * edges).sum(axis=2).max(axis=1)
    valid = [t for t, keep in zip(corners, area > 1e-12 * span2) if keep]
    return Sample(points, owners, valid, scale)


def winding(uv, triangles):
    flipped = collapsed = 0
    for i, j, k in triangles:
        a, b, c = uv[i], uv[j], uv[k]
        x, y = b[0] - a[0], b[1] - a[1]
        u, v = c[0] - a[0], c[1] - a[1]
        signed = x * v - y * u
        if abs(signed) <= 1e-12 * max(hypot(x, y), hypot(u, v), hypot(x - u, y - v)) ** 2:
            collapsed += 1
        elif signed < 0:
            flipped += 1
    return flipped, collapsed


def delta(base, other):
    if base.uv.keys() != other.uv.keys() or base.scale != other.scale:
        raise ValueError("Different corner coverage or scale")
    pairs = {(q, other.islands[f]) for f, q in base.islands.items()}
    if not len(set(base.islands.values())) == len(pairs) == len(set(other.islands.values())):
        raise ValueError("Changed island partition")
    groups = defaultdict(list)
    for f, v in sorted(base.uv):
        a, b = base.uv[f, v], other.uv[f, v]
        groups[base.islands[f]].append((v, b[0] - a[0], b[1] - a[1]))
    raw = centered = 0.
    for rows in groups.values():
        # Each source vertex votes once for translation. Check every occurrence.
        votes = {}
        for v, x, y in rows:
            votes.setdefault(v, (x, y))
        dx, dy = (fsum(axis) / len(votes) for axis in zip(*votes.values()))
        raw = max(raw, max(hypot(x, y) for _, x, y in rows))
        centered = max(centered, max(hypot(x - dx, y - dy) for _, x, y in rows))
    return dict(max_raw_mm=raw * 1000 / base.scale, max_intra_island_mm=centered * 1000 / base.scale)


def _preflight(mesh):
    from cftuv.bevel_faces import FACE_STRENGTH_ATTRIBUTE
    from cftuv.bevel_native import ROLE_ATTRIBUTE

    if any(p.hide for p in mesh.polygons):
        raise ValueError("Variant rebuild would lose hidden faces")
    for name in (FACE_STRENGTH_ATTRIBUTE, ROLE_ATTRIBUTE):
        if name in mesh.attributes:
            raise ValueError(f"Variant rebuild would lose {name}")


def _variant(bpy, obj, tag):
    import bmesh
    from mathutils import Matrix

    mesh = obj.data
    if tag == "objrotz33":
        obj.matrix_world = Matrix.Rotation(radians(33), 4, "Z") @ obj.matrix_world
    if tag == "subdiv":
        bm = bmesh.new()
        try:
            bm.from_mesh(mesh)
            bmesh.ops.subdivide_edges(bm, edges=bm.edges[:], cuts=1, use_grid_fill=True)
            bm.to_mesh(mesh)
            mesh.update()
        finally:
            bm.free()
    if tag in ("base", "objrotz33", "subdiv"):
        return range(len(mesh.polygons)), range(len(mesh.vertices))

    xyz = np.array([tuple(v.co) for v in mesh.vertices])
    edges = [tuple(e.vertices) for e in mesh.edges]
    faces = [list(f.vertices) for f in mesh.polygons]
    world = obj.matrix_world.copy()
    pv, order = list(range(len(xyz))), list(range(len(faces)))
    if tag == "rotz33":
        m = np.array(world)
        xyz = (xyz @ m[:3, :3].T + m[:3, 3]) @ np.array(Matrix.Rotation(radians(33), 3, "Z")).T
        world = Matrix.Identity(4)
    else:
        # Consume the same permutation and edge draws for every cyclic control.
        reindex = tag.startswith("permL")
        rng = np.random.default_rng(int(tag[5:] if reindex else tag[4:]))
        vertices, eo, fo = [rng.permutation(n).tolist() for n in (len(xyz), len(edges), len(faces))]
        if reindex:
            pv, order = vertices, fo
            xyz[pv] = xyz.copy()
            edges = [edges[i] for i in eo]
        edges = [(pv[b], pv[a]) if rng.random() < .5 else (pv[a], pv[b]) for a, b in edges]
        moved = []
        for i in order:
            face = [pv[v] for v in faces[i]]
            k = int(rng.integers(len(face)))
            moved.append(face if tag == "rotQ1" and len(face) != 4 else face[k:] + face[:k])
        faces = moved
    seams = {tuple(sorted(pv[v] for v in e.vertices)) for e in mesh.edges if e.use_seam}
    new = bpy.data.meshes.new("Scaffold probe")
    new.from_pydata(xyz.tolist(), edges, faces)
    new.update()
    for edge in new.edges:
        edge.use_seam = tuple(sorted(edge.vertices)) in seams
    if sum(e.use_seam for e in new.edges) != len(seams) or [list(f.vertices) for f in new.polygons] != faces:
        raise ValueError("Variant changed seams or winding")
    obj.data, obj.matrix_world = new, world
    return order, np.argsort(pv).tolist()


def _source(ctx, obj, original_maps):
    """Compare the prepared variant immediately before and after the operator."""
    mesh = obj.data

    def flags(name):
        # Reading layer.pin can create an attribute and invalidate the RNA handles.
        attr = mesh.attributes.get(name)
        return tuple(i for i, p in enumerate(attr.data) if p.value) if attr else ()

    active = ctx.view_layer.objects.active
    return dict(mesh=mesh.as_pointer(), world=tuple(map(tuple, obj.matrix_world)),
                mode=ctx.mode, active=active.as_pointer() if active else None,
                selected={o.as_pointer() for o in ctx.selected_objects},
                elements=tuple(bytes(e.select for e in items)
                               for items in (mesh.vertices, mesh.edges, mesh.polygons)),
                xyz=[tuple(v.co) for v in mesh.vertices], faces=[tuple(f.vertices) for f in mesh.polygons],
                edges=[(tuple(e.vertices), e.use_seam) for e in mesh.edges],
                maps={layer.name: (tuple(tuple(p.vector) for p in layer.uv), layer.active_render,
                                   *(flags(prefix + layer.name) for prefix in (".pn.", ".vs.", ".es.")))
                      for layer in mesh.uv_layers if layer.name in original_maps})


def _uv(mesh):
    return [tuple(p.vector) for p in mesh.uv_layers.active.uv]


def station_coverage(plan, result, local, scale):
    """Check each planned occurrence on the actual UV layer after all corrections."""
    pinned = {(p.patch_id, p.vertex_id) for p in result.vertices if p.pinned}
    widths, interior = [], 0
    for family in plan.station_plans:
        for level in family.levels:
            values, free = [], False
            for site in level.sites:
                key = site.patch, result.vertex_by_face_corner[site.face, site.vertex]
                free |= key not in pinned
                values.append(local[int(site.face[1:]), int(site.vertex[1:])][1])
            widths.append((max(values) - min(values)) * 1000 / scale)
            interior += free
    return dict(groups=len(widths), with_free_site=interior, exact=widths.count(0.),
                declined=sum(len(f.declined) for f in plan.station_plans),
                reasons=dict(Counter(k for f in plan.station_plans for k, _ in f.declined)),
                max_mm=max(widths, default=0.))


def relation_tables(plan, face_ids, vertex_ids, result):
    """Compare physical occurrences, including both banks of a slit, across renumbering."""
    c = plan.context
    t, g, r = c.topology_snapshot, c.geometry_facts, c.relation_snapshot
    face = lambda f: face_ids[int(f[1:])]
    vertex = lambda v: vertex_ids[int(v[1:])]
    signatures, spans, nodes, levels = {}, [], [], []
    for key, use in t.patch_chains.items():
        chain = g.chain_facts[use.chain_id]
        side = []
        for a, b, f in zip(chain.source_vertex_run[:-1], chain.source_vertex_run[1:],
                           g.patch_chain_facts[key].segment_side_face_ids, strict=True):
            if f is None:
                side.append((-1, *sorted((vertex(a), vertex(b)))))
                continue
            loop = c.source_snapshot.faces[f].vertex_ids
            if loop[(loop.index(a) + 1) % len(loop)] != b:
                a, b = b, a
            side.append((face(f), vertex(a), vertex(b)))
        signatures[key] = tuple(sorted(side))
        for span in r.patch_chain_spans.get(key, ()):
            spans.append((sorted(side[i] for i in span.segment_indices), span.kind.value))
    use_of = {run.id: run.patch_chain_id for run in r.patch_chain_directional_evidence}
    node_vertex = {j.id: [vertex(j.source_vertex_id)] for j in r.run_endpoint_junctions}
    for node, pairs in r.line_lattice.node_relations.items():
        for p in pairs:
            a, b = use_of[p.first_run_id], use_of[p.second_run_id]
            nodes.append(([] if a == b else node_vertex[node], sorted((signatures[a], signatures[b])), p.kind.value))
    patches = {k: min(map(face, p.source_face_ids)) for k, p in t.patches.items()}
    fans = defaultdict(list)
    for (f, v), occurrence in result.vertex_by_face_corner.items():
        fans[occurrence, v].append(face(f))

    def site(s):
        occurrence = result.vertex_by_face_corner[s.face, s.vertex]
        return patches[s.patch], vertex(s.vertex), sorted(fans[occurrence, s.vertex])

    for family in plan.station_plans:
        for level in family.levels:
            levels.append(sorted(map(site, level.sites)))
    cuts = [(sorted((signatures[d.first_patch_chain_id], signatures[d.second_patch_chain_id])), d.accepted)
            for d in plan.topology.assembly.decisions]
    def digest(items):
        return hashlib.sha256(json.dumps(sorted(items), separators=(",", ":")).encode()).hexdigest()
    return dict(uses=digest(signatures.values()), spans=digest(spans), nodes=digest(nodes),
                kinds=dict(Counter(p.kind.value for p in pairs)), cuts=digest(cuts), levels=digest(levels))


def _observe(unwrap, operator, mesh, straight, row, ids=None):
    maps = set(mesh.uv_layers.keys())
    working = operator._working(mesh)  # the press writes into it, else into a new map
    verify, captures = operator._verify, []

    def observe(api, target, plan, result, info, *args, **kwargs):
        try:
            return verify(api, target, plan, result, info, *args, **kwargs)
        finally:
            # On rejection the operator removes the map immediately after verification.
            tris = [(t.polygon_index, tuple(t.vertices)) for t in target.loop_triangles]
            captured = _uv(target)
            captures.append((result, info, captured, tris))
            if plan is not None and "layout" in info:
                corners = ((p.index, v) for p in target.polygons for v in p.vertices)
                levels = station_coverage(plan, result, dict(zip(corners, captured, strict=True)), info["layout"]["scale"])
                row["levels"] = levels
                if ids is not None:
                    row["relations"] = relation_tables(plan, *ids, result)
                if not levels["with_free_site"] or not 0 <= levels["max_mm"] <= .1:
                    row["errors"].append("level_coverage")

    try:
        with patch.object(operator, "_verify", observe):
            row["outcome"] = sorted(unwrap(straighten_strips=straight))
    except RuntimeError as exc:
        row["errors"].append(str(exc))
    capture, = captures
    if row.get("outcome") != ["FINISHED"]:
        row["errors"].append("rejected")
    elif (not mesh.uv_layers.active or set(mesh.uv_layers.keys()) != maps | {mesh.uv_layers.active.name}
          or (mesh.uv_layers.active.name != working if working else mesh.uv_layers.active.name in maps)
          or (_uv(mesh) != capture[2] and not working)):
        row["errors"].append("final_map")
    return capture


def _triangle_counts_match(records, owners, tris):
    return Counter(owners[f] for f, _ in tris) == {k: q["triangles"] for k, q in records.items()}


def _run(bpy, operator, scene, straight, tag, row):
    bpy.ops.wm.open_mainfile(filepath=str(scene), load_ui=False, use_scripts=False)
    ctx = bpy.context
    if ctx.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")
    for other in list(ctx.selected_objects):
        other.select_set(False)
    obj = bpy.data.objects[OBJECT]
    obj.hide_viewport = False
    obj.hide_set(False)
    obj.select_set(True)
    ctx.view_layer.objects.active = obj
    ctx.view_layer.update()
    _preflight(obj.data)
    ids = _variant(bpy, obj, tag)
    ctx.view_layer.update()
    mesh = obj.data
    names = set(mesh.uv_layers.keys())
    names -= {operator._working(mesh)}  # the working map is the one the press rewrites; every other map stays
    original = _source(ctx, obj, names)
    try:
        result, info, uv, tris = _observe(bpy.ops.hotspotuv.unwrap_scaffold, operator, mesh, straight, row, ids)
    finally:
        row["source_unchanged"] = _source(ctx, obj, names) == original
        if not row["source_unchanged"]:
            row["errors"].append("source_changed")
    records = info["quality"]
    status = Counter(q["verdict"] for q in records.values())
    area = fsum(q["source_area"] for q in records.values())
    peak = max(records.values(), key=lambda q: q["stretch_max"])
    row["stretch"] = dict(
        area_pct_over_1_3=100 * fsum(q["stretch_area_over_1_3"] for q in records.values()) / area,
        area_pct_over_2=100 * fsum(q["stretch_area_over_2"] for q in records.values()) / area,
        maximum=peak["stretch_max"], face=peak["worst_face"], sliver=peak["worst_source_sliver"],
        peak_source_area=peak["worst_source_area"])
    row["refinement"] = dict(Counter(q["refinement"] for q in records.values() if q.get("refinement")))
    row.update(quilts=len(records), status=dict(status), loops=len(uv), triangles=len(tris),
               **{k: sum(q[k] for q in records.values()) for k in (*DEFECTS, "source_degenerate")})
    row["errors"].extend(k for k in DEFECTS if row[k])
    if status.keys() - {"ACCEPTED", "WARNING"}:
        row["errors"].append("quilt_verdict")
    if records.keys() != {q.id for q in result.assembly.islands}:
        row["errors"].append("quilt_coverage")
    xyz, faces, edges = original["xyz"], original["faces"], original["edges"]
    patches = [result.patch_by_source_face[f"f{i}"] for i in range(len(faces))]
    owners = [result.assembly.island_by_patch_id[p] for p in patches]
    scale = row["scale"] = info["layout"]["scale"]
    data = sample(xyz, faces, tris, uv, owners, *ids, scale)
    if not _triangle_counts_match(records, owners, tris) or len(tris) - len(data.triangles) != row["source_degenerate"]:
        row["errors"].append("triangle_coverage")
    local = dict(zip(((f, v) for f, face in enumerate(faces) for v in face), uv, strict=True))
    seams = {tuple(sorted(edge)) for edge, marked in edges if marked}
    row.update(seam_levels(faces, seams, patches, local, scale))
    if (row["paired_seams"], row["paired_edges"]) != (20, 1734 if tag == "subdiv" else 867):
        row["errors"].append("seam_coverage")
    return data


def compare(rows, samples):
    flips, collapses = {}, {}
    for tag, data in samples.items():
        row = rows[tag]
        try:
            if tag in EQUIVALENT:
                row.update(delta(samples["base"], data))
                for key, value in rows["base"].get("relations", {}).items():
                    if row.get("relations", {}).get(key) != value:
                        row["errors"].append(f"relations:{key}")
                targets = EQUIVALENT
            else:
                targets = (tag,)
            row["errors"].extend(regressions(tag, row))
            flips[tag], collapses[tag] = {}, {}
            for name in targets:
                if name not in samples:
                    row["errors"].append(f"missing:{name}")
                    continue
                f, c = winding(data.uv, samples[name].triangles)
                flips[tag][name], collapses[tag][name] = f, c
                if f or c:
                    row["errors"].append(f"winding:{name}")
        except (KeyError, ValueError) as exc:
            row["errors"].append(repr(exc))
    return dict(flips_by_UV_then_triangulation=flips, collapses_by_UV_then_triangulation=collapses)


def main():
    import bpy
    import cftuv
    from cftuv import scaffold_uv_operator as operator

    parser = argparse.ArgumentParser()
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--straighten", type=int, choices=(0, 1), required=True)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    scene, output = args.scene.resolve(), args.output.resolve()
    if not bpy.app.background or scene.suffix.lower() != ".blend" or output.suffix.lower() != ".json":
        parser.error("Use background Blender, a .blend source and a separate .json report")
    package = Path(cftuv.__file__).resolve().parent
    manifest = package / "_build.json"
    commit = json.loads(manifest.read_bytes())["commit"] if manifest.exists() else None
    sha = hashlib.sha256(scene.read_bytes()).hexdigest()
    rows, samples = {}, {}
    for tag in CASES:
        row = rows[tag] = dict(errors=[])
        try:
            samples[tag] = _run(bpy, operator, scene, bool(args.straighten), tag, row)
        except Exception as exc:
            row["errors"].append(repr(exc))
        print("SCAFFOLD_VARIANT", tag, row, flush=True)
    report = dict(blender=bpy.app.version_string, package=str(package), commit=commit, scene=str(scene),
                  sha256=sha, object=OBJECT, straighten_strips=bool(args.straighten), variants=rows,
                  limits_mm=LIMITS_MM, expected_quilts=EXPECTED_QUILTS,
                  scene_unchanged=hashlib.sha256(scene.read_bytes()).hexdigest() == sha, **compare(rows, samples))
    report["passed"] = (report["scene_unchanged"] and len(samples) == len(CASES)
                        and all(not row["errors"] for row in rows.values()))
    output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    if not report["passed"]:
        raise RuntimeError(f"Scaffold variant regression, see {output}")


if __name__ == "__main__":
    main()
