"""Blender field experiment on rounded_wall_noise_top. No changes to the product mesh or the input file.

Build the cftuv-tick example rim_wedges. Run Blender in background on building-domain-test.blend
with --python-exit-code 1 --python tools/blender_rim_wedges.py -- EXAMPLE NATIVE_PATH NEW_OUTPUT_DIR.
"""
import json
import math
import subprocess
import sys
from collections import Counter, defaultdict
from itertools import combinations
from pathlib import Path
from struct import pack, unpack

import bpy

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import blender_tree_ab as host


def edges(ring):
    return zip(ring, ring[1:] + ring[:1])


def undirected(a, b):
    return min(a, b), max(a, b)


def triangle_key(tri):
    a, b, c = tri
    return min((a, b, c), (b, c, a), (c, a, b))


def triangles(mesh):
    mesh.calc_loop_triangles()
    result = defaultdict(list)
    for tri in mesh.loop_triangles:
        result[tri.polygon_index].append(triangle_key(tuple(tri.vertices)))
    return result


def topology(mesh):
    """Count triangle multiplicity with winding, actual loop UVs, material and ownership."""
    values = mesh.uv_layers.active.data
    mesh.calc_loop_triangles()
    seen = Counter()
    for tri in mesh.loop_triangles:
        row = tuple((i, tuple(values[j].uv)) for i, j in zip(tri.vertices, tri.loops))
        labels = tuple(mesh.attributes[name].data[tri.polygon_index].value for name in ('cftuv_domain', 'cftuv_owner'))
        seen[triangle_key(row), labels, tri.material_index] += 1
    return seen


def read_groups(mesh, proposals):
    by_patch = defaultdict(list)
    for i, domain in enumerate(mesh.attributes['cftuv_domain'].data):
        by_patch[domain.value].append(i)
    groups = defaultdict(list)
    seams = {e.key for e in mesh.edges if e.use_seam}
    for entry in proposals:
        rows = by_patch[entry['domain']]
        t, q = rows[entry['triangle']], rows[entry['quad']]
        for j, expected in ((t, 'ring_uv'), (q, 'quad_uv')):
            assert mesh.attributes['cftuv_owner'].data[j].value == entry['owner']
            uv = [tuple(mesh.uv_layers.active.data[k].uv) for k in mesh.polygons[j].loop_indices]
            assert uv == [unpack('ff', pack('ff', *v)) for v in entry[expected]]
        a, b, c = (mesh.polygons[t].vertices[entry[k]] for k in ('tip', 'node', 'clip'))
        assert set(mesh.polygons[t].vertices) & set(mesh.polygons[q].vertices) == {a, b}
        assert undirected(a, b) not in seams
        assert mesh.polygons[t].material_index == mesh.polygons[q].material_index
        groups[q].append((t, a, b, c))
    return groups


def variants(mesh, q, group):
    # A quad can have a wedge on either end. Test both together before trying one.
    # Among equivalent single removals, try the narrower wedge first.
    def width(entry):
        _, _, b, c = entry
        return (mesh.vertices[b].co - mesh.vertices[c].co).length_squared

    group = sorted(group, key=width)
    for size in range(len(group), 0, -1):
        for subset in combinations(group, size):
            ring = list(mesh.polygons[q].vertices)
            for _, a, b, c in subset:
                i = next(i for i, e in enumerate(edges(ring)) if set(e) == {a, b})
                ring.insert(i + 1, c)
            if len(set(ring)) == len(ring):
                for shift in range(len(ring)):
                    yield subset, ring[shift:] + ring[:shift]


def choose(mesh, groups):
    original = triangles(mesh)
    tests = [(q, subset, ring) for q, g in groups.items() for subset, ring in variants(mesh, q, g)]
    probe = bpy.data.meshes.new("Rim tessellation probe")
    try:
        probe.from_pydata([v.co[:] for v in mesh.vertices], [], [r for _, _, r in tests])
        tess = triangles(probe)
    finally:
        bpy.data.meshes.remove(probe)
    chosen = {}
    for i, (q, subset, ring) in enumerate(tests):
        if q in chosen:
            continue
        ids = [q] + [t for t, *_ in subset]
        if sorted(tess[i]) == sorted(tri for j in ids for tri in original[j]):
            chosen[q] = (subset, ring)
    return chosen


def candidate(mesh, chosen):
    """Write only to a disposable mesh and test Blender's actual evaluated triangles."""
    removed = {t for subset, _ in chosen.values() for t, *_ in subset}
    keep = [p.index for p in mesh.polygons if p.index not in removed]
    rings = [chosen[i][1] if i in chosen else list(mesh.polygons[i].vertices) for i in keep]
    copy = bpy.data.meshes.new("Rim trial")
    copy.from_pydata([v.co[:] for v in mesh.vertices], [], rings)
    for material in mesh.materials:
        copy.materials.append(material)
    for name in ('cftuv_domain', 'cftuv_owner'):
        target = copy.attributes.new(name, 'INT', 'FACE')
        target.data.foreach_set('value', [mesh.attributes[name].data[i].value for i in keep])
    uv = copy.uv_layers.new(name=mesh.uv_layers.active.name)
    for face, i in zip(copy.polygons, keep):
        face.material_index = mesh.polygons[i].material_index
        corners = {}
        for j in [i] + [t for t, *_ in chosen.get(i, ((), None))[0]]:
            poly = mesh.polygons[j]
            for k, l in zip(poly.vertices, poly.loop_indices):
                value = mesh.uv_layers.active.data[l].uv[:]
                assert corners.setdefault(k, value) == value
        for k, l in zip(face.vertices, face.loop_indices):
            uv.data[l].uv = corners[k]
    seam = {e.key for e in mesh.edges if e.use_seam}
    for edge in copy.edges:
        edge.use_seam = edge.key in seam
    copy.update()
    if copy.validate():
        raise ValueError('Blender repaired the trial mesh')
    assert [v.co[:] for v in copy.vertices] == [v.co[:] for v in mesh.vertices]
    assert seam == {e.key for e in copy.edges if e.use_seam}
    assert {e.key for e in copy.edges} == {e.key for e in mesh.edges} - {
        undirected(a, b) for subset, _ in chosen.values() for _, a, b, _ in subset}
    assert topology(copy) == topology(mesh)
    return copy


def differences(mesh, trial, chosen):
    removed = [t for subset, _ in chosen.values() for t, *_ in subset]
    keep = [i for i in range(len(mesh.polygons)) if i not in removed]
    angles = []
    for poly, index in zip(trial.polygons, keep):
        for old in [index] + [t for t, *_ in chosen.get(index, ((), None))[0]]:
            angles.append(math.degrees(poly.normal.angle(mesh.polygons[old].normal)))
    return dict(removed=sorted(removed), before=len(mesh.polygons), after=len(trial.polygons),
                triangles=len(trial.loop_triangles), vertices=len(trial.vertices), max_flat_normal_change_deg=max(angles))


def run():
    exe, native, out = map(Path, sys.argv[sys.argv.index('--') + 1:])
    assert bpy.app.background and exe.is_file()
    out.mkdir(parents=True)
    host.load_tree(ROOT, str(native))
    from cftuv.envelope_production_mesh import find_decal_object, mesh_content_digest
    obj = bpy.data.objects['rounded_wall_noise_top']
    obj.hide_set(False)
    obj.hide_viewport = False
    selected = host.select_edges(obj, 'seam')
    src = obj.data
    packet = dict(name=obj.name, v=[v.co[:] for v in src.vertices], e=[e.vertices[:] for e in src.edges],
                  f=[p.vertices[:] for p in src.polygons], seam=selected)
    source = out / 'source.json'
    source.write_text(json.dumps(packet), encoding='utf-8')
    settings = bpy.context.scene.hotspotuv_settings
    mesh_settings = bpy.context.scene.hotspotuv_decal_mesh
    mesh_settings.kernel_backend = 'NATIVE'
    mesh_settings.offset = .005
    settings.envelope_debug_max_stretch = 42
    settings.envelope_debug_dissolve_uv_tolerance = .390625
    report = []
    cases = [(.25, d) for d in range(5)] + [(w, 1) for w in (.05, .1, .125, .15, .175, .2, .2239, .3, .35, .4)]
    for width, density in cases:
        host.select_edges(obj, 'seam')
        settings.envelope_debug_alpha = width
        settings.envelope_debug_fan_density = str(density)
        if bpy.ops.hotspotuv.build_envelope_decal_mesh() != {'FINISHED'}:
            raise RuntimeError('Build Decal Mesh failed')
        mesh = find_decal_object(obj).data
        digest = mesh_content_digest(mesh)
        path = out / f'{width}-{density}.json'
        subprocess.run([str(exe), str(source), str(settings.envelope_debug_alpha), str(density), str(path)], check=True)
        proposals = json.loads(path.read_text(encoding='utf-8'))
        groups = read_groups(mesh, proposals)
        chosen = choose(mesh, groups)
        trial = candidate(mesh, chosen)
        result = differences(mesh, trial, chosen)
        result.update(width=width, density=density, source_digest=digest, groups=len(groups), eligible=len(proposals),
                      original_edges=len(mesh.edges), trial_edges=len(trial.edges), seams=sum(e.use_seam for e in mesh.edges))
        report.append(result)
        print('RIM_CHECK', result, flush=True)
        bpy.data.meshes.remove(trial)
        assert mesh_content_digest(mesh) == digest
    assert len({r['source_digest'] for r in report[:5]}) == 1
    assert all(r['before'] == 368 and r['eligible'] == 23 and r['triangles'] == 609 for r in report[:5])
    assert all(r['removed'] == report[1]['removed'] for r in report[:5])
    assert len(report[1]['removed']) >= 18 and 307 not in report[1]['removed']
    (out / 'checks.json').write_text(json.dumps(report, indent=2), encoding='utf-8')


if __name__ == '__main__':
    run()
