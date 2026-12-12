"""Background field check for a bounded rim collapse on rounded_wall_noise_top.

Run building-domain-test.blend with --python-exit-code 1 --python tools/blender_rim_wedges.py
-- RIM_WEDGES_EXE NATIVE_PATH NEW_OUTPUT_DIR [MAX_RIM_FRACTION MAX_UV_FRACTION].
The limits apply to this experiment only. The original scene and installed add-on are untouched.
"""
import json
import os
import subprocess
import sys
from collections import Counter, defaultdict
from pathlib import Path

import bpy
import numpy as np

os.environ["CFTUV_SNAPSHOT_BYTE_CHECK"] = "all"
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import blender_tree_ab as host


def packet(mesh, width):
    mesh.calc_loop_triangles()
    return dict(w=width, loop_triangles=[[t.polygon_index, t.vertices[:]] for t in mesh.loop_triangles], v=[v.co[:] for v in mesh.vertices], e=[e.vertices[:] for e in mesh.edges],
                f=[p.vertices[:] for p in mesh.polygons], seam=[e.index for e in mesh.edges if e.use_seam],
                uv=[[mesh.uv_layers.active.data[k].uv[:] for k in p.loop_indices] for p in mesh.polygons],
                attrs={name: [x.value for x in mesh.attributes[name].data] for name in ('cftuv_domain', 'cftuv_owner')})


def edge(a, b):
    return min(a, b), max(a, b)


def incidence(rings):
    return Counter(edge(i, j) for ring in rings for i, j in zip(ring, ring[1:] + ring[:1]))


def remap_mesh(mesh, src, accepted):
    """Apply the native proposal on scratch data only. Keep the fold corner and its exact loop UV."""
    drop = {r['global_triangle'] for r in accepted}
    replace = {r['global_node']: r['global_clip'] for r in accepted}
    assert len(drop) == len(replace) == len(accepted) and not replace.keys() & set(replace.values())
    verts = [k for k in range(len(src['v'])) if k not in replace]
    ids = {k: j for j, k in enumerate(verts)}
    keep = [i for i in range(len(src['f'])) if i not in drop]
    extra = defaultdict(dict)
    for r in accepted:
        t, q, a, b, c = [r['global_' + k] for k in ('triangle', 'quad', 'tip', 'node', 'clip')]
        assert set(src['f'][t]) == {a, b, c} and len(src['f'][q]) == 4
        assert all(col[t] == col[q] for col in src['attrs'].values())
        assert mesh.polygons[t].material_index == mesh.polygons[q].material_index
        extra[q][c] = src['uv'][t][src['f'][t].index(c)]
    rings = [[ids[replace.get(k, k)] for k in src['f'][j]] for j in keep]
    trial = bpy.data.meshes.new("RimCollapse")
    trial.from_pydata([src['v'][k] for k in verts], [], rings)
    for mat in mesh.materials:
        trial.materials.append(mat)
    for name, values in src['attrs'].items():
        col = trial.attributes.new(name, 'INT', 'FACE')
        col.data.foreach_set('value', [values[j] for j in keep])
    layer = trial.uv_layers.new(name=mesh.uv_layers.active.name)
    for poly, j in zip(trial.polygons, keep):
        poly.material_index = mesh.polygons[j].material_index
        poly.use_smooth = mesh.polygons[j].use_smooth
        uv = dict(zip(src['f'][j], src['uv'][j]))
        uv.update(extra.get(j, {}))
        for k, l in zip(poly.vertices, poly.loop_indices):
            layer.data[l].uv = uv[verts[k]]
    seams = {edge(*src['e'][i]) for i in src['seam']}
    for e in trial.edges:
        e.use_seam = edge(*(verts[k] for k in e.vertices)) in seams
    trial.update()
    if trial.validate():
        raise ValueError("Blender repaired a trial mesh")
    assert [v.co[:] for v in trial.vertices] == [src['v'][k] for k in verts]
    assert {edge(*(verts[k] for k in e.vertices)) for e in trial.edges if e.use_seam} == seams
    old = incidence(src['f'])
    new = incidence([[verts[k] for k in p.vertices] for p in trial.polygons])
    assert len(mesh.vertices) - len(trial.vertices) == len(drop)
    assert len(mesh.edges) - len(trial.edges) == len(old) - len(new) == 2 * len(drop)
    assert len(mesh.polygons) - len(trial.polygons) == len(drop)
    assert all(uses == new[e] for e, uses in old.items() if replace.keys().isdisjoint(e))
    assert all(n == 1 for e, n in new.items() if e not in old)
    assert all(new[edge(r['global_tip'], r['global_clip'])] == 2 for r in accepted)
    trial.calc_loop_triangles()
    assert len(mesh.loop_triangles) - len(trial.loop_triangles) == len(drop)
    return trial, keep, verts


def trim_check(original, trial, keep, verts, accepted):
    """Exercise the add-on's actual trim writer in all four directions, including both long edges."""
    from cftuv.hotspot_blender import map_mesh_uvs
    from cftuv.hotspot_mapping import HotspotMappingV1, MESH_PROPERTY, mapping_to_json
    from cftuv.hotspot_markup import HotspotMarkV1, UP_VECTORS

    changed = {r['global_quad'] for r in accepted}
    for up in UP_VECTORS:
        rect = (0, 192, 1024, 128) if up.endswith('y') else (192, 0, 128, 1024)
        mark = HotspotMarkV1(0, 'strip', 'trim', *rect, up, 0)
        mapping = HotspotMappingV1('Probe', mark, 1024, 1024)
        left = np.array(mapping.left_end(-64))
        copies = [original.copy(), trial.copy()]
        try:
            for m in copies:
                m[MESH_PROPERTY] = mapping_to_json(mapping)
                mapped = map_mesh_uvs(m)
                assert mapped['HOTSPOT_LOOPS_MAPPED'] == len(m.loops)
            def corner(mesh, j):
                p = mesh.polygons[j]
                return {k: mesh.uv_layers.active.data[l].uv[:] for k, l in zip(p.vertices, p.loop_indices)}
            inherited = defaultdict(dict)
            for r in accepted:
                t, q, c = (r['global_' + s] for s in ('triangle', 'quad', 'clip'))
                inherited[q][c] = corner(copies[0], t)[c]
            for i, j in enumerate(keep):
                target = corner(copies[0], j)
                target.update(inherited.get(j, {}))
                actual = corner(copies[1], i)
                assert all(uv == target[verts[k]] for k, uv in actual.items())
                if j in changed:
                    v = (np.array(list(actual.values())) * 1024 - left) @ mapping.up
                    assert sorted(v) == [0, 0, 128, 128]
        finally:
            for m in copies:
                bpy.data.meshes.remove(m)


def triangles(mesh):
    mesh.calc_loop_triangles()
    faces = defaultdict(list)
    for t in mesh.loop_triangles:
        uv = np.array([mesh.uv_layers.active.data[k].uv[:] for k in t.loops])
        xyz = np.array([mesh.vertices[k].co[:] for k in t.vertices])
        faces[t.polygon_index].append((uv, xyz))
    return faces


def measure(original, trial, keep, accepted):
    from rim_strip_check import compare
    old, new = triangles(original), triangles(trial)
    groups = defaultdict(list)
    for row in accepted:
        groups[row['global_quad']].append(row['global_triangle'])
    measurements = {}
    for i, j in enumerate(keep):
        if j in groups:
            assert len(trial.polygons[i].vertices) == 4
            data = [tri for k in [j, *groups[j]] for tri in old[k]]
            measurements[j] = compare(data, new[i])
        else:
            assert len(old[j]) == len(new[i])
            for before, after in zip(old[j], new[i]):
                assert all(np.array_equal(a, b) for a, b in zip(before, after))
    return measurements


def run():
    args = sys.argv[sys.argv.index('--') + 1:]
    exe, native, out = map(Path, args[:3])
    rim, uv = map(float, args[3:] or (0.02, 0.01))
    if not __debug__ or not bpy.app.background or not exe.is_file():
        raise RuntimeError("Use background Blender with assertions enabled and a built rim_wedges executable")
    out.mkdir(parents=True)
    host.load_tree(ROOT, str(native))
    from cftuv.envelope_production_mesh import find_decal_object, mesh_content_digest
    obj = bpy.data.objects['rounded_wall_noise_top']
    obj.hide_set(False)
    obj.hide_viewport = False
    selected = host.select_edges(obj, 'seam')
    src = obj.data
    source = out / 'source.json'
    source.write_text(json.dumps(dict(name=obj.name, v=[v.co[:] for v in src.vertices],
                                      e=[e.vertices[:] for e in src.edges], f=[p.vertices[:] for p in src.polygons],
                                      seam=selected)), encoding='utf-8')
    settings = bpy.context.scene.hotspotuv_settings
    mesh_settings = bpy.context.scene.hotspotuv_decal_mesh
    mesh_settings.kernel_backend = 'NATIVE'
    mesh_settings.offset = .005
    settings.envelope_debug_max_stretch = 42
    settings.envelope_debug_dissolve_uv_tolerance = .390625
    mode = {(.005, .00390625): 'STRICT', (.02, .01): 'MODERATE',
            (.05, .01): 'STRONG', (.2, .1): 'LIMIT'}.get((rim, uv))
    report = []
    cases = [(.25, d) for d in range(5)] + [(w, 1) for w in (.05, .1, .125, .15, .175, .2, .2239, .3, .35, .4)]
    for width, density in cases:
        mesh_settings.rim_cleanup = 'OFF'
        host.select_edges(obj, 'seam')
        settings.envelope_debug_alpha = width
        settings.envelope_debug_fan_density = str(density)
        if bpy.ops.hotspotuv.build_envelope_decal_mesh() != {'FINISHED'}:
            raise RuntimeError('Build Decal Mesh failed')
        mesh = find_decal_object(obj).data
        digest = mesh_content_digest(mesh)
        row = packet(mesh, settings.envelope_debug_alpha)
        path = out / f'{width}-{density}.json'
        export = path.with_suffix('.mesh.json')
        export.write_text(json.dumps(row), encoding='utf-8')
        subprocess.run([str(exe), str(source), str(row['w']), str(density), str(path), str(export), str(rim), str(uv)], check=True)
        proposal = json.loads(path.read_text(encoding='utf-8'))
        accepted = proposal['accepted']
        trial, keep, verts = remap_mesh(mesh, row, accepted)
        if width == .25 and density == 1:
            (out / 'trial.json').write_text(json.dumps(packet(trial, width)), encoding='utf-8')
        measurements = measure(mesh, trial, keep, accepted)
        trim_check(mesh, trial, keep, verts, accepted)
        assert all(r['reason'] == 'RIM_NODE_REMOVED' for r in accepted)
        assert all(r['reason'] and r['reason'] != 'RIM_NODE_REMOVED' for r in proposal['kept'])
        assert all(r['rim_fraction'] <= rim and r['uv_fraction'] <= uv for r in accepted)
        result = dict(width=width, density=density, source_digest=digest, rim_limit=rim, uv_limit=uv,
                      removed_vertices=sorted(v['global_node'] for v in accepted),
                      kept_reasons=Counter(v['reason'] for v in proposal['kept']),
                      removed=sorted(v['global_triangle'] for v in accepted), kept=len(proposal['kept']),
                      vertices=len(trial.vertices), edges=len(trial.edges), faces=len(trial.polygons),
                      triangles=len(trial.loop_triangles), trims=4, quads=measurements)
        report.append(result)
        print('RIM_CHECK', width, density, len(accepted), result['kept'], flush=True)
        assert mesh_content_digest(mesh) == digest
        if mode:
            mesh_settings.rim_cleanup = mode
            host.select_edges(obj, 'seam')
            if bpy.ops.hotspotuv.build_envelope_decal_mesh() != {'FINISHED'}:
                raise RuntimeError(f'{mode} build failed')
            actual = find_decal_object(obj).data
            result['mode'] = mode
            result['final_digest'] = mesh_content_digest(actual)
            assert result['final_digest'] == mesh_content_digest(trial)
            actual.calc_loop_triangles()
            assert [t.vertices[:] for t in actual.loop_triangles] == [t.vertices[:] for t in trial.loop_triangles]
            sample = bpy.context.window_manager._cftuv_envelope_debug_session.width_displayed
            assert sample.info['rim_removed'] == len(accepted)
            handle = sample.seed.native
            (xyz, tex, _, _), job = handle.advance_v1(sample.alpha, True, (1, False, 0, True))
            assert len(xyz) == 12 * len(actual.vertices) and len(tex) == 8 * len(actual.loops)
            lean = job.poll_v1(True)
            assert 'rim_removed' not in lean[1]
            if accepted:
                assert lean[5] is not None and len(lean[2]) == 12 * len(row['v'])
            exact = lean[0].commit_v1(2, sample.alpha, rim_cleanup=mode).poll_v1(True)
            assert exact[1]['layout_digest'] == sample.layout_digest
            assert exact[2] == sample.positions.tobytes() and exact[3] == sample.uvs.tobytes()
            assert exact[4] == sample.image.face_owner.tobytes()
        bpy.data.meshes.remove(trial)
    assert len({r['source_digest'] for r in report[:5]}) == 1
    assert all(len(r['removed']) + r['kept'] == 23 and r['removed'] == report[1]['removed'] for r in report[:5])
    assert all(r['removed_vertices'] == report[1]['removed_vertices'] for r in report[:5])
    (out / 'checks.json').write_text(json.dumps(report, indent=2), encoding='utf-8')


if __name__ == '__main__':
    run()
