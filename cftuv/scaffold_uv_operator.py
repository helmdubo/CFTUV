"""Unwrap a whole object into its working Scaffold UV map, or into a new one, without changing scene settings."""

import hashlib
import re
from array import array
from dataclasses import asdict, replace
from math import atan2, degrees, fsum, isfinite
from types import SimpleNamespace

import bpy
from mathutils import Vector

from . import envelope_wall_cut as bridge, scaffold_bevel
from .envelope_decal_rebind import local_editable
from .envelope_wall_records import RECORDS, follow_unwrap
from .scaffold_bevel import RoleReview, UVTrace, _faces, _some


_MAP_MODES = "_cftuv_scaffold_modes_v1"
_LINE_NAMES = dict(LINE_SIDE_BENDS="a joint of two walls would turn", LINE_REPAIR_LOST="slopes lost their repair",
    LINE_BY_LENGTH="the columns at it may lean", LINE_FILL_KEPT="the rows inside may bend",
    LINE_INNER_EDGE="not on the border of a patch", LINE_PARTIAL_RUN="a part of a straight side", LINE_BRANCHES="the line forks",
    LINE_CLOSED="a ring has no two ends", LINE_ENDS_MEET="both ends lie at one place", LINE_END_FREE="an end has no fixed place",
    LINE_SIDE_FREE="a side beside it has no fixed place", LINE_JOINTS_OUT_OF_ORDER="two joints on it would change places",
    LINE_NOT_STRAIGHT="the island cannot hold it", LINE_CORNER="two lines meet", Straight="a turn as large as a corner",
    LINE_DEVELOPED_STRIP="a curved wall is unrolled as it is", RETAINED="it keeps its previous UVs")


_LINE_STANDS = {"LINE_BY_LENGTH", "LINE_FILL_KEPT", "LINE_REPAIR_LOST"}  # the names of a straight line


def home_name(name):
    """The hidden attribute with the answer the map of this name was written from. Its mode has the same key."""
    return ".cftuv_home_" + hashlib.blake2s(name.encode("utf8"), digest_size=12).hexdigest()


def _homes(mesh):
    return {a.name for a in mesh.attributes if (a.data_type, a.domain) == ("FLOAT_VECTOR", "CORNER")
            and re.fullmatch(r"\.cftuv_home_[0-9a-f]{24}", a.name)}


def _read(mesh, name):
    data = mesh.attributes[name].data
    flat = array("f", bytes(4 * len(data) * len(data[0].vector)))
    data.foreach_get("vector", flat)
    return flat


def _working(mesh):
    """The active map if it has a home: the button writes into it. A NaN or an infinity in either is no place."""
    name = mesh.uv_layers.active.name if mesh.uv_layers.active is not None else ""
    if home_name(name) in _homes(mesh) and all(isfinite(sum(_read(mesh, key))) for key in (name, home_name(name))):
        return name


def _drop_old_marks(mesh):
    """Old scenes carry hidden pairs of the UV marks the product had. Nothing reads them."""
    attrs = mesh.attributes
    active = attrs.active.name if attrs.active else ""
    vectors = [a.name for a in attrs if (a.data_type, a.domain) == ("FLOAT_VECTOR", "CORNER")]
    for ref in vectors:
        last = ref.replace("_ref_", "_last_")
        if re.fullmatch(r"\.cftuv_ref_[0-9a-f]{24}", ref) and last in vectors:
            attrs.remove(attrs[ref])
            attrs.remove(attrs[last])
    if active in attrs:
        attrs.active_index = attrs.find(active)


def inspection_mode(mesh):
    """A map unwrapped by Straighten (S) reads as Straighten; any other map as Unwrap."""
    layers = mesh.uv_layers
    if layers.active is None:
        return False
    return mesh.get(_MAP_MODES, {}).get(home_name(layers.active.name)) == "S"


def _checked(pipeline):
    if pipeline.diagnostics.has_blocking:
        issue = next(d for d in pipeline.diagnostics.diagnostics if d.severity == "BLOCKING")
        raise ValueError(f"SCAFFOLD_UV_INVALID_STRUCTURE {issue.code} - {issue.message}")
    return pipeline


def _relations(context, api, roles, warnings, review=None, source=None, known=None, joins=True):
    # Exactly one source of bevel evidence. Never interpret the same Blender
    # attribute a second time as an instruction to join UV islands.
    # Without joins the reader sews nothing (G0 DD-59): the bevels are bound all the same, a mesh that Unwrap refuses answers.
    if source is None:
        source = api.read(context, include_face_strength=False)
    if joins and (not source.faces or len(source.selected_face_ids) != len(source.faces)):
        raise ValueError("SCAFFOLD_UV_EXPECTED_WHOLE_MESH")
    if roles is not None:
        if review and (existing := review.existing_network(api, source)):
            return existing
        source, added = scaffold_bevel.prepare(api, source, roles)
    if known and source.marks in known:  # A marked network that left keeps its borders: the patches are the same.
        base = known[source.marks]
    elif joins:
        first = _checked(review.prepare(api, source) if review else api.passes.run_pass_0(source))
        base = _checked(api.passes.run_pass_1_relations(first))
        if known is not None:
            known[source.marks] = base
    else:
        first = api.passes.run_pass_0(source)
        # Of Pass 1 what binds a bevel and measures a corner, and nothing empty: a reader of another relation fails here.
        base = replace(first, relation_snapshot=SimpleNamespace(
            patch_adjacencies=api.adjacencies(first.topology_snapshot, first.geometry_facts),
            patch_quad_ladder_relations=api.ladders(first.topology_snapshot, source)))
    if roles is None:
        return base, "", None
    binding = review.bind(api, base) if review else scaffold_bevel.bind(api, base, roles)
    base = replace(base, bound_bevel_roles=getattr(binding, "feature_roles", ()))
    if roles.ambiguous:
        warnings.append(f"{len(roles.ambiguous)} ambiguous bevel faces skipped")
    if review and (more := review.unsaid()):
        warnings.append(f"A bevel role or mark speaks for its whole network, {more} more bevels")
    return base, scaffold_bevel.status(binding, roles, added), binding


def _build(context, straighten_strips, *, capture=None, said=(), word=(), grow=None):
    from .envelope_production_operator import _session

    obj = context.active_object
    mesh = obj.data
    if mesh.users != 1 or not local_editable(obj) or not local_editable(mesh):
        raise ValueError("SCAFFOLD_UV_SHARED_DATA")
    controller = _session(context)
    if controller.width_drag_active or (controller.width_live is not None and controller.width_live.busy):
        raise ValueError("REOPEN_WIDTH_BUSY")
    trace = None
    if capture is not None:
        trace = UVTrace(capture)
    return _unwrap(context, straighten_strips, trace, said, word, grow)


def with_bevel_roles(context, action, *, trace=None):
    """Inspection and unwrap use identical source marks and retry rules."""
    warnings = []
    roles, inferred = scaffold_bevel.query(context.active_object, warnings, trace=trace)
    while True:
        try:
            return action(roles, inferred, [*warnings])
        except ValueError as exc:
            if roles is None:
                raise
            roles, inferred, warnings = scaffold_bevel.retry_local(roles, inferred, warnings, exc, trace)


def _unwrap_status(name, info, bevel_status, rows_info, warnings, scaled):
    summary = f"{name} | {info['quilts']} islands" + bevel_status + bridge.layout_status(info.get("layout"))
    summary += bridge.rows_status(rows_info)
    count = sum(code.startswith(("SLIDING", "LOCAL")) for code in info["conformal"].values())
    summary += f" | Constrained fill on {count} islands"
    print(f"[CFTUV][Scaffold] {summary}")
    status = f"{name} | {info['quilts']} island" + ("s" if info["quilts"] != 1 else "") + scaled
    if warnings:
        status += " | " + " | ".join(warnings)
    return status, summary


def _quality_warnings(records, seams):
    issues = []
    stretched = [key for key, row in records.items() if row.get("stretch_warning")]
    if stretched:
        key = max(stretched, key=lambda k: records[k]["stretch_max"])
        peak = records[key]
        measured = [r for r in records.values() if "source_area" in r]  # a quilt without one sound triangle has none
        area = fsum(r["source_area"] for r in measured)
        high = fsum(r["stretch_area_over_1_3"] for r in measured)
        sliver = " (source sliver)" if peak["worst_source_sliver"] else ""
        issues.append(f"UV stretch on {len(stretched)} islands, {100 * high / area:.3g}% of area >1.3, "
                      f"peak {peak['stretch_max']:.5g} at {key}/{peak['worst_face']}{sliver}")
    mismatches, missing = [], 0
    for reading in seams:
        row = records[reading["island_id"]]
        row["self_seam_edges"] += 1
        if reading["final"] == "MATCH":
            continue
        if row["verdict"] == "ACCEPTED":
            row["verdict"] = "WARNING"
        if reading["final"] == "MISMATCH":
            row["self_seam_mismatches"] += 1
            mismatches.append(reading)
        else:
            row["self_seam_unmeasured"] += 1
            missing += 1
    if mismatches:
        worst = max(mismatches, key=lambda r: r["relative_error"])
        issues.append(f"Self-seam UV lengths differ on {len(mismatches)}/{len(seams)} edges, "
                      f"max {worst['relative_error']:.3%} at {worst['island_id']}/{worst['source_edge_id']}")
    if missing:
        issues.append(f"Self-seam UV lengths unavailable on {missing}/{len(seams)} edges")
    return issues


def _bad_face(result, key, q):
    """The most stretched face may be a sound one. A quilt of flat source triangles has no stretch: all are bad."""
    faces = q.invalid_faces or {q.worst_face} - {None} or {
        f for f, p in result.patch_by_source_face.items() if result.assembly.island_by_patch_id[p] == key}
    return q.worst_face if q.worst_face in faces else min(faces, key=lambda f: int(f[1:]))


def _broken_lines(records):
    return [f"BROKEN {key}/{r['face']} {r['reason']}: {r['flipped']} flipped, {r['collapsed']} collapsed, "
            f"{r['within_patch'] + r['between_patches']} overlapping face pairs"
            + (f", {r['source_degenerate']} flat source triangles" if r["source_degenerate"] else "")
            for key, r in records.items() if r["verdict"] == "BROKEN"]


def _verify(api, mesh, plan, result, info, notes, trace):
    charts = (info.get("layout") or {}).get("charts", {})
    quality, errors, crossed = {}, {}, {}
    for key in sorted(set(plan.belt_islands) | plan.walls):
        if not charts.get(key, {}).get("aligned"):
            errors[key] = "QUILT_HEIGHT_UNRESOLVED"
    if plan.walls:
        for key in sorted(plan.walls):
            ratios = charts[key].get("wall_scales", {})
            if not ratios or not all(r > 0 for r in ratios.values()):
                errors.setdefault(key, "WALL_BELT_ORIENTATION")
            notes += (f"WALL_BELT_HEIGHT_SCALE {key} {ratios}",)
        messages, quality, invalid, crossed = api.check_walls(mesh, result, plan.walls, info)
        for key in invalid:
            errors.setdefault(key, "WALL_BELT_INVALID_UV")
        notes += tuple(messages)
    for message in notes:
        print(f"[CFTUV][Scaffold] {message}")
    info.setdefault("guide_notes", []).extend(notes)
    checked = plan.checked.union(s.island_id for s in result.constraints if s.profile_rows)
    wanted = {q.id for q in result.assembly.islands}
    if wanted - plan.walls:
        measured, slits = api.measure(mesh, result, wanted - plan.walls)
        quality.update(measured)
        crossed.update(slits)
    errors.update(crossed)

    def across(q):
        return sum(len({result.patch_by_source_face[f] for f in pair}) > 1 for pair in q.overlap_pairs)

    # A mark or a role gives no map of the bevels alone: with every quilt of a wall broken the object is refused, also where
    # the borders of a network that left broke the last one. Where the user named every face there is no wall to ask for.
    said, patches = info.pop("marked_faces", ()), plan.context.topology_snapshot.patches
    walls = wanted if not said else {
        q.id for q in result.assembly.islands if any(not said.issuperset(patches[p].source_face_ids) for p in q.patch_ids)}
    unmeasured = (wanted ^ quality.keys()) | ((checked | errors.keys()) - wanted)
    bad = errors.keys() | {key for key, q in quality.items() if (
        q.flipped or q.collapsed > q.unresolved or q.triangle_count <= q.source_degenerate
        or (key in plan.walls and across(q)) or (key in checked and not q.valid)
        or (key in plan.belt_islands and q.source_degenerate))}
    refused = unmeasured or bad >= (walls or wanted)
    coupled = checked | plan.walls | set(plan.belt_islands) | {
        c.island_id for c in result.constraints if getattr(c, "station_axis", None)}
    retained = {}
    prior = info.pop("previous_map", None)
    if prior and not refused and not plan.binding:
        for key in [k for k in quality if k in bad and k not in coupled]:
            fill = quality[key]
            try:
                quality[key] = api.retain(mesh, result, key, prior)
            except ValueError as exc:
                info["guide_notes"].append(f"{key} keeps its fill, its chart of {prior} does not fit: {exc}")
                print(f"[CFTUV][Scaffold] {info['guide_notes'][-1]}")
                continue
            bad.remove(key)
            retained[key] = dict(face=_bad_face(result, key, fill), flipped=fill.flipped, collapsed=fill.collapsed,
                                 reason=errors.get(key, "QUILT_INVALID_UV"))
            charts[key] = dict(aligned=False, reason="RETAINED_PREVIOUS_UV")
        if retained and info.get("layout"):
            info["layout"]["aligned"] = sum(row["aligned"] for row in charts.values())
            info["layout"]["unsupported"] = len(charts) - info["layout"]["aligned"]
    records = info["quality"] = {}
    for key, q in quality.items():
        cross = across(q)
        level = "WALL" if key in plan.walls else "STRICT" if key in checked else "BASE"
        stretch = asdict(q.stretch_report) if q.stretch_report else {}
        warning = q.source_degenerate or q.unresolved or q.overlaps or stretch.get("stretch_warning")
        records[key] = dict(level=level, triangles=q.triangle_count, source_degenerate=q.source_degenerate,
                            flipped=q.flipped, collapsed=q.collapsed, unresolved=q.unresolved, between_patches=cross,
                            within_patch=len(q.overlap_pairs) - cross,
                            stretch_p95=q.stretch_p95, stretch_max=q.stretch_max, worst_face=q.worst_face,
                            self_seam_edges=0, self_seam_mismatches=0, self_seam_unmeasured=0,
                            refinement=info.get("conformal", {}).get(key, "BASE_FILL"),
                            released_runs=info.get("released_runs", {}).get(key, ()),
                            verdict="REJECTED" if key in bad else
                            "WARNING" if warning else "ACCEPTED", **stretch)
        if key in retained:
            records[key].update(verdict="RETAINED", previous_map=prior, rejected=retained[key])
    if refused:
        failed = sorted(bad | unmeasured)
        for key in failed:
            row = records.setdefault(key, dict(verdict="UNMEASURED"))
            row["reason"] = errors.get(key, "QUILT_INVALID_UV")
            print("[CFTUV][Scaffold]", key, row)
        error = ValueError(f"{next(iter(errors.values()), 'QUILT_INVALID_UV')} {failed[:5]}")
        error.quality = records
        raise error
    for key in bad:
        records[key].update(verdict="BROKEN", reason=errors.get(key, "QUILT_INVALID_UV"),
                            face=_bad_face(result, key, quality[key]))
    info["self_seams"] = api.read_self_seams(mesh, result)
    issues = _quality_warnings(records, info["self_seams"])
    if retained:
        issues.insert(0, f"Partial unwrap | RETAINED_PREVIOUS_UV {prior} " + str([f"{key}/{row['face']}" for key, row in sorted(retained.items())]))
    if trace is not None:
        trace.measure(peak=max(q.stretch_max for q in quality.values()),
                      max_island_p95=max(q.stretch_p95 for q in quality.values()),
                      quality_warnings=sum(r["verdict"] == "WARNING" for r in records.values()))
    defects = sum(q.source_degenerate for q in quality.values())
    within = sum(r["within_patch"] for r in records.values())
    between = sum(r["between_patches"] for r in records.values())
    return issues + [f"{name}: {count}" for name, count in (("Source degenerate triangles", defects),
            ("UV triangles thinner than float32 can store", sum(q.unresolved for q in quality.values())),
            ("Overlapping face pairs within patches", within),
            ("Overlapping face pairs across patches", between)) if count]


_APART = {  # What became of the user's cuts, and what found no place, in the words of the report.
    "APART_MIXED": "Patches detached only in part, the larger area decides: {}",
    "BEVEL_JOIN_APART_BY_USER": "Bevels beside a cut lie apart: {}",
    "BEVEL_JOIN_APART": "Bevels without a place lie apart: {}",
}


def _apart_lines(notes, patches, detached):
    """One warning for each code: the first faces of the patches its notes name. The console has every note in full. A
    bevel with a detached face and no seam that the plan would join lies apart as the artist asked, and is no news."""
    asked = {f"BEVEL_JOIN_APART_BY_USER {key}" for key, patch in patches.items() if not detached.isdisjoint(patch.source_face_ids)}
    lines = []
    for code, line in _APART.items():
        if named := [note.split()[1] for note in notes if note.startswith(f"{code} ") and note not in asked]:
            # The first with the word, if any: Attach works from it.
            lines.append(line.format(_some([min(patches[patch].source_face_ids, key=lambda f: f not in detached) for patch in named])))
    return lines


def _said_straight(filters):
    """The edges with the word that the core knows: on a Chain, and inside a patch, where a line may have lain before."""
    inner = [d.entity_ids for d in filters.diagnostics if d.code == "LINE_INNER_EDGE"]
    return {edge for edges in (*(line.source_edge_ids for line in filters.lines), *inner) for edge in edges}


def _placed(api, mesh, plan, result, info, name, working, scale, density, said, pressed):
    """What the home and the map will hold, by attribute, and what the report says of the place. Writes nothing."""
    def rows(key, width):
        points = list(zip(*[iter(_read(mesh, key))] * width))
        return {f"f{p.index}": points[p.loop_start:p.loop_start + p.loop_total] for p in mesh.polygons}

    placed, hidden = rows(name, 2), home_name(working or name)
    home, notes = {f: [(*p, scale) for p in row] for f, row in placed.items()}, ()
    if working is not None:
        # Only a press on a line silences corners: under U and S in turns the quilt is cut otherwise, and it would walk.
        word = _said_straight(plan.context.filter_snapshot).union(edge for edge in pressed if not pressed[edge]) if pressed else ()
        placed, home, notes = api.place(
            plan.context.source_snapshot, result, {key: row["aligned"] for key, row in info["layout"]["charts"].items()},
            placed, rows(working, 2), rows(hidden, 3), {f"f{p.index}": p.area for p in mesh.polygons}, scale,
            retained=[key for key, row in info["quality"].items() if row["verdict"] == "RETAINED"], density=density,
            said=said, word=word)
    elif hidden in mesh.attributes and hidden not in _homes(mesh):
        raise ValueError(f"SCAFFOLD_UV_HOME_NAME_TAKEN {hidden}")
    return {key: array("f", [x for p in mesh.polygons for point in table[f"f{p.index}"] for x in point])
            for key, table in ((hidden, home), (working or name, placed))}, _place_lines(notes)


def _place_lines(notes):
    """The warnings of the place, and the change of the setting for the status. The console has every note in full."""
    for code, key, detail in notes:
        print("[CFTUV][Scaffold]", code, key, detail or "")
    lines = []
    for lost, line in (("PLACE_RESHAPED", "UV edits lost on faces {}: an island keeps its place, not its shape"),
                       ("PLACE_UNRECORDED", "UVs that Scaffold did not write are replaced on faces {}")):
        if faces := [f for code, _, detail in notes if code == lost for f in detail]:
            lines.append(line.format(_some(faces)) + ". Ctrl+Z restores them")
    if faces := [f for code, _, detail in notes if code == "PLACE_SOLVED_ANEW" for f in detail]:
        lines.append(f"Cut or joined, the island has a slightly different shape on faces {_some(faces)}")
    if far := sorted({key for code, key, _ in notes if code == "PLACE_ROUNDED"}):
        lines.append(f"Too far from 0,0 for fine detail: {', '.join(far)}. Move them closer and unwrap again. Ctrl+Z restores the old UVs")
    scales = [f"{detail:.3g}" for code, _, detail in notes if code == "PLACE_SCALED"]
    return lines, "".join(f" | scale ×{s} on {scales.count(s)} placed islands"  # Bevel and Inset blur the scale of the home
                          for s in dict.fromkeys(scales) if s != "1")


def _lines(read, mesh, plan, result, word, torn=()):
    """The straight lines as read from the map, for the status and by name. An edge of the word on none is a refusal, that
    begins with the broken quilts of the word."""
    lines, slopes, joint, notes = [], [], 0., {}
    filters = plan.context.filter_snapshot
    named = [(d.code, d.entity_ids) for d in filters.diagnostics if d.code == "LINE_INNER_EDGE"]
    asked = _said_straight(filters).intersection(word)
    if word and not asked:
        raise ValueError("LINE_NO_EDGES the selected edges have no length")
    named += [(" ".join((name, *about)), line.source_edge_ids) for line, name, about in read if not _LINE_STANDS.issuperset(name.split())]
    for line, name, lost in (row for row in read if _LINE_STANDS.issuperset(row[1].split())):
        edges = {*line.source_edge_ids}  # the word on both sides of a sewn seam is one line
        lines = [x for x in lines if not x & edges] + [edges.union(*(x for x in lines if x & edges))]
        run = next(run for quilt in result.constraints for run in quilt.runs if run.run_id == line.run_ids[0])
        slopes.append(degrees(atan2(*sorted((abs(run.end.a - run.start.a), abs(run.end.b - run.start.b))))))
        joint = max(joint, line.joint_change_percent, key=abs)
        named += (name, name and (lost or line.source_edge_ids)), ("Straight over", line.corner_vertex_ids)
    wrong = asked.difference(*lines)
    # Two vertices at one place are one end: nobody sees the edge without length between them.
    ends = sorted((*mesh.vertices[v].co, v) for line in lines for v in {v for edge in line.intersection(word) for v in mesh.edges[int(edge[1:])].vertices})
    for name, ids in (*named, ("LINE_CORNER", [f"v{a[3]}" for a, b in zip(ends, ends[1:]) if a[:3] == b[:3]])):
        aside = not _LINE_STANDS.issuperset(name.split()) and any({*ids} <= x for x in lines)
        notes.setdefault(name + " on one side" * aside, {}).update((x, None) for x in ids if x in wrong or not wrong)
    notes = [f"{name} {', '.join([*ids][:5])}{f' +{len(ids) - 5} more' * (len(ids) > 5)}: "
             + "straight, but " * _LINE_STANDS.issuperset(name.split()) + "; ".join(_LINE_NAMES[x] for x in name.split() if x in _LINE_NAMES)
             for name, ids in notes.items() if ids]
    if wrong:
        raise ValueError(" | ".join([*torn, *notes]))
    changed = f", a joint {joint:+.1f}%" if round(joint, 1) else ""
    return f" | {len(lines)} straight line{'s' * (len(lines) > 1)}, {max(slopes):.2f}° off the UV axis{changed}" if lines else "", notes


def _show(mesh, active, render, attribute):
    """Adding and removing a layer moves the active map, the map of the render and the active attribute."""
    if active:
        mesh.uv_layers.active = mesh.uv_layers[active]
    if render:
        mesh.uv_layers[render].active_render = True
    if attribute in mesh.attributes:
        mesh.attributes.active_index = mesh.attributes.find(attribute)


def _prepare(context, straighten_strips, *, trace=None, inspection_api=None, grow=None):
    """Resolve virtual seams and all local join refusals before inspection or quilt planning."""
    obj = context.active_object
    # Up is the scene's vertical in the space of the mesh. The shape of the mesh never decides it (LAT-8).
    try:
        up = obj.matrix_world.to_3x3().inverted() @ Vector((0., 0., 1.))
    except ValueError as exc:
        raise ValueError("SCAFFOLD_UV_INVALID_TRANSFORM zero scale: the object has no vertical") from exc

    original, known, said = None, {}, set()

    def read(roles, _inferred, warnings):
        nonlocal original
        api = inspection_api or bridge._scaffold(bevels=roles is not None, bands=True)
        review = None
        if roles is not None and hasattr(roles, "split"):
            review = RoleReview(obj.data, roles)
            said.update(f"f{i}" for i in _faces(roles.split.topology, *review.marked))  # later some of these have left
            if original is None:
                original = api.read(context, include_face_strength=False)
        base, status, binding = _relations(context, api, roles, warnings, review, original, known)
        features = api.features(straighten_strips=straighten_strips)
        second = _checked(api.passes.run_pass_2_features(base, features))
        if grow:  # The word of a press waits for the patches, and the filters read it first.
            second = grow(second)
        switches = context.scene.hotspotuv_decal_mesh
        options = api.filters(world_up=tuple(up.normalized()), walls_apart=switches.walls_apart,
                              cut_inner_corners=switches.cut_inner_corners)
        pipeline = _checked(api.passes.run_pass_3_filters(second, options))
        if review and binding.strips:
            prepared = review.prepare_quilts(api, pipeline, binding)
        else:
            if review:
                review.finish()
            prepared = api.prepare_quilts(pipeline, binding)
        return api, prepared, status, binding, warnings, said

    return with_bevel_roles(context, read, trace=trace)


def _unwrap(context, straighten_strips, trace, said=(), word=(), grow=None):
    obj = context.active_object
    mesh = obj.data
    _, scale = bridge.height_settings(context)
    density = context.scene.hotspotuv_decal_mesh.keep_texel_density
    api, prepared, bevel_status, binding, warnings, said_faces = _prepare(context, straighten_strips, trace=trace, grow=grow)
    plan = api.assemble_quilts(prepared)
    if trace is not None:
        trace.start(plan.route)
    result, rows_info, notes = bridge.solve_rows(api, plan)
    notes += tuple(f"{d.code} {p}" for d in plan.context.filter_snapshot.diagnostics if d.code in _APART for p in d.entity_ids)
    detached = {m.target_id for m in plan.context.source_snapshot.marks if m.kind.value == "APART"}
    warnings.extend(_apart_lines(notes, plan.context.topology_snapshot.patches, detached))
    if result.patch_by_source_face.keys() != plan.context.source_snapshot.faces.keys():
        raise ValueError("SCAFFOLD_UV_INCOMPLETE")
    layout = api.layout(plan.context.source_snapshot, result, mode="NEAREST", matrix_world=tuple(map(tuple, obj.matrix_world)),
                        scale=scale, belt_anchors=plan.belt_anchors, band_axes=dict(plan.axes),
                        wall_islands=plan.walls)
    fill_options = {"constrained": True, "strip_rows": straighten_strips}
    if plan.walls:
        fill_options["wall_islands"] = plan.walls
    maps, attrs = mesh.uv_layers, mesh.attributes
    prior = maps.active.name if maps.active is not None else None
    render = next((layer.name for layer in maps if layer.active_render), None)
    attribute = attrs.active.name if attrs.active else ""
    working, known, saved = _working(mesh), set(maps.keys()), {}
    modes = dict(mesh[_MAP_MODES]) if _MAP_MODES in mesh else None
    cuts = mesh.get(RECORDS)
    try:
        target = maps.new(name="Scaffold", do_init=False)
        if target is None:
            raise ValueError("SCAFFOLD_UV_NO_FREE_MAP")
        name = target.name
        maps.active = target
        with api.stage(context, result, preserve_flags=True, layout=layout, **fill_options) as info:
            info.update(previous_map=prior, marked_faces=said_faces)
        if maps.active is None or maps.active.name != name:
            raise ValueError("SCAFFOLD_UV_LAYER_CHANGED")
        if plan.binding:
            bevel_status += " | Bevels joined"
            if plan.belt_cuts:
                bevel_status += ", inclined support separated"
        curved = [f"{o.patch_id} {o.reason}" for o in result.form_outcomes if o.status != "APPLIED"]
        if curved:
            warnings.append(f"{len(curved)} strips not straightened: {', '.join(curved[:3])}")
        issues = _verify(api, mesh, plan, result, info, notes, trace)
        read = api.read_lines(mesh, result, info) if result.line_outcomes else ()
        asked = {edge for edge in word if word[edge]}
        torn = _broken_lines({line.island_id: info["quality"][line.island_id] for line in result.line_outcomes
                              if asked.intersection(line.source_edge_ids)})
        laid, named = _lines(read, mesh, plan, result, asked, torn=torn)
        if torn:  # After the other button this quilt has a map to keep, and the line stands on the other side of its seam.
            raise ValueError(" | ".join(torn + ["Unwrap first, then Straighten"] * (working is None)))
        written, (lines, scaled) = _placed(api, mesh, plan, result, info, name, working, scale, density, said, word)
        lines, scaled = lines + named, laid + scaled
        broken = _broken_lines(info["quality"])
        warnings[:0] = broken + lines
        warnings.extend(issues)
        hidden, target = written
        status, summary = _unwrap_status(target, info, bevel_status + scaled, rows_info, warnings, scaled)
        if trace is not None:
            reason = "Verified with quality warnings" if broken or issues else "Verified all quilts"
            trace.accept(plan.context, binding, result, reason, belt=plan.belt, quilt_plan=plan)
            trace.publish(info, rows_info, warnings, summary)
        live = {home_name(layer.name) for layer in maps if layer.name != name} | {hidden}
        saved.update((key, _read(mesh, key) if key in attrs else None) for key in written)
        # All is counted. Only from here on the map of the user changes.
        if hidden not in attrs:
            attrs.new(hidden, "FLOAT_VECTOR", "CORNER")
        for key, flat in written.items():
            attrs[key].data.foreach_set("vector", flat)
        mesh[_MAP_MODES] = {k: v for k, v in (modes or {}).items() if k in live} | {hidden: "S" if straighten_strips else "U"}
        if working is not None:
            maps.remove(maps[name])
        _drop_old_marks(mesh)
        for key in _homes(mesh) - live:
            attrs.remove(attrs[key])
        _show(mesh, target, render, attribute)
        if cuts is not None:  # A cut reads the seams of the mesh, without the virtual ones of bevels.
            follow_unwrap(mesh, api, api.read(context, include_face_strength=False), hidden)
        return status, "WARNING" if warnings else "INFO"
    except BaseException:
        if obj.mode == "OBJECT":
            for key, flat in saved.items():  # By name: a reference is stale once another layer comes or goes.
                if flat is not None:
                    attrs[key].data.foreach_set("vector", flat)
                elif key in attrs:
                    attrs.remove(attrs[key])
            mesh.pop(_MAP_MODES, None)
            if modes is not None:
                mesh[_MAP_MODES] = modes
            if cuts is not None:
                mesh[RECORDS] = cuts
            for key in set(maps.keys()) - known:
                maps.remove(maps[key])
            _show(mesh, prior, render, attribute)
        raise


class HOTSPOTUV_OT_UnwrapScaffold(bpy.types.Operator):
    bl_idname = "hotspotuv.unwrap_scaffold"
    bl_label = "Scaffold UV"
    bl_description = ("Unwrap the active mesh in Object Mode into the working map the button made; another active map is left "
                      "alone and a new one is created. Keep seams and allow tiling across islands")
    bl_options = {"UNDO"}

    straighten_strips: bpy.props.BoolProperty(options={"HIDDEN", "SKIP_SAVE"})

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == "MESH" and obj.mode == "OBJECT"

    def execute(self, context):
        try:
            status, level = _build(context, self.straighten_strips)
        except Exception as exc:
            hint = " Review bevel roles and seams." if str(exc).startswith("BEVEL_BIND_") else ""
            self.report({"ERROR"}, f"Scaffold UV failed. {exc}{hint}")
            return {"CANCELLED"}
        self.report({level}, status)
        return {"FINISHED"}


class HOTSPOTUV_OT_ScaffoldStraight(bpy.types.Operator):
    bl_idname = "hotspotuv.scaffold_straight"
    bl_label = "Straighten Edges"
    bl_description = "Unwrap the mesh again with the selected edges on one straight line. Every later unwrap keeps it, until Clear"
    bl_options = {"UNDO"}
    clear: bpy.props.BoolProperty(options={"HIDDEN", "SKIP_SAVE"})

    @classmethod
    def poll(cls, context):
        return context.mode == "EDIT_MESH"

    def execute(self, context):
        import bmesh
        from .scaffold_word import press_word
        try:
            edges = [i for i, edge in enumerate(bmesh.from_edit_mesh(context.active_object.data).edges) if edge.select]
            if len({*context.objects_in_mode, *(o for o in context.selected_objects if o.type == "MESH")}) != 1 or not edges:
                raise ValueError("LINE_NO_EDGES select edges of one mesh, and no other mesh object")
            api = bridge._scaffold(bands=True)
            if self.clear and not (edges := [*{*edges}.intersection(api.said_straight(context.active_object))]):
                raise ValueError("LINE_NO_WORD no selected edge is called straight")
            status, level = press_word(context, api.straight, "BOOLEAN", "EDGE", dict.fromkeys(edges, not self.clear),
                                       word={f"e{i}": not self.clear for i in edges})
        except Exception as exc:
            self.report({"ERROR"}, f"{'Clear' if self.clear else 'Straighten'} changed nothing. {str(exc) or type(exc).__name__}")
            return {"CANCELLED"}
        self.report({level}, status)
        return {"FINISHED"}
