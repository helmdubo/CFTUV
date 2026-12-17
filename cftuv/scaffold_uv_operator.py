"""Build a separate whole-object Scaffold UV map without changing scene settings."""

from dataclasses import asdict, replace
from math import fsum

import bpy
from mathutils import Vector

from . import envelope_wall_cut as bridge
from .envelope_decal_rebind import local_editable


_MAP_MODES = "_cftuv_scaffold_modes_v1"


def _layer_key(layer, slot):
    from .scaffold_uv_marks import _names
    return _names(layer.name, slot)[0]


def inspection_mode(mesh):
    """Unmarked maps use Unwrap. The map key follows the UV marks' name and slot."""
    layers = mesh.uv_layers
    if layers.active is None:
        return False
    return mesh.get(_MAP_MODES, {}).get(_layer_key(layers.active, layers.active_index)) == "S"


def _record_mode(mesh, straighten):
    layers = mesh.uv_layers
    live = {_layer_key(layer, i) for i, layer in enumerate(layers)}
    modes = {k: v for k, v in mesh.get(_MAP_MODES, {}).items() if k in live}
    modes[_layer_key(layers.active, layers.active_index)] = "S" if straighten else "U"
    mesh[_MAP_MODES] = modes


def _checked(pipeline):
    if pipeline.diagnostics.has_blocking:
        issue = next(d for d in pipeline.diagnostics.diagnostics if d.severity == "BLOCKING")
        raise ValueError(f"SCAFFOLD_UV_INVALID_STRUCTURE {issue.code} - {issue.message}")
    return pipeline


def _relations(context, api, roles, warnings, review=None, source=None):
    # Exactly one source of bevel evidence. Never interpret the same Blender
    # attribute a second time as an instruction to join UV islands.
    if source is None:
        source = api.read(context, include_face_strength=False)
    if not source.faces or len(source.selected_face_ids) != len(source.faces):
        raise ValueError("SCAFFOLD_UV_EXPECTED_WHOLE_MESH")
    if roles is not None:
        from . import scaffold_bevel
        if review and (existing := review.existing_network(api, source)):
            return existing
        source, added = scaffold_bevel.prepare(api, source, roles)
    first = _checked(review.prepare(api, source) if review else api.passes.run_pass_0(source))
    base = _checked(api.passes.run_pass_1_relations(first))
    if roles is None:
        return base, "", None
    binding = review.bind(api, base) if review else scaffold_bevel.bind(api, base, roles)
    base = replace(base, bound_bevel_roles=getattr(binding, "feature_roles", ()))
    if roles.ambiguous:
        warnings.append(f"{len(roles.ambiguous)} ambiguous bevel faces skipped")
    return base, scaffold_bevel.status(binding, roles, added), binding


def _build(context, straighten_strips, *, capture=None):
    from .envelope_production_operator import _session

    obj = context.active_object
    mesh = obj.data
    if mesh.users != 1 or not local_editable(obj) or not local_editable(mesh):
        raise ValueError("SCAFFOLD_UV_SHARED_DATA")
    controller = _session(context)
    if controller.width_drag_active or (controller.width_live is not None and controller.width_live.busy):
        raise ValueError("REOPEN_WIDTH_BUSY")
    # Both buttons supply a value. Omitted arguments keep the original
    # scene-driven operator contract for scripts and existing files.
    trace = None
    if capture is not None:
        from .scaffold_bevel import UVTrace
        trace = UVTrace(capture)
    return _unwrap(context, straighten_strips, trace)


def with_bevel_roles(context, automatic, action, *, trace=None):
    """Inspection and unwrap use identical source marks and retry rules."""
    roles, inferred, warnings = None, False, []
    if automatic or context.scene.hotspotuv_decal_mesh.uv_respect_bevels:
        from . import scaffold_bevel
        roles, inferred = scaffold_bevel.query(context.active_object, automatic, warnings, trace=trace)
    elif trace is not None:
        trace.skip("JOIN_BEVELS", "Respect Bevels disabled")
    try:
        return action(roles, inferred, warnings)
    except ValueError as exc:
        if not automatic or roles is None:
            raise
        return scaffold_bevel.retry_local(roles, inferred, action, warnings, exc, trace)


def _unwrap_status(name, info, bevel_status, rows_info, automatic, warnings):
    status = f"{name} | {info['quilts']} islands" + bevel_status + bridge.layout_status(info.get("layout"))
    status += bridge.rows_status(rows_info)
    if "conformal" in info:
        count = sum(code.startswith(("SLIDING", "LOCAL")) for code in info["conformal"].values())
        status += f" | Constrained fill on {count} islands"
    summary = status
    if automatic:
        print(f"[CFTUV][Scaffold] {status}")
        status = f"{name} | {info['quilts']} island" + ("s" if info["quilts"] != 1 else "")
        if warnings:
            status += " | " + " | ".join(warnings)
    return status, summary


def _quality_warnings(records, seams):
    issues = []
    stretched = [key for key, row in records.items() if row.get("stretch_warning")]
    if stretched:
        key = max(stretched, key=lambda k: records[k]["stretch_max"])
        peak = records[key]
        area = fsum(r["source_area"] for r in records.values())
        high = fsum(r["stretch_area_over_1_3"] for r in records.values())
        sliver = " (source sliver)" if peak["worst_source_sliver"] else ""
        issues.append(f"UV stretch on {len(stretched)} islands, {100 * high / area:.3g}% of area >1.3, "
                      f"peak {peak['stretch_max']:.5g} at {key}/{peak['worst_face']}{sliver}")
    mismatches, missing = [], 0
    for reading in seams:
        row = records[reading["island_id"]]
        row["self_seam_edges"] += 1
        if reading["final"] == "MATCH":
            continue
        if row.get("verdict") != "RETAINED":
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


def _verify(api, mesh, plan, result, info, notes, trace):
    charts = (info.get("layout") or {}).get("charts", {})
    quality, errors = {}, {}
    for key in sorted(set(plan.belt_islands) | plan.walls):
        if not charts.get(key, {}).get("aligned"):
            errors[key] = "QUILT_HEIGHT_UNRESOLVED"
    if plan.walls:
        for key in sorted(plan.walls):
            ratios = charts[key].get("wall_scales", {})
            if not ratios or not all(r > 0 for r in ratios.values()):
                errors.setdefault(key, "WALL_BELT_ORIENTATION")
            notes += (f"WALL_BELT_HEIGHT_SCALE {key} {ratios}",)
        messages, quality, invalid = api.check_walls(mesh, result, plan.walls, info)
        for key in invalid:
            errors.setdefault(key, "WALL_BELT_INVALID_UV")
        notes += tuple(messages)
    for message in notes:
        print(f"[CFTUV][Scaffold] {message}")
    info.setdefault("guide_notes", []).extend(notes)
    checked = plan.checked.union(s.island_id for s in result.constraints if s.profile_rows)
    wanted = {q.id for q in result.assembly.islands}
    if wanted - plan.walls:
        quality.update(api.measure(mesh, result, wanted - plan.walls))
    failed = (wanted ^ quality.keys()) | (checked - wanted) | errors.keys()
    broken = {key for key, q in quality.items() if q.flipped or q.collapsed}
    coupled = checked | plan.walls | set(plan.belt_islands) | {
        c.island_id for c in result.constraints if getattr(c, "station_axis", None)}
    retained = {}
    prior = info.pop("previous_map", None)
    if (prior and not failed and broken and broken < wanted and broken.isdisjoint(coupled)
            and not plan.binding):
        retained = {k: dict(flipped=quality[k].flipped, collapsed=quality[k].collapsed) for k in broken}
        previous, indices = api.retain(mesh, result, broken, prior)
        quality.update(previous)
        if info.get("strip_marks"):
            info["strip_marks"] = tuple(m for m in info["strip_marks"] if m[0] not in indices)
        for key in broken:
            charts[key] = dict(aligned=False, reason="RETAINED_PREVIOUS_UV")
        if info.get("layout"):
            info["layout"]["aligned"] = sum(row["aligned"] for row in charts.values())
            info["layout"]["unsupported"] = len(charts) - info["layout"]["aligned"]
    records = info["quality"] = {}
    for key, q in quality.items():
        cross = sum(len({result.patch_by_source_face[f] for f in pair}) > 1 for pair in q.overlap_pairs)
        if (q.flipped or q.collapsed or q.triangle_count <= q.source_degenerate
                or (cross and key in plan.walls)
                or (key in checked and not q.valid) or (key in plan.belt_islands and q.source_degenerate)):
            failed.add(key)
        level = "WALL" if key in plan.walls else "STRICT" if key in checked else "BASE"
        stretch = asdict(q.stretch_report) if q.stretch_report else {}
        warning = q.source_degenerate or q.overlaps or stretch.get("stretch_warning")
        records[key] = dict(level=level, triangles=q.triangle_count, source_degenerate=q.source_degenerate,
                            flipped=q.flipped, collapsed=q.collapsed, between_patches=cross,
                            within_patch=len(q.overlap_pairs) - cross,
                            stretch_p95=q.stretch_p95, stretch_max=q.stretch_max, worst_face=q.worst_face,
                            self_seam_edges=0, self_seam_mismatches=0, self_seam_unmeasured=0,
                            refinement=info.get("conformal", {}).get(key, "BASE_FILL"),
                            joined_guides=info.get("joined_guides", {}).get(key),
                            released_runs=info.get("released_runs", {}).get(key, ()),
                            verdict="REJECTED" if key in failed else
                            "WARNING" if warning else "ACCEPTED", **stretch)
        if key in retained:
            records[key].update(verdict="RETAINED", previous_map=prior, rejected=retained[key])
    if failed or not wanted:
        for key in sorted(failed):
            row = records.setdefault(key, dict(verdict="UNMEASURED"))
            row["reason"] = errors.get(key, "QUILT_INVALID_UV")
            print("[CFTUV][Scaffold]", key, row)
        error = ValueError(f"{next(iter(errors.values()), 'QUILT_INVALID_UV')} {sorted(failed)[:5]}")
        error.quality = records
        raise error
    info["self_seams"] = api.read_self_seams(mesh, result)
    issues = _quality_warnings(records, info["self_seams"])
    if retained:
        issues.insert(0, f"Partial unwrap | RETAINED_PREVIOUS_UV {prior} {sorted(retained)}")
    if trace is not None:
        trace.measure(peak=max(q.stretch_max for q in quality.values()),
                      max_island_p95=max(q.stretch_p95 for q in quality.values()),
                      quality_warnings=sum(r["verdict"] == "WARNING" for r in records.values()))
    defects = sum(q.source_degenerate for q in quality.values())
    within = sum(r["within_patch"] for r in records.values())
    between = sum(r["between_patches"] for r in records.values())
    return issues + [f"{name}: {count}" for name, count in (("Source degenerate triangles", defects),
            ("Overlapping face pairs within patches", within),
            ("Overlapping face pairs across patches", between)) if count]


def _prepare(context, straighten_strips, *, automatic, trace=None, inspection_api=None):
    """Resolve virtual seams and all local join refusals before inspection or quilt planning."""
    obj = context.active_object
    options = context.scene.hotspotuv_decal_mesh
    if not automatic:
        try:
            up = obj.matrix_world.to_3x3().inverted() @ Vector((0., 0., 1.))
        except ValueError as exc:
            raise ValueError("SCAFFOLD_UV_INVALID_TRANSFORM") from exc

    original = None

    def read(roles, _inferred, warnings):
        nonlocal original
        join = roles is not None and (automatic or options.uv_join_bevels)
        api = inspection_api or bridge._scaffold(bevels=roles is not None, join_bevels=join, bands=True)
        review = None
        if automatic and join and hasattr(roles, "split"):
            from .scaffold_bevel import RoleReview
            review = RoleReview(obj.data, roles)
            if original is None:
                original = api.read(context, include_face_strength=False)
        base, status, binding = _relations(context, api, roles, warnings, review, original)
        features = api.features(straighten_strips=straighten_strips)
        second = _checked(api.passes.run_pass_2_features(base, features))
        policy = api.filters(intrinsic=True) if automatic else api.filters(world_up=tuple(up.normalized()))
        pipeline = _checked(api.passes.run_pass_3_filters(second, policy))
        if review and binding.strips:
            prepared = review.prepare_quilts(api, pipeline, binding)
        else:
            if review:
                review.finish()
            prepared = api.prepare_quilts(pipeline, binding if join else None, automatic=automatic)
        return api, prepared, status, binding, warnings

    return with_bevel_roles(context, automatic, read, trace=trace)


def _unwrap(context, straighten_strips, trace):
    obj = context.active_object
    mesh = obj.data
    options = context.scene.hotspotuv_decal_mesh
    automatic = straighten_strips is not None
    constrained = automatic or options.uv_constrained_fill
    mode, scale = bridge.height_settings(context)
    if automatic:
        mode = "NEAREST"
    else:
        straighten_strips = context.scene.hotspotuv_settings.straighten_strips
    api, prepared, bevel_status, binding, warnings = _prepare(
        context, straighten_strips, automatic=automatic, trace=trace)
    plan = api.assemble_quilts(prepared)
    if trace is not None:
        trace.start(plan.route)
    result, rows_info, notes = bridge.solve_rows(api, plan, enabled=automatic or options.uv_structural_rows)
    if result.patch_by_source_face.keys() != plan.context.source_snapshot.faces.keys():
        raise ValueError("SCAFFOLD_UV_INCOMPLETE")
    layout = api.layout(plan.context.source_snapshot, result, mode=mode, matrix_world=tuple(map(tuple, obj.matrix_world)),
                        scale=scale, belt_anchors=plan.belt_anchors, band_axes=dict(plan.axes),
                        wall_islands=plan.walls, **({"structural_axis": plan.context.filter_snapshot.options.world_up,
                                                      "structural_axes": plan.context.filter_snapshot.axes}
                                                   if automatic else {}))
    fill_options = {}
    if constrained:
        fill_options["constrained"] = True
        fill_options["strip_rows"] = (automatic or options.uv_strip_rows) and straighten_strips
    if plan.walls:
        fill_options["wall_islands"] = plan.walls
    maps = mesh.uv_layers
    old = maps.active_index
    prior = maps.active.name if automatic and maps.active is not None else None
    render = next((layer.name for layer in maps if layer.active_render), None)
    target = maps.new(name="Scaffold", do_init=False)
    if target is None:
        raise ValueError("SCAFFOLD_UV_NO_FREE_MAP")
    name = target.name
    try:
        from .scaffold_uv_marks import ensure_fresh_name, seed_grid
        try:
            ensure_fresh_name(mesh, target)
        finally:
            name = target.name
        maps.active = target
        with api.stage(context, result, preserve_flags=True, layout=layout, **fill_options) as info:
            pass
        if maps.active is None or maps.active.name != name:
            raise ValueError("SCAFFOLD_UV_LAYER_CHANGED")
        if plan.binding:
            bevel_status += " | Bevels joined"
            if plan.belt_cuts:
                bevel_status += ", inclined support separated"
            if constrained and straighten_strips:
                from .scaffold_bevel import finish_join
                bevel_status += finish_join(api, mesh, plan.context, binding, result, info, trace)
        info["previous_map"] = prior
        issues = _verify(api, mesh, plan, result, info, notes, trace)
        warnings.extend(issues)
        if issues and not automatic:
            bevel_status += " | " + " | ".join(issues)
        status, summary = _unwrap_status(name, info, bevel_status, rows_info, automatic, warnings)
        if render:
            maps[render].active_render = True
        if info.get("strip_marks"):
            seed_grid(mesh, info["strip_marks"])
        if trace is not None:
            reason = "Verified with quality warnings" if issues else "Verified all quilts"
            trace.accept(plan.context, binding, result, reason, belt=plan.belt, quilt_plan=plan)
            trace.publish(info, rows_info, warnings, summary)
        _record_mode(mesh, straighten_strips)
    except Exception:
        if obj.mode == "OBJECT" and name in maps:
            maps.remove(maps[name])
            if maps:
                maps.active_index = old
                if render:
                    maps[render].active_render = True
        raise
    return status, "WARNING" if issues or (automatic and warnings) else "INFO"


class HOTSPOTUV_OT_UnwrapScaffold(bpy.types.Operator):
    bl_idname = "hotspotuv.unwrap_scaffold"
    bl_label = "Scaffold UV (New Map)"
    bl_description = "Unwrap the active mesh to a new UV map in Object Mode. Keep seams and allow tiling across islands"
    bl_options = {"UNDO"}

    straighten_strips: bpy.props.BoolProperty(options={"HIDDEN", "SKIP_SAVE"})

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == "MESH" and obj.mode == "OBJECT"

    def execute(self, context):
        try:
            explicit = self.properties.is_property_set("straighten_strips")
            status, level = _build(context, self.straighten_strips if explicit else None)
        except Exception as exc:
            hint = " Review bevel roles and seams." if str(exc).startswith("BEVEL_BIND_") else ""
            self.report({"ERROR"}, f"Scaffold UV failed. {exc}{hint}")
            return {"CANCELLED"}
        self.report({level}, status)
        return {"FINISHED"}
