"""Prepare one edge decal and keep its publication reversible until the wall edit commits."""

from __future__ import annotations

from types import SimpleNamespace

import bpy

from . import envelope_decal_rebind as rebind
from . import envelope_decal_reopen as saved
from . import envelope_production_mesh as mesh


def _panel_inputs(scene):
    from .envelope_kernel_backend import kernel_backend_of
    from .envelope_request_policy import stored_uv_policy
    from .envelope_width_adjust import width_refusal
    from .hotspot_blender import press_record

    settings, panel = scene.hotspotuv_settings, scene.hotspotuv_decal_mesh
    if reason := width_refusal(settings.envelope_debug_alpha):
        raise ValueError(reason)
    hotspot, refusal, detail = press_record(scene, face_side=None)
    if refusal:
        raise ValueError(f"{refusal} {detail}")
    if panel.rim_cleanup != "OFF":
        mesh._require_rim_mapping(hotspot)
    uv, warning = stored_uv_policy(panel)
    options = SimpleNamespace(offset=panel.offset, kernel_backend=kernel_backend_of(panel), face_side=None,
                              uv_policy_id=uv, rim_cleanup=panel.rim_cleanup)
    name = mesh.resolve_decal_material_name(panel.material_name, bpy.data.materials)
    return settings, options, hotspot, name, warning


def prepare_wall_decal(context, source, indices, existing, binding):
    """Run native rebind checks against the live BMesh, without publishing a width session."""
    from .envelope_production_operator import _session

    if source.mode != "EDIT" or binding.get("domain") != "EDGE":
        raise ValueError("REBIND_EDIT_EDGES_REQUIRED")
    controller = _session(context)
    if controller.width_drag_active or (controller.width_live is not None and controller.width_live.busy):
        raise ValueError("REOPEN_WIDTH_BUSY")
    if existing is None:
        settings, options, hotspot, material_name, warning = _panel_inputs(context.scene)
        material = bpy.data.materials.get(material_name)
        name = mesh.decal_object_name(source.name)
    else:
        if rebind._check_target(existing, source_mode="EDIT") != source:
            raise ValueError("REBIND_SOURCE_MISSING")
        _, settings, options = saved._inputs(existing)
        if options.face_side is not None:
            raise ValueError("REBIND_EDIT_EDGES_REQUIRED")
        hotspot = rebind._hotspot(existing.data)
        name, material = existing.data.name, existing.data.materials[0]
        material_name, warning = material.name, ""
    indices = tuple(indices)
    selection = mesh.element_selection_key(indices, faces=False)
    order = 1 + max((mesh._order(obj) for obj in bpy.data.objects if mesh._belongs_to(obj, source)), default=0)
    candidate, recipe, revision, warnings = rebind._candidate(
        controller, source, indices, binding, settings, options, name, hotspot, material, edit_edges=True,
    )
    if warning:
        warnings.append(warning)
    props = {saved.RECIPE: recipe, mesh.DECAL_REVISION_PROPERTY: revision, mesh.DECAL_SOURCE_PROPERTY: source.name,
             mesh.DECAL_SELECTION_PROPERTY: selection, mesh.DECAL_BUILD_PROPERTY: order}
    return _Publication(source, existing, candidate, material_name, props, warnings)


class _Publication:
    def __init__(self, source, existing, candidate, material_name, props, warnings):
        self.source, self.decal, self.candidate = source, existing, candidate
        self.old = existing.data if existing is not None else None
        self.props, self.warnings = props, warnings
        self.material_name, self.created_material = material_name, None
        self.before = None

    def publish(self):
        if self.candidate is None or self.before is not None:
            raise ValueError("REBIND_STAGE_CLOSED")
        try:
            if self.old is None:
                self.before = {}
                if not len(self.candidate.materials):
                    self.created_material = bpy.data.materials.new(self.material_name)
                    self.candidate.materials.append(self.created_material)
                self.decal = mesh._link_child(self.source, mesh.decal_object_name(self.source.name), self.candidate)
            else:
                self.before = {key: self.decal.get(key) for key in self.props}
                self.decal.data = self.candidate
            for key, value in self.props.items():
                self.decal[key] = value
            if self.decal.data != self.candidate or any(self.decal.get(k) != v for k, v in self.props.items()):
                raise ValueError("REBIND_WRITE_FAILED")
            return self.decal
        except Exception:
            self.rollback()
            raise

    def rollback(self):
        if self.candidate is None:
            return
        if self.before is not None:
            if self.old is None:
                # Linking may fail after objects.new and before _link_child returns.
                child = self.decal
                if child is None and self.candidate.users:
                    child = next((obj for obj in bpy.data.objects if obj.data == self.candidate), None)
                if child is not None:
                    bpy.data.objects.remove(child, do_unlink=True)
            else:
                self.decal.data = self.old
                for key, value in self.before.items():
                    if value is None:
                        if key in self.decal:
                            del self.decal[key]
                    elif self.decal.get(key) != value:
                        self.decal[key] = value
        if not self.candidate.users:
            bpy.data.meshes.remove(self.candidate)
        if self.created_material is not None and not self.created_material.users:
            bpy.data.materials.remove(self.created_material)
        self.candidate = None

    def finish(self):
        if self.candidate is None:
            return
        if self.before is None:
            self.rollback()
            return
        # Other participants have committed. Cleanup cannot turn this into a cancellation.
        try:
            if self.old is not None and not self.old.users:
                name = self.old.name
                bpy.data.meshes.remove(self.old)
                self.candidate.name = name
        except RuntimeError as exc:
            self.warnings.append(f"REBIND_MESH_CLEANUP {exc}")
        self.candidate = None
