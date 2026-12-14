"""Нажатие «Build Decal Mesh» по выделенным граням бевела (BEVEL_FACES_INWARD_OUTWARD_V1): чтение bmesh и пакет анализа.

Решения принимает `bevel_faces` (чистый Python); здесь только Blender:
- локальный вид меша вокруг выделения (циклы граней, координаты, номера рёбер, атрибут Face Strength);
- пакет анализа ПОДМНОЖЕСТВА граней (`build_analysis_bundle(bm, scope, ...)`): грань вне анализа для него не существует, и граница
  выделения становится открытой границей меша (`_neighbor_for_side` даёт MESH_BORDER) - «как будто другой части нет»;
- разрез «узел | полоса» INWARD (BEVEL_NODE_STRIP_SPLIT_V1) - флаги шва на рёбрах разреза ТОЛЬКО на время анализа, в `finally`
  возвращаются прежние значения. Тот же приём, что у самого анализа (`analysis_classification._unwrap_patch_faces_for_loop_classification`
  гасит швы на время развёртки): копия bmesh не годится, потому что анализ многопетлевого патча разворачивает ИМЕННО edit-mesh объекта;
- отпечаток анализа - отпечаток меша плюс сторона, грани и разрез (`scope_digest`): кэши сессии не путают его с нажатием по рёбрам,
  а живая ширина сверяет с мешем ОТПЕЧАТОК МЕША (`mesh_digest` записи кнопки).
Путь по рёбрам сюда не заходит и не меняется.

Кнопка «Select Bevel Faces» (BEVEL_SELECT_FACES_V1): вид всего меша в координатах мира с выделенными гранями (`read_mesh_view`,
семена BEVEL_SELECT_SEED_V1) и запись предложенного выделения граней (`apply_face_selection`); что выделять, решают
`bevel_faces.select_bevel_faces` (весь меш) и `bevel_seed.select_from_seeds` (группа выделенных граней).
"""

from __future__ import annotations

from dataclasses import dataclass, replace

from .bevel_faces import (
    BEVEL_FACES_NO_SOURCE,
    BOTH,
    FACE_STRENGTH_ATTRIBUTE,
    INWARD,
    OUTWARD,
    STRIP_BOUNDARIES,
    BevelFacesPlanV1,
    BevelFacesViewV1,
    BevelMeshViewV1,
    scope_digest,
)
from .bevel_copy import BevelCopySpecV1, copy_spec
from .bevel_patch_split import (
    BOTH_PATCH_SPLIT_NO_CUT,
    SPLIT_ISOLATE_OUTCOMES,
    SPLIT_MAX_ROUNDS,
    SPLIT_TRIGGER_OUTCOMES,
    isolating_cut,
    named_faces,
    overlap_pair,
    patch_cut,
)
from .surface_ir import SourceRevision

FACE_SIDE_ITEMS = (
    (BOTH, "Cover Faces", "Cover selected bevel faces and weld them to the decal growing outward from their perimeter"),
    (INWARD, "Inward", "Selected bevel faces: every strip and node is filled from its whole boundary inward, as if the other faces were absent"),
    (OUTWARD, "Outward", "Faces around the selection: the edges the selected bevel faces leave are the sources, as if the selection were absent"),
    (STRIP_BOUNDARIES, "Strip Borders", "Grow on both sides of strip rails and turn across junction corners. Strip-to-junction contacts never start a front"),
)


class BevelFacesRefused(RuntimeError):
    """Нажатие по граням отказано по имени (`outcome`): меш декали не тронут."""

    def __init__(self, outcome: str, detail: str):
        self.outcome = outcome
        super().__init__(f"{outcome}: {detail}")


def face_side_of(context, mesh_settings) -> str | None:
    """Сторона нажатия по граням либо `None` (путь по рёбрам): только режим выделения граней без режима рёбер."""

    mode = tuple(context.tool_settings.mesh_select_mode)
    if mode[1] or not mode[2]:
        return None
    return str(getattr(mesh_settings, "face_side", BOTH))


def read_view(bm, *, face_ids=None) -> BevelFacesViewV1:
    """Выделенные грани, их соседи по рёбрам, координаты, номера рёбер выделенных граней и Face Strength выделенных граней."""

    bm.faces.ensure_lookup_table()
    selected = [face for face in bm.faces if (face.select and not face.hide if face_ids is None else face.index in face_ids)]
    faces: dict[int, tuple[int, ...]] = {}
    edge_ids = {}
    for face in selected:
        for edge in face.edges:
            edge_ids[frozenset(int(vertex.index) for vertex in edge.verts)] = int(edge.index)
            for linked in edge.link_faces:
                if int(linked.index) not in faces:
                    faces[int(linked.index)] = tuple(int(loop.vert.index) for loop in linked.loops)
    bm.verts.ensure_lookup_table()
    coords = {
        index: tuple(float(value) for value in bm.verts[index].co)
        for cycle in faces.values()
        for index in cycle
    }
    layer = bm.faces.layers.int.get(FACE_STRENGTH_ATTRIBUTE)
    strength = None if layer is None else {int(face.index): int(face[layer]) for face in selected}
    return BevelFacesViewV1(coords, faces, frozenset(int(face.index) for face in selected), edge_ids, strength)


@dataclass(frozen=True, slots=True)
class FaceBuildV1:
    """Нажатие по граням: план, отпечаток меша, отпечаток анализа и копия граней бевела (только BOTH, `bevel_copy.copy_spec`)."""

    plan: BevelFacesPlanV1
    mesh_revision: SourceRevision
    revision: SourceRevision
    copy: BevelCopySpecV1 | None = None
    buffers: object = None

    def build_bundle(self, bm, obj):
        """Пакет анализа граней `scope`; рёбра разреза - швы только на время анализа."""

        from .analysis import build_analysis_bundle

        bm.edges.ensure_lookup_table()
        edges = [bm.edges[index] for index in sorted(self.plan.cut_edges)]
        previous = [bool(edge.seam) for edge in edges]
        try:
            for edge in edges:
                edge.seam = True
            return build_analysis_bundle(bm, self.plan.scope, obj, self.revision)
        finally:
            for edge, seam in zip(edges, previous):
                edge.seam = seam
            if edges and getattr(obj, "mode", "") == "EDIT":
                import bmesh

                bmesh.update_edit_mesh(obj.data)  # анализ многопетлевого патча сбрасывал edit-mesh с разрезом: сброс без него

    def with_cuts(self, cuts) -> "FaceBuildV1":
        """То же нажатие с добавленными рёбрами разреза (BOTH_PATCH_SPLIT_V1): разрез входит в отпечаток анализа (`scope_digest`)."""

        plan = replace(self.plan, cut_edges=self.plan.cut_edges | frozenset(cuts))
        revision = SourceRevision(source_name=self.mesh_revision.source_name, digest=scope_digest(self.mesh_revision.digest, plan))
        return replace(self, plan=plan, revision=revision)

    def sources(self, bundle) -> frozenset[int]:
        """Рёбра-источники: OUTWARD и BOTH - рёбра, которые оставляет выделение; INWARD - вся граница каждого патча анализа."""

        if self.plan.strip_sides_only or self.plan.side in (OUTWARD, BOTH, STRIP_BOUNDARIES):
            found = self.plan.outward_sources
        else:
            found = frozenset(
                int(edge_id)
                for node in bundle.patch_graph.nodes.values()
                for loop in node.boundary_loops
                for chain in loop.chains
                for edge_id in chain.edge_indices
            )
        if not found:
            raise BevelFacesRefused(BEVEL_FACES_NO_SOURCE, "the analysed faces have no boundary edge")
        return found


@dataclass(frozen=True, slots=True)
class PatchSplitV1:
    """Итог разреза отказанных патчей Both (BOTH_PATCH_SPLIT_V1): разрезанные патчи, их куски в последнем пакете, раунды, отказы кусков
    по имени исхода, патчи без хорды (`BOTH_PATCH_SPLIT_NO_CUT`) и рёбра разреза."""

    patches: int
    pieces: int
    rounds: int
    refused: tuple[tuple[str, int], ...]
    no_cut: int
    cut_edges: int


def _patch_faces(bm, matrix_world, face_ids):
    """Циклы вершин граней патча и координаты их вершин в мире (длины хорды и площади - метры сцены)."""

    bm.faces.ensure_lookup_table()
    bm.verts.ensure_lookup_table()
    faces = {int(index): tuple(int(vertex.index) for vertex in bm.faces[index].verts) for index in face_ids}
    coords = {vertex: tuple(float(value) for value in matrix_world @ bm.verts[vertex].co) for cycle in faces.values() for vertex in cycle}
    return faces, coords


def _round_cuts(bm, obj, bundle, run, origin: list, edge_ids: dict) -> tuple[set[int], int]:
    """Рёбра разреза всех патчей прогона, отказанных исходом из `SPLIT_TRIGGER_OUTCOMES` (хорда) либо `SPLIT_ISOLATE_OUTCOMES` (контур
    названных граней, BOTH_PATCH_ISOLATE_V1), и число патчей, которые резать нечем; `origin` - грани исходных разрезанных патчей (дополняется)."""

    cuts, no_cut, triangle_faces = set(), 0, None
    for item in sorted(run.results, key=lambda result: result.patch_id):
        if item.outcome not in SPLIT_TRIGGER_OUTCOMES and item.outcome not in SPLIT_ISOLATE_OUTCOMES:
            continue
        face_ids = frozenset(int(index) for index in bundle.patch_graph.nodes[item.patch_id].face_indices)
        faces, coords = _patch_faces(bm, obj.matrix_world, face_ids)
        if item.outcome in SPLIT_ISOLATE_OUTCOMES:
            if triangle_faces is None:
                triangle_faces = {int(triangle.triangle_id): int(triangle.source_face_id) for triangle in bundle.patch_surface.triangles}
            chord = isolating_cut(faces, named_faces(item.outcome, item.detail, triangle_faces))
        else:
            chord = patch_cut(faces, coords, overlap_pair(item.detail))
        if not chord and item.outcome in SPLIT_ISOLATE_OUTCOMES and face_ids <= named_faces(item.outcome, item.detail, triangle_faces):
            continue  # кусок - уже одна названная грань: его отказ назван в счёте кусков, резать дальше нечего и незачем
        if not chord:
            no_cut += 1
            print(f"[CFTUV][BevelFaces] {BOTH_PATCH_SPLIT_NO_CUT}: patch {item.patch_id} ({len(face_ids)} faces, {item.outcome})", flush=True)
            continue
        if not any(face_ids <= known for known in origin):
            origin.append(face_ids)
        if not edge_ids:
            bm.edges.ensure_lookup_table()
            edge_ids.update((frozenset(int(vertex.index) for vertex in edge.verts), int(edge.index)) for edge in bm.edges)
        cuts.update(edge_ids[frozenset(pair)] for pair in chord)
    return cuts, no_cut


def split_refused_patches(face_build: FaceBuildV1, bm, obj, bundle, selected, run, analyse):
    """BOTH_PATCH_SPLIT_V1: патч внешней части Both, отказанный исходом из `SPLIT_TRIGGER_OUTCOMES`, режется хордой (`patch_cut`), из
    `SPLIT_ISOLATE_OUTCOMES` - по контуру названных граней (`isolating_cut`, BOTH_PATCH_ISOLATE_V1), пакет
    пересобирается и прогон повторяется (`analyse(face_build) -> (bundle, selected, run)`), пока отказанные куски есть, хорда находится и
    раундов не больше `SPLIT_MAX_ROUNDS`. Возвращает `(face_build, bundle, selected, run, PatchSplitV1 | None)`; `None` - ни один патч не
    разрезан (нажатие прежнее побитово, кроме строки `BOTH_PATCH_SPLIT_NO_CUT`)."""

    origin: list[frozenset[int]] = []
    edge_ids: dict = {}
    rounds = no_cut = 0
    while rounds < SPLIT_MAX_ROUNDS:
        cuts, missing = _round_cuts(bm, obj, bundle, run, origin, edge_ids)
        no_cut += missing
        if not cuts:
            break
        rounds += 1
        face_build = face_build.with_cuts(cuts)
        bundle, selected, run = analyse(face_build)
    if not origin:
        return face_build, bundle, selected, run, None
    pieces = {
        patch_id
        for patch_id, node in bundle.patch_graph.nodes.items()
        if any(frozenset(int(index) for index in node.face_indices) <= faces for faces in origin)
    }
    refused: dict[str, int] = {}
    for item in run.results:
        if item.patch_id in pieces and not item.is_materialized:
            refused[item.outcome] = refused.get(item.outcome, 0) + 1
    split = PatchSplitV1(len(origin), len(pieces), rounds, tuple(sorted(refused.items())), no_cut, len(face_build.plan.cut_edges))
    return face_build, bundle, selected, run, split


def plan_face_build(bm, obj, side: str, *, strip_sides_only=False, selected_faces=None) -> FaceBuildV1:
    """План нажатия, отпечаток меша (тот же, что у нажатия по рёбрам) и отпечаток анализа; отказ плана - `BevelFacesRefused`."""

    from .bevel_native import face_plan

    try:
        plan, buffers, digest = face_plan(
            obj, side, revision=True, strip_sides_only=strip_sides_only, selected_faces=selected_faces,
        )
    except (RuntimeError, ValueError) as exc:
        raise BevelFacesRefused(str(exc).split()[0], str(exc)) from exc
    if plan.refusal:
        raise BevelFacesRefused(plan.refusal, plan.detail)
    if plan.side == STRIP_BOUNDARIES:
        digest, effective = digest
    else:
        effective = scope_digest(digest, plan)
    mesh_revision = SourceRevision(source_name=buffers.source_name, digest=digest)
    revision = SourceRevision(source_name=buffers.source_name, digest=effective)
    copy = None
    if plan.side == BOTH:
        rails = plan.outward_sources if plan.strip_sides_only else None
        copy = copy_spec(read_view(bm, face_ids=plan.selected), plan.split, source_edges=rails)
    return FaceBuildV1(plan, mesh_revision, revision, copy, buffers)


def read_mesh_view(bm, matrix_world) -> BevelMeshViewV1:
    """Все грани меша, координаты вершин в мире (ширина бевела - метры сцены), Face Strength всех граней либо `None` и выделенные
    грани (семена).

    Номера элементов обновляются (`index_update`): после правки топологии в Edit Mode они бывают устаревшими, а выделение пишется
    по тем же номерам. Меш не меняется.
    """

    bm.verts.index_update()
    bm.faces.index_update()
    coords = {int(vertex.index): tuple(float(value) for value in matrix_world @ vertex.co) for vertex in bm.verts}
    faces = {int(face.index): tuple(int(vertex.index) for vertex in face.verts) for face in bm.faces}
    layer = bm.faces.layers.int.get(FACE_STRENGTH_ATTRIBUTE)
    strength = None if layer is None else {int(face.index): int(face[layer]) for face in bm.faces}
    return BevelMeshViewV1(coords, faces, strength, frozenset(int(face.index) for face in bm.faces if face.select))


def apply_face_selection(bm, face_ids, extend: bool) -> None:
    """Выделение граней `face_ids` (номера `read_mesh_view`) в режиме граней: заменяет выделение либо добавляет к нему."""

    bm.select_mode = {"FACE"}
    if not extend:
        for element in (*bm.faces, *bm.edges, *bm.verts):
            element.select = False
    bm.faces.ensure_lookup_table()
    for index in sorted(face_ids):
        bm.faces[index].select_set(True)
    bm.select_flush_mode()


def restore_face_selection(obj, face_ids) -> None:
    """Выделение граней владельца после анализа (анализ многопетлевого патча переставлял выделение)."""

    import bmesh
    import bpy

    if obj is None or obj.name not in bpy.data.objects or obj.mode != "EDIT":
        return
    wanted = {int(index) for index in face_ids}
    bm = bmesh.from_edit_mesh(obj.data)
    for element in (*bm.faces, *bm.edges, *bm.verts):
        element.select = False
    for face in bm.faces:
        if int(face.index) in wanted:
            face.select = True
    bm.select_flush_mode()
    bmesh.update_edit_mesh(obj.data)


__all__ = (
    "BevelFacesRefused",
    "FACE_SIDE_ITEMS",
    "FaceBuildV1",
    "PatchSplitV1",
    "apply_face_selection",
    "face_side_of",
    "plan_face_build",
    "read_mesh_view",
    "read_view",
    "restore_face_selection",
    "split_refused_patches",
)
