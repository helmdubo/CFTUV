"""Плоский вход контуров при начале протяжки и неизменяемые линии для оверлея."""

from __future__ import annotations

from struct import Struct

from . import envelope_width_preview as preview


_COUNT = Struct("<Q")
_FACE = Struct("<qqQ7d")
_POINT = Struct("<q3d")
_EDGE = Struct("<qQ")
_ID = Struct("<q")
_RUN = Struct("<q?Q")
_SIDE = Struct("<q6dB??")
_RAY = Struct("<qqq8d")
_XYZ = Struct("<3d")


def seed_contour(inputs) -> tuple | None:
    """Входы уже построенных вееров. Длина луча и первый выход остаются исходными."""

    if not isinstance(inputs, preview.PreviewInputsV1):
        return None
    data = bytearray(_COUNT.pack(len(inputs.faces)))
    put = data.extend

    def ray(item):
        reach, edge, neighbour = item.exit
        put(_RAY.pack(item.face_id, edge, neighbour, *item.origin, *item.direction, item.scale, reach))

    for number, face in inputs.faces.items():
        put(_FACE.pack(number, face.patch_id, len(face.points), *face.normal, *face.centroid, face.size))
        for edge, point in zip(face.edge_ids, face.points, strict=True):
            put(_POINT.pack(edge, *point))
    put(_COUNT.pack(len(inputs.edge_faces)))
    for edge, owners in inputs.edge_faces.items():
        put(_EDGE.pack(edge, len(owners)))
        for owner in owners:
            put(_ID.pack(owner))
    put(_COUNT.pack(len(inputs.runs)))
    for run in inputs.runs:
        put(_RUN.pack(run.patch_id, run.closed, len(run.sides)))
        for side, corner in zip(run.sides, run.corners, strict=True):
            rays = () if corner is None else corner.rays
            put(_SIDE.pack(side.face_id, *side.start, *side.end, len(rays), bool(corner and corner.limited), bool(corner and corner.gentle)))
            for item in rays:
                ray(item)
        if not run.closed:
            for item in run.ends:
                data.append(int(item is not None))
                if item is not None:
                    ray(item)
    return bytes(data), inputs.outcomes, preview.MARCH_STEP_LIMIT, preview.STRAIGHT_SINE


class _Polylines:
    """Чтение по строкам для диагностики. Для отрисовки создаётся один массив концов отрезков."""

    __slots__ = ("_starts", "_points")

    def __init__(self, starts, points):
        self._starts = memoryview(starts).cast("Q")
        self._points = memoryview(points)

    def __len__(self):
        return len(self._starts) - 1

    def __getitem__(self, index):
        if isinstance(index, slice):
            return tuple(self[i] for i in range(*index.indices(len(self))))
        if index < 0:
            index += len(self)
        if index < 0 or index >= len(self):
            raise IndexError(index)
        start, end = self._starts[index : index + 2]
        return tuple(_XYZ.iter_unpack(self._points[start * _XYZ.size : end * _XYZ.size]))

    def __eq__(self, other):
        if isinstance(other, _Polylines):
            return self._starts == other._starts and self._points == other._points
        return tuple(self) == other

    def segments(self):
        import numpy as np

        points = np.frombuffer(self._points, dtype="<f8").reshape(-1, 3)
        starts = np.frombuffer(self._starts, dtype="<u8")
        # У внутренней вершины два вхождения, у крайних по одному.
        repeats = np.full(len(points), 2, dtype=np.intp)
        repeats[starts[:-1]] = 1
        repeats[starts[1:] - 1] = 1
        return np.repeat(points.astype(np.float32), repeats, axis=0)


def from_native(data) -> preview.WidthPreviewV1:
    width, lift, starts, points, counts, original, seconds = data
    names = (
        preview.OUTCOME_CLIPPED,
        preview.OUTCOME_MITRE_LIMITED,
        preview.OUTCOME_STEP_LIMIT,
        preview.OUTCOME_FOLDS_BACK,
        preview.PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1,
    )
    outcomes = tuple(item for item in (*zip(names, counts, strict=True), *original) if item[1])
    return preview.WidthPreviewV1(preview.PREVIEW_BINARY64_V1, width, lift, _Polylines(starts, points), outcomes, seconds)
