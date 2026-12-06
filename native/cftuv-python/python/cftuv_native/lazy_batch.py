"""BATCH_HANDLE_NATIVE_V1: the `GeometryBatchV1` of a fused tail whose records stay native rows (`_core.BatchHandle`, `batch_handle.rs`) until something asks.

The batch is an instance of a subclass of `GeometryBatchV1` named as it is (the canonical codec names a record by `type(value).__name__`). Its scalar fields are set;
its six record fields (`RECORD_FIELDS`) are built by the handle at the first read of any of them, all six at once, and are then the objects the records of the call
always were (`project` in `assemble_hot.rs`: values, sharing, order). The native readers of the worker read the handle and build nothing: `batch_checks`,
`domain_view_bytes`, the arrays of the drag certificate, the sorted keys the certificate's slope memory replays, the counts of the empty-batch check, the
counters of the batch's shape (`shape_counters`) and the vertices of the offset normals (`vertex_views`). Any other reader reads the fields as before: equality, hashing, `repr`, `dataclasses.replace`, the codec (which writes `plain`). Pickling,
copying and packing (`plain`) give a plain `GeometryBatchV1`, so the subclass never leaves the process.
"""

from __future__ import annotations

#: The record fields the handle builds, in the order of its `records()`.
RECORD_FIELDS = ("vertices", "faces", "station_facts", "semantic_regions", "boundary_chains", "interface_chains")

#: The names of `audit.batch_shape_counters` in its order, the numbers of `BatchHandle.shape_counts`.
SHAPE_COUNTERS = (
    "MATERIALIZE_TRIANGLES", "MATERIALIZE_FACES_EMITTED", "MATERIALIZE_QUADS", "MATERIALIZE_VERTICES", "MATERIALIZE_REGIONS", "MATERIALIZE_STATION_FACTS",
    "MATERIALIZE_STATION_CONSTANT_S", "MATERIALIZE_BOUNDARY_CHAINS", "MATERIALIZE_INTERFACE_CHAINS",
)

_CLASS: list = []


class _KeyView:
    """`vert_key` of a vertex view: what `offset_normals` reads of a `VertexKey` (`value`)."""

    __slots__ = ("value",)

    def __init__(self, value: str) -> None:
        self.value = value


class _VertexView:
    """A vertex of the batch as `offset_normals` reads it (`vert_key.value`, `position`), without its record."""

    __slots__ = ("vert_key", "position")

    def __init__(self, key: str, position) -> None:
        self.vert_key = _KeyView(key)
        self.position = position


def lazy_class():
    """The subclass of `GeometryBatchV1` (made once per process, from the kernel's live class)."""

    if _CLASS:
        return _CLASS[0]
    import dataclasses

    from cftuv_envelope.contracts.geometry_batch import GeometryBatchV1 as Plain

    names = tuple(item.name for item in dataclasses.fields(Plain))

    class GeometryBatchV1(Plain):
        __slots__ = ("_native_handle",)

        def __getattr__(self, name):
            if name in RECORD_FIELDS:
                try:
                    handle = object.__getattribute__(self, "_native_handle")
                except AttributeError:
                    raise AttributeError(name) from None
                for field, value in zip(RECORD_FIELDS, handle.records()):
                    object.__setattr__(self, field, value)
                # the mesh of the records, for a copy that shares them (`dataclasses.replace`: the sealed batch has no handle), kept as a plain batch's is
                from . import materialized_buffers

                materialized_buffers.remember(self, handle.mesh())
                return object.__getattribute__(self, name)
            raise AttributeError(f"'GeometryBatchV1' object has no attribute {name!r}")

        def __eq__(self, other):
            if isinstance(other, Plain):
                return tuple(getattr(self, name) for name in names) == tuple(getattr(other, name) for name in names)
            return NotImplemented

        __hash__ = Plain.__hash__

        def plain(self):
            """The plain `GeometryBatchV1` of the same fields (the records built, the same objects)."""

            found = object.__new__(Plain)
            for name in names:
                object.__setattr__(found, name, getattr(self, name))
            return found

        def __reduce_ex__(self, protocol):
            # the plain batch's reduction; `__newobj__` of another class is refused by pickle for this object, so it is spelt as `_reconstructor` (the same
            # `object.__new__(GeometryBatchV1)` and the same state on loading)
            import copyreg

            found = self.plain().__reduce_ex__(protocol)
            if found[0] is copyreg.__newobj__ and len(found[1]) == 1:
                return (copyreg._reconstructor, (found[1][0], object, None), *found[2:])
            return found

        def __copy__(self):
            return self.plain()

        def __deepcopy__(self, memo):
            import copy

            return copy.deepcopy(self.plain(), memo)

        def native_counts(self) -> tuple:
            """`(faces, vertices)`: the numbers of the records, from the handle when the records are not built."""

            handle = handle_of(self)
            return (len(self.faces), len(self.vertices)) if handle is None else tuple(handle.counts())

        def shape_counters(self) -> tuple:
            """`audit.batch_shape_counters(self)`: counted on the handle's rows while the records are not built (`SHAPE_COUNTERS`, its names in its order; the
            fused tail pins the oracle, so a moved oracle is a stale tail and a plain batch); the oracle on the records otherwise."""

            handle = handle_of(self)
            counts = None if handle is None or handle.built() else handle.shape_counts()
            if counts is None:
                from cftuv_envelope.materialize.audit import batch_shape_counters

                return batch_shape_counters(self)
            return tuple(zip(SHAPE_COUNTERS, counts))

        def vertex_views(self):
            """The vertices as `offset_normals` reads them (`vert_key.value`, `position`), in the order of their keys; the records themselves once built."""

            handle = handle_of(self)
            if handle is None or handle.built():
                return self.vertices
            return [_VertexView(key, position) for key, position in handle.sorted_positions()]

    GeometryBatchV1.__qualname__ = "GeometryBatchV1"
    _CLASS.append(GeometryBatchV1)
    return GeometryBatchV1


def lazy(handle, scalars: dict):
    """A batch of the handle's records with the scalar fields `scalars` (every field of `GeometryBatchV1` but `RECORD_FIELDS`)."""

    found = object.__new__(lazy_class())
    for name, value in scalars.items():
        object.__setattr__(found, name, value)
    object.__setattr__(found, "_native_handle", handle)
    return found


def handle_of(batch):
    """The handle of a batch whose records are native rows (`None`: any other batch, or a copy `dataclasses.replace` made)."""

    if not _CLASS or type(batch) is not _CLASS[0]:
        return None
    try:
        return object.__getattribute__(batch, "_native_handle")
    except AttributeError:
        return None


def plain(value):
    """`value` with a batch of native rows at its top (itself, or an item of a tuple) made plain; anything else as it is."""

    if not _CLASS:
        return value
    kind = _CLASS[0]
    if type(value) is kind:
        return value.plain()
    if type(value) is tuple and any(type(item) is kind for item in value):
        return tuple(item.plain() if type(item) is kind else item for item in value)
    return value


def sorted_keys(batch) -> list:
    """The vertex keys of a batch in the order of `parametric._sorted_vertices`."""

    handle = handle_of(batch)
    if handle is not None:
        return handle.sorted_keys()
    from cftuv_envelope.materialize import parametric

    return [vertex.vert_key.value for vertex in parametric._sorted_vertices(batch)]
