"""BATCH_HANDLE_NATIVE_V1: the `GeometryBatchV1` of a fused tail whose records stay native rows (`_core.BatchHandle`, `batch_handle.rs`) until something asks.

The batch is an instance of a subclass of `GeometryBatchV1` named as it is (the canonical codec names a record by `type(value).__name__`). Its scalar fields are set;
its six record fields (`RECORD_FIELDS`) are built by the handle at the first read of any of them, all six at once, and are then the objects the records of the call
always were (`project` in `assemble_hot.rs`: values, sharing, order). The native readers of the worker read the handle and build nothing: `batch_checks`,
`domain_view_bytes`, the arrays of the drag certificate, the sorted keys the certificate's slope memory replays, the counts of the empty-batch check, the
counters of the batch's shape (`shape_counters`) and the vertices of the offset normals (`vertex_views`). What they replace of the kernel is pinned by digest
(`materialize_hot_op.HANDLE_FUNCTIONS`): a kernel that moved any of it gets plain batches (`handle_verdict`). The counts, the shape counters, the sorted keys and the
mesh come with the handle out of the tail's crossing (`facts`, TAIL_READERS_NATIVE_V1: `BatchHandle::facts`), so those readers do not cross again; without
them (an older wheel) each asks the handle.

Any other reader reads the fields as before and meets the plain batch: `__class__` is `GeometryBatchV1`, so `dataclasses.replace` (the sealed batch of the cold
path) and a constructor call make a plain one, and pickle writes the plain batch's bytes; the codec writes `plain()` (the class is registered with it,
`codec.register_plain_form`), copying gives `plain()`, and the native packer packs `plain()` wherever the batch sits in the graph (`__cftuv_plain_form__`,
`graph_pack.rs`). `plain()` is one object per batch, so a batch met twice is packed and pickled as one object met twice.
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
    """The subclass of `GeometryBatchV1` (made once per process, from the kernel's live class), registered with the kernel's writer as a plain form."""

    if _CLASS:
        return _CLASS[0]
    import dataclasses

    from cftuv_envelope import codec
    from cftuv_envelope.contracts.geometry_batch import GeometryBatchV1 as Plain

    names = tuple(item.name for item in dataclasses.fields(Plain))

    class GeometryBatchV1(Plain):
        __slots__ = ("_native_handle", "_native_facts", "_plain")
        #: the class the native packer packs instead (`plain()`), wherever the batch sits in the graph
        __cftuv_plain_form__ = Plain

        def __new__(cls, *args, **kwargs):
            # a constructor call (no handle to read) makes the plain batch
            return Plain(*args, **kwargs)

        @property
        def __class__(self):
            # `dataclasses.replace` builds `obj.__class__(...)` and pickle checks `obj.__class__` against the class of the reduction: both meet the plain class
            return Plain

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

                facts = facts_of(self)
                materialized_buffers.remember(self, handle.mesh() if facts is None else facts[4])
                return object.__getattribute__(self, name)
            raise AttributeError(f"'GeometryBatchV1' object has no attribute {name!r}")

        def __eq__(self, other):
            if isinstance(other, Plain):
                return tuple(getattr(self, name) for name in names) == tuple(getattr(other, name) for name in names)
            return NotImplemented

        __hash__ = Plain.__hash__

        def plain(self):
            """The plain `GeometryBatchV1` of the same fields (the records built, the same objects); one object per batch."""

            try:
                return object.__getattribute__(self, "_plain")
            except AttributeError:
                pass
            found = object.__new__(Plain)
            for name in names:
                object.__setattr__(found, name, getattr(self, name))
            object.__setattr__(self, "_plain", found)
            return found

        def __reduce_ex__(self, protocol):
            # the plain batch's reduction as it is: with `__class__` the plain class, pickle writes the bytes of the plain batch
            return self.plain().__reduce_ex__(protocol)

        def __copy__(self):
            return self.plain()

        def __deepcopy__(self, memo):
            import copy

            return copy.deepcopy(self.plain(), memo)

        def native_counts(self) -> tuple:
            """`(faces, vertices)`: the numbers of the records, from the handle when the records are not built."""

            facts = facts_of(self)
            if facts is not None:
                return facts[0], facts[1]
            handle = handle_of(self)
            return (len(self.faces), len(self.vertices)) if handle is None else tuple(handle.counts())

        def shape_counters(self) -> tuple:
            """`audit.batch_shape_counters(self)`: counted on the handle's rows (`SHAPE_COUNTERS`, its names in its order; the handle verdict pins the oracle, so a
            moved oracle is a plain batch) - by the tail (`facts`), or by the handle while the records are not built; the oracle on the records otherwise."""

            facts = facts_of(self)
            if facts is not None:
                counts = facts[2]
            else:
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
    codec.register_plain_form(GeometryBatchV1, Plain)
    _CLASS.append(GeometryBatchV1)
    return GeometryBatchV1


def lazy(handle, facts, scalars: dict):
    """A batch of the handle's records with the scalar fields `scalars` (every field of `GeometryBatchV1` but `RECORD_FIELDS`); `facts` - `BatchHandle::facts`
    from the tail's crossing (TAIL_READERS_NATIVE_V1), or `None`."""

    found = object.__new__(lazy_class())
    for name, value in scalars.items():
        object.__setattr__(found, name, value)
    object.__setattr__(found, "_native_handle", handle)
    if facts is not None:
        object.__setattr__(found, "_native_facts", facts)
    return found


def handle_of(batch):
    """The handle of a batch whose records are native rows (`None`: any other batch)."""

    if not _CLASS or type(batch) is not _CLASS[0]:
        return None
    try:
        return object.__getattribute__(batch, "_native_handle")
    except AttributeError:
        return None


def facts_of(batch):
    """`(faces, vertices, shape counts | None, sorted keys, mesh | None)` the tail answered with the handle of a batch (TAIL_READERS_NATIVE_V1); `None`: any other
    batch, or a handle without them."""

    if not _CLASS or type(batch) is not _CLASS[0]:
        return None
    try:
        return object.__getattribute__(batch, "_native_facts")
    except AttributeError:
        return None


def sorted_keys(batch):
    """The vertex keys of a batch in the order of `parametric._sorted_vertices` (a tuple from the tail, a list otherwise)."""

    facts = facts_of(batch)
    if facts is not None:
        return facts[3]
    handle = handle_of(batch)
    if handle is not None:
        return handle.sorted_keys()
    from cftuv_envelope.materialize import parametric

    return [vertex.vert_key.value for vertex in parametric._sorted_vertices(batch)]
