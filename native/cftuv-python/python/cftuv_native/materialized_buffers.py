"""Keep assembled vertex and face operands for the lifetime of one product call."""

from contextlib import contextmanager
from contextvars import ContextVar


_active = ContextVar("cftuv_materialized_buffer_scope", default=None)


@contextmanager
def materialized_buffer_scope():
    token = _active.set({})
    try:
        yield
    finally:
        _active.reset(token)


def capture_enabled():
    return _active.get() is not None


def remember(batch, operand):
    entries = _active.get()
    if entries is not None and operand is not None:
        entries[id(batch.faces)] = (batch.faces, batch.vertices, operand)


def materialized_buffer_operand(batch):
    entries = _active.get()
    if entries is not None:
        # BATCH_HANDLE_NATIVE_V1: a batch of native rows carries the mesh its tail captured in its handle (reading its faces would build its records)
        from .lazy_batch import facts_of, handle_of

        facts = facts_of(batch)
        if facts is not None:
            # TAIL_READERS_NATIVE_V1: the mesh came with the handle out of the tail's crossing
            return facts[4]
        handle = handle_of(batch)
        if handle is not None:
            return handle.mesh()
        found = entries.get(id(batch.faces))
        if found is not None and found[0] is batch.faces and found[1] is batch.vertices:
            return found[2]
    return None
