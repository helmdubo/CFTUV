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
        found = entries.get(id(batch.faces))
        if found is not None and found[0] is batch.faces and found[1] is batch.vertices:
            return found[2]
    return None
