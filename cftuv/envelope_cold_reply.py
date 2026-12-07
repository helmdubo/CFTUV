"""Lossless transport of large cold worker answers across the local pool pipe."""

import pickle

from .envelope_snapshot_handle import reply_fields as snapshot_reply_fields  # noqa: F401 - SNAPSHOT_HANDLE_V1: снапшот холодного ответа байтами

# Compress only substantial cold answers. A single oversized domain keeps the
# ordinary frame path and never allocates an unbounded decoder buffer.
_MIN_COLD_REPLY = 16 * 1024
_MAX_COLD_REPLY = 32 * 1024 * 1024


def native_codec():
    try:
        from cftuv_envelope.backend import _native
    except ImportError:
        return None
    module, _detail = _native()
    pack = getattr(module, "pack_cold_reply_v1", None)
    unpack = getattr(module, "unpack_cold_reply_v1", None)
    return (pack, unpack) if callable(pack) and callable(unpack) else None


def _unpack_cold_reply(size, compressed, checksum):
    if not _MIN_COLD_REPLY <= size <= _MAX_COLD_REPLY:
        raise ValueError("COLD_REPLY_DECODE_SIZE")
    codec = native_codec()
    if codec is None:
        raise ValueError("COLD_REPLY_LZ4_UNAVAILABLE")
    return pickle.loads(codec[1](size, checksum, compressed))



class _PackedColdReply:
    def __init__(self, size, compressed, checksum):
        self.size, self.compressed, self.checksum = size, compressed, checksum

    def __reduce__(self):
        return _unpack_cold_reply, (self.size, self.compressed, self.checksum)


def cold_reply_payload(payload, codec=None):
    if codec is not None and _MIN_COLD_REPLY <= len(payload) <= _MAX_COLD_REPLY:
        checksum, compressed = codec[0](payload)
        if len(compressed) + 256 < len(payload):
            return pickle.dumps(_PackedColdReply(len(payload), compressed, checksum), protocol=5)
    return payload
