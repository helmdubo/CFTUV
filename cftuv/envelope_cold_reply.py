"""Lossless transport of large cold worker answers across the local pool pipe."""

import pickle
import zlib

# Compress only substantial cold answers. A single oversized domain keeps the
# ordinary frame path and never allocates an unbounded decoder buffer.
_MIN_COLD_REPLY = 16 * 1024
_MAX_COLD_REPLY = 32 * 1024 * 1024


def _unpack_cold_reply(size, compressed):
    if not _MIN_COLD_REPLY <= size <= _MAX_COLD_REPLY:
        raise ValueError("COLD_REPLY_DECODE_SIZE")
    decoder = zlib.decompressobj()
    payload = decoder.decompress(compressed, size + 1)
    if len(payload) != size or not decoder.eof or decoder.unused_data:
        raise ValueError("COLD_REPLY_DECODE_INVALID")
    return pickle.loads(payload)


class _PackedColdReply:
    def __init__(self, size, compressed):
        self.size, self.compressed = size, compressed

    def __reduce__(self):
        return _unpack_cold_reply, (self.size, self.compressed)


def cold_reply_payload(payload):
    if _MIN_COLD_REPLY <= len(payload) <= _MAX_COLD_REPLY:
        compressed = zlib.compress(payload, level=1)
        if len(compressed) + 256 < len(payload):
            return pickle.dumps(_PackedColdReply(len(payload), compressed), protocol=5)
    return payload
