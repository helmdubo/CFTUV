"""Bind manual face roles to the indexed mesh that the user marked."""

import hashlib
import struct
from itertools import islice

import numpy as np


PROOF = ".cftuv_bevel_role_proof"


def _signature(source, role_bytes):
    digest = hashlib.blake2s(digest_size=12, person=b"BVROLE01")
    digest.update(struct.pack("<QQQ", source.positions.size // 3, source.edge_vertices.size // 2, source.face_sizes.size))
    for column in (source.edge_vertices, source.face_sizes, source.loop_vertices, role_bytes):
        digest.update(column)
    return struct.unpack("<3i", digest.digest())


def valid_roles(mesh, source, role_bytes):
    if not role_bytes:
        return True
    if len(role_bytes) != source.face_sizes.size * 4:
        return False
    if not np.frombuffer(role_bytes, np.int32).any():
        return True
    return saved_proof(mesh) == _signature(source, role_bytes)


def saved_proof(mesh):
    if mesh.is_editmode:
        import bmesh

        bm = bmesh.from_edit_mesh(mesh)
        layer = bm.verts.layers.int.get(PROOF)
        if layer is None:
            return False
        saved = tuple(v[layer] for v in islice(bm.verts, 3))
    else:
        attr = mesh.attributes.get(PROOF)
        if attr is None or attr.domain != "POINT" or attr.data_type != "INT":
            return False
        saved = tuple(item.value for item in islice(attr.data, 3))
    return saved


def stamp_roles(bm, source, role_bytes):
    # BMesh Undo restores custom data with the roles. Every marked face has at least three vertices.
    proof = bm.verts.layers.int.get(PROOF)
    if proof is None:
        proof = bm.verts.layers.int.new(PROOF)
    for vertex, word in zip(bm.verts, _signature(source, role_bytes)):
        vertex[proof] = word
