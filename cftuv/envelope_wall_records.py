"""Persistent wall ownership. No runtime patch, chain, object name or Blender index is an identity."""

from __future__ import annotations

import hashlib
import json
import math
import struct
from contextlib import suppress
from dataclasses import dataclass

from .envelope_decal_reopen import _checksum, signed_recipe
from .mesh_identity import _hex_digest, _stamp, _validate_keys


RECORDS = ".cftuv_wall_cuts_v1"
FOLLOW = "cftuv_wall_follow_v1"


@dataclass(frozen=True)
class Wall:
    namespace: str
    key: str
    faces: dict
    chains: tuple
    cut: tuple
    sides: tuple
    joints: dict


def describe(plan, index):
    topology = plan.context.topology_snapshot
    patches = sorted(index.patches[pid] for pid in plan.wall_patch_ids)
    key = _checksum(patches)
    faces = {int(fid[1:]): index.faces[fid] for pid in plan.wall_patch_ids
             for fid in topology.patches[pid].source_face_ids}
    chains = tuple(sorted(tuple(sorted(int(e[1:]) for e in topology.chains[c].source_edge_ids))
                          for c in plan.wall_chain_ids))
    cut = tuple(sorted(int(e[1:]) for e in topology.chains[plan.chain_id].source_edge_ids))
    # A wall opening follows the entire physical chain, in both directed uses.
    # Persist the complete edge subset and a digest of each structural side.
    uses = {cid: [] for cid in plan.wall_chain_ids}
    for uid, use in topology.patch_chains.items():
        if use.chain_id in uses:
            uses[use.chain_id].append(_checksum(index.patch_chains[uid]))
    joints = {index.chains[cid]: tuple(sorted(pair)) for cid, pair in uses.items()}
    if (not cut or cut not in chains or len(joints) != len(chains)
            or any(len(pair) != 2 or pair[0] == pair[1] for pair in joints.values())):
        raise ValueError("WALL_CUT_SIDE_INVALID")
    return Wall(index.mesh_id, key, faces, chains, cut, joints[index.chains[plan.chain_id]], joints)


def _check_row(key, row):
    if (not _hex_digest(key) or not _hex_digest(row["uv"])
            or not isinstance(row["layer"], str) or not row["layer"]
            or (row["token"] != "" and not _hex_digest(row["token"]))):
        raise ValueError
    for field in ("faces", "sides"):
        values = row[field]
        if (not isinstance(values, list) or not values or not all(map(_hex_digest, values))
                or values != sorted(set(values))):
            raise ValueError
    joints = row["joints"]
    if (len(row["sides"]) != 2 or not isinstance(joints, list) or len(joints) < 2
            or any(not isinstance(chain, list) or not chain for chain in joints)
            or row["edges"] not in joints):
        raise ValueError
    edges = [edge for chain in joints for edge in chain]
    _validate_keys(row["edges"], "EDGE")
    _validate_keys(edges, "EDGE")
    if (any(a >= b for a, b in edges) or joints != sorted(joints)
            or any(chain != sorted(chain) for chain in joints)):
        raise ValueError


def read_records(mesh, namespace):
    if RECORDS not in mesh:
        return {}
    try:
        data = json.loads(mesh[RECORDS])
        if (data.pop("checksum") != _checksum(data) or type(data["version"]) is not int
                or data["version"] != 1 or data["mesh"] != namespace):
            raise ValueError
        records = data["walls"]
        tokens = set()
        for key, row in records.items():
            _check_row(key, row)
            if row["token"]:
                if row["token"] in tokens:
                    raise ValueError
                tokens.add(row["token"])
        return records
    except (KeyError, TypeError, ValueError, AttributeError, RecursionError) as exc:
        raise ValueError("WALL_CUT_RECORD_INVALID") from exc


def encoded(namespace, records):
    return signed_recipe(dict(version=1, mesh=namespace, walls=records))


def _members(wall):
    return sorted(_checksum(face) for face in wall.faces.values())


def _joint_keys(wall):
    return [[list(edge) for edge in chain] for chain in sorted(wall.joints)]


def uv_digest(bm, wall, ids):
    layer = bm.loops.layers.uv.active
    if layer is None:
        raise ValueError("WALL_CUT_UV_EDITED")
    bm.faces.ensure_lookup_table()
    digest = hashlib.blake2s(digest_size=16)
    for fid, cycle in sorted(wall.faces.items(), key=lambda item: item[1]):
        loops = bm.faces[fid].loops
        by_id = {ids[loop.vert.index]: loop[layer] for loop in loops}
        if len(by_id) != len(cycle) or set(by_id) != set(cycle):
            raise ValueError("WALL_CUT_FACE_CHANGED")
        for vid in cycle:
            value = by_id[vid]
            if not all(math.isfinite(v) for v in value.uv):
                raise ValueError("WALL_CUT_INVALID_UV")
            digest.update(struct.pack("<iff?", vid, *value.uv, value.pin_uv))
    return digest.hexdigest()


def previous_wall(records, wall, bm, ids):
    occupied = set(_members(wall))
    # Flipping or triangulating every face can replace *all* oriented face keys
    # while leaving the physical wall joints intact, even away from the old cut.
    edges = {edge for chain in wall.joints for edge in chain}
    for key, row in records.items():
        if key != wall.key and (occupied.intersection(row["faces"]) or any(
                tuple(edge) in edges for chain in row["joints"] for edge in chain)):
            raise ValueError("WALL_CUT_SCOPE_CHANGED")
    row = records.get(wall.key)
    if row is not None:
        old_cut = tuple(map(tuple, row["edges"]))
        if (row["faces"] != sorted(occupied) or row["joints"] != _joint_keys(wall)
                or tuple(row["sides"]) != wall.joints.get(old_cut)):
            raise ValueError("WALL_CUT_SCOPE_CHANGED")
        layer = bm.loops.layers.uv.active
        if not layer or row["layer"] != layer.name or row["uv"] != uv_digest(bm, wall, ids):
            raise ValueError("WALL_CUT_UV_EDITED")
    return row


def updated(records, wall, bm, ids, binding, token):
    edges = sorted(binding["keys"])
    if binding["domain"] != "EDGE" or wall.joints.get(tuple(map(tuple, edges))) != wall.sides:
        raise ValueError("WALL_CUT_SIDE_INVALID")
    row = dict(faces=_members(wall), edges=edges, sides=list(wall.sides), joints=_joint_keys(wall),
               token=token, layer=bm.loops.layers.uv.active.name, uv=uv_digest(bm, wall, ids))
    return {**records, wall.key: row}


def follow_unwrap(mesh, api, source, home):
    """An accepted unwrap is no edit by hand: the row of a wall that is still the same takes the new map and its UVs.

    Not where the map differs from its home: the wall stands by the hand of the user, and the next cut would undo that."""
    import bmesh

    bm = bmesh.new()
    with suppress(ValueError):  # A damaged record stays as it is, and the press goes on.
        bm.from_mesh(mesh)
        stamp = _stamp(mesh)
        rows, ids = read_records(mesh, stamp.namespace), stamp.ids.tolist()
        layer, written = bm.loops.layers.uv.active, bm.loops.layers.float_vector[home]
        bm.faces.ensure_lookup_table()
        index = api.identify(source, api.passes.run_pass_0(source).topology_snapshot, stamp.namespace, dict(zip(source.vertices, ids)))
        known = {_checksum(cycle): (int(fid[1:]), cycle) for fid, cycle in index.faces.items()}
        for key, row in rows.items():
            faces = dict(known[face] for face in row["faces"] if face in known)
            patches = sorted(patch for patch in index.patches.values() if not set(patch).isdisjoint(faces.values()))
            if key == _checksum(patches) and {tuple(map(tuple, c)) for c in row["joints"]} <= {*index.chains.values()} and all(
                    loop[layer].uv == loop[written].xy for fid in faces for loop in bm.faces[fid].loops):
                row.update(layer=mesh.uv_layers.active.name, uv=uv_digest(bm, Wall(stamp.namespace, key, faces, (), (), (), {}), ids))
        mesh[RECORDS] = encoded(stamp.namespace, rows)
    bm.free()
