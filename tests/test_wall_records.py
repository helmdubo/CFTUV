"""JOIN-1 must recognise a managed belt even if every oriented face key changed."""

from types import SimpleNamespace as NS

import pytest

from cftuv import envelope_wall_records as records


def _belt(cut=0, *, ids=(1, 2, 3, 4), edit="", start=0):
    # Four patches, two quads high, two directed uses per vertical chain.
    topology = NS(patches={}, chains={}, patch_chains={})
    index = NS(mesh_id="a" * 32, patches={}, faces={}, chains={}, patch_chains={})
    for i, x in enumerate(ids):
        y = ids[(i + 1) % 4]
        faces = []
        for a, b in ((x, y), (x + 4, y + 4)):
            if edit == "triangulate":
                faces.extend(((a, b, b + 4), (a, b + 4, a + 4)))
            elif edit == "flip":
                faces.append((a, a + 4, b + 4, b))
            else:
                faces.append((a, b, b + 4, a + 4))
        fids = [f"f{start + len(index.faces) + k}" for k in range(len(faces))]
        index.faces.update(zip(fids, faces))
        index.patches[i] = tuple(faces)
        topology.patches[i] = NS(source_face_ids=fids)
        index.chains[i] = ((x, x + 4), (x + 4, x + 8))
        topology.chains[i] = NS(source_edge_ids=[f"e{start + i}", f"e{start + i + 4}"])
    for i, chain in index.chains.items():
        for k, pid in enumerate((i, (i - 1) % 4)):
            topology.patch_chains[i, k] = NS(chain_id=i)
            anchor = chain[0] if k == 0 else chain[0][::-1]
            index.patch_chains[i, k] = (index.patches[pid], chain, anchor)
    plan = NS(context=NS(topology_snapshot=topology), wall_patch_ids=set(index.patches),
              wall_chain_ids=set(index.chains), chain_id=cut)
    return records.describe(plan, index)


def _load(rows):
    namespace = "a" * 32
    mesh = {records.RECORDS: records.encoded(namespace, rows)}
    return records.read_records(mesh, namespace)


@pytest.fixture
def saved(monkeypatch):
    layer = NS(name="Wall", digest="f" * 32)
    bm = NS(loops=NS(layers=NS(uv=NS(active=layer))))
    monkeypatch.setattr(records, "uv_digest", lambda bm, wall, ids: layer.digest)
    binding = dict(domain="EDGE", keys=[[5, 9], [1, 5]])
    rows = _load(records.updated({}, _belt(), bm, [], binding, "b" * 32))
    return NS(rows=rows, row=rows[_belt().key], bm=bm, layer=layer)


@pytest.mark.parametrize("edit", ["flip", "triangulate"])
def test_retopology_does_not_reset_ownership_after_manual_uv_edit(saved, edit):
    saved.layer.digest = "0" * 32
    changed = _belt(2, edit=edit)
    assert not set(records._members(changed)).intersection(saved.row["faces"])
    with pytest.raises(ValueError, match="WALL_CUT_SCOPE_CHANGED"):
        records.previous_wall(saved.rows, changed, saved.bm, [])


def test_one_surviving_joint_away_from_both_cuts_still_owns_the_scope(saved):
    changed = _belt(3, ids=(21, 22, 3, 24))
    assert set(changed.joints).intersection(_belt().joints) == {((3, 7), (7, 11))}
    with pytest.raises(ValueError, match="WALL_CUT_SCOPE_CHANGED"):
        records.previous_wall(saved.rows, changed, saved.bm, [])


def test_disjoint_belt_with_identical_blender_indices_is_free(saved):
    other = _belt(ids=(21, 22, 23, 24))
    assert other.chains == _belt().chains
    assert records.previous_wall(saved.rows, other, saved.bm, []) is None


def test_new_cut_after_reindex_checks_old_sides_and_all_edges(saved):
    changed = _belt(2, start=65)
    assert changed.sides != _belt().sides and changed.chains != _belt().chains
    assert records.previous_wall(saved.rows, changed, saved.bm, []) is saved.row
    saved.row["sides"] = list(changed.sides)
    with pytest.raises(ValueError, match="WALL_CUT_SCOPE_CHANGED"):
        records.previous_wall(_load(saved.rows), changed, saved.bm, [])


def test_binding_must_cover_the_selected_chain_only(saved):
    for keys in ([[1, 5]], [[1, 5], [2, 6]], [[2, 6], [6, 10]]):
        with pytest.raises(ValueError, match="WALL_CUT_SIDE_INVALID"):
            records.updated({}, _belt(), saved.bm, [], dict(domain="EDGE", keys=keys), "")


@pytest.mark.parametrize(("field", "value"), [
    ("joints", None), ("edges", [[1, 5]]), ("edges", [[True, 5], [5, 9]]),
    ("sides", ["0" * 32] * 2), ("layer", None), ("token", None), ("faces", "f" * 32),
])
def test_incomplete_signed_wall_is_rejected(saved, field, value):
    saved.row[field] = value
    with pytest.raises(ValueError, match="WALL_CUT_RECORD_INVALID"):
        _load(saved.rows)


def test_edge_cannot_belong_to_two_joints(saved):
    saved.row["joints"][2].append([8, 12])
    with pytest.raises(ValueError, match="WALL_CUT_RECORD_INVALID"):
        _load(saved.rows)
