"""HOTSPOT_ISLAND_MARKS_V1 без Blender: выделение -> острова (corner - с соседом по шву), запись v2 (и чтение v1), отображение по островам от
UV ядра (повтор не копит ошибку), правило пары corner и якоря шва, которые переживают пересборку граней с новыми номерами владельцев."""

from __future__ import annotations

import json

import numpy as np
import pytest

from cftuv.hotspot_islands import (
    COUNTER_DROPPED,
    COUNTER_MARK_MISSING,
    COUNTER_MIXED,
    COUNTER_OFF_DEFAULT,
    COUNTER_UNMATCHED,
    GROUP_DOMAIN_SCALE,
    HotspotRecordV2,
    IslandMarkV1,
    anchor_tolerance,
    assign,
    carry_islands,
    chosen_islands,
    code_for,
    decode,
    encode,
    face_groups,
    island_codes,
    NO_MARK,
    loop_next,
    map_islands,
    record_from_json,
    record_of,
    record_to_json,
    paired_corner_groups,
    remap_atlas,
    remember_islands,
    seam_points,
    selection_text,
    strip_border_groups,
    strip_from_atlas,
    unmapped_record,
    unwarp_paired,
)
from cftuv.hotspot_mapping import COUNTER_PAIRS, COUNTER_UNPAIRED, HotspotMappingV1, atlas_uvs, mapping_to_json
from cftuv.hotspot_markup import HotspotMarkV1, HotspotMarkupV1

TRIM = HotspotMarkV1(0, "drips", "trim", 0, 64, 1024, 128, "+y")
CORNER = HotspotMarkV1(1, "edge", "corner", 0, 256, 1024, 96, "+y", 12)
OTHER = HotspotMarkV1(2, "rust", "trim", 0, 384, 1024, 64, "+y")


def _record(default=TRIM, swap=False, islands=()):
    return HotspotRecordV2("Sheet", 1024, 512, code_for(default, swap), (TRIM, CORNER, OTHER), islands)


class _Decal:
    """Декаль из трёх островов: A (домен 3, владелец 0) и B (домен 5, владелец 1) - две стороны шва 0-1-2 (станции навстречу), C (домен 3,
    владелец 4) - полоса на своём шве 40-41-42 без пары. `width` масштабирует внешний ряд (позиции и `u` в единицах ширины), как живая ширина."""

    def __init__(self, width=1.0, owners=(0, 1, 4), order=None):
        a, b, c = owners
        faces = [
            ((0, 1, 11, 10), [(0.0, 0.0), (1.5, 0.0), (1.5, 1.0), (0.0, 1.0)], 3, a),
            ((1, 2, 12, 11), [(1.5, 0.0), (2.5, 0.0), (2.5, 1.0), (1.5, 1.0)], 3, a),
            ((2, 1, 21, 22), [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)], 5, b),
            ((1, 0, 20, 21), [(1.0, 0.0), (2.5, 0.0), (2.5, 1.0), (1.0, 1.0)], 5, b),
            ((40, 41, 51, 50), [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)], 3, c),
            ((41, 42, 52, 51), [(1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0)], 3, c),
        ]
        order = range(len(faces)) if order is None else order
        faces = [faces[index] for index in order]
        self.loop_vertex = np.array([v for face in faces for v in face[0]], dtype=np.int64)
        self.uvs = np.array([uv for face in faces for uv in face[1]], dtype=np.float64) / np.array([width, 1.0])
        self.totals = np.array([len(face[0]) for face in faces], dtype=np.int64)
        self.face_group = face_groups([face[2] for face in faces], [face[3] for face in faces])
        self.loop_group = np.repeat(self.face_group, self.totals)
        positions = np.zeros((64, 3))
        stations = np.array([0.0, 0.6, 1.0])
        positions[0:3, 0] = stations  # шов A/B: от ширины не зависит
        positions[10:13] = np.stack((stations, np.full(3, width), np.zeros(3)), axis=1)  # внешний ряд A (пол)
        positions[20:23] = np.stack((stations, np.zeros(3), np.full(3, width)), axis=1)  # внешний ряд B (стена)
        positions[40:43] = np.stack((stations, np.full(3, -2.0), np.full(3, 0.5)), axis=1)  # шов C
        positions[50:53] = np.stack((stations, np.full(3, -2.0 - width), np.full(3, 0.5)), axis=1)
        self.positions = positions

    def points(self):
        return seam_points(self.uvs[:, 1], self.loop_vertex, loop_next(self.totals), self.loop_group, self.positions)

    def group(self, domain, owner):
        return domain * GROUP_DOMAIN_SCALE + owner


@pytest.fixture
def native_islands():
    from cftuv_envelope.backend import _native

    native, _ = _native()
    if native is None:
        pytest.skip("Rust island connectivity is covered by cftuv-session without PyO3")
    assert native.strip_groups_v1 and native.corner_plan_v1
    return native


def test_strip_border_components_respect_cuts_owners_and_anchor_domains(native_islands):
    # Faces 0, 3, 1 form one arm. Face 2 shares a cut with 1, face 4
    # touches 2 but belongs to another owner, 5 starts another domain.
    group = face_groups([7, 7, 7, 7, 7, 8], [2, 2, 2, 2, 1, 2])
    edges = np.array([[0, 1, 2], [4, 5, 6], [6, 7, 8], [2, 3, 4], [8, 9, 10], [10, 11, 12]])
    seams = np.zeros(13, dtype=bool)
    seams[6] = True
    ids = strip_border_groups(group, np.full(6, 3), edges.ravel(), seams)
    assert ids[0] == ids[3] == ids[1]
    assert len(set(ids)) == 4
    assert ids[4] < ids[0] < ids[5]
    assert np.array_equal(ids // GROUP_DOMAIN_SCALE, group // GROUP_DOMAIN_SCALE)
    seams[6] = False
    assert len(set(strip_border_groups(group, np.full(6, 3), edges.ravel(), seams))) == 3


def test_strip_border_crosses_owners_only_at_a_continuous_three_domain_section(native_islands):
    # The two rails 0 and 1 meet at a shared vertex. Edge 2 crosses the
    # panel, edge 3 separates strip domains, edges 4..7 are free.
    edges = np.array([[0, 2, 4], [2, 1, 5], [3, 0, 6], [1, 3, 7]])
    seams = np.array([True, True] + [False] * 6)

    def groups(domains, rows=edges):
        group = face_groups(domains, np.arange(len(rows)))
        return strip_border_groups(group, np.full(len(rows), 3), rows.ravel(), seams)

    a, b, c, d = groups([4, 4, 7, 8])
    assert a == b and c == d and a != c
    assert len(set(groups([4, 4, 7, 7]))) == 4
    assert len(set(groups([4, 4], edges[:2]))) == 2
    seams[2] = True
    assert len(set(groups([4, 4, 7, 8]))) == 3


def test_codes_carry_mark_and_swap_and_a_trim_mark_has_no_wings():
    assert decode(encode(7, True)) == (7, True) and decode(encode(7, False)) == (7, False)
    assert code_for(TRIM, True) == code_for(TRIM, False) == encode(0, False)
    assert code_for(CORNER, True) == encode(1, True)


def test_the_v1_record_reads_as_v2_without_islands_and_v2_round_trips_with_islands():
    old = mapping_to_json(HotspotMappingV1("Sheet", CORNER, 1024, 512, True))
    record = record_from_json(old)
    assert (record.markup, record.width, record.height, decode(record.default), record.marks, record.islands) == ("Sheet", 1024, 512, (1, True), (CORNER,), ())
    island = IslandMarkV1(3, encode(1, True), ((0.1, 0.2, 0.3), (0.4, 0.5, 0.6)))
    full = _record(islands=(island,))
    again = record_from_json(record_to_json(full))
    assert again == full
    assert json.loads(record_to_json(full))["version"] == 2


@pytest.mark.parametrize(
    "payload",
    [
        "[]",
        json.dumps({"format": "CFTUV_HOTSPOT_MAPPING", "version": 3}),
        json.dumps({"format": "OTHER", "version": 2}),
        record_to_json(HotspotRecordV2("Sheet", 1024, 512, encode(9, False), (TRIM,))),
    ],
    ids=["not-a-dict", "unknown-version", "other-format", "default-not-in-table"],
)
def test_a_record_that_does_not_read_is_a_value_error(payload):
    with pytest.raises(ValueError):
        record_from_json(payload)


def test_a_face_selection_expands_to_its_island_and_a_corner_mark_to_the_seam_partner():
    decal = _Decal()
    one_face = np.zeros(decal.face_group.shape[0], dtype=bool)
    one_face[0] = True
    trim, added = chosen_islands(decal.face_group, one_face, "trim", decal.loop_vertex, decal.loop_group, decal.uvs[:, 1])
    assert trim.tolist() == [decal.group(3, 0)] and added == 0
    corner, added = chosen_islands(decal.face_group, one_face, "corner", decal.loop_vertex, decal.loop_group, decal.uvs[:, 1])
    assert corner.tolist() == [decal.group(3, 0), decal.group(5, 1)] and added == 1
    lonely = np.zeros_like(one_face)
    lonely[5] = True
    alone, added = chosen_islands(decal.face_group, lonely, "corner", decal.loop_vertex, decal.loop_group, decal.uvs[:, 1])
    assert alone.tolist() == [decal.group(3, 4)] and added == 0


def test_one_code_for_the_whole_mesh_is_the_single_mark_mapping_bit_for_bit():
    decal = _Decal()
    record = _record(CORNER)
    codes = np.full(decal.loop_group.shape[0], record.default)
    atlas, counters = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, codes, record)
    expected, numbers = atlas_uvs(decal.uvs, decal.loop_vertex, decal.loop_group, record.mapping(record.default))
    assert np.array_equal(atlas, expected) and counters[COUNTER_PAIRS] == numbers[COUNTER_PAIRS] == 1


def test_islands_map_into_their_own_marks_and_the_corner_pair_meets_on_the_seam():
    decal = _Decal()
    record = _record(TRIM)
    face_code = assign(np.full(decal.face_group.shape[0], record.default), decal.face_group, [decal.group(3, 0), decal.group(5, 1)], code_for(CORNER, False))
    loop_code = np.repeat(face_code, decal.totals)
    atlas, counters = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, loop_code, record)
    pixels = atlas * (1024, 512)
    c_rows = decal.loop_group == decal.group(3, 4)
    alone, _numbers = atlas_uvs(decal.uvs[c_rows], decal.loop_vertex[c_rows], decal.loop_group[c_rows], record.mapping(record.default))
    assert np.array_equal(atlas[c_rows], alone), "a trim island maps as it would alone"
    seam = decal.uvs[:, 1] == 0.0
    assert np.max(np.abs(pixels[seam & ~c_rows, 1] - 304.0)) <= 1e-9, "the corner pair has its seam on the centre line"
    for vertex in (0, 1, 2):
        here = atlas[seam & (decal.loop_vertex == vertex)]
        assert np.max(np.abs(here - here[0])) <= 1e-12
    assert counters[COUNTER_PAIRS] == 1 and counters[COUNTER_UNPAIRED] == 0 and counters[COUNTER_MARK_MISSING] == 0


def test_a_corner_side_whose_partner_has_another_mark_maps_unpaired_and_is_named():
    decal = _Decal()
    record = _record(TRIM)
    face_code = assign(np.full(decal.face_group.shape[0], record.default), decal.face_group, [decal.group(3, 0)], code_for(CORNER, False))
    _atlas, counters = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, np.repeat(face_code, decal.totals), record)
    assert counters[COUNTER_UNPAIRED] == 1 and counters[COUNTER_PAIRS] == 0


def test_a_code_whose_mark_left_the_record_takes_the_default_and_is_counted_per_island():
    decal = _Decal()
    record = _record(TRIM)
    face_code = assign(np.full(decal.face_group.shape[0], record.default), decal.face_group, [decal.group(3, 4)], encode(9, False))
    atlas, counters = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, np.repeat(face_code, decal.totals), record)
    expected, _numbers = atlas_uvs(decal.uvs, decal.loop_vertex, decal.loop_group, record.mapping(record.default))
    assert counters[COUNTER_MARK_MISSING] == 1 and np.array_equal(atlas, expected)


@pytest.mark.parametrize("up", ["+y", "-y", "+x", "-x"])
def test_a_trim_mark_inverts_exactly_back_to_the_kernel_strip_uv(up):
    decal = _Decal()
    mark = HotspotMarkV1(3, "side", "trim", 100, 0, 128, 512, up) if up in ("+x", "-x") else HotspotMarkV1(3, "side", "trim", 0, 100, 1024, 128, up)
    record = HotspotRecordV2("Sheet", 1024, 512, code_for(mark, False), (mark,))
    codes = np.full(decal.loop_group.shape[0], record.default)
    atlas, _ = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, codes, record)
    assert np.max(np.abs(strip_from_atlas(atlas, decal.loop_group, codes, record) - decal.uvs)) <= 1e-12
    single = atlas.astype(np.float32)
    back = strip_from_atlas(single, decal.loop_group, codes, record)
    assert np.all(back[decal.uvs[:, 1] == 0.0, 1] == 0.0), "the float32 seam row snaps to v = 0"


def test_a_corner_mark_inverts_to_the_aligned_frame_with_the_wings_turned_back_and_the_seam_on_zero():
    decal = _Decal()
    for swap in (False, True):
        record = _record(CORNER, swap)
        codes = np.full(decal.loop_group.shape[0], record.default)
        atlas, _ = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, codes, record)
        frame = strip_from_atlas(atlas.astype(np.float32), decal.loop_group, codes, record)
        assert np.max(np.abs(frame[:, 1] - decal.uvs[:, 1])) <= 1e-6, "v of both wings comes back (no mirror: the - wing is turned 180 degrees back)"
        again, _ = map_islands(frame, decal.loop_vertex, decal.loop_group, codes, record)
        residual = float(np.max(np.abs(again - atlas)))
        assert residual <= 1e-6, residual  # выравнивание corner на выровненном along - тождество до float32
        for group in np.unique(decal.loop_group):
            rows = decal.loop_group == group
            slope = np.polyfit(decal.uvs[rows, 0], frame[rows, 0], 1)[0]
            assert slope > 0.0, "the recovered along runs with the kernel u: the texture keeps its orientation"


def test_no_mark_is_the_kernel_strip_uv_and_an_unmapped_decal_maps_only_what_was_applied():
    decal = _Decal()
    record = unmapped_record("Sheet", 1024, 512).with_marks([OTHER])
    codes = np.full(decal.face_group.shape[0], NO_MARK)
    new_codes = assign(codes, decal.face_group, [decal.group(3, 4)], code_for(OTHER, False))
    kernel = decal.uvs.astype(np.float32)
    atlas, counters = remap_atlas(kernel, decal.loop_vertex, decal.loop_group, np.repeat(codes, decal.totals), np.repeat(new_codes, decal.totals), record, record)
    c_rows = decal.loop_group == decal.group(3, 4)
    assert np.array_equal(atlas[~c_rows], kernel[~c_rows]), "islands without a mark keep their kernel UV bit for bit"
    alone, _ = atlas_uvs(decal.uvs[c_rows], decal.loop_vertex[c_rows], decal.loop_group[c_rows], record.mapping(code_for(OTHER, False)))
    assert np.max(np.abs(atlas[c_rows] - alone)) <= 1e-7 and counters[COUNTER_MARK_MISSING] == 0
    assert record_from_json(record_to_json(record)).default == NO_MARK and selection_text(record, [NO_MARK]) == "no mark (kernel strip UV)"


def test_remap_keeps_untouched_islands_bit_for_bit_and_re_maps_a_corner_pair_whose_partner_changed():
    decal = _Decal()
    record = _record(CORNER)
    old = np.full(decal.face_group.shape[0], record.default)
    atlas, _ = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, np.repeat(old, decal.totals), record)
    atlas = atlas.astype(np.float32)
    new = assign(old, decal.face_group, [decal.group(3, 0)], code_for(OTHER, False))
    out, counters = remap_atlas(atlas, decal.loop_vertex, decal.loop_group, np.repeat(old, decal.totals), np.repeat(new, decal.totals), record, record)
    b_rows = decal.loop_group == decal.group(5, 1)
    c_rows = decal.loop_group == decal.group(3, 4)
    assert counters[COUNTER_UNPAIRED] == 2, "B lost its partner; C never had one"
    assert not np.array_equal(out[b_rows], atlas[b_rows]), "the corner partner of a changed island is re-mapped (now unpaired)"
    same = assign(old, decal.face_group, [], 0)
    kept, _ = remap_atlas(atlas, decal.loop_vertex, decal.loop_group, np.repeat(old, decal.totals), np.repeat(same, decal.totals), record, record)
    assert np.array_equal(kept, atlas) and kept[c_rows].dtype == np.float64


def test_fifty_alternating_remaps_drift_less_than_a_thousandth_of_a_pixel():
    """Метка острова A trim <-> corner 50 раз, каждый раз через float32 слоя UV: ошибка против одного отображения от UV ядра."""

    decal = _Decal()
    record = _record(TRIM)
    trim = np.full(decal.face_group.shape[0], record.default)
    corner = assign(trim, decal.face_group, [decal.group(3, 0), decal.group(5, 1)], code_for(CORNER, True))
    loop = lambda codes: np.repeat(codes, decal.totals)  # noqa: E731
    atlas, _ = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, loop(trim), record)
    atlas = atlas.astype(np.float32)
    single = atlas.copy()
    direct, _ = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, loop(corner), record)
    codes, seen = trim, []
    for step in range(50):
        following = corner if step % 2 == 0 else trim
        atlas, _ = remap_atlas(atlas, decal.loop_vertex, decal.loop_group, loop(codes), loop(following), record, record)
        atlas, codes = atlas.astype(np.float32), following
        seen.append(atlas.astype(np.float64))
    px = lambda a, b: float(np.max(np.abs(a - b))) * 1024  # noqa: E731
    corner_vs_direct = px(seen[0], direct)  # trim -> corner против corner от UV ядра: обращение trim точно
    shift = px(seen[1], single)  # первый круг trim -> corner -> trim: along выровнен (сдвиг по длине, не ошибка float)
    drift = max(px(seen[-1], seen[1]), px(seen[-2], seen[0]))  # 50 нажатий против первого круга: накопление float32
    print(f"HOTSPOT ISLANDS remap: corner vs direct {corner_vs_direct:.2e} px, first round-trip along shift {shift:.2e} px, drift after 50 {drift:.2e} px (of 1024)")
    assert corner_vs_direct < 1e-3 and drift < 1e-3, (corner_vs_direct, drift)


def test_island_marks_survive_a_rebuild_with_new_owner_numbers_new_face_order_and_another_width():
    built = _Decal()
    record = _record(TRIM)
    face_code = assign(np.full(built.face_group.shape[0], record.default), built.face_group, [built.group(3, 0), built.group(5, 1)], code_for(CORNER, True))
    points, groups = built.points()
    remembered = remember_islands(record, built.face_group, face_code, points, groups)
    assert sorted(island.domain for island in remembered.islands) == [3, 5] and all(island.code == encode(1, True) for island in remembered.islands)
    remembered = record_from_json(record_to_json(remembered))  # через свойство меша
    rebuilt = _Decal(width=1.7, owners=(6, 2, 0), order=(5, 3, 1, 0, 4, 2))
    points, groups = rebuilt.points()
    codes, counters = island_codes(remembered, rebuilt.face_group, None, points, groups, anchor_tolerance(rebuilt.positions))
    by_group = dict(zip(rebuilt.face_group.tolist(), codes.tolist()))
    assert by_group[rebuilt.group(3, 6)] == by_group[rebuilt.group(5, 2)] == encode(1, True)
    assert by_group[rebuilt.group(3, 0)] == record.default, "the island on its own seam keeps the default even though it took an old owner number"
    assert counters[COUNTER_UNMATCHED] == 0 and counters[COUNTER_OFF_DEFAULT] == 2


def test_a_remembered_island_without_an_island_now_is_named_and_its_faces_take_the_default():
    built = _Decal()
    record = _record(TRIM)
    face_code = assign(np.full(built.face_group.shape[0], record.default), built.face_group, [built.group(3, 4)], code_for(OTHER, False))
    points, groups = built.points()
    remembered = remember_islands(record, built.face_group, face_code, points, groups)
    rebuilt = _Decal(order=(0, 1, 2, 3))  # острова C больше нет
    points, groups = rebuilt.points()
    codes, counters = island_codes(remembered, rebuilt.face_group, None, points, groups, anchor_tolerance(rebuilt.positions))
    assert counters[COUNTER_UNMATCHED] == 1 and set(codes.tolist()) == {record.default}


def test_the_face_attribute_is_the_truth_of_a_kept_mesh_and_a_mixed_island_takes_its_majority():
    decal = _Decal()
    record = _record(TRIM, islands=(IslandMarkV1(3, encode(2, False), ((99.0, 99.0, 99.0),)),))
    face_code = np.full(decal.face_group.shape[0], record.default)
    face_code[0] = encode(2, False)  # одна грань острова A из двух: ничья - меньший код
    face_code[4] = face_code[5] = encode(2, False)
    codes, counters = island_codes(record, decal.face_group, face_code)
    by_group = dict(zip(decal.face_group.tolist(), codes.tolist()))
    assert by_group[decal.group(3, 0)] == min(record.default, encode(2, False)) and by_group[decal.group(3, 4)] == encode(2, False)
    assert counters[COUNTER_MIXED] == 1 and counters[COUNTER_UNMATCHED] == 0


def test_the_selection_line_names_one_mark_or_mixed():
    record = _record(TRIM)
    assert selection_text(record, []) == ""
    assert selection_text(record, [encode(1, True), encode(1, True)]) == "1: edge (corner, swapped)"
    assert selection_text(record, [encode(0, False), encode(1, False)]) == "mixed: 0: drips (trim), 1: edge (corner)"
    assert "HOTSPOT_ISLAND_MARK_NOT_IN_RECORD" in selection_text(record, [encode(5, False)])


def test_the_press_carries_the_island_marks_of_the_same_markup_and_drops_them_by_name_otherwise():
    island = IslandMarkV1(3, encode(2, False), ((0.0, 0.0, 0.0),))
    old = _record(TRIM, islands=(island,))
    moved = HotspotMarkV1(2, "rust", "trim", 0, 320, 1024, 64, "+y")
    new = record_of(HotspotMappingV1("Sheet", CORNER, 1024, 512, False))
    carried, dropped = carry_islands(old, new, (moved,))
    assert dropped == 0 and carried.islands == (island,) and carried.mark(2) == moved and decode(carried.default) == (1, False)
    assert carried.mark(0) is None, "marks no island uses are not carried"
    other = record_of(HotspotMappingV1("Other", CORNER, 1024, 512, False))
    assert carry_islands(old, other) == (other, 1) and COUNTER_DROPPED == "HOTSPOT_ISLAND_MARKS_DROPPED"
    same = record_of(HotspotMappingV1("Sheet", OTHER, 1024, 512, False))
    assert carry_islands(old, same)[0].islands == (), "an island whose mark is the new default is the default"


def test_refresh_updates_unused_rectangles_and_replaces_a_gone_mark_by_kind():
    record = _record(TRIM)
    moved = HotspotMarkV1(1, "edge", "corner", 0, 200, 1024, 96, "+y", 12)
    refreshed, codes, counts = refresh_record(record, _sheet(TRIM, moved), [3], [code_for(OTHER, False)])
    assert refreshed.mark(1) == moved and refreshed.mark(2) is None and refreshed.mark(0) == TRIM
    assert codes.tolist() == [record.default] and counts[COUNTER_FALLBACK_SAME_KIND] == 1


ALPHA = 0.4  # станции шва фикстуры: u = длина ряда / 0.4 у обеих сторон, каждая от своего начала (A от вершины 0, B от вершины 2)


@pytest.mark.parametrize("up", ["+y", "+x"])
def test_the_seam_arc_unwarps_the_aligned_corner_pair_back_to_the_kernel_u_and_corner_to_trim_has_no_pop(up):
    decal = _Decal()
    corner = HotspotMarkV1(1, "edge", "corner", 300, 0, 96, 512, up, 12) if up == "+x" else CORNER
    record = HotspotRecordV2("Sheet", 1024, 512, code_for(corner, False), (TRIM, corner))
    codes = np.full(decal.loop_group.shape[0], record.default)
    atlas, _ = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, codes, record)
    atlas = atlas.astype(np.float32)
    frame = strip_from_atlas(atlas, decal.loop_group, codes, record)
    paired = paired_corner_groups(decal.loop_vertex, decal.loop_group, codes, frame[:, 1], record)
    assert sorted(paired.tolist()) == [decal.group(3, 0), decal.group(5, 1)], "C has no ridge partner"
    assert np.max(np.abs(frame[:, 0] - decal.uvs[:, 0])) > 0.5, "the plain inversion gives the aligned along, not the kernel u"
    kernel, done = unwarp_paired(frame, decal.loop_vertex, decal.loop_group, paired, decal.positions, ALPHA)
    residual = float(np.max(np.abs(kernel - decal.uvs)))
    print(f"HOTSPOT ISLANDS seam-arc unwarp residual {residual:.2e} widths (up {up})")
    assert done == 2 and residual <= 1e-4, residual
    trim = assign(np.full(decal.face_group.shape[0], record.default), decal.face_group, decal.face_group, code_for(TRIM, False))
    moved, _ = remap_atlas(atlas, decal.loop_vertex, decal.loop_group, codes, np.repeat(trim, decal.totals), record, record, kernel)
    fresh, _ = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, np.repeat(trim, decal.totals), record)
    assert float(np.max(np.abs(moved - fresh))) * 1024 <= 0.1, "corner -> trim lands where a rebuild puts it (no pop on the next width change)"


def test_a_one_sided_island_takes_one_wing_of_a_corner_mark_and_swap_flips_it_the_build_rule():
    decal = _Decal()
    for swap, half in ((False, (304.0, 352.0)), (True, (256.0, 304.0))):
        record = _record(TRIM)
        face_code = assign(np.full(decal.face_group.shape[0], record.default), decal.face_group, [decal.group(3, 4)], code_for(CORNER, swap))
        atlas, counters = map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, np.repeat(face_code, decal.totals), record)
        rows = decal.loop_group == decal.group(3, 4)
        v = atlas[rows, 1] * 512
        assert counters[COUNTER_UNPAIRED] == 1 and v.min() >= half[0] - 1e-6 and v.max() <= half[1] + 1e-6, (swap, v.min(), v.max())
        seam = rows & (decal.uvs[:, 1] == 0.0)
        assert np.max(np.abs(atlas[seam, 1] * 512 - 304.0)) <= 1e-9, "the seam is on the band centre line"
        lone, _ = atlas_uvs(decal.uvs[rows], decal.loop_vertex[rows], decal.loop_group[rows], record.mapping(code_for(CORNER, swap)))
        assert np.array_equal(atlas[rows], lone), "Apply and the press map a one-sided island with the same function"


# --------------------------------------------------------------------------
# HOTSPOT_REFRESH_ON_CLOSE_V1, HOTSPOT_MARK_FALLBACK_V1, HOTSPOT_MARK_ID_MONOTONIC_V1
# --------------------------------------------------------------------------

from dataclasses import replace as _replace  # noqa: E402

from cftuv.hotspot_islands import (  # noqa: E402
    COUNTER_FALLBACK_CORNER_TO_TRIM,
    COUNTER_FALLBACK_SAME_KIND,
    COUNTER_FALLBACK_TRIM_TO_WING,
    COUNTER_FALLBACK_WHOLE,
    COUNTER_MARKS_CHANGED,
    COUNTER_TRANSFERRED,
    COUNTER_WHOLE_REPLACED,
    FALLBACK_COUNTERS,
    changed_islands,
    fallback_mark,
    known_codes,
    referenced_mark_ids,
    refresh_record,
)
from cftuv.hotspot_markup import WHOLE_TEXTURE_MARK_ID, whole_texture_mark  # noqa: E402


def _sheet(*marks):
    return HotspotMarkupV1(1024, 512, "sheet.png", tuple(marks))


def _mapped(decal, record, face_code):
    """UV слоя (float32) декали, отображённой кнопкой по кодам граней - то, что лежит в меше."""

    return map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, np.repeat(face_code, decal.totals), record)[0].astype(np.float32)


def _refresh(decal, record, face_code, markup, strip=None, transfer=True):
    fresh, codes, counters = refresh_record(record, markup, decal.face_group, known_codes(record, face_code))
    atlas = _mapped(decal, record, face_code)
    loops = np.repeat(face_code, decal.totals), np.repeat(codes, decal.totals)
    out, numbers = remap_atlas(atlas, decal.loop_vertex, decal.loop_group, *loops, record, fresh, strip, transfer)
    counters.update(numbers)
    return fresh, codes, atlas, out, counters


def _rebuilt(decal, codes, record):
    return map_islands(decal.uvs, decal.loop_vertex, decal.loop_group, np.repeat(codes, decal.totals), record)[0]


def test_the_fallback_of_a_deleted_mark_is_by_kind_then_the_smallest_id_then_the_whole_texture():
    trims = (HotspotMarkV1(5, "t5", "trim", 0, 0, 1024, 64, "+y"), HotspotMarkV1(3, "t3", "trim", 0, 64, 1024, 64, "+y"))
    corners = (HotspotMarkV1(7, "c7", "corner", 0, 128, 1024, 64, "+y"), HotspotMarkV1(4, "c4", "corner", 0, 192, 1024, 64, "+y"))

    def pick(marks, kind):
        mark, name = fallback_mark(_sheet(*marks), kind)
        return mark.id, name

    assert pick(trims + corners, "corner") == (4, COUNTER_FALLBACK_SAME_KIND)
    assert pick(trims, "corner") == (3, COUNTER_FALLBACK_CORNER_TO_TRIM)
    assert pick(trims + corners, "trim") == (3, COUNTER_FALLBACK_SAME_KIND)
    assert pick(corners, "trim") == (4, COUNTER_FALLBACK_TRIM_TO_WING)
    for kind in ("trim", "corner"):
        mark, name = fallback_mark(_sheet(), kind)
        assert mark == whole_texture_mark(1024, 512) and name == COUNTER_FALLBACK_WHOLE
    assert len(set(FALLBACK_COUNTERS)) == len(FALLBACK_COUNTERS)


def test_unchanged_marks_keep_their_islands_bit_for_bit_and_a_moved_trim_is_transferred_exactly():
    decal = _Decal()
    record = _record(TRIM)
    face = assign(np.full(decal.face_group.shape[0], record.default), decal.face_group, [decal.group(3, 4)], code_for(OTHER, False))
    renamed = _replace(TRIM, name="drips renamed")  # имя - только показ: UV побитово, снимок обновлён
    moved = _replace(OTHER, y=320, up="-y")
    fresh, codes, atlas, out, counters = _refresh(decal, record, face, _sheet(renamed, CORNER, moved))
    assert np.array_equal(codes, face) and fresh.mark(0) == renamed and fresh.mark(2) == moved and (fresh.width, fresh.height) == (1024, 512)
    assert counters[COUNTER_MARKS_CHANGED] == 1 and all(counters[name] == 0 for name in FALLBACK_COUNTERS)
    c_rows = decal.loop_group == decal.group(3, 4)
    assert np.array_equal(out[~c_rows], atlas[~c_rows]), "islands of unchanged marks stay bit for bit"
    error = float(np.max(np.abs(out[c_rows] - _rebuilt(decal, codes, fresh)[c_rows])))
    assert error <= 1e-6 and counters[COUNTER_TRANSFERRED] == 1, error
    assert changed_islands(atlas, out, decal.loop_group) == (1, 2)


@pytest.mark.parametrize("swap", [False, True])
def test_a_moved_and_flipped_corner_pair_is_transferred_exactly_where_a_rebuild_puts_it(swap):
    decal = _Decal()
    record = _record(TRIM)
    face = assign(np.full(decal.face_group.shape[0], record.default), decal.face_group, [decal.group(3, 0), decal.group(5, 1)], code_for(CORNER, swap))
    moved = _replace(CORNER, y=160, up="-y", band=20)
    fresh, codes, atlas, out, counters = _refresh(decal, record, face, _sheet(TRIM, moved, OTHER))
    pair = np.isin(decal.loop_group, [decal.group(3, 0), decal.group(5, 1)])
    direct = _rebuilt(decal, codes, fresh)
    error = float(np.max(np.abs(out[pair] - direct[pair])))
    print(f"HOTSPOT REFRESH corner transfer (swap={swap}) vs rebuild {error:.2e} UV")
    assert error <= 1e-6 and counters[COUNTER_TRANSFERRED] == 2 and np.array_equal(out[~pair], atlas[~pair]), error
    kernel = _refresh(decal, record, face, _sheet(TRIM, moved, OTHER), strip=decal.uvs, transfer=False)[3]
    assert float(np.max(np.abs(kernel[pair] - direct[pair]))) <= 1e-12, "with the session kernel UV the remap is the rebuild itself"


def test_deleted_marks_fall_back_by_kind_and_the_corner_keeps_its_swap():
    decal = _Decal()
    record = _record(TRIM)
    face = assign(np.full(decal.face_group.shape[0], record.default), decal.face_group, [decal.group(3, 0), decal.group(5, 1)], code_for(CORNER, True))
    face = assign(face, decal.face_group, [decal.group(3, 4)], code_for(OTHER, False))
    corner = HotspotMarkV1(9, "new edge", "corner", 0, 300, 1024, 96, "+y", 8)
    fresh, codes, _atlas, out, counters = _refresh(decal, record, face, _sheet(TRIM, corner))
    by_group = dict(zip(decal.face_group.tolist(), codes.tolist()))
    assert by_group[decal.group(3, 0)] == by_group[decal.group(5, 1)] == encode(9, True), "corner -> the smallest corner, swap kept"
    assert by_group[decal.group(3, 4)] == encode(0, False), "trim -> the smallest trim"
    assert counters[COUNTER_FALLBACK_SAME_KIND] == 3 and counters[COUNTER_PAIRS] == 1 and fresh.mark(1) is None and fresh.mark(2) is None
    assert float(np.max(np.abs(out - _rebuilt(decal, codes, fresh)))) * 1024 <= 0.1, "the fallback lands where a rebuild with the new codes puts it"
    fresh, codes, _atlas, _out, counters = _refresh(decal, record, face, _sheet(OTHER))
    assert set(codes.tolist()) == {encode(2, False)} and counters[COUNTER_FALLBACK_CORNER_TO_TRIM] == 2 and counters[COUNTER_FALLBACK_SAME_KIND] == 0
    assert fresh.default == encode(2, False), "the default mark falls back as well"


def test_a_deleted_trim_without_trims_takes_the_corner_one_wing_unless_its_seam_partner_falls_with_it():
    decal = _Decal()
    record = _record(TRIM)
    face = assign(np.full(decal.face_group.shape[0], record.default), decal.face_group, [decal.group(3, 4)], code_for(OTHER, False))
    _fresh, codes, _atlas, _out, counters = _refresh(decal, record, face, _sheet(CORNER))
    assert set(codes.tolist()) == {encode(1, False)} and counters[COUNTER_FALLBACK_TRIM_TO_WING] == 3
    assert counters[COUNTER_UNPAIRED] == 1 and counters[COUNTER_PAIRS] == 1, "the lone side takes one wing; A and B both fell onto the corner and pair"


def test_no_marks_left_maps_every_shell_into_the_whole_texture_and_a_later_mark_replaces_it():
    decal = _Decal()
    record = _record(TRIM)
    face = np.full(decal.face_group.shape[0], record.default)
    fresh, codes, _atlas, out, counters = _refresh(decal, record, face, _sheet())  # trim обращается точно: сравнение с UV ядра
    whole = encode(WHOLE_TEXTURE_MARK_ID, False)
    assert set(codes.tolist()) == {whole} and fresh.default == whole and counters[COUNTER_FALLBACK_WHOLE] == 3
    assert whole <= np.iinfo(np.int32).max, "the face attribute is INT32"
    pixels = np.asarray(out) * (1024, 512)
    assert np.max(np.abs(pixels[:, 1] - decal.uvs[:, 1] * 512)) <= 1e-3, "v runs over the whole height"
    assert np.max(np.abs(pixels[:, 0] - decal.uvs[:, 0] * 512)) <= 1e-3, "one width of u is the texture height along x (repeats through wrap)"
    assert record_from_json(record_to_json(fresh)) == fresh, "the pseudo-mark round-trips through the mesh record"
    assert "whole texture" in selection_text(fresh, [whole])
    again, same_codes, counters = refresh_record(fresh, _sheet(), decal.face_group, codes)
    assert again == fresh and np.array_equal(same_codes, codes) and not any(counters[name] for name in FALLBACK_COUNTERS), "a second refresh changes nothing"
    real = HotspotMarkV1(12, "first", "trim", 0, 200, 1024, 64, "+y")
    later, later_codes, counters = refresh_record(fresh, _sheet(real), decal.face_group, codes)
    assert set(later_codes.tolist()) == {encode(12, False)} and counters[COUNTER_WHOLE_REPLACED] == 3 and later.mark(WHOLE_TEXTURE_MARK_ID) is None
    assert referenced_mark_ids(fresh, codes) == set(), "the pseudo-mark is no floor for new ids"


def test_the_id_floor_names_every_mark_a_decal_refers_to():
    island = IslandMarkV1(3, encode(7, True), ((0.0, 0.0, 0.0),))
    record = _record(TRIM, islands=(island,))
    assert referenced_mark_ids(record, [encode(11, False), NO_MARK]) == {0, 1, 2, 7, 11}



def test_a_record_is_current_only_when_every_mark_of_its_table_is_unchanged_in_the_markup():
    from cftuv.hotspot_islands import record_is_current

    record = _record(TRIM)
    assert record_is_current(record, _sheet(TRIM, CORNER, OTHER))
    assert not record_is_current(record, _sheet(TRIM, CORNER, _replace(OTHER, y=320))), "a moved mark of a non-default island"
    assert not record_is_current(record, _sheet(TRIM, CORNER)), "a deleted mark"
    assert not record_is_current(record, _sheet(_replace(TRIM, name="renamed"), CORNER, OTHER)), "the snapshot follows the name too"
    assert not record_is_current(record, HotspotMarkupV1(2048, 512, "", (TRIM, CORNER, OTHER))), "another texture size"
    whole, _codes, _counters = refresh_record(record, _sheet(), np.zeros(1, dtype=np.int64), np.full(1, record.default))
    assert record_is_current(whole, _sheet()) and not record_is_current(whole, _sheet(OTHER)), "the pseudo-mark gives way to a real mark"


def test_strip_groups_require_native_and_planner_errors_have_named_outcomes(monkeypatch):
    from types import SimpleNamespace
    from cftuv_envelope import backend
    from cftuv.hotspot_mapping import CornerRefused, corner_plan

    monkeypatch.setattr(backend, "_native", lambda: (None, "no extension"))
    with pytest.raises(CornerRefused, match="HOTSPOT_STRIP_NATIVE_REQUIRED"):
        strip_border_groups([], [], [], [])
    module = SimpleNamespace()
    monkeypatch.setattr(backend, "_native", lambda: (module, ""))
    with pytest.raises(CornerRefused, match="HOTSPOT_CORNER_NATIVE_REQUIRED"):
        corner_plan([], [], [])

    def fail(*args):
        raise ValueError("invalid column")

    module.corner_plan_v1 = module.strip_groups_v1 = fail
    with pytest.raises(CornerRefused, match="HOTSPOT_CORNER_INVALID"):
        corner_plan([0], [0], [True])
    with pytest.raises(CornerRefused, match="HOTSPOT_STRIP_INVALID"):
        strip_border_groups([], [], [], [])


def test_rust_wing_plan_matches_oracle_for_mixed_marks_and_cycles(native_islands):
    from dataclasses import fields
    from cftuv.hotspot_mapping import _reference_corner_plan, corner_plan

    rng = np.random.default_rng(1312)
    for n in (0, 1, 7, 64, 550):
        vertices = rng.integers(0, 29, n, dtype=np.int64)
        groups = rng.integers(-2, 12, n, dtype=np.int64)
        for mask in (np.zeros(n, bool), rng.random(n) < 0.7):
            expected = _reference_corner_plan(vertices, groups, mask)
            found = corner_plan(vertices, groups, mask)
            for field in fields(expected):
                key = field.name
                if key != "levels":
                    assert np.array_equal(getattr(found, key), getattr(expected, key)), key
            for a, b in zip(expected.levels, found.levels, strict=True):
                for left, right in zip(a, b, strict=True):
                    np.testing.assert_array_equal(left, right)


def test_rust_island_planners_reject_inconsistent_columns(native_islands):
    with pytest.raises(ValueError, match="HOTSPOT_COLUMN_SIZE"):
        native_islands.corner_plan_v1(b"a", b"", b"")
    with pytest.raises(ValueError, match="CORNER_PLAN_COLUMNS"):
        native_islands.corner_plan_v1(bytes(8), b"", b"")
    with pytest.raises(ValueError, match="STRIP_EDGE_INDEX"):
        native_islands.strip_groups_v1(bytes(8), np.int32(3).tobytes(), bytes(12), b"")
