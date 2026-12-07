"""CHORD_BUDGET_FROM_OFFSET_V1 natively: whole domains at decal offsets other than the reference answer bit for bit as the Python reference answers them.

The chord budget of a request (`clip_cells.chord_budget(decal_offset)`, the offset x 1/4) reaches three native stages: the clip (`cftuv-clip`, the depth of a kept piece and
the split of a face, `geometry.rs`), the station plans recomputed under it (`cftuv-station`) and the silhouette pass. The reference offset is covered by every other native test;
here every step of the kernel's synthetic fixtures (a raised quad under both laws, a twisted L, developable folds, a quarter cylinder, the cut fans and the sagging wall) is
materialized at 1 mm, 5 mm, 1/12 m and 0.5 m, two widths each, memories off, once with every stage NATIVE and once PYTHON, and the answers, the drag certificates and the
backend ledger (the native stages were reached, none fell back) are compared.
"""

from __future__ import annotations

import sys
from decimal import Decimal
from fractions import Fraction
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT / "kernel" / "src", ROOT / "kernel" / "tests", ROOT / "tests"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

try:
    import cftuv_native
except ModuleNotFoundError as error:
    if error.name != "cftuv_native":
        raise
    pytest.skip("расширение cftuv_native не собрано: сверка допуска хорды запроса с эталоном пропущена", allow_module_level=True)

from cftuv_envelope import backend  # noqa: E402
from cftuv_envelope.contracts.geometry_batch import DecalTopologyLawV1  # noqa: E402
from cftuv_envelope.contracts.metric import NearPlanarLiftLawV1  # noqa: E402

HOST = (NearPlanarLiftLawV1.SOURCE_FACES_CLIPPED_V1, DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1)
CERT = (NearPlanarLiftLawV1.SOURCE_TRIANGLES_CLIPPED_V1, DecalTopologyLawV1.PLANAR_POLYGONS_V1)
#: 1 mm, 5 mm (the budget 1.25 mm), 1/12 m (a budget no binary64 holds) and the lawful ceiling 0.5 m.
OFFSETS = (Fraction(1, 1000), Fraction(1, 200), Fraction(1, 12), Fraction(1, 2))
EXTRA = ("frame_backend", "density_backend", "angular_backend", "chain_station_backend", "domain_topology_backend")


def _quad(raise_by=0.004):
    import developable_factories as df

    rings = [((0.0, 0.0, 0.0), (0.0, 1.0, 0.0)), ((1.0, 0.0, 0.0), (1.0, 1.0, raise_by))]
    return df.surface(df.strip_points(rings), df.strip_cycles(2))


def _l_shape():
    import developable_factories as df

    points = {"r": (1.0, 1.0, 0.0), "p1": (1.0, 2.0, 0.0), "p2": (0.0, 2.0, 0.003), "p3": (0.0, 0.0, 0.0), "p4": (2.0, 0.0, 0.0), "p5": (2.0, 1.0, 0.0),
              "q1": (4.0, 0.0, 0.0), "q2": (4.0, 1.0, 0.0), "q3": (3.0, 1.25, 0.0)}
    points = {name: (x + 0.2 * y, y, z) for name, (x, y, z) in points.items()}
    return df.surface(points, [["r", "p1", "p2", "p3", "p4", "p5"], ["p4", "q1", "q2", "q3", "p5"]])


def _cases() -> list:
    import developable_factories as df

    found = []
    for label, make, route, alpha in (
        ("quad4mm", _quad, ("r0a", "r0b"), "0.8"), ("lshape", _l_shape, ("p3", "p4", "q1"), "1.5"), ("fold_strip", df.fold_strip, ("r0a", "r0b"), "0.3"),
        ("slant_fold", df.slant_fold, ("r0a", "r0b"), "0.7"), ("quarter_cyl", df.quarter_cylinder, ("r0a", "r0b"), "0.7"),
    ):
        def prepare(make=make, route=route):
            from developable_route import developable_domain
            from materialize_factories import prepare_and_cover

            snapshot, request = developable_domain(make(), route, alpha="1")
            return prepare_and_cover(snapshot, request)[0]

        found.append((label, prepare, HOST, alpha))
        if label in ("quad4mm", "fold_strip"):
            found.append((label + "/cert", prepare, CERT, alpha))
    for name in ("mesh2_patch0_cut_fans_v1", "sagging_wall_convex_partition_v1"):
        def prepare(name=name):
            import materialize_factories as factories
            from cftuv_envelope.wavefront import prepare_conveyor

            snapshot, request = factories.load_fixture(name)
            return prepare_conveyor(snapshot, request)

        found.append((name, prepare, HOST, None))
    return found


CASES = _cases()


def _certificate(c):
    if c is None:
        return None
    return (c.markers, c.detail, c.vertex_count, c.loop_count, tuple(c.position_slopes), tuple(c.loop_slopes), c.approximate, repr(c.approximate_rate),
            tuple(c.vertex_limit_widths), tuple(c.vertex_floor_widths), c.counters)


def _run(prepare, laws, alpha, offset, which):
    from cftuv_envelope.materialize import clip_memo, memo as materialize_memo
    from cftuv_envelope.materialize.admit import materialization_request
    from cftuv_envelope.materialize.step import step_domain

    prepared = prepare()
    text = str(prepared.requested_alpha.value) if alpha is None else alpha
    found = []
    with backend.use_backend(*(which,) * 6, **{key: which for key in EXTRA}) as ledger, clip_memo.memo_disabled(), materialize_memo.memo_disabled():
        for width in (text, str(Decimal(text) * Decimal("1.001"))):
            request = materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1", decal_offset=offset)
            found.append(step_domain(prepared, width, request=request, near_planar_lift_law=laws[0], decal_topology_law=laws[1], digests=True, parametric=True).result)
    return found, ledger


@pytest.mark.parametrize("offset", OFFSETS, ids=lambda value: f"{value.numerator}/{value.denominator}")
@pytest.mark.parametrize("case", CASES, ids=lambda case: case[0])
def test_a_whole_domain_at_a_request_offset_answers_natively_as_the_reference(case, offset):
    from cftuv_envelope.materialize.step import answer_differences

    label, prepare, laws, alpha = case
    expected, _none = _run(prepare, laws, alpha, offset, "PYTHON")
    found, ledger = _run(prepare, laws, alpha, offset, "NATIVE")
    for index, (oracle, port) in enumerate(zip(expected, found)):
        assert answer_differences(oracle, port) == (), (label, offset, index, answer_differences(oracle, port))
        assert _certificate(oracle.parametric) == _certificate(port.parametric), (label, offset, index)
        assert oracle.is_materialized, (label, offset, index, oracle.outcome, oracle.detail)
        assert dict(oracle.counters)["MATERIALIZE_CHORD_BUDGET_NM"] == -((-offset / 4 * 10**9) // 1)
    fell_back = sorted((outcome, operation) for outcome, operation in ledger.fallbacks if operation in (backend.CLIP, backend.CHAIN_STATION))
    assert not fell_back, (label, offset, fell_back)
    # a domain on its exact plane (the cut fans) is not clipped: the budget reaches it through the station plans only
    if any(name.startswith("MATERIALIZE_CLIP_") for name, _value in expected[0].counters):
        assert ledger.native.get(backend.CLIP, 0) > 0, (label, offset, dict(ledger.native))
    if laws[1] is DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1:
        assert ledger.native.get(backend.CHAIN_STATION, 0) > 0, (label, offset, dict(ledger.native))
