"""Замороженный проход силуэта по числителям UV (`domain._uniform_shaped`, `silhouette.freeze_geometry`): физика DIRECT не меняется.

Перенесено из тестов Uniform trim (UNIFORM_UV_CUT_V1): режим вырезан, а второй проход по сохранённым кольцам читает числители UV
`UV_DIRECT_STRIP_V1` (`uv_straighten`), поэтому его законы держатся здесь.
"""

from __future__ import annotations

import dataclasses
from types import SimpleNamespace

import materialize_factories as fixtures
from cftuv_envelope.exact_sqrt_sum import SqrtSumV1 as S
from cftuv_envelope.materialize import domain, silhouette
from test_silhouette_topology import _grid, _key


def test_frozen_sampling_keeps_the_physical_membership_when_the_uv_numerators_would_keep_more_vertices():
    source = _grid(3, 1)
    physical = silhouette.apply_silhouette(source, fixtures.budget())
    assert _key(2, 1) in physical.dissolved
    values = dict(source.facts)
    for key in (_key(2, 1), _key(1, 0)):
        values[(0, key)] = (values[(0, key)][0] + S.rational(1), values[(0, key)][1])
    unfrozen = silhouette.apply_silhouette(dataclasses.replace(source, uv_numerators=values), fixtures.budget())
    assert unfrozen.polygons != physical.polygons
    sampled = domain._uniform_shaped(physical, fixtures.budget(), SimpleNamespace(silhouette_uv_slide=source.uv_slide),
                                     (source.points, physical.facts, source.frame_faces, source.layout, source.lattice_alpha), source.reverse, values)
    for field in ("polygons", "cycles", "vertex_cycles", "positions", "facts", "dissolved", "runs", "fits", "merged_frames"):
        assert getattr(sampled, field) == getattr(physical, field), field
    counters = dict(sampled.counters)
    assert counters[silhouette.UNIFORM_SAMPLED] == 1
    assert counters[silhouette.UNIFORM_NONAFFINE] and counters[silhouette.UNIFORM_EXCEEDS]
    assert silhouette.UNIFORM_SAMPLED in sampled.note


def test_optional_frozen_fit_budget_exhaustion_keeps_the_fixed_geometry_and_the_uv_chains(monkeypatch):
    from cftuv_envelope.exact_sqrt_sum import ExactWorkOperationV1, exact_work_budget

    source = _grid(2, 1, split=1)
    physical = silhouette.apply_silhouette(source, fixtures.budget())
    values = {slot: (pair[0] + S.rational(slot[0]), pair[1]) for slot, pair in source.facts.items()}
    fixed = dataclasses.replace(source, polygons=physical.polygons, positions=physical.positions, facts=physical.facts,
                                cycles=physical.cycles, uv_numerators=values, freeze_geometry=True)

    def exhausted(mesh):
        mesh.budget.spend_gcd_operations(2, operation=ExactWorkOperationV1.PRIME_SUPPORT, radicand=2)

    monkeypatch.setattr(silhouette, "_uniform_fit_statistics", exhausted)
    budget = exact_work_budget(stage="MATERIALIZE", cap=1)
    result = silhouette.apply_silhouette(fixed, budget)
    assert result.polygons == physical.polygons and result.positions == physical.positions and not result.dissolved
    assert result.interface_chains and dict(result.counters)[silhouette.UNIFORM_SKIPPED] == 1
    assert dict(result.counters)[silhouette.UNIFORM_UNRESOLVED] == sum(map(len, physical.polygons))
    assert budget.spent == 0
