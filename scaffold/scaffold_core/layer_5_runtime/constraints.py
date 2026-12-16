"""
Layer: 5 - Runtime

Rules:
- Snapshot the skeleton in its own A/B frame before the transfer picks pins.
- A shared coordinate is a relation, even when its value is unknown.
  Two solved coordinates do not turn a run end into a hard anchor.
- A source vertex identifies geometry. Its patch-side occurrence identifies
  the UV site. Only the skeleton may join sites into the same solve node.
"""

from __future__ import annotations

from dataclasses import dataclass

from scaffold_core.layer_3_relations.model import PatchChainSpan
from scaffold_core.layer_5_runtime.axis_solve import AxisRow, RESIDUAL_TOLERANCE
from scaffold_core.layer_5_runtime.quilt_ladders import LadderTie
from scaffold_core.layer_5_runtime.skeleton import LADDER_LAYOUT, IslandSkeleton


@dataclass(frozen=True)
class RunEnd:
    patch_id: str
    vertex_id: str | None
    source_vertex_id: str
    node_id: str
    a: float | None
    b: float | None


@dataclass(frozen=True)
class Station:
    patch_id: str
    vertex_id: str
    source_vertex_id: str
    fraction: float
    # An unfolded bridge can change direction inside one directional run.
    # Its station keeps the measured displacement from the start instead.
    bridge_offset: tuple[float, float] | None = None


@dataclass(frozen=True)
class RunConstraint:
    """Signed deltas are the submitted equations, including rejected ones.

    The availability flags identify the equations whose endpoints the solve
    placed. Source edges retain the parent run's order. Stations follow
    START to END on this side, with an empty slot for each unresolved site.
    """

    run_id: str
    line_id: str | None
    patch_chain_id: str
    parent_chain_id: str
    source_edge_ids: tuple[str, ...]
    kind: str
    axis_role: str | None
    start: RunEnd
    end: RunEnd
    stations: tuple[Station | None, ...]
    delta_a: float | None
    delta_b: float | None
    unmeasured: bool
    issues: tuple[str, ...]
    # Transfer can withdraw a shared coordinate without rewriting the solve.
    released_kind: str | None = None

    @property
    def delta_a_available(self) -> bool:
        return self.delta_a is not None and self.start.a is not None and self.end.a is not None

    @property
    def delta_b_available(self) -> bool:
        return self.delta_b is not None and self.start.b is not None and self.end.b is not None


@dataclass(frozen=True)
class LadderPin:
    vertex_id: str
    patch_id: str
    source_vertex_id: str
    uv: tuple[float, float]


@dataclass(frozen=True)
class ProfileOutcome:
    island_id: str
    patch_id: str
    status: str
    reason: str


@dataclass(frozen=True)
class LevelAnchor:
    patch_id: str
    vertex_id: str
    height: float
    source: str = "RELIEF_LEVEL"


@dataclass(frozen=True)
class IslandConstraints:
    island_id: str
    frame: str
    runs: tuple[RunConstraint, ...]
    rows_a: tuple[AxisRow, ...]
    rows_b: tuple[AxisRow, ...]
    ladder_pins: tuple[LadderPin, ...]
    # Proposed profile ties may be superseded by run-end pins or lack a
    # partner. Only the keys placed by tie_free_rails are recorded below.
    ladder_ties: tuple[LadderTie, ...]
    applied_ladder_keys: tuple[tuple[str, str], ...] = ()
    # Transfer only. Keep the solved runs as evidence after every grid site is pinned.
    profile_grid_pinned: bool = False
    # Only accepted transfers own profile_rows. A panel missing a complete
    # rail can still identify the family's height levels after the fill.
    profile_rows: tuple[str, tuple[tuple[str, ...], ...]] | None = None
    reference_rows: tuple[str, tuple[tuple[str, ...], ...]] | None = None
    station_axis: tuple[float, float, float] | None = None
    station_origin: float = 0.
    # A single surface line can contain many oblique directional runs.
    # Preserve its side and ordered physical interval even in a free frame.
    surface_spans: tuple[tuple[str, PatchChainSpan], ...] = ()
    level_anchors: tuple[LevelAnchor, ...] = ()


def _matches_offset(start, pin, offset):
    return all(abs(pin.uv[i] - start.uv[i] - offset[i]) <= RESIDUAL_TOLERANCE for i in (0, 1))


def ladder_transfer_status(island: IslandConstraints, pins) -> str:
    """An isolated layout places every profile site, including those between run ends."""
    sites = island.ladder_pins
    if not sites:
        return "SKIPPED"
    active = [pins.get((s.vertex_id, s.patch_id)) for s in sites]
    if island.profile_grid_pinned or any(p and p.source != "LADDER" for p in active):
        return "REPLACED"
    if not all(active):
        return "PARTIAL" if any(active) else "RELEASED"
    for site, pin in zip(sites, active):
        offset = site.uv[0] - sites[0].uv[0], site.uv[1] - sites[0].uv[1]
        if not _matches_offset(active[0], pin, offset):
            return "REJECTED"
    return "APPLIED"


def run_transfer_status(run: RunConstraint, pins, island: IslandConstraints, *, ladder_status=None) -> str:
    """Which run constraints survive in the pins sent to the fill.

    A solved coordinate can still guide a sliding refinement. Its presence
    alone does not establish that this run was transferred as pinned sites.
    """
    if island.profile_grid_pinned or island.station_axis:
        return "REPLACED"
    if run.released_kind:
        return "RELEASED"
    if "CONTRADICTION_A" in run.issues or "CONTRADICTION_B" in run.issues:
        return "REJECTED"
    if run.kind == "FREE":
        return "FREE"
    if run.kind == "LADDER":
        return ladder_status or ladder_transfer_status(island, pins)
    if run.kind not in ("SHARED_A", "SHARED_B", "BRIDGE"):
        return "SKIPPED"
    sites = (run.start, *run.stations, run.end)
    active = [pins.get((s.vertex_id, s.patch_id)) if s is not None else None for s in sites]
    if any(p and p.source == "LADDER_TIE" for p in active):
        return "REPLACED"
    if not all(active):
        if any(active):
            return "PARTIAL"
        measured = all(end.vertex_id is not None and end.a is not None and end.b is not None
                       for end in (run.start, run.end))
        return "RELEASED" if measured else "SKIPPED"
    if run.kind == "BRIDGE":
        if not (run.delta_a_available and run.delta_b_available):
            return "SKIPPED"
        # Pins include an island translation. The solved vector already absorbs
        # permissible equation drift, which the submitted deltas do not.
        vector = run.end.a - run.start.a, run.end.b - run.start.b
        if not _matches_offset(active[0], active[-1], vector):
            return "REJECTED"
        for site, pin in zip(run.stations, active[1:-1]):
            offset = site.bridge_offset or (site.fraction * vector[0], site.fraction * vector[1])
            if not _matches_offset(active[0], pin, offset):
                return "REJECTED"
    if run.kind in ("SHARED_A", "SHARED_B"):
        axis = 0 if run.kind == "SHARED_A" else 1
        if not all(abs(p.uv[axis] - active[0].uv[axis]) <= RESIDUAL_TOLERANCE for p in active):
            return "REJECTED"
    return "APPLIED"


def _kind(skeleton, run_id, start, end):
    if run_id in skeleton.fill_run_ids:
        return "FREE"
    if skeleton.frame == LADDER_LAYOUT:
        return "LADDER"
    if start.node_id == end.node_id:
        return "CLOSED"
    if run_id in skeleton.bridge_vector_by_run:
        return "BRIDGE"
    role = skeleton.axis_role_by_run.get(run_id)
    return {"AXIS_A": "SHARED_B", "AXIS_B": "SHARED_A", "OBLIQUE": "OBLIQUE"}.get(role, "UNRESOLVED")


def island_constraints(skeleton: IslandSkeleton, evidence_by_id, stations_by_run) -> IslandConstraints:
    """Read actual axis targets, including strip overrides and bridge offsets."""

    a, b = skeleton.axis_a, skeleton.axis_b
    delta_a = {run: target for _, _, target, run in a.equations}
    delta_b = {run: target for _, _, target, run in b.equations}

    def endpoint(evidence, role, source):
        key = evidence.id, role
        node = skeleton.node_by_run_end[key]
        return RunEnd(
            str(evidence.patch_id), skeleton.vertex_by_run_end.get(key), str(source), node,
            a.coordinate_by_node.get(node), b.coordinate_by_node.get(node),
        )

    runs = []
    for run_id in sorted({run for run, _ in skeleton.node_by_run_end}):
        evidence = evidence_by_id[run_id]
        start = endpoint(evidence, "START", evidence.start_source_vertex_id)
        end = endpoint(evidence, "END", evidence.end_source_vertex_id)
        kind = _kind(skeleton, run_id, start, end)
        stations = stations_by_run.get(run_id, ()) if kind in ("SHARED_A", "SHARED_B", "BRIDGE") else ()
        issues = []
        if start.vertex_id is None or end.vertex_id is None:
            issues.append("MISSING_OCCURRENCE")
        if None in stations:
            issues.append("UNRESOLVED_STATION")
        if run_id in a.contradiction_by_run:
            issues.append("CONTRADICTION_A")
        if run_id in b.contradiction_by_run:
            issues.append("CONTRADICTION_B")
        runs.append(RunConstraint(
            run_id, skeleton.line_by_run.get(run_id), str(evidence.patch_chain_id),
            str(evidence.parent_chain_id), tuple(evidence.source_edge_ids), kind,
            skeleton.axis_role_by_run.get(run_id), start, end, stations,
            delta_a.get(run_id), delta_b.get(run_id), run_id in skeleton.unmeasured_run_ids, tuple(issues),
        ))
    pins = tuple(
        LadderPin(vertex, patch, source, uv)
        for (vertex, patch), (source, uv) in sorted(skeleton.ladder_pins.items())
    )
    return IslandConstraints(skeleton.island_id, skeleton.frame, tuple(runs), a.rows, b.rows, pins, skeleton.ladder_ties)
