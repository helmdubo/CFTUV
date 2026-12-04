"""Boundary facts for the retained PatchDomain and its downstream Python readers."""

import json
import time
from dataclasses import replace
from fractions import Fraction
from functools import cached_property

from ..domain_preparation import prepare_retry_faces
from .bridge import BridgeOutcome, BridgeReportV1, VertexFanLawV1, bridge_arrival_laws
from .polygon import FanSupportV1, LoopV1, PolygonV1, VertexFanV1


class NativeRegionBridge:
    """Pass the Rust polygon to the skeleton and project it once for faces or the oracle."""

    def __init__(self, owner, reading, lattice, binding_residual):
        self.scale = lattice.scale
        self.binding_residual = binding_residual
        self.law_count = len(reading.laws)
        self.non_unit_speed_laws = []
        laws = []
        for law in reading.laws:
            ratio = law.speed_ratio_squared
            if ratio != 1:
                self.non_unit_speed_laws.append((law.name, ratio))
            laws.append({
                "name": law.name, "n": [str(law.normal_x), str(law.normal_y)],
                "c": str(law.constant), "ratio": str(ratio),
                "span": None if law.span is None else [[str(x), str(y)] for x, y in law.span],
            })
        facts = {
            "scale": str(self.scale),
            "laws": laws,
            "fans": [{
                "name": fan.name,
                "p": [str(value) for value in fan.point],
                "supports": [[str(a), str(b), str(q)] for a, b, q in fan.supports],
            } for fan in reading.fans],
        }
        self.handle = owner.prepare_region_bridge(json.dumps(facts, separators=(",", ":")).encode())

    @cached_property
    def report(self):
        raw = json.loads(self.handle.response())
        loops = tuple(
            LoopV1(tuple(tuple(point) for point in points), tuple(Fraction(q) for q in speeds))
            for points, speeds in zip(raw["loops"], raw["speeds"], strict=True)
        )
        fans = tuple(
            VertexFanV1(tuple(point), tuple(FanSupportV1(int(a), int(b), Fraction(q)) for a, b, q in supports))
            for point, supports in raw["fans"]
        )
        return BridgeReportV1(
            outcome=BridgeOutcome.EXACT, findings=(), polygon=PolygonV1(loops[0], loops[1:], fans),
            edge_count=raw["edge_count"], law_count=self.law_count, matched_edge_count=raw["matched_edge_count"],
            off_lattice_points=(), unmatched_laws=(), surplus_laws=(),
            non_unit_speed_laws=tuple(self.non_unit_speed_laws),
            owner_by_edge=tuple((tuple(edge), name) for edge, name in raw["owners"]),
            ambiguous_owner_spans=tuple(tuple(edge) for edge in raw["ambiguous"]),
            wall_spans=tuple(tuple(edge) for edge in raw["walls"]),
            lattice_scale=self.scale, snap_residual=max(self.binding_residual, Fraction(raw["residual"])),
            weighted_edge_count=raw["weighted_edge_count"], fan_edge_count=raw["fan_edge_count"],
            span_resolved_edge_count=raw["span_resolved_edge_count"],
        )


def native_region_bridge(owner, reading, lattice, binding_residual, clock):
    started = time.perf_counter()
    native = NativeRegionBridge(owner, reading, lattice, binding_residual)
    if native.handle.exact:
        clock.add("BRIDGE_NATIVE", started)
        return native
    refusal = json.loads(native.handle.response())
    clock.add(f"BRIDGE_{refusal['outcome']}: {refusal['detail']}", started)
    return None


def _max_snap_residual(*values: Fraction | None) -> Fraction | None:
    """Максимум измеренных стадий; `None` не подменяет измеренный ноль."""

    present = tuple(value for value in values if value is not None)
    return None if not present else max(present)


def reference_region_bridge(region, reading, lattice, binding_residual, clock, creeping_walls, hole_channels, region_loops):
    started = time.perf_counter()
    loops, issue = region_loops(region)
    clock.add("DOMAIN_LOOPS", started)
    if loops is None:
        return None, issue

    started = time.perf_counter()
    bound_report = bridge_arrival_laws(
        loops,
        reading.laws,
        lattice=lattice,
        weighted_fronts=True,
        creeping_walls=creeping_walls,
        hole_channels=hole_channels,
        vertex_fans=tuple(
            VertexFanLawV1(fan.name, fan.point, fan.supports)
            for fan in reading.fans
        ),
    )
    report = replace(bound_report, snap_residual=_max_snap_residual(binding_residual, bound_report.snap_residual))
    clock.add("BRIDGE", started)
    return report, None


def retry_face_operand(owner, report, clock):
    started = time.perf_counter()
    handle = prepare_retry_faces(owner, report)
    if handle.exact:
        clock.add("FACES_REFERENCE_INPUT", started)
        return handle
    refusal = json.loads(handle.response())
    clock.add(f"FACES_REFERENCE_INPUT_DECLINED: {refusal['detail']}", started)
    return None


def finish_region(prepared, skeleton, partition, crowded_chains=None, face_spec_ids=None):
    """Bind source specs to the exact partition whose face order Rust certified."""
    return replace(
        prepared,
        skeleton=skeleton,
        partition=partition,
        skeleton_outcome=skeleton.outcome,
        face_outcome=None if partition is None else partition.outcome,
        crowded_chains=crowded_chains,
        _face_owners=None if face_spec_ids is None else (partition, face_spec_ids),
    )
