"""Density declarations that reference geometry already held by a native preparation."""

from dataclasses import dataclass

from .density_oracle_v1 import (
    DensityOracleCanonV1, DensityOracleLimitsV1, RawDensityBatchInputV1,
    RawDensityCanonicalFactsV1, RawDensitySelectionV1, RawDensitySpecInput,
)


@dataclass(frozen=True, slots=True)
class ResidentDensitySpecInputV1:
    geometry: object
    turn_orientation_sign: int
    selection: RawDensitySelectionV1
    canonical: RawDensityCanonicalFactsV1
    spec_id: str
    source_relation_id: str
    owner_sector_id: str


@dataclass(frozen=True, slots=True)
class ResidentDensityBatchV1:
    specs: tuple[RawDensitySpecInput | ResidentDensitySpecInputV1, ...]
    canon_ids: DensityOracleCanonV1
    limits: DensityOracleLimitsV1
    window_law: str
    context: object
    source_context: object

    def __post_init__(self):
        RawDensityBatchInputV1((), self.canon_ids, self.limits, self.window_law)
        if type(self.specs) is not tuple or any(type(s) not in (ResidentDensitySpecInputV1, RawDensitySpecInput) for s in self.specs):
            raise TypeError("Density owner batch requires typed declarations")
        ids = tuple(s.spec_id for s in self.specs)
        if any(type(s) is not str for s in ids) or ids != tuple(sorted(set(ids))):
            raise ValueError("Density batch spec identities must be present, unique and sorted")

    def as_raw(self):
        """The existing named Python fallback reads its raw operands only when selected."""
        from .density_compile_v1 import _eligible_specs
        from .density_raw_v1 import extract_raw_density_spec_input

        declarations = dict((spec.envelope_spec_id.value, (spec, selection))
                            for spec, selection in _eligible_specs(self.context.compilation))
        specs = tuple(extract_raw_density_spec_input(self.source_context, self.context, *declarations[s.spec_id])
                      if type(s) is ResidentDensitySpecInputV1 else s for s in self.specs)
        return RawDensityBatchInputV1(specs, self.canon_ids, self.limits, self.window_law)


def corner_for(source, context, sector, anchor):
    from .density_raw_v1 import RawDensityExtractionErrorV1

    view = context.native_support_view
    if view is None or source.native_support_view is None or view.geometry is not source.native_support_view.geometry:
        return None
    first, last = sector.ordered_incident_chain_use_ids[0], sector.ordered_incident_chain_use_ids[-1]
    for chart in (source, context):
        for use_id in (first, last):
            use = chart.uses_by_id.get(use_id)
            chain = None if use is None else chart.chains_by_id.get(use.physical_chain_id)
            if chain is None or not chart.native_support_view.matches(chart, use_id, use, chain):
                return None
    try:
        return view.owner(context).density_corner(first.value, last.value, anchor.value)
    except ValueError as exc:
        raise RawDensityExtractionErrorV1(str(exc)) from exc


def evaluate_reference_batch(batch, snapshot):
    from .density_raw_frontend_v1 import evaluate_raw_density_batch, evaluate_raw_density_batch_with_memo

    raw = batch.as_raw() if type(batch) is ResidentDensityBatchV1 else batch
    return (evaluate_raw_density_batch(raw) if snapshot is None
            else evaluate_raw_density_batch_with_memo(raw, snapshot))
