"""The snapshot validators of the EXPORT stage as a CLEAN-OR-DECLINE operation: `snapshot_check(snapshot, scope)`, native.

The unit the product replaces is the question the worker asks twice per domain of the snapshot it has just exported: does `validate_analysis_snapshot` (alone: under the request budget; and
then `validate_reference_geometry_payload` of every domain: on export) report nothing? The Python validators stay the ORACLE: this operation answers "nothing" only when it proves it, and in every
other case it DECLINES by name (`NativePortUnsupported`, raised before anything changed) and the caller runs the Python validators exactly as it ran them before the port existed. Native never
refuses a snapshot itself - the refusal, with its text, is the validators' - and never attests a snapshot they would refuse (a silent acceptance is what AGENTS.md rule 4 forbids).

What the extension takes from Python (exact types only; see `snapshot_check.rs`): the snapshot graph, read slot by slot at the offsets a probe of a real instance found. What it carries: planar
domains with an exact-source-plane metric on the canonical basis, exact affine support directions, certified reflex measures. What it declines by name: near-planar, developable and band
metrics, a float support direction, a coordinate-free fixture payload, an angle on which the cheap interval path and the exact right-angle rule do not decide, a process that is not in the state the
port mirrors (`symbolic_backend` not `NATIVE_EXACT`, a decimal context too narrow for `phi - 1`).

The ANSWER of a clean snapshot carries the side effects the Python validators leave on the process counters (`symbolic_backend.BACKEND_COUNTS`: `angle_certificate_sign.certified` and
`angle_certificate_sign.exact_fallback.straddles_zero`), so that the dispatcher (`cftuv_envelope.backend.snapshot_check_compute`) leaves the same ones and the tree A/B compares counters
bit for bit.

The mirrored code is pinned: whole files by `pin.SNAPSHOT_CHECK_FILES`, and the functions of files that change for other reasons by the digest of their source when the classes bind
(`SHAPE_FUNCTIONS`: a change in any of them is `NativePortStale` naming the function). `python -m cftuv_native.snapshot_check_op` prints the table of the tree it is run against.
"""

from __future__ import annotations

import dataclasses
import sys
from decimal import getcontext

from . import pin

OPERATION = "snapshot_check"

#: `scope` of a call.
SCOPE_ANALYSIS = 0
SCOPE_ANALYSIS_AND_REFERENCE = 1

#: The status codes of the extension's answer (`snapshot_check.rs`).
STATUS_CLEAN = 0
STATUS_DECLINED = 2

#: `Reason::code` of the extension (`cftuv-snapshot/src/verdict.rs`).
REASONS = {1: "ISSUE", 2: "UNSUPPORTED", 3: "SHAPE", 4: "MODE", 5: "UNDECIDED"}

#: `(file, qualified name, sha256 of the source text with CRLF turned into LF)` of the functions the Rust code mirrors that live in files the pin does not hold whole.
#: Regenerate by `python -m cftuv_native.snapshot_check_op` after a deliberate catch-up.
SHAPE_FUNCTIONS = (
    ("validation_metric.py", "validate_rational_affine_planar_metric", "618be01767b2bfa8a858d524b8944b09dcd249970bead32e438b4607993b04d9"),
    ("validation_metric.py", "_check_gram", "e029a4a5f515107c001bb7addc5b0e1ca97693b4262df14419db2136021f3825"),
    ("validation_metric.py", "_check_reduced_frame", "6d1a635a25c070687c59094b3da2d266011e95ab26194ce2669ba34926aa897b"),
    ("validation_metric.py", "position_under_grid_law", "8fafdfa3b976ecc6c164630c54e0507798d878fdd3bc63b06ec7cd0f99544900"),
    ("validation_metric.py", "expected_source_position", "53f9bf753d1fdc12c2b723c14cedd5315f10488aadf0f7abf1d0d198967e3cb1"),
    ("validation_metric.py", "validate_metric_against_source", "6242c503b95bd20c1bcaefbffb8830b8ab5fd0f9839639d7440d311fe9aba930"),
    ("validation_metric.py", "validate_width_distortion_recomputation", "962c3ade3c046d63f1348eff84a180ce11635463400f914abf124b25a5e10af6"),
    ("validation_metric.py", "chart_source_vertices", "88fb058ae68dd83e27f69994626c222a7614e83b732b48ee5f5df868f31250f3"),
    ("validation_metric.py", "metric_covers_patch", "8358541af8aeff8050adcda3dfcc25bb4e4d120786e30475d5836b2a7c1658ee"),
    ("validation_metric.py", "fraction_of", "955d465cde4f3bc6b201aee9e87deed5c58d0f2c4054a3d1fcbaabb3d57572a6"),
    ("validation_metric.py", "fraction_point3", "719c6e076b55cb2f44781a99d14f851725016519365bec71f8f47b02dd597856"),
    ("validation_metric.py", "fraction_dot3", "d4dee561a26e1123cb95079669ac76c67b51ec0821380eb6174377c66bd4edd2"),
    ("validation_metric.py", "fraction_cross3", "b9ad1413d1108cac7d38402e1e568dde45e00a26ef810fb49bc4d261af994f54"),
    ("validation_chain_station.py", "seam_neighbour_face_issues", "0025f6ed9fd4d966391ca09aa6478c6f5cb6380fce470d1c0fb487822679e18a"),
    ("_metric_wire.py", "classify_metric_normal_wire", "236f23c42e839fa5175a080d4bab2f391f4ad94ea0dfcd5e1c0d2633da1eafb4"),
    ("robust/grid.py", "snap_value", "6d7be5ee4812a3ad0669c2e0b6b29a58f12958adbc05b988fe1cb7bea5b9bd08"),
    ("robust/grid.py", "GridSpecV1.__post_init__", "061194e9b7573974d761967da213bca4d588679509f72e3e36006cc35c831399"),
    ("contracts/metric.py", "source_vertex_of_chart_vertex", "f2fa2372a8e7eef16e967febc60d8a138625c6a8c109e2ced4d9cc363fcf3d2d"),
    ("contracts/metric.py", "GridSnappingLawV1.snaps_source", "556571f72d672ac9d2df3f092127579e62326d7b81d790e971115528cfb65750"),
    ("contracts/metric.py", "GridSnappingLawV1.snaps_constructions", "dec0920a572305a947381283b4232c82e2be18167cde7e0753f537e59a9d3b04"),
    ("source_grid.py", "chart_grid_for", "db4ca36b6201ab1426b6bc8d8223b194cce649f84807055c621bf8308a06a3f8"),
    # GEOMETRY_PAYLOAD_SETTLED_V1: `certificates=None` (the transaction's settled certificate answer) added; the port mirrors the call without it, unchanged
    ("reference/validation.py", "validate_reference_geometry_payload", "5e4e880a55d7e4535d0706415323623047570e3670b8b5c87e355d37ecb54b5b"),
    ("reference/validation.py", "validate_reference_geometry_certificates", "8c714231f52fd46d8966e6df3fe3a78350b8eaa9e60d4cff3152b578641509d0"),
    ("reference/validation.py", "_validate_angle_certificates", "0879b8230cbc33855bd16ef2feaba5332b4d25ac389bd9205b9d0935a14e8af8"),
    ("reference/validation.py", "_support_direction", "3d995b6f38c84cb10714517804f48aa171505dad50c0682313b3b8c005b3366c"),
    ("reference/validation.py", "_interval_contains_oriented_support_delta", "ebf7ada9fe15d00fd75b2d4baf852ae14554b39b7c7c35d4ed6db3ded3dc3bf2"),
    ("reference/validation.py", "_interval_contains_oriented_support_delta_exact", "f1c118077925ebe15deed6e0a3df9c9800c8021ab6ca4426bfd62605dea90011"),
    ("reference/metric.py", "ExactPlanarMetric.from_descriptor", "db88cdeee2d064454d9b11186fabb6d672981e5a7bed7e3155745dcc814d07dd"),
    ("reference/metric.py", "_chart_grid", "15377f9660825b6ddcb2948f2df6b17d5735f896b266ae6ef2a4119fb8ef7f42"),
    ("reference/metric.py", "_matrix", "2609bf8a06c85ecb557f60eb2e37ed85b18b0f3168584a4ecc9615f24d3d4416"),
    ("reference/metric.py", "_scalar", "a85c5a689e8facc13b5586e0e6a1f312555bfba72d0858b093e34b8172fe3651"),
    ("reference/symbolic_backend.py", "count", "6b5599f4bede3d92ab152025003132a139069313c6481b2962dd55adcffd7529"),
    ("reference/symbolic_backend.py", "backend_mode", "ca4adac1f88edb5d2fdd1cc19811800432e28ec49632c1129d186b869da6036b"),
)

#: The classes the extension reads, by module: `{module: names}`; the dictionary handed to `SnapshotCheck` maps each name to the live class.
CLASS_NAMES = {
    "cftuv_envelope.ids": (
        "SourceRevision", "PatchId", "PatchDomainId", "PhysicalChainId", "ChainUseId", "SourceVertexId", "SourceFaceId", "SurfaceTriangleId", "PhysicalEdgeId", "BoundaryLoopId",
        "BoundaryConstraintId", "OwnerSectorId", "AngleCertificateId", "PlanarityCertificateId", "ReferenceMetricId", "CornerRelationId", "JunctionRelationId", "TerminalRelationId", "RoutePairingId",
    ),
    "cftuv_envelope.contracts.analysis": (
        "AnalysisSnapshotV1", "AnalysisCapability", "SurfaceRegime", "PatchDescriptorV1", "PatchDomainV1", "PatchSectorV1", "SourceVertexV1",
        "PhysicalChainV1", "ChainUseV1", "LaunchLocusV1", "BoundaryLoopV1", "BoundaryConstraintV1", "BoundaryLoopConstraintTargetV1", "ChainUseConstraintTargetV1",
        "PhysicalEdgeSequenceConstraintTargetV1", "UnavailableBoundaryConstraintTargetV1", "OrientedOwnerSectorV1", "SourceSupportRefV1", "CertifiedPlanarSupportDirectionV1",
        "UnavailableSourceSupportDirectionV1", "ReflexAngleCertificateV1", "CertifiedReflexAngleMeasureV1", "UnavailableReflexAngleMeasureV1", "TurnOrientation", "CornerRelationV1",
        "JunctionRelationV1", "JunctionRelationKind", "JunctionRoutePairV1", "TJunctionRouteTopologyV1", "XJunctionRouteTopologyV1", "YJunctionRouteTopologyV1",
        "DeclaredRoutePairsTopologyV1", "UnavailableJunctionRouteTopologyV1", "TerminalRelationV1", "TerminalEndpointRole", "SeamNeighbourFaceV1", "PlanarPatchFrameV1",
        "IntrinsicSurfaceMetricDescriptorV1", "UnavailableSurfaceMetricDescriptorV1",
    ),
    "cftuv_envelope.contracts.surface": ("PatchSurfaceIRV1", "SurfacePayloadMode", "SourceEdgeV1", "SourceFaceV1", "SurfaceTriangleV1"),
    "cftuv_envelope.contracts.metric": (
        "RationalAffinePlanarMetricV2", "ExactSourcePlaneCertificateV1", "NearPlanarProjectionCertificateV1", "DevelopableUnfoldCertificateV1", "DevelopableBandChartCertificateV1",
        "ExactRationalV1", "ExactPoint2V1", "ExactPoint3V1", "ExactVector2V1", "ExactVector3V1", "ExactMatrix2V1", "ExactSourceVertexCoordinateV2", "CertifiedAffineSupportDirectionV2",
        "IntegerGridCertificateV1", "GridSnappingLawV1", "AffineChartOrientationV1", "AffineFrameSelectionLawV1", "PlanarityAdmissionLawV1", "AffineReconstructionLawV1",
    ),
    "cftuv_envelope.numeric": ("IntervalEndpointKind", "CertifiedDecimalIntervalV1", "LocalPoint3V1", "LocalVector2V1", "UnavailableSourcePositionV1"),
}

_KERNEL: list = []


def _names(cls) -> tuple:
    return tuple(item.name for item in dataclasses.fields(cls))


def source_digest(function) -> str:
    """The digest of a mirrored function (a property is its getter): its source (CRLF as LF) and what it reads from its module (`pin.mirrored_digest`, MIRRORED_READS_V1)."""

    return pin.mirrored_digest(function)


def _resolve(module, qualified: str):
    found = module
    for part in qualified.split("."):
        found = getattr(found, part)
    return found


def _kernel_modules() -> dict:
    """`{file: module}` of the oracle files whose functions are digested."""

    import importlib

    names = {
        "validation_metric.py": "cftuv_envelope.validation_metric",
        "validation_chain_station.py": "cftuv_envelope.validation_chain_station",
        "_metric_wire.py": "cftuv_envelope._metric_wire",
        "robust/grid.py": "cftuv_envelope.robust.grid",
        "contracts/metric.py": "cftuv_envelope.contracts.metric",
        "source_grid.py": "cftuv_envelope.source_grid",
        "reference/validation.py": "cftuv_envelope.reference.validation",
        "reference/metric.py": "cftuv_envelope.reference.metric",
        "reference/symbolic_backend.py": "cftuv_envelope.reference.symbolic_backend",
    }
    return {file: importlib.import_module(module) for file, module in names.items()}


def shape_digests(modules: dict | None = None) -> dict:
    """`{(file, name): digest or None}` of the `SHAPE_FUNCTIONS`, read from the live kernel (`None`: the function or its source is gone)."""

    modules = _kernel_modules() if modules is None else modules
    found = {}
    for file, name, _wanted in SHAPE_FUNCTIONS:
        try:
            found[(file, name)] = source_digest(_resolve(modules[file], name))
        except (AttributeError, OSError, TypeError, KeyError):
            found[(file, name)] = None
    return found


def _class_table() -> dict:
    import importlib

    table: dict = {}
    for module_name, names in CLASS_NAMES.items():
        module = importlib.import_module(module_name)
        for name in names:
            table[name] = getattr(module, name)
    from decimal import Decimal

    table["Decimal"] = Decimal
    return table


def _bind(core) -> tuple:
    """`(handle, signature)`: the extension's reader built on the live classes, after checking the oracle functions it mirrors are the ones it was written against."""

    if not pin.certified():  # PIN_REFERENCE_CERTIFIED_V1: the digests of the mirrored functions are the exact path's (a function of the certified tree's text)
        live = shape_digests(_kernel_modules())
        pin.check_mirrored_functions(OPERATION, tuple((file, f"{name} is the function the Rust code mirrors", live[(file, name)] == wanted) for file, name, wanted in SHAPE_FUNCTIONS))
    table = _class_table()
    try:
        handle = core.SnapshotCheck(table)
    except TypeError as error:
        if "raw slot access was forced" in str(error):
            raise  # the refusal of a forced slot mode (CFTUV_NATIVE_SLOTS=raw): not a change of the oracle's classes
        raise pin.NativePortStale(f"the oracle classes the native snapshot_check is built from changed: {error}") from None
    return handle, tuple(id(item) for item in table.values())


def _modules() -> tuple:
    """The kernel modules the classes come from, as they are in `sys.modules` now (a reloaded kernel is a new set of module objects, hence of classes)."""

    modules = sys.modules
    return tuple(modules.get(name) for name in CLASS_NAMES)


def _handle(core):
    """The reader bound to the live kernel classes: one dictionary lookup per module on the hot path, a rebind when the kernel was reloaded."""

    live = _modules()
    if _KERNEL and _KERNEL[0][0] is core and all(a is b for a, b in zip(_KERNEL[0][2], live)) and None not in live:
        return _KERNEL[0][1]
    handle, _signature = _bind(core)
    _KERNEL[:] = [(core, handle, _modules())]
    return handle


_LIVE: list = []


def _live() -> tuple:
    """`(schema text, backend_mode, NATIVE_EXACT)` of the live kernel, looked up once per kernel (the module objects are checked by `_handle`)."""

    if _LIVE and _LIVE[0][0] is _KERNEL[0][2]:
        return _LIVE[0][1]
    from cftuv_envelope.contracts.analysis import ANALYSIS_SNAPSHOT_SCHEMA_V1
    from cftuv_envelope.reference import symbolic_backend

    found = (ANALYSIS_SNAPSHOT_SCHEMA_V1, symbolic_backend.backend_mode, symbolic_backend.SymbolicBackendV1.NATIVE_EXACT)
    _LIVE[:] = [(_KERNEL[0][2], found)]
    return found


@dataclasses.dataclass(frozen=True, slots=True)
class SnapshotCheckV1:
    """The attestation: the snapshot has no issue and no diagnostic; `certified` and `straddled` are the counter increments the Python validators would have left (`angle_certificate_sign`)."""

    domains: int
    corners: int
    certified: int
    straddled: int


def snapshot_check(core, snapshot, scope: int = SCOPE_ANALYSIS_AND_REFERENCE) -> SnapshotCheckV1:
    """`SnapshotCheckV1` when the Python validators of `scope` would report nothing for `snapshot`; otherwise `NativePortUnsupported` naming why the port did not attest.

    `scope`: `SCOPE_ANALYSIS` (`validate_analysis_snapshot` under the request budget) or `SCOPE_ANALYSIS_AND_REFERENCE` (that, then `validate_reference_geometry_payload` of every domain).
    Raises `NativePortStale` when a pinned oracle moved; nothing is touched either way.
    """

    pin.require(OPERATION)
    handle = _handle(core)
    schema, mode_of, exact = _live()
    answer = handle.check(snapshot, scope, mode_of() is exact, getcontext().prec, schema)
    if answer[0] == STATUS_CLEAN:
        return SnapshotCheckV1(answer[1], answer[2], answer[3], answer[4])
    raise pin.NativePortUnsupported(f"snapshot_check declined: {REASONS.get(answer[1], answer[1])}: {answer[2]}")


def warm(core) -> bool:
    """Binds the reader to the live kernel classes ahead of the first domain: the digests of the mirrored functions (`inspect.getsource` of 33 functions; on CPython 3.11, the pure-Python tokenizer,
    tens of milliseconds) and the class table are the one-time cost of a process. A pool worker pays it in its start (`warm_worker_identities`), not in the seconds of its first domain.

    Raises what a call would raise (`NativePortStale` when a pinned oracle moved): the caller decides that the first domain then names it.
    """

    pin.require(OPERATION)
    _handle(core)
    _live()
    return True


def raw_layouts(core) -> dict:
    """`{class: raw slot layout confirmed}` of the reader bound to the live kernel (the CI step of the slot modes reads it)."""

    pin.require(OPERATION)
    return dict(_handle(core).raw_layouts())


def last_timings() -> tuple:
    """`(read ns, check ns)` of the last call: reading the Python graph into the model, and the check on the model (zeros before the first call)."""

    return _KERNEL[0][1].last_timings() if _KERNEL else (0, 0)


def main(argv=None) -> int:
    """Prints the `SHAPE_FUNCTIONS` table of the tree it runs against (the functions listed in `FUNCTIONS`)."""

    modules = _kernel_modules()
    print("SHAPE_FUNCTIONS = (")
    for file, name in FUNCTIONS:
        digest = source_digest(_resolve(modules[file], name))
        print(f'    ("{file}", "{name}", "{digest}"),')
    print(")")
    return 0


#: The functions of shared files the Rust code mirrors (their digests are `SHAPE_FUNCTIONS`).
FUNCTIONS = (
    ("validation_metric.py", "validate_rational_affine_planar_metric"),
    ("validation_metric.py", "_check_gram"),
    ("validation_metric.py", "_check_reduced_frame"),
    ("validation_metric.py", "position_under_grid_law"),
    ("validation_metric.py", "expected_source_position"),
    ("validation_metric.py", "validate_metric_against_source"),
    ("validation_metric.py", "validate_width_distortion_recomputation"),
    ("validation_metric.py", "chart_source_vertices"),
    ("validation_metric.py", "metric_covers_patch"),
    ("validation_metric.py", "fraction_of"),
    ("validation_metric.py", "fraction_point3"),
    ("validation_metric.py", "fraction_dot3"),
    ("validation_metric.py", "fraction_cross3"),
    ("validation_chain_station.py", "seam_neighbour_face_issues"),
    ("_metric_wire.py", "classify_metric_normal_wire"),
    ("robust/grid.py", "snap_value"),
    ("robust/grid.py", "GridSpecV1.__post_init__"),
    ("contracts/metric.py", "source_vertex_of_chart_vertex"),
    ("contracts/metric.py", "GridSnappingLawV1.snaps_source"),
    ("contracts/metric.py", "GridSnappingLawV1.snaps_constructions"),
    ("source_grid.py", "chart_grid_for"),
    ("reference/validation.py", "validate_reference_geometry_payload"),
    ("reference/validation.py", "validate_reference_geometry_certificates"),
    ("reference/validation.py", "_validate_angle_certificates"),
    ("reference/validation.py", "_support_direction"),
    ("reference/validation.py", "_interval_contains_oriented_support_delta"),
    ("reference/validation.py", "_interval_contains_oriented_support_delta_exact"),
    ("reference/metric.py", "ExactPlanarMetric.from_descriptor"),
    ("reference/metric.py", "_chart_grid"),
    ("reference/metric.py", "_matrix"),
    ("reference/metric.py", "_scalar"),
    ("reference/symbolic_backend.py", "count"),
    ("reference/symbolic_backend.py", "backend_mode"),
)


if __name__ == "__main__":
    sys.exit(main())
