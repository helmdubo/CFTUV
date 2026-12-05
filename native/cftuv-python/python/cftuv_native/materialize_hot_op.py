"""The hot part of the materializer's SILHOUETTE stage as native operations: `silhouette.apply_silhouette` and `assemble.lift_vertices` on an exact plane.

The Python law stays the ORACLE (`materialize/silhouette.py`, `materialize/assemble.py`, `materialize/lift.py`); the Rust mirror (`native/cftuv-silhouette`, read by
`cftuv-python/src/materialize_hot.rs`) answers bit for bit what it carries, counters and the exact side effects included, and declines by name (`NativePortUnsupported`, nothing applied)
every input it does not carry; the dispatcher then runs the oracle on the same state.

* `apply_silhouette(mirror, source, budget)`: the pass and its check. The exact questions (orientations the binary64 filter cannot decide, signs of sums of products) are asked in the
  oracle's order on the oracle's budget: the INNER budget of the pass when the domain's budget has a cap (cap = what the domain has left, articles zero; spent replayed into the domain's
  budget after a pass that finished, nothing on an exhaustion, which is the pass's own `SKIPPED_WORK_BUDGET`), the domain's budget itself otherwise. The canonicalization memory, `SIGN_COUNTS`
  and the articles end where the oracle leaves them (`CostMirror`). A violation of the law is the oracle's `MaterializationRefusal(BATCH_DID_NOT_VALIDATE, "SILHOUETTE:...")`, raised here with
  the oracle's text. `HALF_EDGE_SHARED_IN_ONE_DIRECTION` (the chains of a mesh whose half-edge two faces own) is declined: the oracle names it with its own text.
* `source_lift(mirror, plane, positions, triangles, host_positions, step, polygons, points, budget, reverse)`: `domain._sourced` (the law `SOURCE_VERTEX_LIFTED_AT_HOST_POSITION_V1` and the
  check of the emitted faces), the triangulations exact and priced on the domain's budget.
* `lift_vertices(mirror, points, plane)`: `({key: PlaneLiftV1.lift(point)}, {key: (None, None)})` for a `PlaneLiftV1` (no budget, no memory); on a `BoundSurfaceLiftV1`
  (SURFACE_LIFT_NATIVE_V1) `locate` and `lift_known` of every point (`cost.CostMirror.surface_lift`: the signs on the plane's budget, its counters and offset normals as the
  oracle leaves them; a point in no triangle, the continuation `_nearest`, is declined); any other lift is declined.
* `surface_vertex_facts(mirror, plane, items, floats)`: `parametric._surface_vertex_facts_of` (SURFACE_LIFT_NATIVE_V1), the exact facts of the moving vertices of the drag
  certificate on a `BoundSurfaceLiftV1` (no budget, no memory).
* `key_slopes(mirror, prepared, coverage, templates, points)`: `parametric.key_slopes_of` (MATERIALIZE_CERTIFICATE_NATIVE_V1), the slopes of the points before the cut by vertex
  key; every refusal of the oracle is declined (no budget, no memory).
* `instantiate(mirror, template, partition, alpha, work_budget)`: `coverage_template.instantiate` (MATERIALIZE_INSTANTIATE_NATIVE_V1), the coverage of a width step from
  its template; the checks and the recorded price stay here (the price last, as the oracle pays it), the template is converted once per template and partition.
* `side_inputs(mirror, ...)` and `clip_slope_values(mirror, ...)`: `parametric._side_inputs` and `parametric._clip_slope_values` (SIDE_CUT_NATIVE_V1), the points, contours
  and facts of a side cut of the drag certificate and the slopes of the clip by the exact second differences of three cuts (no budget, no memory).
* `clip_memo_key(mirror, inputs, triangles, policy)`: `clip_memo.clip_key` (CLIP_MEMO_KEY_NATIVE_V1), the key of the clip memory: the same canonical record in one walk and
  its sha256; a value the record does not know is declined (the oracle raises `ClipKeyUnsupported`).

What the shim reads LIVE: the chord budget (`silhouette.CHORD_BUDGET`), the copy mark of a cut vertex (`audit.CUT_RIGHT_COPY_MARK`), the classes the result is built from.

PINS: gate-approved (MATERIALIZE_HOT_PINS_APPROVED_V1, PIN_APPROVAL_BY_GATES_V1, `materialize_hot_approved_pins.py`, data only). A file that differs from its pin makes the operation
`stale(<file>)` and a call refuse (`NativePortStale`); `audit.location_key` (a file that changes for other reasons) is checked by the digest of its source when the classes bind.
"""

from __future__ import annotations

import dataclasses
import hashlib
import importlib
import inspect
import sys
from fractions import Fraction
from time import perf_counter_ns
from types import MappingProxyType

from . import codec, cost, pin
from .materialize_hot_approved_pins import APPROVED as _APPROVED

OPERATION = "materialize_hot"

#: The pins the operation answers under: exactly the gate-approved table (empty: `unavailable`).
APPROVED_PINS = MappingProxyType(_APPROVED)

#: `(module, function, sha256 of its source)`: functions of files the pin does not hold whole that the Rust code mirrors.
SHAPE_FUNCTIONS = (
    ("materialize/audit.py", "location_key", "c0b3a2846c5b4fe542bd2de580281527a613f7ae5243e376312a18ece1c30fe5"),
    # the port replaces the whole body of the oracle `domain._sourced` (lift at the host, the rebinding of the normals, the settle of the faces)
    ("materialize/domain.py", "_sourced", "d7065c4f855d2df5f687b47b77f18e57525071dcdcfc744c8677a3f0f528b811"),
    ("materialize/mesh.py", "decimal_of", "6de4873688c25968df0f5f2569c7fd34ceeae1e83edbd93387386b7e8bbcce7d"),
    ("ids.py", "OpaqueId.__post_init__", "e0f93f57af960b5533329678d2d2b0c2009e19689bd50ab4c013fe911c823bc3"),
    # `canonical_json.rs` (MATERIALIZE_DIGEST_NATIVE_V1): the canonical tree, the C encoder's settings, the canonical Decimal and the wire-default fields
    ("codec.py", "to_canonical_data", "adf01f776c7192a2841a3a5121677ca0bd10ee763dadba7e7d8deb183463692b"),
    ("codec.py", "_canonical_decimal", "59af0426a73b1eccdcd23f80beb15a2d9885bebb5c9ffcf9cc8482417b7bb661"),
    ("codec.py", "_build_text_encoder", "9a9b55af0ee1f70edb7c9c2dfc77bebb4961a4a887ace72aa469926ecdd7d12d"),
    ("codec.py", "canonical_json_bytes", "a00baaa6d8a183fad9b8f4927dff4144a9ab74fa75c745e36390e17998e45875"),
    ("codec.py", "_json_sort_key", "c0298dee535ec5763bc344d27e9132a86ae65386bfb74a799ffe0f6de4eb9184"),
    ("schema.py", "is_wire_default_field", "9676153834bf0dfb2f32ebf266a77f44e3ad93f95f4672bc8744b59ea9fce00e"),
    # `materialize_hot.rs` `key_slopes` (MATERIALIZE_CERTIFICATE_NATIVE_V1): the slopes of the moving coverage points by the identity of the point, per vertex key
    ("materialize/parametric.py", "key_slopes_of", "39ac7e60b320608c16685ac34a208b7c82ec4ab63d68e6f76d586a6583d5f4e1"),
    ("materialize/parametric.py", "point_slopes_of", "30f671add21281b54006d1429f8ba179af9b730a79407066e60b2e7a1d872ae9"),
    # `materialize_hot.rs` `instantiate` (MATERIALIZE_INSTANTIATE_NATIVE_V1): the coverage of a width step from its template (`faces.doubled_shoelace` is pinned whole)
    ("wavefront/coverage_template.py", "instantiate", "ee557997faccc3d8e5ef40c749ce29f9be1dc24a38862c9e3911a7f7279787e9"),
    ("wavefront/coverage_template.py", "_points_of", "4a0465f75a900ef340458215730800e046cb04b558745e95b6b89cb023ab1b99"),
    ("wavefront/coverage_template.py", "CutPointV1.at", "2cb3b2d55838c62c42d884c17d0ea4b06aba9b75f77723525e9df6f1759f4643"),
    ("materialize/parametric.py", "_point_identity", "8188dff341887f3c478f25367ce54b6c741f0606116a1f86de3f8ef9887a13e1"),
    # `cftuv_clip::surface::vertex_facts` (SURFACE_LIFT_NATIVE_V1): the exact facts of a moving vertex the certificate reads (`lift_surface.py` and `lift.py` are pinned whole)
    ("materialize/parametric.py", "_surface_vertex_facts", "4196a9024edf90fbad9b15d322f86902ff9feaa4373f1dad8183ec376d84fd9a"),
    ("materialize/parametric.py", "_surface_vertex_facts_of", "ede368b06d2d35d57d6ebc624e0d355203b074585fec5727a9634ff787dc8adb"),
    ("materialize/parametric.py", "_leaves_edge", "acec677466c6d2118eb6717340894bdc577d8709513d3a46f1137610e0f7c26b"),
    ("materialize/parametric.py", "_edge_slope", "f4e0c47d0e77b3d0de7dd7e286176c4e8e2635b6f0cbca59b64e78ff8da26cd9"),
    ("materialize/parametric.py", "_float", "abc9aec9ec1dd0eaffeb28d2a35cd0071154b3abbd4774cb26b7ab48f105bb03"),
    # `side_cut.rs` (SIDE_CUT_NATIVE_V1): the inputs of a side cut of the drag certificate and the slopes by the second differences of three cuts
    ("materialize/parametric.py", "_side_inputs", "d4eb39bc2c4f25b4644df50d0d2b3dfcdb809de08e54b37384c3c8e15abebde1"),
    ("materialize/parametric.py", "_shifted", "bdfdfa36b0ef692eeb3603fde1c27087c7516095c899d6cadb6d337ceb33a43f"),
    ("materialize/parametric.py", "_nonzero", "909b4d4dd820499ea94615e15057f5e2511577a76b1304a678f4f68aa89be7cd"),
    ("materialize/parametric.py", "_clip_slope_values", "afa6a31a0b6bbfdcd44f77073762c3e1b397111b3b4d0d9382e65973915b0f73"),
    ("materialize/parametric.py", "_second_difference_slope", "35f4028876adcf1fe5893070031868dd9ceac156d66804042292e735c19d78d2"),
    # `certificate.rs` (CERTIFICATE_SIDE_CUTS_NATIVE_V1): the attempts of the side cuts, one side cut (`clip.py` is pinned whole by the clip pin) and the structure they are checked by
    ("materialize/parametric.py", "_clip_slopes_at", "56e1e3dacc7411b70bf79586b6eab4d51ccf9c55bc839cedc9824887cd3ff45f"),
    ("materialize/parametric.py", "_side_cut", "4d860299ce2fbf694b077881e7accbc8c75ef443da3a6f1d1e54a22730eb526b"),
    ("materialize/parametric.py", "_shape", "cb51e212669bcd803a7d685f108a49eff33ddcc80d641c1738585f3efa9fa06b"),
    # `certificate.rs` (CERTIFICATE_CORE_NATIVE_V1): the arrays of the certificate after the slopes, the slope of a lifted position, the rate of the offset normal, the floats of the facts
    ("materialize/parametric.py", "_certificate_tail", "f6674f033818ffdad49359fdd3e6fc90ca6db1bc17ba89cea0fa990cc56ed55e"),
    ("materialize/parametric.py", "_triangle_slope", "dec93f4d28a914f60d15b39939ea046c88d2fac7f2928ebb78d7bb5052e28a6c"),
    ("materialize/parametric.py", "_normal_rate", "bce13bb8aee78ce793e145a643702c44d666ec599d9ade72b54ecb43b9bfe1f3"),
    ("materialize/parametric.py", "_fact_floats", "254f0e604fdc86afe9ce01579b02808876fb1f727725ca4cf11e9b3b59934229"),
    ("materialize/parametric.py", "_uniform_loop_slopes", "9a6836a9287798827cf02995d9c9b043ecdf396282d61a30b7b6b12975261d6b"),
    # `certificate.rs::flat` (CERTIFICATE_FLAT_NATIVE_V1): the slope of a position lifted onto the exact plane of a flat domain (`lift.py` is pinned whole)
    ("materialize/parametric.py", "_plane_slope", "e55a87d3f4c9e6a4ec85f0c77274d264b5c4ea8d47a82270008927605ad0d460"),
    # `materialize_w1_op._replay_positions`: the hits, misses and positions memory of the slope source the native certificate keeps as the oracle's loop would
    ("materialize/parametric.py", "_SlopeSource.position", "81dd757223b5aae56c01ba8d69a0f6f93509a79ce562e66ecbbb83562fc8e73b"),
    ("materialize/uv_uniform.py", "uniform_uv_slopes", "7158db9f64266ea7ab40ede4bbb50327ae378ca20876dd937263a82706938c6d"),
    # `memo_key.rs` (CLIP_MEMO_KEY_NATIVE_V1): the canonical record of the arguments of the clip stage and its sha256
    ("materialize/clip_memo.py", "_encode", "6cd672b25eb43d40bd99adfb7ddfdb4b8663c56140bcb32cbfb9f1592103cd61"),
    ("materialize/clip_memo.py", "clip_key", "8a0f14000dad1c0d924f5b1c431959814cdfe2524ec2d34474d4a1f4cf01f021"),
    # `straight_uv.rs` (STRAIGHT_UV_NATIVE_V1): `map_straight_uv` whole - the islands and numbers of the unfold, the chart, the interpolation, the forms, the measures and
    # the triangulation of an emitted face (`lift.py` with `sqrt_sum_binary64` is pinned whole; the unfold's constants are checked by `_check_unfold`)
    ("materialize/uv_straighten.py", "_straight_uv", "780a8b11d66de763d27f1ff22bf64e497b86fdd52497e791fd87364f7a1c4c88"),
    ("materialize/uv_straighten.py", "unfold_input", "aaf401a809fa1b01f04fee4fdb057293392eab9e7e727e24e6214f1f4fe228d9"),
    ("materialize/uv_straighten.py", "_run_station", "3bd7dc4bf6a2a98f69c7a9de7b947e4719d758789d3fa25ff3b1be4d004508a4"),
    ("materialize/uv_straighten.py", "_chart", "d99a3f9ccdd6e98f5bee00c9770243e601ee618c4cd9c93f2f781bdec0422ab0"),
    ("materialize/uv_straighten.py", "_located", "96a64e569b158c621772de71ce188ba7e3c1692432f29bb5df139169b877b41d"),
    ("materialize/uv_straighten.py", "_exact", "f4e5f2a66413d6d86777bcab1945b8769513f468eee16f1f2779828e940b33d6"),
    ("materialize/uv_straighten.py", "_emitted_measures", "0bde007ac62e87ff14117a714eb95d0c50a8b3549f6647ac9a19315ccc386e74"),
    ("materialize/uv_unfold.py", "polyfill", "26009c423a2cc8d8ddf8c02bfb6a9a0d3b9d5a9d99cd608795119f1ae83e4064"),
    ("materialize/uv_unfold.py", "_cross", "b7b975803f21555c697156fa20bf735df7c8939256489f84d5360c84c5cb145c"),
    ("materialize/uv_unfold.py", "_sign", "0f80227ecc3b93af1b9f11136d745c0a32edee12d865eccaed94076ccca4a9fb"),
    ("materialize/uv_unfold.py", "_doubled_area", "0850bb6fafda6d7bdd300956199963a4758aed0381b9d8b11d96fe4327ea1db6"),
    # `fact_slopes.rs` (FACT_SLOPES_NATIVE_V1): the pure part of `_fact_slopes` after its roots (`_fact_floats` and `_float` are above; `exact_sqrt_sum.py` is pinned whole)
    ("materialize/parametric.py", "_fact_slopes_of", "843d9ce1e3912d3af7e326dbfe4f7fcd7ccfa6aac0d067fc9df170faf6898073"),
)

#: The classes `assemble_batch` builds, in the order of `assemble_hot.rs` `CLASS_NAMES`: `(module, name)`.
ASSEMBLE_CLASSES = (
    ("ids", "SourceFaceId"), ("ids", "PhysicalEdgeId"), ("ids", "ChainUseId"), ("ids", "LineageId"), ("ids", "VertexKey"), ("ids", "SemanticLocationId"), ("ids", "GeometryFaceId"),
    ("ids", "SemanticRegionId"), ("ids", "OwnershipClaimId"), ("ids", "GeometryStationFactId"), ("ids", "SemanticBoundaryId"), ("ids", "SemanticInterfaceId"),
    ("contracts.geometry_batch", "GeometryProvenanceV1"), ("contracts.geometry_batch", "GeometryVertexV1"), ("contracts.geometry_batch", "GeometryUvFactV1"), ("numeric", "UvPoint2V1"),
    ("contracts.geometry_batch", "GeometryStationFactV1"), ("numeric", "LocalCoordinateV1"), ("contracts.geometry_batch", "GeometryFaceV1"), ("contracts.geometry_batch", "GeometrySemanticRegionV1"),
    ("contracts.geometry_batch", "GeometryBoundaryChainV1"), ("contracts.geometry_batch", "GeometryInterfaceChainV1"),
)

#: `mesh.DECIMAL_CONTEXT` as the Rust side divides (`cftuv_silhouette::assemble_law`): 28 digits, half even, exponent limits a station never reaches, the three traps.
DECIMAL_CONTEXT_SHAPE = (28, "ROUND_HALF_EVEN", -999999, 999999, 1, 0, ("DivisionByZero", "InvalidOperation", "Overflow"))

SILHOUETTE_INPUT_FIELDS = ("polygons", "cycles", "vertex_cycles", "positions", "points", "facts", "frame_faces", "layout", "lattice_alpha", "uv_slide", "reverse", "free", "uv_numerators", "freeze_geometry")
SILHOUETTE_FIELDS = (
    "polygons", "cycles", "vertex_cycles", "positions", "facts", "merged_frames", "dissolved", "counters", "note", "changed", "runs", "fits", "boundary_chains", "interface_chains",
)
PLANE_FIELDS = ("origin", "basis_a", "basis_b", "scale")

_KERNEL: list = []


def refresh() -> None:
    """Forgets the verdict: the next call reads the pins again. The verdict lives in `pin`'s cache of verdicts, so `pin.refresh()` forgets it too."""

    pin._VERDICTS.pop(OPERATION, None)


def verdict() -> tuple:
    """`("unavailable",)` without approved pins, `("unsupported_python",)`, `("stale", files)` or `("available",)`; once per process (until `pin.refresh()`)."""

    found = pin._VERDICTS.get(OPERATION)
    if found is None:
        if not APPROVED_PINS:
            found = ("unavailable",)
        elif not pin.python_supported():
            found = ("unsupported_python",)
        else:
            root = pin.kernel_root()
            stale = tuple(name if pin.digest(root, name) is not None else f"{name} (missing)" for name, wanted in APPROVED_PINS.items() if pin.digest(root, name) != wanted)
            found = ("stale", stale) if stale else ("available",)
        pin._VERDICTS[OPERATION] = found
    return found


def status() -> str:
    found = verdict()
    return f"stale({', '.join(found[1])})" if found[0] == "stale" else found[0]


def _require() -> None:
    found = verdict()
    if found[0] == "unavailable":
        raise pin.NativePortStale("MATERIALIZE_HOT_PINS_NOT_APPROVED: the native materialize_hot has no approved pins (materialize_hot_approved_pins.APPROVED is empty)")
    if found[0] == "unsupported_python":
        raise pin.NativeUnsupportedPython(f"the native `{OPERATION}` port needs CPython {'.'.join(map(str, pin.MINIMUM_PYTHON))} or newer")
    if found[0] == "stale":
        raise pin.NativePortStale(f"the native `{OPERATION}` port was compared with another version of the Python oracle; changed since the pin: " + ", ".join(found[1]))


def _kernel():
    if not _KERNEL:
        from cftuv_envelope import exact_sqrt_sum
        from cftuv_envelope.materialize import assemble, audit, lift, silhouette
        from cftuv_envelope.numeric import LocalPoint3V1

        _KERNEL.append((silhouette, assemble, audit, lift, exact_sqrt_sum, LocalPoint3V1))
    return _KERNEL[0]


def source_digest(function) -> str:
    """sha256 of the source text of `function` (CRLF turned into LF)."""

    return hashlib.sha256(inspect.getsource(function).replace("\r\n", "\n").encode("utf-8")).hexdigest()


def _function(file: str, name: str):
    """The function `name` (a dotted path inside the module) of the kernel module `file` (`materialize/audit.py` -> `cftuv_envelope.materialize.audit`)."""

    found = importlib.import_module("cftuv_envelope." + file[: -len(".py")].replace("/", "."))
    for part in name.split("."):
        found = getattr(found, part)
    return found


def shape_digests() -> dict:
    found = {}
    for file, name, _wanted in SHAPE_FUNCTIONS:
        try:
            found[(file, name)] = source_digest(_function(file, name))
        except (AttributeError, ImportError, OSError, TypeError):
            found[(file, name)] = None
    return found


def _names(cls) -> tuple:
    return tuple(item.name for item in dataclasses.fields(cls))


def bind(mirror) -> None:
    """Hands the classes to the extension after checking the shapes the Rust side reads and builds (`NativePortStale` else)."""

    silhouette, assemble, _audit, lift, exact, point = _kernel()
    live = shape_digests()
    pin.check_shapes(
        (
            ("materialize/silhouette.py", "SilhouetteInputV1 fields", _names(silhouette.SilhouetteInputV1) == SILHOUETTE_INPUT_FIELDS),
            ("materialize/silhouette.py", "SilhouetteV1 fields", _names(silhouette.SilhouetteV1) == SILHOUETTE_FIELDS),
            ("materialize/lift.py", "PlaneLiftV1 fields", _names(lift.PlaneLiftV1) == PLANE_FIELDS),
            *((file, f"{name} is the function the Rust code mirrors", live[(file, name)] == wanted) for file, name, wanted in SHAPE_FUNCTIONS),
        )
    )
    import decimal
    import enum

    from cftuv_envelope import ids
    from cftuv_envelope.materialize import mesh

    context = mesh.DECIMAL_CONTEXT
    shape = (context.prec, context.rounding, context.Emin, context.Emax, context.capitals, context.clamp, tuple(sorted(name.__name__ for name, on in context.traps.items() if on)))
    pin.check_shapes((("materialize/mesh.py", "DECIMAL_CONTEXT is the context the Rust division mirrors", shape == DECIMAL_CONTEXT_SHAPE),))
    table = []
    for module, name in ASSEMBLE_CLASSES:
        cls = getattr(importlib.import_module("cftuv_envelope." + module), name)
        table.append((name, cls, _names(cls)))
    try:
        mirror._session.bind_hot(exact.SqrtSumV1, Fraction, point)
        mirror._session.bind_assemble(table, decimal.Decimal, _metric_default())
        mirror._session.bind_canonical(ids.OpaqueId, enum.Enum, decimal.Decimal, _record_plan)
        mirror._session.bind_memo_key(Fraction, enum.Enum, _field_names)
    except TypeError as error:
        if "raw slot access was forced" in str(error):
            raise
        raise pin.NativePortStale(f"the oracle classes the native materialize_hot is built from changed: {error}") from None
    mirror._hot_bound = True


def _record_plan(kind):
    """`((name, is wire default, default), ...)` of a record class in the order of `dataclasses.fields` (what `codec.to_canonical_data` reads of it)."""

    from cftuv_envelope.schema import is_wire_default_field

    return tuple((item.name, is_wire_default_field(item), item.default if is_wire_default_field(item) else None) for item in dataclasses.fields(kind))


def _field_names(kind):
    """The names of `dataclasses.fields(kind)` in their order (what `clip_memo._encode` reads of a dataclass)."""

    return tuple(item.name for item in dataclasses.fields(kind))


def side_inputs(mirror, points_before, cycles_before, facts_before, key_slope, fact_slope, shift):
    """`parametric._side_inputs(...)` (`side_cut.rs`, SIDE_CUT_NATIVE_V1): the points, contours and facts of a side cut of the drag certificate."""

    _begin(mirror)
    found = mirror._session.side_inputs(points_before, cycles_before, facts_before, key_slope, fact_slope, shift)
    if found is None:
        raise pin.NativePortUnsupported("side_inputs: an input the port does not carry")
    return tuple(found)


def clip_slope_values(mirror, cut, up, down, facts_before, facts_after, facts_up, facts_down, delta):
    """`parametric._clip_slope_values(...)` (`side_cut.rs`, SIDE_CUT_NATIVE_V1): the slopes of the clip nodes and of the facts the clip added; a second difference
    that is not exactly zero is the oracle's `ParametricRefusal` with its name."""

    _begin(mirror)
    found = mirror._session.clip_slope_values(cut.points, up.points, down.points, cut.snapped, up.snapped, down.snapped, facts_before, facts_after, facts_up, facts_down, delta)
    if found is None:
        raise pin.NativePortUnsupported("clip_slope_values: an input the port does not carry")
    status, point_slopes, fact_slopes = found
    if status:
        from cftuv_envelope.materialize import parametric

        raise parametric.ParametricRefusal(parametric.PARAM_CLIP_NODE if status == 1 else parametric.PARAM_CLIP_FACT)
    return point_slopes, fact_slopes


def clip_memo_key(mirror, inputs, triangles, policy):
    """`clip_memo.clip_key(inputs, triangles, policy)` (`memo_key.rs`, CLIP_MEMO_KEY_NATIVE_V1): the same hexdigest, or `NativePortUnsupported` for a value the port does not walk
    (the oracle then raises `ClipKeyUnsupported` as it does). The prefix (the schema and the code identity of the kernel) is the oracle's own."""

    _begin(mirror)
    from cftuv_envelope.materialize import clip_memo

    done, found = mirror._session.clip_memo_key(f"{clip_memo.CLIP_MEMO_SCHEMA};{clip_memo.kernel_code_identity()};", policy, tuple(triangles), inputs)
    if not done:
        raise pin.NativePortUnsupported(f"clip_memo_key: {found}")
    return found


def canonical_json_bytes(mirror, value):
    """`codec.canonical_json_bytes(value)` (`canonical_json.rs`): the same bytes, or `NativePortUnsupported` for a value the port does not walk (the oracle then answers
    or raises as it does). The Decimal context is the caller's (`_canonical_decimal` normalizes under it): its precision goes to the Rust side."""

    import decimal

    _begin(mirror)
    done, found = mirror._session.canonical_json(value, decimal.getcontext().prec)
    if not done:
        raise pin.NativePortUnsupported(f"canonical_json_bytes: {found}")
    return found


def instantiate(mirror, template, partition, alpha, work_budget):
    """`coverage_template.instantiate(template, partition, alpha, work_budget)`: its checks and its price here, the contours, the areas and their sum in Rust (the
    template converted once per template and partition). The price is paid last, as the oracle pays it, when the answer is built."""

    _begin(mirror)
    from cftuv_envelope.wavefront import coverage_template as template_module
    from cftuv_envelope.wavefront.coverage import CoverageOutcome, CoverageV1, FaceCoverageV1
    from cftuv_envelope.wavefront.faces import FaceOutcome

    if partition.outcome is not FaceOutcome.EXACT or alpha < 0 or len(template.faces) != len(partition.faces):
        return None
    if template.polygon_doubled_area != partition.polygon_doubled_area:
        return None
    if any(pattern.owner != face.owner for face, pattern in zip(partition.faces, template.faces)):
        return None
    done, found = mirror._session.hot_instantiate(template, partition, alpha, template_module.KIND_BEHIND, template_module.KIND_AHEAD, template_module.KIND_CUT)
    if not done:
        raise pin.NativePortUnsupported(f"instantiate: {found}")
    faces, total = found
    if work_budget is not None and template.price is not None and not work_budget.replay(template.price):
        return None
    covered = tuple(FaceCoverageV1(face.owner, points, doubled) for face, (points, doubled) in zip(partition.faces, faces))
    return CoverageV1(CoverageOutcome.EXACT, alpha, covered, total, partition.polygon_doubled_area, work_budget=work_budget)


def key_slopes(mirror, prepared, coverage, templates, points):
    """`parametric.key_slopes_of(prepared, coverage, templates, points)`: the region loop of `point_slopes_of` here, the faces, the identities and the dict in Rust. Every refusal of
    the oracle (`ParametricRefusal`: a region without contours or template, a template and contour that disagree, a point with two slopes) is declined: the oracle then names it."""

    _begin(mirror)
    from cftuv_envelope.wavefront.coverage_template import KIND_CUT

    partitions = {item.region_id: item.partition for item in prepared.regions}
    pairs = []
    for region in coverage.regions:
        contours = getattr(region, "contours", None)
        if contours is None:
            raise pin.NativePortUnsupported("key_slopes: a region without contours (the oracle names the refusal)")
        partition = partitions.get(region.region_id)
        template = None if partition is None else templates.get(id(partition))
        if template is None or len(template.faces) != len(contours):
            raise pin.NativePortUnsupported("key_slopes: a region without its template (the oracle names the refusal)")
        pairs.append((template.faces, contours))
    done, found = mirror._session.hot_key_slopes(pairs, points, KIND_CUT)
    if not done:
        raise pin.NativePortUnsupported(f"key_slopes: {found}")
    return found


def _metric_default():
    """The default `metric_space` of `LocalCoordinateV1` (the oracle builds it with one argument)."""

    from cftuv_envelope.numeric import LocalCoordinateV1

    fields = dataclasses.fields(LocalCoordinateV1)
    if tuple(field.name for field in fields) != ("value", "metric_space") or fields[1].default is dataclasses.MISSING:
        raise pin.NativePortStale("LocalCoordinateV1 is not (value, metric_space=default) any more")
    return fields[1].default


def _begin(mirror):
    _require()
    if not getattr(mirror, "_hot_bound", False):
        bind(mirror)


def warm(mirror) -> bool:
    """Binds ahead of the first domain. Raises what a call would raise."""

    _begin(mirror)
    return True


def _bound_surface():
    from cftuv_envelope.materialize.lift_surface import BoundSurfaceLiftV1

    return BoundSurfaceLiftV1


_UNFOLD_CHECKED: list = []


def unfold_u(mirror, data, native, constants):
    """`uv_unfold.unfold(data)` (UNFOLD_ALONG_U_V1), the `u` of the islands of Straight strips: the same `UnfoldResultV1` within `UNFOLD_NATIVE_EQUALITY_V1` (bit for bit on one
    machine by construction). `native`, `constants` are the extension's `unfold_u` and `unfold_constants`; the constants and counter names of the port are checked against the
    reference once per process (`NativePortStale` naming the file), an input the port cannot read is `NativePortUnsupported` and the reference answers."""

    _begin(mirror)
    from cftuv_envelope.materialize import uv_unfold

    _check_unfold(constants)
    if type(data) is not uv_unfold.UnfoldInputV1:
        raise pin.NativePortUnsupported(f"unfold_u: the port reads an UnfoldInputV1, not a {type(data).__name__}")
    try:
        u, slope_x, slope_y, held, counters = native(data)
    except ValueError as exc:
        if str(exc).startswith("cftuv_native: unfold declines"):
            raise pin.NativePortUnsupported(str(exc)) from exc
        raise
    return uv_unfold.UnfoldResultV1(tuple(u), tuple(slope_x), tuple(slope_y), tuple(held), tuple(counters))


def _check_unfold(constants) -> None:
    """The constants and counter names of `cftuv-unfold` against the reference's, once per process (`NativePortStale` naming the file)."""

    if not _UNFOLD_CHECKED:
        from cftuv_envelope.materialize import uv_unfold

        wanted = (uv_unfold.DEGENERATE_SINE, uv_unfold.FLAT_GRADIENT, uv_unfold.UNORIENTED_SINE, uv_unfold.GUARD_FLOOR, uv_unfold.GUARD_CEILING, uv_unfold.GUARD_FACTOR, list(uv_unfold.COUNTER_NAMES))
        pin.check_shapes((("materialize/uv_unfold.py", "the constants and the counter names are the ones the Rust code mirrors", tuple(constants()) == wanted),))
        _UNFOLD_CHECKED.append(True)


def straight_uv(mirror, constants, frame_faces, layout, canonical, rings, points, facts, final_facts, positions, scale, hold_source):
    """`uv_straighten._straight_uv(...)` whole (STRAIGHT_UV_NATIVE_V1, `straight_uv.rs`): the unknowns, the unfold (`cftuv-unfold`, the port `unfold_u` the reference
    calls), the UV numerators and forms and the measures of the emitted faces in ONE call, the same `(values, forms, counters)` bit for bit (the builtin `sum` of the
    running CPython). The functions it mirrors are in `SHAPE_FUNCTIONS`, the unfold constants are checked as for `unfold_u`; an input the port does not carry is
    `NativePortUnsupported` (nothing applied) and the reference answers."""

    _begin(mirror)
    from cftuv_envelope.materialize import uv_straighten, uv_unfold

    _check_unfold(constants)
    regions = [layout.region_of(face) for face in frame_faces]
    fans = [bool(face.is_fan) for face in frame_faces]
    runs = [face.run for face in frame_faces]
    names = (uv_straighten.INTERPOLATED, uv_straighten.INTERPOLATED_OUTSIDE, uv_straighten.EMITTED_FLIPPED, uv_straighten.EMITTED_FLIPPED_AREA, uv_straighten.CENTROID_GAP)
    done, found = mirror._session.hot_straight_uv(
        regions, fans, runs, canonical, rings, points, facts, final_facts, positions, scale, bool(hold_source), uv_unfold.ARAP_ITERATIONS, uv_unfold.GUARD_ROUNDS,
        uv_straighten.ZERO, names, sys.version_info >= (3, 12),
    )
    if not done:
        raise pin.NativePortUnsupported(f"straight_uv: {found}")
    values, forms, counters = found
    return values, forms, counters


def fact_slopes(mirror, frame_faces, cycles, layout, key_slope, rungs, roots):
    """`parametric._fact_slopes_of(...)` with `_fact_floats` of its answer (FACT_SLOPES_NATIVE_V1, `fact_slopes.rs`): the same `(found, floats)` object for object,
    or the reference's `ParametricRefusal`. The formulas are numbered here as the reference keys them: a run by its id, a line by its IDENTITY (`id(line)`: a copy
    of a line is another formula), a root by `line.q` (`roots` - `parametric._fact_roots`, computed by the caller). An input the port does not carry is
    `NativePortUnsupported` (nothing applied) and the reference answers."""

    _begin(mirror)
    from cftuv_envelope.materialize import parametric

    regions, fans, run_ids, run_objects, line_objects, root_numbers = [], [], [], [], [], []
    ids: dict = {}
    run_index: dict = {}
    line_index: dict = {}
    root_index: dict = {}
    runs, lines, root_values = [], [], []
    for frame_face in frame_faces:
        line, run = frame_face.line, frame_face.run
        regions.append(layout.region_of(frame_face))
        fans.append(bool(frame_face.is_fan))
        run_ids.append(ids.setdefault(run.run_id, len(ids)))
        number = run_index.get(id(run))
        if number is None:
            number = run_index[id(run)] = len(runs)
            runs.append((run.covector[0], run.covector[1], run.inverse_length))
        run_objects.append(number)
        number = line_index.get(id(line))
        if number is None:
            number = line_index[id(line)] = len(lines)
            lines.append((line.a, line.b))
        line_objects.append(number)
        number = root_index.get(line.q)
        if number is None:
            number = root_index[line.q] = len(root_values)
            root_values.append(roots[line.q])
        root_numbers.append(number)
    status, found = mirror._session.hot_fact_slopes(
        regions, fans, run_ids, run_objects, line_objects, root_numbers, runs, lines, root_values, cycles, key_slope, rungs, parametric._ZERO, parametric._ZERO_PAIR,
    )
    if status == 2:
        raise pin.NativePortUnsupported(f"fact_slopes: {found}")
    if status == 1:
        raise parametric._identity_refusal(*found)
    return found


def surface_vertex_facts(mirror, plane, items, floats):
    """`[parametric._surface_vertex_facts(triangle, point, slope, floats) ...]` for `(triangle name, point, slope)` items on a `BoundSurfaceLiftV1` (SURFACE_LIFT_NATIVE_V1)."""

    _begin(mirror)
    if type(plane) is not _bound_surface():
        raise pin.NativePortUnsupported(f"surface_vertex_facts: the port reads a BoundSurfaceLiftV1, not a {type(plane).__name__}")
    return mirror.surface_vertex_facts(plane, items, floats)


def lift_vertices(mirror, points, plane):
    """`assemble.lift_vertices(points, plane)` for a `PlaneLiftV1`: `({key: position}, {key: (None, None)})`; any other lift, or an input the port does not carry, is declined."""

    _begin(mirror)
    _silhouette, _assemble, _audit, lift, _exact, _point = _kernel()
    if type(plane) is _bound_surface():
        # SURFACE_LIFT_NATIVE_V1: `locate` and `lift_known` of every point on the source triangles (`cost.CostMirror.surface_lift`)
        return mirror.surface_lift(plane, points)
    if type(plane) is not lift.PlaneLiftV1:
        raise pin.NativePortUnsupported(f"lift_vertices: the port lifts on a PlaneLiftV1 or a BoundSurfaceLiftV1, not a {type(plane).__name__}")
    positions = mirror._session.hot_plane_lift(points, plane.origin, plane.basis_a, plane.basis_b, plane.scale)
    if positions is None:
        raise pin.NativePortUnsupported("lift_vertices: an input the port does not carry (a point that is not a pair of SqrtSumV1, a coordinate that is not a finite float, a zero scale)")
    return positions, dict.fromkeys(positions, (None, None))


def apply_silhouette(mirror, source, budget):
    """`silhouette.apply_silhouette(source, budget)`, whole, with its exact side effects (see the module note)."""

    started = perf_counter_ns()
    _begin(mirror)
    silhouette, assemble, audit, _lift, _exact, _point = _kernel()
    if budget is None:
        raise pin.NativePortUnsupported("apply_silhouette without a budget: the oracle reads `budget.cap`")
    mark = audit.CUT_RIGHT_COPY_MARK
    if not isinstance(mark, str) or not mark:
        raise pin.NativePortUnsupported("the copy mark of a cut vertex is not a non-empty str")
    layout, frame_faces = source.layout, source.frame_faces
    regions = [layout.region_of(frame_face) for frame_face in frame_faces]
    cut = [tuple(pair) for pair in layout.cut_pairs(frame_faces)]
    exact = cost._exact()
    sync, slow = mirror._sync_in(exact)
    real = (exact._KNOWN_PRIMES, exact._KNOWN_PRIME_SET, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO)
    inner = budget.cap is not None
    state = (max(budget.remaining, 0), (0, 0, 0, 0, 0, 0)) if inner else (None, budget.spent_by_article())
    called = perf_counter_ns()
    try:
        result, status, detail, counts, articles, bits, native = mirror._session.hot_silhouette(
            source.polygons, source.cycles, source.positions, source.points, _uv_fact_payload(source.facts, source.uv_numerators, getattr(source, "freeze_geometry", False)), regions, cut, mark, source.lattice_alpha, source.uv_slide, silhouette.CHORD_BUDGET,
            bool(source.reverse), source.free, None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status not in cost.ORACLE_STATUSES or status != 0:
        mirror.invalidate()
        mirror.last_hot_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
        raise mirror._port_refusal(status, detail) if status not in cost.ORACLE_STATUSES else cost.NativeMirrorError(f"the native silhouette answered the outcome code {status}")
    mirror._settle_counts(exact, counts)
    kind = result[0]
    if kind == 0:
        if inner:
            budget.replay(tuple(articles))
        else:
            mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    shaped = _result(silhouette, assemble, source, result)
    mirror.last_hot_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
    problems = result[9]
    if problems:
        raise silhouette.MaterializationRefusal(silhouette.MaterializationOutcome.BATCH_DID_NOT_VALIDATE, "SILHOUETTE:" + ",".join(problems), shaped.counters)
    return shaped


def _chains(assemble, rows):
    if rows is None:
        return None, None
    boundary, interface = rows
    vertex = assemble.VertexKey
    return (
        frozenset(assemble.GeometryBoundaryChainV1(assemble.SemanticBoundaryId(text), tuple(vertex(key) for key in keys)) for text, keys in boundary),
        frozenset(assemble.GeometryInterfaceChainV1(assemble.SemanticInterfaceId(text), tuple(vertex(key) for key in keys)) for text, keys in interface),
    )


def _result(silhouette, assemble, source, result):
    """`SilhouetteV1` from the native answer, as the oracle builds it (`_Mesh.result`, `_unchanged`)."""

    kind, faces, gone, counters, note, changed, runs, fits, chains, _problems = result
    boundary, interface = _chains(assemble, chains)
    frozen = getattr(source, "freeze_geometry", False)
    if kind != 0 or frozen:
        return silhouette.SilhouetteV1(
            source.polygons, source.cycles, source.vertex_cycles, source.positions, source.facts, {}, frozenset(), counters, note if frozen else "", boundary_chains=boundary, interface_chains=interface,
        )
    polygons = [[] for _ in source.polygons]
    merged = {}
    for index, ring, others in faces:
        polygons[index].append(ring)
        if others:
            merged[(index, ring)] = others
    gone = frozenset(gone)
    return silhouette.SilhouetteV1(
        polygons,
        [[item for item in cycle if item[0] not in gone] for cycle in source.cycles],
        None if source.vertex_cycles is None else [[item for item in cycle if item[0] not in gone] for cycle in source.vertex_cycles],
        {key: value for key, value in source.positions.items() if key not in gone},
        {slot: value for slot, value in source.facts.items() if slot[1] not in gone},
        merged,
        gone,
        counters,
        note,
        changed,
        runs,
        tuple(fits),
        boundary,
        interface,
    )


def source_lift(mirror, plane, positions, triangles, host_positions, step, polygons, points, budget, reverse):
    """`materialize.domain._sourced(...)`: `lift_source_vertices`, `rebind_offset_normals` (the oracle's own function), `settle_emitted_faces`, whole, with the exact side effects of the
    triangulations. Returns `(faces, SourceLiftV1, SourceFacesV1)`; an exact outcome of the oracle in the settle (exhaustion, ...) is raised after the normals were rebound, as the oracle does."""

    started = perf_counter_ns()
    _begin(mirror)
    from cftuv_envelope.materialize import source_lift as law

    mark = law.CUT_RIGHT_COPY_MARK
    if not isinstance(mark, str) or not mark:
        raise pin.NativePortUnsupported("the copy mark of a cut vertex is not a non-empty str")
    exact = cost._exact()
    sync, slow = mirror._sync_in(exact)
    real = (exact._KNOWN_PRIMES, exact._KNOWN_PRIME_SET, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO)
    state = None if budget is None else (budget.cap, budget.spent_by_article())
    called = perf_counter_ns()
    try:
        result, status, detail, counts, articles, bits, native = mirror._session.hot_source_lift(
            positions, triangles, host_positions, step, mark, polygons, points, bool(reverse), None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status not in cost.ORACLE_STATUSES:
        mirror.invalidate()
        mirror.last_hot_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
        raise mirror._port_refusal(status, detail)
    mirror._settle_counts(exact, counts)
    mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    (final, (lifted, moved, displaced, unavailable, kept, total), (worst, max_lifted, metres, followed, drivers, max_follow)), faces = result
    sourced = law.SourceLiftV1(
        positions=final, lifted=lifted, moved=moved, displaced=displaced, unavailable=unavailable, kept_for_orientation=kept, total=total, worst_displaced=worst,
        max_lifted_displacement=max_lifted, budget=metres, followed=followed, followed_drivers=drivers, max_follow_displacement=max_follow,
    )
    law.rebind_offset_normals(plane, positions, sourced)
    mirror.last_hot_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
    if status != 0:
        cost.OpResult(status, None, detail, counts, articles, (), None).raise_for(budget)
        raise cost.NativeMirrorError(f"the native source lift answered the outcome code {status}")
    if faces is None:
        return polygons, sourced, law.SourceFacesV1(0.0, 0, 0)
    settled, worst_plane, cut, flipped = faces
    return settled, sourced, law.SourceFacesV1(worst_plane, cut, flipped)


def _uv_fact_payload(facts, uv_numerators, freeze_geometry=False):
    """Физические станции неизменны; новая UV-таблица имеет отдельного владельца."""

    if type(facts) is not dict or (uv_numerators is not None and type(uv_numerators) is not dict):
        raise pin.NativePortUnsupported("physical/UV facts must be dictionaries")
    return facts if uv_numerators is None else ((facts, uv_numerators, True) if freeze_geometry else (facts, uv_numerators))


def assemble_batch(mirror, *, frame_faces, cycles, positions, polygons, facts, layout, scale, lattice_alpha, edge_faces, request, source_revision, patch_domain_id, contract_versions,
                   diagnostics, vertex_cycles=None, merged_frames=None, chains=None, uv_numerators=None):
    """`assemble.assemble_batch(...)`: the records natively (`assemble_hot.rs`), the diagnostics, the contract versions and the batch here, as the oracle builds them.

    The frame faces are read here (a few per domain: the region, the claim number, the lineage of the provenance, the physical edges, the chain uses, the run's
    lineage, the station model); a layout that is not the oracle's `Layout`, an attribute the frame face does not have, or anything the Rust side declines is
    `NativePortUnsupported` (the dispatcher runs the oracle on the same input; nothing was built that it keeps)."""

    started = perf_counter_ns()
    _begin(mirror)
    _silhouette, assemble, audit, _lift, _exact, _point = _kernel()
    if type(layout) is not assemble.Layout:
        raise pin.NativePortUnsupported(f"assemble_batch: the layout is a {type(layout).__name__}, not assemble.Layout")
    try:
        frames = [
            (layout.region_of(item), layout.claim[item.claim_key], (*item.run.lineage_ids, *assemble._claim_lineage(item)), tuple(item.physical_edge_ids), tuple(item.chain_use_ids),
             tuple(item.run.lineage_ids), item.station_model)
            for item in frame_faces
        ]
        cut = () if chains is not None else [tuple(pair) for pair in layout.cut_pairs(frame_faces)]
        material = assemble.MaterialId(request.material_policy_id.value)
    except Exception as error:  # noqa: BLE001 - the oracle meets the same input and names it itself
        raise pin.NativePortUnsupported(f"assemble_batch: a frame face the port does not read ({type(error).__name__}: {error})") from None
    called = perf_counter_ns()
    from . import materialized_buffers

    done, records = mirror._session.hot_assemble(
        frames, edge_faces, cycles, vertex_cycles, positions, polygons, _uv_fact_payload(facts, uv_numerators), merged_frames, chains, cut, audit.CUT_RIGHT_COPY_MARK, lattice_alpha, scale, material, materialized_buffers.capture_enabled(),
    )
    returned = perf_counter_ns()
    if not done:
        raise pin.NativePortUnsupported(f"assemble_batch: {records}")
    vertices, faces, station_facts, regions, boundary, interface, operand = records
    batch = assemble.GeometryBatchV1(
        schema_version=assemble.GEOMETRY_BATCH_SCHEMA_V1,
        source_revision=source_revision,
        decal_request_id=request.decal_request_id,
        patch_domain_id=patch_domain_id,
        vertices=vertices,
        faces=faces,
        station_facts=station_facts,
        semantic_regions=regions,
        boundary_chains=boundary,
        interface_chains=interface,
        diagnostics=frozenset(diagnostics()),
        contract_versions=frozenset(assemble.ContractVersionId(x) for x in contract_versions),
        semantic_digest=assemble.SemanticDigestValue(assemble.PENDING_SEMANTIC_DIGEST),
    )
    materialized_buffers.remember(batch, operand)
    mirror.last_assemble_timings = (called - started, returned - called, perf_counter_ns() - returned)
    return batch
