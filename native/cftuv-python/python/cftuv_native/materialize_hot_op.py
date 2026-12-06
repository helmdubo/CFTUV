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
`stale(<file>)` and a call refuse (`NativePortStale`); the functions of files that change for other reasons (`SHAPE_FUNCTIONS`) are checked by the verdict, by the digest
of their source and of what they read from their module (MIRRORED_READS_V1): a moved one is `stale(<file>:<function>)`.
"""

from __future__ import annotations

import dataclasses
import importlib
import sys
from fractions import Fraction
from time import perf_counter_ns
from types import MappingProxyType

from . import codec, cost, pin
from .materialize_hot_approved_pins import APPROVED as _APPROVED

OPERATION = "materialize_hot"

#: The pins the operation answers under: exactly the gate-approved table (empty: `unavailable`).
APPROVED_PINS = MappingProxyType(_APPROVED)

#: `(module, function, digest)`: functions of files the pin does not hold whole that the Rust code mirrors; the digest is `pin.mirrored_digest` (the source and
#: what the function reads from its module, MIRRORED_READS_V1), checked by the verdict.
SHAPE_FUNCTIONS = (
    ("materialize/audit.py", "location_key", "3945a06a259d6db7e31314a06519d17a7fa55b4c06ddbaff390cc33b5399ce92"),
    # the port replaces the whole body of the oracle `domain._sourced` (lift at the host, the rebinding of the normals, the settle of the faces)
    ("materialize/domain.py", "_sourced", "74662f12e62561b57b9acf34c2ed8366b6fa6488c1f4fe2cc86a04f1d5431115"),
    ("materialize/mesh.py", "decimal_of", "f446b4b3cf94868fb412bd8dc801ed1e35547b18bd186fb01a407f297d75a7d3"),
    ("ids.py", "OpaqueId.__post_init__", "e0f93f57af960b5533329678d2d2b0c2009e19689bd50ab4c013fe911c823bc3"),
    # `canonical_json.rs` (MATERIALIZE_DIGEST_NATIVE_V1): the canonical tree, the C encoder's settings, the canonical Decimal and the wire-default fields
    ("codec.py", "to_canonical_data", "48299270635d518eb264a8dc93a1671f74c36482b786822e7d5022009eaf31f9"),
    ("codec.py", "_canonical_decimal", "de2044909e7195d5eadd4bf2e026c43bc40e2ef02ac0f649fa9d1ab8014a869f"),
    ("codec.py", "_build_text_encoder", "7c274cdcdc762797b8c4e8e11dae55cd91f543a4f85c02c0e3b67745e3ddc447"),
    ("codec.py", "canonical_json_bytes", "1a361d326ca44d95cac44ee27eb29c3ceab3eb76cf4d959a6307c5d42807b8ef"),
    ("codec.py", "_json_sort_key", "fedad49b8e1da5dde87f6477491562c0c30156cb80289e727d262577c6a67da8"),
    ("schema.py", "is_wire_default_field", "e4accc7401fd11cb4ca21a2560384075778cb297893a9c66c2595abc9ff4988b"),
    # `materialize_hot.rs` `key_slopes` (MATERIALIZE_CERTIFICATE_NATIVE_V1): the slopes of the moving coverage points by the identity of the point, per vertex key
    ("materialize/parametric.py", "key_slopes_of", "b55afacbaa4b06c59ce7c20cf0da7f0bdb94a05bd6ce28a486143195ea0a2d60"),
    ("materialize/parametric.py", "point_slopes_of", "bfa483f35da4fb26c8c7f6eced7839ac3ea912f45833f027d1c326a5f6102623"),
    # `materialize_hot.rs` `instantiate` (MATERIALIZE_INSTANTIATE_NATIVE_V1): the coverage of a width step from its template (`faces.doubled_shoelace` is pinned whole)
    ("wavefront/coverage_template.py", "instantiate", "8553c4841270a1a80439a8c6d0c49399aff8a0a5de8b7c5bd206c94455ac9b4f"),
    ("wavefront/coverage_template.py", "_points_of", "54468cd8a5149deef8e98355662076889b0810358f9a47484666085c6f6951dc"),
    ("wavefront/coverage_template.py", "CutPointV1.at", "78926f45f5da3c198fcf24caae80e0650d943757a66bfafce4c5490399dd6c3e"),
    ("materialize/parametric.py", "_point_identity", "8188dff341887f3c478f25367ce54b6c741f0606116a1f86de3f8ef9887a13e1"),
    # `cftuv_clip::surface::vertex_facts` (SURFACE_LIFT_NATIVE_V1): the exact facts of a moving vertex the certificate reads (`lift_surface.py` and `lift.py` are pinned whole)
    ("materialize/parametric.py", "_surface_vertex_facts", "b759a281d7bf73639fa1f068de98addfa54127e07f85841b65819b38e32f6fa9"),
    ("materialize/parametric.py", "_surface_vertex_facts_of", "0f467f3734058c26c56f8d0bedb0c2a1bce3c5d9c7ed6b67ff23bec85d246cd0"),
    ("materialize/parametric.py", "_leaves_edge", "96da3de914f797249a0dd199026b6fb3db474760cf12595d9271b9b620fb14ef"),
    ("materialize/parametric.py", "_edge_slope", "218b3b9fffa39f73e10229f57cfc7518d649b7b222558885bdbe0af9946f5ac7"),
    ("materialize/parametric.py", "_float", "1bbcfcfc0c6534fcf1424396b93443048666a25269e7cb3a37f92f6d3ce276fd"),
    # `side_cut.rs` (SIDE_CUT_NATIVE_V1): the inputs of a side cut of the drag certificate and the slopes by the second differences of three cuts
    ("materialize/parametric.py", "_side_inputs", "16f482e4bb454a686b8867b776b4a325525ac17edff1696f38101e0098ac7b6b"),
    ("materialize/parametric.py", "_shifted", "e69cb3b5dcef8d983007388b09d268243ebb4edfc4083a98702e99801d7cf4fb"),
    ("materialize/parametric.py", "_nonzero", "da1662605d241bb556a444cbe8b98a995259b0afa005dcea0f8ed9b55b0f9d65"),
    ("materialize/parametric.py", "_clip_slope_values", "219c7affaa43be29132c020a6eb74688a1e17704b306aac440ce08476c72183a"),
    ("materialize/parametric.py", "_second_difference_slope", "f705855327e023a6e45be039cc884a2a94d5ed71ad822a412109630c82da74c9"),
    # `certificate.rs` (CERTIFICATE_SIDE_CUTS_NATIVE_V1): the attempts of the side cuts, one side cut (`clip.py` is pinned whole by the clip pin) and the structure they are checked by
    ("materialize/parametric.py", "_clip_slopes_at", "b75ffabe7a9ac68acb58a7b697c93eb6f2433772ed44fc811ceac43f61a4db63"),
    ("materialize/parametric.py", "_side_cut", "4e6f476d1c87e916d7e4e5ad167f578ff24cf619c8ce599fe2e743faf2e6e6e1"),
    ("materialize/parametric.py", "_shape", "cb51e212669bcd803a7d685f108a49eff33ddcc80d641c1738585f3efa9fa06b"),
    # `certificate.rs` (CERTIFICATE_CORE_NATIVE_V1): the arrays of the certificate after the slopes, the slope of a lifted position, the rate of the offset normal, the floats of the facts
    ("materialize/parametric.py", "_certificate_tail", "3805b747eedc4ea8dc518b3890c63615e032933fdf45614eda325e03ef954850"),
    ("materialize/parametric.py", "_triangle_slope", "0261f5faab49c43d81efeac7feb15e0aa1fe20353d759bb8bbd3c0d416a7f0e9"),
    ("materialize/parametric.py", "_normal_rate", "3eb42fefc43dc42aafb07ddf593443abdaf1f5596b0ff62fac721599f3d52071"),
    ("materialize/parametric.py", "_fact_floats", "24a2acd1582f5663c1251b0ce02cfb60f924761a4893b476a1777cb1eda71b80"),
    ("materialize/parametric.py", "_uniform_loop_slopes", "51931bb764b62bc795338ab68a19c37ed5aeaac95619d627573111dbf97e670c"),
    # `certificate.rs::flat` (CERTIFICATE_FLAT_NATIVE_V1): the slope of a position lifted onto the exact plane of a flat domain (`lift.py` is pinned whole)
    ("materialize/parametric.py", "_plane_slope", "e3215dfbfc726d69ca612b2b6d5f2b9cc94ee0c0384657288206c62167195f41"),
    # `materialize_w1_op._replay_positions`: the hits, misses and positions memory of the slope source the native certificate keeps as the oracle's loop would
    ("materialize/parametric.py", "_SlopeSource.position", "997f049599154e26669ca88dc61979ca89e20d8138bf3cea6c2af8bdb6a39f18"),
    ("materialize/uv_uniform.py", "uniform_uv_slopes", "a0d2fa1d67789ce9dbabea067eb95e8cad383c332719cd0c0304a46364b21a65"),
    # `memo_key.rs` (CLIP_MEMO_KEY_NATIVE_V1): the canonical record of the arguments of the clip stage and its sha256
    ("materialize/clip_memo.py", "_encode", "458a2807487c765860d7957607761d976db9b4c74c3722c55bada71ce617dfa9"),
    ("materialize/clip_memo.py", "clip_key", "8ae6d8b48c22ab1a71d73c6dad2d2d10ca1f58f6139a8a22f1b686a2657c1421"),
    # `straight_uv.rs` (STRAIGHT_UV_NATIVE_V1): `map_straight_uv` whole - the islands and numbers of the unfold, the chart, the interpolation, the forms, the measures and
    # the triangulation of an emitted face (`lift.py` with `sqrt_sum_binary64` is pinned whole; the unfold's constants are checked by `_check_unfold`)
    ("materialize/uv_straighten.py", "_straight_uv", "6ebd215457b981115f68b708a6b483f55158af34aefd10bb910fb230c3c54b1d"),
    ("materialize/uv_straighten.py", "unfold_input", "48aeb801b0c6a64365c507d7c9e647d3dfd4866985c14ca1267bb115bdc0e833"),
    ("materialize/uv_straighten.py", "_run_station", "a57133ed9df8c4c45b68504c237dd701a2122d20c8fb4c7d2ff2dfb84ad59c37"),
    ("materialize/uv_straighten.py", "_chart", "03aa3d6483f8f4b34b842161031c993b0e22e5754d9a6f5e03829a8d0b9fb644"),
    ("materialize/uv_straighten.py", "_located", "96a64e569b158c621772de71ce188ba7e3c1692432f29bb5df139169b877b41d"),
    ("materialize/uv_straighten.py", "_exact", "601533c9cda9af94250eed457f2c24a3d12d5a43a90b052c12b171a639809864"),
    ("materialize/uv_straighten.py", "_emitted_measures", "e02ae8966e13cd74f7f3e485e5aea26023a6173a3304c35bd7c538aa16a9bc00"),
    ("materialize/uv_unfold.py", "polyfill", "e6173355efdd599d67eed71dab645def792d92ac03fe257b07b664b079449643"),
    ("materialize/uv_unfold.py", "_cross", "b7b975803f21555c697156fa20bf735df7c8939256489f84d5360c84c5cb145c"),
    ("materialize/uv_unfold.py", "_sign", "0f80227ecc3b93af1b9f11136d745c0a32edee12d865eccaed94076ccca4a9fb"),
    ("materialize/uv_unfold.py", "_doubled_area", "0850bb6fafda6d7bdd300956199963a4758aed0381b9d8b11d96fe4327ea1db6"),
    # `fact_slopes.rs` (FACT_SLOPES_NATIVE_V1): the pure part of `_fact_slopes` after its roots (`_fact_floats` and `_float` are above; `exact_sqrt_sum.py` is pinned whole)
    ("materialize/parametric.py", "_fact_slopes_of", "501921e203b11155ed1ebe30f9a0ca2bd796a3334da5fb93cfe0c4ab13f8aea6"),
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
    """`("unavailable",)` without approved pins, `("unsupported_python",)`, `("stale", names)` or `("available",)`; once per process (until `refresh()` or
    `pin.refresh()`). The names are the pinned files that differ and the mirrored functions (`file:name`) whose digest moved: the source and what it reads from
    its module (MIRRORED_READS_V1), so a constant or an import of the reference that moved in the file or in the live module stales the operation at the next
    verdict."""

    found = pin._VERDICTS.get(OPERATION)
    if found is None:
        if not APPROVED_PINS:
            found = ("unavailable",)
        elif not pin.python_supported():
            found = ("unsupported_python",)
        else:
            root = pin.kernel_root()
            stale = tuple(name if pin.digest(root, name) is not None else f"{name} (missing)" for name, wanted in APPROVED_PINS.items() if pin.digest(root, name) != wanted)
            live = shape_digests()
            stale += tuple(f"{file}:{name}" for file, name, wanted in SHAPE_FUNCTIONS if live[(file, name)] != wanted)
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
    """The digest of a mirrored function (a property is its getter): its source (CRLF as LF) and what it reads from its module (`pin.mirrored_digest`, MIRRORED_READS_V1)."""

    return pin.mirrored_digest(function)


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
    # the mirrored functions (`SHAPE_FUNCTIONS`) are checked by the verdict, which `refresh()` renews
    pin.check_shapes(
        (
            ("materialize/silhouette.py", "SilhouetteInputV1 fields", _names(silhouette.SilhouetteInputV1) == SILHOUETTE_INPUT_FIELDS),
            ("materialize/silhouette.py", "SilhouetteV1 fields", _names(silhouette.SilhouetteV1) == SILHOUETTE_FIELDS),
            ("materialize/lift.py", "PlaneLiftV1 fields", _names(lift.PlaneLiftV1) == PLANE_FIELDS),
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
