"""W1 of the MATERIALIZE chain as a WHOLE operation: `mesh.exact_mesh` and `mesh.canonical_triangles`, native, with the oracle's side effects.

The unit the product replaces is what `domain._assemble` and `domain._at_host_positions` call (through `backend.materialize_w1_compute`): the vertices of the merged faces of a domain,
their exact `(s, r)`, their faces (`exact_mesh`), and the second, canonical triangulation of the same faces (`canonical_triangles`, which pays again when it is called). Everything the
oracle does besides returning a value is part of the answer and is reproduced here by `CostMirror.exact_mesh` / `CostMirror.canonical_triangles` (this module holds their bodies, so that
`cost.py` stays what it is): the six articles of the budget (one `radical` per distinct squared speed, every exact sign the binary64 filter cannot decide), the four tables of the
canonicalization memory with their order, `SIGN_COUNTS`, `UNBUDGETED_WORK` for a call without a budget, the lines `SOURCE_VERTEX_NAME_DROPPED` appended to `notes` in place, and the real
exceptions with the oracle's text.

The texts that need Python objects are composed HERE from structured fields the extension returns, never in Rust: `owner {owner}: ... differ from the face` takes the `repr` of the owner tuple
of the face (or of the part of its merged run) it names, and `STATION_VALUE_CONFLICT` takes the `Decimal` text of the answers (`mesh.decimal_of`, the oracle's own function, so the context and the
rounding are the oracle's).

Around the clip stage (`clip.cut_domain`, `domain._at_host_positions`), on the same mirror: `chord_stations` (CHORD_STATIONS_NATIVE_V1, `mesh.station_values` of the new vertices of the
clip with `chords` and `anchors`), `seam_edges` and `piece_triangles` (CLIP_STAGE_NATIVE_V1, the seam edges the clip may not cut and the triangles of the emitted pieces).

Before the frames, on the same mirror: `covered_regions` (COVERED_REGIONS_NATIVE_V1, `domain._covered_regions` whole: the match of the coverage faces, the merge of
the faces of one chain on one line with the exact signs of its simplicity, the area check), checked by its own verdict (`COVERED_REGIONS_FUNCTIONS`); every
input on which the reference refuses is declined by name with nothing applied, and the reference answers it; an exhausted budget is the reference's own
exception after its effects. Before the frames too: `station_flows` (STATION_FLOWS_NATIVE_V1, `stations._flow_tables`). Both hold `cost.NATIVE_LOCK`.

What the oracle reads LIVE, and what the shim does about it: `mesh.VERIFY_PLAIN_AFFINE` (a test turns it on to force the exact check of a plain face and an `AssertionError`): read at the call, a port
refusal when on.

A refusal of the PORT (`NativePortStale`, `NativePortUnsupported` whenever it is raised, an input the port does not carry) leaves every Python-visible state exactly as it was before the call
(articles, `SIGN_COUNTS`, `UNBUDGETED_WORK`, the four memory tables with their order, the lines of `notes`): the caller runs the oracle on the same budget, notes and tables. An exception of the
ORACLE (`MaterializationRefusal`, `ExactCanonicalizationWorkBudgetExhausted`) leaves the partial effects the oracle's exception leaves.
"""

from __future__ import annotations

import dataclasses
from collections import Counter
from fractions import Fraction
from time import perf_counter_ns

from . import codec, cost, lazy_batch, pin

OPERATION = "materialize_w1"
STATUS_REFUSAL = 11

RESULT_FIELDS = ("cycles", "points", "facts", "polygons", "tally", "rungs")
FRAME_FACE_FIELDS = (
    "face", "line", "claim_key", "frame_key", "station_model", "run", "fan_station", "physical_edge_ids", "chain_use_ids", "chain_ids", "flow_key", "instance_claim",
)
COVERED_FACE_FIELDS = (
    "region_id", "owner", "envelope_spec_id", "envelope_instance_id", "points", "doubled_area", "source_chain_id", "merged_owners", "parts",
)
RUN_FIELDS = ("run_id", "chain_id", "chain_use_id", "run_index", "origin", "direction", "s_origin", "inverse_length", "covector", "physical_edge_ids", "lineage_ids")
LINE_FIELDS = ("a", "b", "c", "q")
TABLE_NAMES = ("node_vertex_ids", "joins", "frame_of_run")

#: `(file, function, sha256 of its source)`: the functions of files too shared to pin whole (`stations.py`) that the Rust code mirrors. `native_status` does not see them; the binding does.
SHAPE_FUNCTIONS = (
    ("materialize/stations.py", "station_of", "68900847571a0606cf294d4af465d36fdc8d16185e1e1bc75d8e372423fdf7b3"),
    ("materialize/stations.py", "transverse_root", "4a670747ee0392626a286095ded34acb97738170fa457a117ade548a64c846a1"),
    ("materialize/stations.py", "transverse_of", "84452717ce01ee19774ae8c2048e0311bd1b653eb200bb2870efc8ea8d24a7d3"),
    ("materialize/stations.py", "ChainStationTableV1.join_station", "74ac842508c9c1bd457472e3bd81356201a599d7fb1b48b00a5b2d920fb95e59"),
    ("materialize/stations.py", "ChainStationTableV1.cut_join_station", "3f945e2850f612b9990cc76a1fa698b1712c2ac8213e599d04af72d76f0fcc17"),
)

#: `(file, function, digest)`: what `covered_regions` (COVERED_REGIONS_NATIVE_V1, `covered_regions.rs`, `cftuv_mesh::coalesce`) mirrors past the pinned files
#: (`coalesce.py`, `wavefront/faces.py` and `exact_sqrt_sum.py` are pinned whole by the W1 pin): the reference it replaces whole and the area check it calls. The
#: digest is `pin.mirrored_digest` (MIRRORED_READS_V1), checked by `covered_regions_verdict`: a moved one is `NativePortStale` and the reference answers by name.
COVERED_REGIONS_FUNCTIONS = (
    ("materialize/domain.py", "_covered_regions", "a978761ce8d91817f220953e46af96aa14c2a51a79212e14d3f55d09ff59513c"),
    ("materialize/domain.py", "_merged_area_gap", "810ce3388f7f36ac3d4ee76ea268948c2afe53a25ef8e39685cb10ca98524414"),
)

#: The verdict key of `covered_regions` in `pin._VERDICTS` (and in `native_status()`).
COVERED_REGIONS_OPERATION = "materialize_w1.covered_regions"

#: Why `covered_regions` declined, by the text of the refusal (a measuring aid; the reference answered each of them).
COVERED_REGIONS_DECLINES: dict = {}

#: How many distinct texts a table of declines keeps (the rest are counted under `(other)`).
COVERED_REGIONS_DECLINE_TEXTS = 32

#: Why `station_flows` (STATION_FLOWS_NATIVE_V1) declined, by the text of the refusal (a measuring aid; the reference answered or raised each of them).
STATION_FLOWS_DECLINES: dict = {}

#: The fields of `stations.StationEdgeV1`, in the order `station_flows.rs` sets its slots.
EDGE_FIELDS = ("run_id", "chain_id", "chain_use_id", "physical_edge_id", "start", "end", "start_vertex_id", "end_vertex_id", "along_chain_use")

_KERNEL: list = []


def covered_regions_verdict() -> tuple:
    """`("available",)`, `("unsupported_python",)` or `("stale", names)` of `COVERED_REGIONS_FUNCTIONS` (`file:name` whose digest moved or that the kernel lacks); once
    per process (until `pin.refresh()`); under the whole-reference verdict (`pin.certified`) `available` without the digests."""

    found = pin._VERDICTS.get(COVERED_REGIONS_OPERATION)
    if found is None and not pin.python_supported():
        found = pin._VERDICTS[COVERED_REGIONS_OPERATION] = ("unsupported_python",)
    if found is None and pin.certified():
        # PIN_REFERENCE_CERTIFIED_V1: the digests of the functions are the exact path's (a function of the certified tree's text)
        found = pin._VERDICTS[COVERED_REGIONS_OPERATION] = ("available",)
    if found is None:
        import importlib

        stale = []
        for file, name, wanted in COVERED_REGIONS_FUNCTIONS:
            try:
                live = source_digest(_resolve(importlib.import_module("cftuv_envelope." + file[: -len(".py")].replace("/", ".")), name))
            except (AttributeError, ImportError, OSError, TypeError):
                live = None
            if live != wanted:
                stale.append(f"{file}:{name}")
        found = ("stale", tuple(stale)) if stale else ("available",)
        pin._VERDICTS[COVERED_REGIONS_OPERATION] = found
    return found


def _note_decline(table: dict, detail) -> None:
    """Counts a decline of a port by the text of its refusal (at most `COVERED_REGIONS_DECLINE_TEXTS` texts, the rest under `(other)`)."""

    if detail:
        text = str(detail[0])[:200]
        text = text if text in table or len(table) < COVERED_REGIONS_DECLINE_TEXTS else "(other)"
        table[text] = table.get(text, 0) + 1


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


def _kernel():
    """The kernel modules and classes the drop-in is built from (on `sys.path`), resolved on first use."""

    if not _KERNEL:
        from cftuv_envelope import exact_sqrt_sum
        from cftuv_envelope.contracts.geometry_batch import DecalTopologyLawV1
        from cftuv_envelope.materialize import admit, coalesce, frames, mesh, stations
        from cftuv_envelope.wavefront import event_time

        _KERNEL.append((exact_sqrt_sum, mesh, frames, coalesce, stations, event_time, admit, DecalTopologyLawV1))
    return _KERNEL[0]


def shape_digests() -> dict:
    """`{(file, function): digest or None}` of the `SHAPE_FUNCTIONS`, read from the live kernel (`None`: the function or its source is gone)."""

    _exact, _mesh, _frames, _coalesce, stations, _time, _admit, _law = _kernel()
    found = {}
    for file, name, _wanted in SHAPE_FUNCTIONS:
        try:
            found[(file, name)] = source_digest(_resolve(stations, name))
        except (AttributeError, OSError, TypeError):
            found[(file, name)] = None
    return found


def bind(mirror) -> None:
    """Hands the result classes to the extension, after checking they have the shape the Rust side reads and builds (`NativePortStale` else)."""

    exact, mesh, frames, coalesce, stations, event_time, admit, laws = _kernel()
    pin.check_shapes(
        (
            ("materialize/mesh.py", "ExactMeshV1 fields", _names(mesh.ExactMeshV1) == RESULT_FIELDS),
            ("materialize/frames.py", "FrameFaceV1 fields", _names(frames.FrameFaceV1) == FRAME_FACE_FIELDS),
            ("materialize/coalesce.py", "CoveredFaceV1 fields", _names(coalesce.CoveredFaceV1) == COVERED_FACE_FIELDS),
            ("materialize/stations.py", "StationRunV1 fields", _names(stations.StationRunV1) == RUN_FIELDS),
            ("wavefront/event_time.py", "SupportLineV1 fields", _names(event_time.SupportLineV1) == LINE_FIELDS),
            ("materialize/stations.py", "ChainStationTableV1 has the tables W1 reads", all(name in _names(stations.ChainStationTableV1) for name in TABLE_NAMES)),
            ("materialize/admit.py", "MaterializationOutcome names", all(name in admit.MaterializationOutcome.__members__ for name in ("BATCH_DID_NOT_VALIDATE", "TESSELLATION_DID_NOT_CLOSE"))),
            ("contracts/geometry_batch.py", "DecalTopologyLawV1 members", hasattr(laws, "PLANAR_POLYGONS_V1") and hasattr(laws, "QUAD_STRIPS_V1")),
        )
    )
    if not pin.certified():  # PIN_REFERENCE_CERTIFIED_V1: the digests of the mirrored functions are the exact path's (a function of the certified tree's text)
        live = shape_digests()
        pin.check_mirrored_functions(OPERATION, tuple((file, f"{name} is the function the Rust code mirrors", live[(file, name)] == wanted) for file, name, wanted in SHAPE_FUNCTIONS))
    try:
        mirror._session.bind_w1(exact.SqrtSumV1, Fraction, mesh.ExactMeshV1, Counter)
    except TypeError as error:
        if "raw slot access was forced" in str(error):
            raise  # the refusal of a forced slot mode (CFTUV_NATIVE_SLOTS=raw): not a change of the oracle's classes
        raise pin.NativePortStale(f"the oracle classes the native W1 is built from changed: {error}") from None
    mirror._w1_bound = True


def _owner_of(frame_faces, face: int, part: int):
    """The `owner` a text of the oracle names: that of the merged face, or of the part of its merged run."""

    covered = frame_faces[face].face
    return covered.owner if part < 0 else covered.parts[part].owner


def _raise_refusal(detail, frame_faces, table) -> None:
    """The `MaterializationRefusal` of the oracle for a refused mesh (after every effect was applied), with its text composed from the structured detail."""

    _exact, mesh, frames, _coalesce, _stations, _time, admit, _laws = _kernel()
    outcomes = admit.MaterializationOutcome
    kind = detail[0]
    if kind == "collision":
        _kind, key, region, place = detail
        raise frames.MaterializationRefusal(outcomes.BATCH_DID_NOT_VALIDATE, f"VERTEX_KEY_COLLISION: {key} names two different points (region {region}, {place})")
    if kind == "conflict":
        _kind, key, region, face, answered = detail
        owner = frame_faces[face].face.owner
        text = ", ".join(f"{name}=(s {mesh.decimal_of(s, table.scale):.6f}, r {mesh.decimal_of(r, table.scale):.6f})" for name, s, r in answered)
        run_id = answered[-1][0]
        raise frames.MaterializationRefusal(
            outcomes.BATCH_DID_NOT_VALIDATE,
            f"STATION_VALUE_CONFLICT: vertex {key} in region {region} has two (s, r) answers from owner {owner}: {text}",
            station_conflict=(run_id, *(name for name, _s, _r in answered[:-1])),
        )
    if kind == "not_closed":
        _kind, face, part, what = detail
        raise frames.MaterializationRefusal(outcomes.TESSELLATION_DID_NOT_CLOSE, f"owner {_owner_of(frame_faces, face, part)}: {what} differ from the face")
    if kind == "no_triangulation":
        _kind, face, part, points = detail
        raise frames.MaterializationRefusal(outcomes.TESSELLATION_DID_NOT_CLOSE, f"owner {_owner_of(frame_faces, face, part)}: {points} contour points")
    raise pin.NativePortUnsupported(f"the native W1 answered a refusal it cannot name: {kind!r}")


def _begin(mirror):
    """`(sync, slow, real tables)` of a call, after the pin check and the binding."""

    pin.require(OPERATION)
    if not mirror._w1_bound:
        bind(mirror)
    exact = cost._exact()
    sync, slow = mirror._sync_in(exact)
    real = (exact._KNOWN_PRIMES, exact._KNOWN_PRIME_SET, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO)
    return exact, sync, slow, real


def exact_mesh(mirror, frame_faces, region_ids, layout, table, notes, chord_names, lattice_alpha, budget, chart_cw, law, exact_plane, lap=None, consumed_piece=True):
    """`mesh.exact_mesh(frame_faces, region_ids, layout, table, notes, chord_names, lattice_alpha, budget, chart_cw, law, exact_plane, lap, consumed_piece)`, whole, with its exact side effects (see the module note).

    Returns the oracle's `ExactMeshV1`. `lap` is called as the oracle calls it, after the stations and after the tessellation, but only once the call is over: the clock sees the whole operation under
    `STATIONS_UV` and a moment under `TESSELLATE`.
    """

    _exact_module, mesh, _frames, _coalesce, _stations, _time, _admit, laws = _kernel()
    if mesh.VERIFY_PLAIN_AFFINE:
        raise pin.NativePortUnsupported("mesh.VERIFY_PLAIN_AFFINE is on: the oracle checks every plain face and raises an AssertionError the port does not claim")
    started = perf_counter_ns()
    exact, sync, slow, real = _begin(mirror)
    code = 0 if law is laws.PLANAR_POLYGONS_V1 else 1 if law is laws.QUAD_STRIPS_V1 else 2
    regions = [layout.region_of(frame_face) for frame_face in frame_faces]
    state = None if budget is None else (budget.cap, budget.spent_by_article())
    called = perf_counter_ns()
    try:
        result, status, detail, counts, articles, bits, native = mirror._session.w1_exact_mesh(
            frame_faces, region_ids, regions, table, notes, chord_names, lattice_alpha, bool(chart_cw), code, bool(exact_plane), bool(consumed_piece),
            None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status not in cost.ORACLE_STATUSES:
        # a refusal of the port: the extension applied nothing and forgot its mirror; neither do we apply the (zero) cost, and the mirror is forgotten here too
        mirror.invalidate()
        mirror.last_w1_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
        raise mirror._port_refusal(status, detail)
    mirror._settle_counts(exact, counts)
    mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    finished = perf_counter_ns()
    mirror.last_w1_timings = (called - started, returned - called, finished - returned, finished - started, *native)
    if status == 0:
        if lap is not None:
            lap("STATIONS_UV")
            lap("TESSELLATE")
        return result
    if lap is not None and detail[0] in ("not_closed", "no_triangulation"):
        lap("STATIONS_UV")  # the refusal is the tessellation's: the stations were done
    if status == STATUS_REFUSAL:
        _raise_refusal(detail, frame_faces, table)
    if status == cost.CLIP_STATUS_MISSING_KEY:
        raise KeyError(tuple(detail))
    cost.OpResult(status, None, detail, counts, articles, (), None).raise_for(budget)
    raise cost.NativeMirrorError(f"the native W1 answered the outcome code {status}")


def _raise_seam_refusal(detail, owner) -> None:
    """The `MaterializationRefusal` of a seam (one contour): the owner is that of the piece or of the fan."""

    _exact, _mesh, frames, _coalesce, _stations, _time, admit, _laws = _kernel()
    outcomes = admit.MaterializationOutcome
    if detail[0] == "not_closed":
        raise frames.MaterializationRefusal(outcomes.TESSELLATION_DID_NOT_CLOSE, f"owner {owner}: {detail[3]} differ from the face")
    if detail[0] == "no_triangulation":
        raise frames.MaterializationRefusal(outcomes.TESSELLATION_DID_NOT_CLOSE, f"owner {owner}: {detail[3]} contour points")
    raise pin.NativePortUnsupported(f"the native W1 seam answered a refusal it cannot name: {detail[0]!r}")


def _seam(mirror, kind, owner, text_owner, area, cycle, budget, reverse, exact_plane, tally, uv, unit, in_flow, partition, affine_known):
    """The part seam of the tessellation of ONE contour (`mesh._contour_polygons`, `mesh._fan_faces`) with the `(s, r)` of its vertices in a mapping `uv` (the oracle takes a `uv_of` callable)."""

    started = perf_counter_ns()
    exact, sync, slow, real = _begin(mirror)
    state = None if budget is None else (budget.cap, budget.spent_by_article())
    called = perf_counter_ns()
    try:
        result, status, detail, counts, articles, bits, native = mirror._session.w1_seam(
            kind, [key for key, _point in cycle], [point for _key, point in cycle], dict(uv), area, owner, bool(reverse), bool(exact_plane), unit, bool(in_flow), bool(partition),
            bool(affine_known), None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status not in cost.ORACLE_STATUSES:
        mirror.invalidate()
        mirror.last_w1_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
        raise mirror._port_refusal(status, detail)
    mirror._settle_counts(exact, counts)
    mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    mirror.last_w1_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
    polygons, items = result
    for name, value in items:
        if name.endswith("_MAX_MILLI_ALPHA"):
            tally[name] = max(tally[name], value)
        else:
            tally[name] += value
    if status == 0:
        return polygons
    if status == STATUS_REFUSAL:
        _raise_seam_refusal(detail, text_owner)
    if status == cost.CLIP_STATUS_MISSING_KEY:
        raise KeyError(detail[1])
    cost.OpResult(status, None, detail, counts, articles, (), None).raise_for(budget)
    raise cost.NativeMirrorError(f"the native W1 seam answered the outcome code {status}")


def contour_polygons(mirror, piece, cycle, budget, reverse, exact_plane, tally, uv, unit=1, in_flow=False, partition=False, affine_known=False):
    """`mesh._contour_polygons(piece, cycle, budget, reverse, exact_plane, tally, uv_of, unit, in_flow, partition, affine_known)`, whole, with `uv` a mapping `key -> (s, r)` (a test seam of the port)."""

    return _seam(mirror, 0, (), piece.owner, piece.doubled_area, cycle, budget, reverse, exact_plane, tally, uv, Fraction(unit), in_flow, partition, affine_known)


def fan_faces(mirror, frame_face, cycle, budget, reverse, exact_plane, tally, uv, affine_known=False):
    """`mesh._fan_faces(frame_face, cycle, budget, reverse, exact_plane, tally, uv_of, affine_known)`, whole, with `uv` a mapping `key -> (s, r)` (a test seam of the port)."""

    return _seam(mirror, 1, frame_face.face.owner, frame_face.face.owner, frame_face.face.doubled_area, cycle, budget, reverse, exact_plane, tally, uv, Fraction(1), False, False, affine_known)


def canonical_triangles(mirror, frame_faces, cycles, budget, reverse):
    """`mesh.canonical_triangles(frame_faces, cycles, budget, reverse)`, whole, with its exact side effects: the ear-clipped triangles of every merged face by keys."""

    started = perf_counter_ns()
    exact, sync, slow, real = _begin(mirror)
    state = None if budget is None else (budget.cap, budget.spent_by_article())
    called = perf_counter_ns()
    try:
        result, status, detail, counts, articles, bits, native = mirror._session.w1_canonical(
            frame_faces, cycles, bool(reverse), None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status not in cost.ORACLE_STATUSES:
        mirror.invalidate()
        mirror.last_w1_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
        raise mirror._port_refusal(status, detail)
    mirror._settle_counts(exact, counts)
    mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    finished = perf_counter_ns()
    mirror.last_w1_timings = (called - started, returned - called, finished - returned, finished - started, *native)
    if status == 0:
        return result
    if status == STATUS_REFUSAL:
        _raise_refusal(detail, frame_faces, None)
    cost.OpResult(status, None, detail, counts, articles, (), None).raise_for(budget)
    raise cost.NativeMirrorError(f"the native W1 answered the outcome code {status}")


@cost._serialized
def covered_regions(mirror, prepared, coverage, spans, budget):
    """`domain._covered_regions(prepared, coverage, table, spans, budget, clock)` without its clock (COVERED_REGIONS_NATIVE_V1, `covered_regions.rs`): `(items,
    MergeStatsV1, FaceMatchV1, laps)`, `laps` the `CONTOURS` marks the reference leaves before its `COALESCE`. The signs of the simplicity of the merged contours are
    paid on `budget` with the reference's side effects. Every input on which the reference refuses, and every one the port does not read, is
    `NativePortUnsupported` (nothing applied): the reference then answers on the same state. An exhausted budget in a merge is the reference's own exception,
    raised here after the effects it leaves (COVERED_REGIONS_ORACLE_OUTCOMES_V1). A moved reference (`COVERED_REGIONS_FUNCTIONS`) is `NativePortStale`. The call
    holds `cost.NATIVE_LOCK` (the extension releases the GIL while it computes), as every public method of `CostMirror` does."""

    found = covered_regions_verdict()
    if found[0] == "unsupported_python":
        raise pin.NativeUnsupportedPython(f"the native covered regions need CPython {'.'.join(map(str, pin.MINIMUM_PYTHON))} or newer")
    if found[0] == "stale":
        raise pin.NativePortStale("the native covered regions were compared with another version of the reference; changed since the pin: " + ", ".join(found[1]))
    started = perf_counter_ns()
    exact, sync, slow, real = _begin(mirror)
    _exact, _mesh, _frames, coalesce, _stations, _time, _admit, _laws = _kernel()
    state = None if budget is None else (budget.cap, budget.spent_by_article())
    called = perf_counter_ns()
    try:
        result, status, detail, counts, articles, bits, native = mirror._session.w1_covered_regions(
            prepared.regions, coverage.regions, spans, coalesce.CoveredFaceV1, None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status not in cost.ORACLE_STATUSES:
        mirror.invalidate()
        mirror.last_w1_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
        _note_decline(COVERED_REGIONS_DECLINES, detail)
        raise mirror._port_refusal(status, detail)
    mirror._settle_counts(exact, counts)
    mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    finished = perf_counter_ns()
    mirror.last_w1_timings = (called - started, returned - called, finished - returned, finished - started, *native)
    if status != 0:
        cost.OpResult(status, None, detail, counts, articles, (), None).raise_for(budget)
        raise cost.NativeMirrorError(f"the native covered regions answered the outcome code {status}")
    items, (separators, groups, unresolved), (faces_in, matched, empty), laps = result
    return items, coalesce.MergeStatsV1(separators, groups, unresolved), coalesce.FaceMatchV1(faces_in, matched, empty), laps


@cost._serialized
def station_flows(mirror, context, uses, by_use, flows, gram, budget):
    """`stations._flow_tables(context, uses, by_use, flows, gram, budget, skips, unnamed, cuts)` without its in-place appends (STATION_FLOWS_NATIVE_V1,
    `station_flows.rs`): `(runs, edges, restarted, flow_of_run, frame_of_run, joins, skips, unnamed, cuts)`, `restarted` a set, the last three what the
    reference appends to its lists, in its order. The radicals of the lengths are paid on `budget` (the six articles of the exact work, the same canonicalization
    memory); an exhausted budget or a negative length is the reference's own exception, raised here after the effects its loop leaves
    (STATION_FLOWS_ORACLE_OUTCOMES_V1). Every other input on which the reference raises, and every one the port does not read (record classes other than the
    ones it builds), is `NativePortUnsupported` (nothing applied): the reference then runs on the same state. The texts the records carry are the reference's
    constants, read here at the call (`OPENING_FRAME_SUFFIX`, the `SKIP_*` of a use). No digest of the reference guards it at run time: the wheel-free
    `test_station_flows_reference_is_the_ported_one` (tests/test_architecture.py) and the parity tests do, in CI. The call holds `cost.NATIVE_LOCK`."""

    if not pin.python_supported():
        raise pin.NativeUnsupportedPython(f"the native station flows need CPython {'.'.join(map(str, pin.MINIMUM_PYTHON))} or newer")
    _exact, _mesh, _frames, _coalesce, stations, _time, _admit, _laws = _kernel()
    classes = (stations.StationRunV1, stations.StationEdgeV1)
    if not all(isinstance(cls, type) and dataclasses.is_dataclass(cls) for cls in classes) or (_names(classes[0]), _names(classes[1])) != (RUN_FIELDS, EDGE_FIELDS):
        raise pin.NativePortUnsupported("station_flows: the record classes of the station table are not the ones the port builds")
    texts = (stations.OPENING_FRAME_SUFFIX, stations.SKIP_USE_NOT_IN_SNAPSHOT, stations.SKIP_USE_EDGE_VERTEX_UNNAMED, stations.SKIP_USE_EDGE_PAIR_UNRESOLVED)
    started = perf_counter_ns()
    exact, sync, slow, real = _begin(mirror)
    state = None if budget is None else (budget.cap, budget.spent_by_article())
    called = perf_counter_ns()
    try:
        result, status, detail, counts, articles, bits, native = mirror._session.w1_station_flows(
            context, uses, by_use, flows, gram, classes, texts, None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status not in cost.ORACLE_STATUSES:
        mirror.invalidate()
        mirror.last_w1_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
        _note_decline(STATION_FLOWS_DECLINES, detail)
        raise mirror._port_refusal(status, detail)
    mirror._settle_counts(exact, counts)
    mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    finished = perf_counter_ns()
    mirror.last_w1_timings = (called - started, returned - called, finished - returned, finished - started, *native)
    if status != 0:
        cost.OpResult(status, None, detail, counts, articles, (), None).raise_for(budget)
        raise cost.NativeMirrorError(f"the native station flows answered the outcome code {status}")
    runs, edges, restarted, flow_of_run, frame_of_run, joins, skips, unnamed, cuts = result
    return runs, edges, set(restarted), flow_of_run, frame_of_run, joins, skips, unnamed, cuts


def chord_stations(mirror, frame_faces, lists, layout, table, budget, tally, chords, anchors):
    """`mesh.station_values(frame_faces, lists, layout, table, lattice_alpha, budget, tally, chords=chords, anchors=anchors)` of the clip stage (`clip.cut_domain`), whole, with its
    exact side effects: the `(s, r)` of the new vertices of the clip (`lists`: `ClippedV1.extra_lists`), with the station of a vertex on a SHARED edge interpolated between the facts of its
    ends (`anchors`, law `RUNG_CHORD_STATION_V1`). Returns the oracle's dict `facts` in its order; the oracle's additions to `tally` are made in place, also when it refuses afterwards.
    """

    started = perf_counter_ns()
    exact, sync, slow, real = _begin(mirror)
    regions = [layout.region_of(frame_face) for frame_face in frame_faces]
    state = None if budget is None else (budget.cap, budget.spent_by_article())
    called = perf_counter_ns()
    try:
        result, status, detail, counts, articles, bits, native = mirror._session.w1_chord_stations(
            frame_faces, regions, lists, chords, anchors, table, None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status not in cost.ORACLE_STATUSES:
        mirror.invalidate()
        mirror.last_w1_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
        raise mirror._port_refusal(status, detail)
    mirror._settle_counts(exact, counts)
    mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    finished = perf_counter_ns()
    mirror.last_w1_timings = (called - started, returned - called, finished - returned, finished - started, *native)
    facts, items = result
    if tally is not None:
        for name, value in items:
            tally[name] += value
    if status == 0:
        return facts
    if status == STATUS_REFUSAL:
        _raise_refusal(detail, frame_faces, table)
    cost.OpResult(status, None, detail, counts, articles, (), None).raise_for(budget)
    raise cost.NativeMirrorError(f"the native W1 stations answered the outcome code {status}")

#: `assemble.edge_kind` (a file the W1 pin does not hold): the law `seam_edges` reads, checked by the digest of its source once per process.
EDGE_KIND_DIGEST = "d2a792cbfa34bc3459d0be01212270ebb27679ce4eec72aca27c995b4c35759e"
_EDGE_KIND_CHECKED: list = []


def _clip_stage(mirror):
    """The pins of a port of the clip stage around the clip (CLIP_STAGE_NATIVE_V1): the clip's (`clip.py`, `tessellate.py`), W1's and the digest of `edge_kind`."""

    pin.require("clip")
    exact, sync, slow, real = _begin(mirror)
    if not _EDGE_KIND_CHECKED:
        if not pin.certified():  # PIN_REFERENCE_CERTIFIED_V1: the digest of a mirrored function is the exact path's
            from cftuv_envelope.materialize import assemble

            pin.check_mirrored_functions("clip", (("materialize/assemble.py", "edge_kind is the function the Rust code mirrors", source_digest(assemble.edge_kind) == EDGE_KIND_DIGEST),))
        _EDGE_KIND_CHECKED.append(True)
    return exact, sync, slow, real


def piece_triangles(mirror, polygons, points, budget):
    """`clip.piece_triangles(polygons, points, budget)` (CLIP_STAGE_NATIVE_V1), whole, with its exact side effects: a triangle as it is, every other emitted polygon by
    the exact ear triangulation of its chart points (the signs on `budget`, the memory and `SIGN_COUNTS` as the oracle leaves them)."""

    started = perf_counter_ns()
    exact, sync, slow, real = _clip_stage(mirror)
    state = None if budget is None else (budget.cap, budget.spent_by_article())
    called = perf_counter_ns()
    try:
        result, status, detail, counts, articles, bits, native = mirror._session.w1_piece_triangles(
            polygons, points, None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status not in cost.ORACLE_STATUSES:
        mirror.invalidate()
        mirror.last_w1_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
        raise mirror._port_refusal(status, detail)
    mirror._settle_counts(exact, counts)
    mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    finished = perf_counter_ns()
    mirror.last_w1_timings = (called - started, returned - called, finished - returned, finished - started, *native)
    if status == 0:
        return result
    if status == STATUS_REFUSAL and detail[0] == "no_piece_triangulation":
        _exact_module, _mesh, frames, _coalesce, _stations, _time, admit, _laws = _kernel()
        raise frames.MaterializationRefusal(
            admit.MaterializationOutcome.TESSELLATION_DID_NOT_CLOSE, f"an emitted clip face of {detail[1]} vertices has no triangulation"
        )
    cost.OpResult(status, None, detail, counts, articles, (), None).raise_for(budget)
    raise cost.NativeMirrorError(f"the native piece triangles answered the outcome code {status}")


def seam_edges(mirror, frame_faces, polygons, facts, layout, lattice_alpha):
    """`clip.seam_edges(frame_faces, polygons, facts, layout, lattice_alpha)` (CLIP_STAGE_NATIVE_V1): the same frozenset of key pairs (no budget, no memory); a missing
    fact (the oracle's `KeyError`) or a class the port does not carry is declined."""

    _clip_stage(mirror)
    regions = [layout.region_of(frame_face) for frame_face in frame_faces[: len(polygons)]]
    if len(regions) != len(polygons):
        raise pin.NativePortUnsupported("seam_edges: more polygon lists than frame faces (IndexError in the oracle)")
    found = mirror._session.w1_seam_edges(polygons, regions, facts, lattice_alpha)
    if found is None:
        raise pin.NativePortUnsupported("seam_edges: an input the port does not carry")
    return found


#: `certificate.rs` statuses of an oracle refusal (CERTIFICATE_SIDE_CUTS_NATIVE_V1) and the decline of the port.
CERTIFICATE_STATUS_DECLINED = 12
CERTIFICATE_REFUSALS = {21: "PARAM_CLIP_NODE", 22: "PARAM_CLIP_FACT", 23: "PARAM_CLIP_STRUCTURE_CHANGED", 24: "PARAM_CLIP_REFUSED"}


def certificate_side_slopes(mirror, inputs, step, key_slope, fact_slope):
    """`parametric._clip_slopes_at(inputs, step, key_slope, fact_slope)` (CERTIFICATE_SIDE_CUTS_NATIVE_V1, `certificate.rs`): the side cuts of the drag certificate, their structure
    against the domain's cut and the second differences in ONE native call; the inputs are read once and nothing in between crosses the boundary.

    Returns `(point slopes, fact slopes)` (the order of the dicts is not part of the answer: the certificate looks slopes up by key), or raises the oracle's `ParametricRefusal`
    by name (`PARAM_CLIP_REFUSED` carries the value of the clip's `MaterializationOutcome`). The memory tables and `SIGN_COUNTS` end as the Python side cuts leave them; the offset
    normals of the side lifts, the articles of the throwaway unlimited budgets and the throwaway tally are not reproduced (no answer reads them). A decline of the port
    (`NativePortUnsupported`: a plane that is not a bound surface, an input or an outcome the port leaves to the oracle) applies nothing, so the caller runs the oracle on the same state.
    """

    from . import materialize_hot_op

    materialize_hot_op._begin(mirror)
    if type(inputs.plane) is not materialize_hot_op._bound_surface():
        raise pin.NativePortUnsupported(f"certificate_side_slopes: the side clip runs on a BoundSurfaceLiftV1, not a {type(inputs.plane).__name__}")
    if inputs.cut is None:
        raise pin.NativePortUnsupported("certificate_side_slopes: the domain has no cut")
    started = perf_counter_ns()
    if not mirror._clip_bound:
        mirror._bind_clip()
    exact, sync, slow, real = _clip_stage(mirror)
    _exact_module, _mesh, _frames, _coalesce, _stations, _time, admit, laws = _kernel()
    from cftuv_envelope.materialize import parametric

    law = inputs.law
    code = 0 if law is laws.PLANAR_POLYGONS_V1 else 1 if law is laws.QUAD_STRIPS_V1 else 2
    frame_faces = inputs.frame_faces
    layout = inputs.layout
    regions = [layout.region_of(frame_face) for frame_face in frame_faces]
    fans = [item.is_fan for item in frame_faces]
    flows = [getattr(item, "flow_key", None) is not None for item in frame_faces]
    called = perf_counter_ns()
    try:
        status, detail, point_slopes, fact_slopes, counts, bits, native, attempts = mirror._session.certificate_side_slopes(
            inputs.plane.triangles, inputs.points_before, inputs.cycles, inputs.facts_before, key_slope, fact_slope, frame_faces, regions, fans, flows, inputs.polygons, code,
            bool(inputs.by_faces), inputs.inert, inputs.table, inputs.lattice_alpha, inputs.scale, step, parametric._STEP_ATTEMPTS, inputs.cut, inputs.facts_after,
            cost.chord_pair(getattr(inputs, "chord", None)), None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status == CERTIFICATE_STATUS_DECLINED:
        mirror.invalidate()
        mirror.last_certificate_timings = (called - started, returned - called, 0, *native, attempts)
        raise pin.NativePortUnsupported(f"certificate_side_slopes: {detail}")
    mirror._settle_counts(exact, counts)
    mirror._remember(exact, bits, slow)
    mirror.last_certificate_timings = (called - started, returned - called, perf_counter_ns() - returned, *native, attempts)
    if status == 0:
        return point_slopes, fact_slopes
    name = CERTIFICATE_REFUSALS.get(status)
    if name is None:
        raise cost.NativeMirrorError(f"the native certificate side cuts answered the status {status}")
    if status == 24:
        raise parametric.ParametricRefusal(parametric.PARAM_CLIP_REFUSED, admit.MaterializationOutcome[detail].value)
    raise parametric.ParametricRefusal(getattr(parametric, name))

#: `certificate.rs` statuses of the arrays' oracle refusals (CERTIFICATE_CORE_NATIVE_V1).
CORE_REFUSALS = {31: "PARAM_LIFT_UNSUPPORTED", 32: "PARAM_LIFT_ON_EDGE", 33: "PARAM_FACT_UNRESOLVED"}


def certificate_core(mirror, inputs, batch, interval, request, key_slope, fact_slope, fact_floats, developable, source=None):
    """`parametric._certificate_tail(...)` on a bound surface outside the exact mode (CERTIFICATE_CORE_NATIVE_V1, `certificate.rs`): the side cuts of the domain's cut, the slopes
    of the clip and the arrays of the batch (positions, loops, limits, floors, the rate of the offset normal) in ONE native call that reads the batch once.

    Returns the oracle's `ParametricCertificateV1` (the `memo` label is set by the caller), or raises the oracle's `ParametricRefusal` by name. The positions are computed natively;
    CERTIFICATE_SURFACE_MEMO_V1: the slope source `source` then gets the hits, the misses and the positions memory the oracle's `source.position` calls would have given it
    (`_replay_positions`, with the clip node slopes the call answers), up to the vertex an in-loop refusal names. Effects as `certificate_side_slopes`; a decline of the port
    applies nothing.
    """

    from . import materialize_hot_op
    from cftuv_envelope.materialize import parametric

    materialize_hot_op._begin(mirror)
    if type(inputs.plane) is not materialize_hot_op._bound_surface():
        if _flat_plane(inputs):
            return _certificate_flat(mirror, inputs, batch, interval, request, key_slope, fact_slope, fact_floats, source)
        raise pin.NativePortUnsupported(f"certificate_core: the arrays are read on a BoundSurfaceLiftV1, not a {type(inputs.plane).__name__}")
    started = perf_counter_ns()
    if not mirror._clip_bound:
        mirror._bind_clip()
    exact, sync, slow, real = _clip_stage(mirror)
    scale = inputs.scale
    side = None
    if inputs.cut is not None:
        step = parametric._step_for(inputs.alpha, interval)
        if step is None:
            raise parametric.ParametricRefusal(parametric.PARAM_WINDOW_NOT_CERTIFIED)
        _exact_module, _mesh, _frames, _coalesce, _stations, _time, _admit, laws = _kernel()
        law = inputs.law
        frame_faces = inputs.frame_faces
        layout = inputs.layout
        side = (
            inputs.points_before, inputs.cycles, inputs.facts_before, key_slope, fact_slope, frame_faces, [layout.region_of(item) for item in frame_faces],
            [item.is_fan for item in frame_faces], [getattr(item, "flow_key", None) is not None for item in frame_faces], inputs.polygons,
            0 if law is laws.PLANAR_POLYGONS_V1 else 1 if law is laws.QUAD_STRIPS_V1 else 2, bool(inputs.by_faces), inputs.inert, inputs.table, inputs.lattice_alpha, scale,
            step, parametric._STEP_ATTEMPTS, inputs.cut, inputs.facts_after, cost.chord_pair(getattr(inputs, "chord", None)),
        )
    reach = _reach(request, key_slope, scale)
    window = (float(interval.low), float("inf") if interval.high is None else float(interval.high))
    remembered = source is not None and source.memo is not None
    called = perf_counter_ns()
    try:
        status, detail, columns, rate, sizes, counts, bits, native, attempts, nodes = mirror._session.certificate_core(
            inputs.plane.triangles, side, *_batch_operands(batch), inputs.points_after, key_slope, inputs.lifted_names, reach, window, bool(developable), scale,
            fact_floats if inputs.uv_forms is None else (fact_floats, fact_slope, inputs.uv_forms),
            None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), real, remembered,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status == CERTIFICATE_STATUS_DECLINED:
        mirror.invalidate()
        mirror.last_certificate_timings = (called - started, returned - called, 0, *native, attempts)
        raise pin.NativePortUnsupported(f"certificate_core: {detail}")
    mirror._settle_counts(exact, counts)
    mirror._remember(exact, bits, slow)
    mirror.last_certificate_timings = (called - started, returned - called, perf_counter_ns() - returned, *native, attempts)
    if status:
        if status == 24:
            _exact_module, _mesh, _frames, _coalesce, _stations, _time, admit, _laws = _kernel()
            raise parametric.ParametricRefusal(parametric.PARAM_CLIP_REFUSED, admit.MaterializationOutcome[detail].value)
        name = CERTIFICATE_REFUSALS.get(status) or CORE_REFUSALS.get(status)
        if name is None:
            raise cost.NativeMirrorError(f"the native certificate answered the status {status}")
        if remembered and status in CORE_REFUSALS:
            # the arrays' refusals: a vertex without its triangle or on an edge stops the oracle's positions loop at that vertex; an unresolved fact comes after it
            stop = _refusing_vertex(batch, status, detail) if status != 33 else None
            _replay_positions(source, inputs, batch, key_slope, scale, None, nodes, stop)
        raise parametric.ParametricRefusal(getattr(parametric, name), detail or "")
    certificate = _core_certificate(inputs, scale, columns, rate, sizes)
    if remembered:
        _replay_positions(source, inputs, batch, key_slope, scale, certificate.position_slopes, nodes, None)
    return certificate


def _refusing_vertex(batch, status, detail) -> str:
    """The vertex key an in-loop refusal of the arrays names (`_certificate_tail`: `f"vertex {key}: no source triangle"`, `f"vertex {key}"`)."""

    for key in lazy_batch.sorted_keys(batch):
        if detail == (f"vertex {key}: no source triangle" if status == 31 else f"vertex {key}"):
            return key
    raise cost.NativeMirrorError(f"the native certificate refused a vertex the batch does not have: {detail!r}")


def _batch_operands(batch) -> tuple:
    """`(vertices, faces)` the certificate's arrays read: `(handle, None)` for a batch of native rows (BATCH_HANDLE_NATIVE_V1: its keys and its faces' regions and UV
    keys are read from the rows, no record built), its records otherwise."""

    from . import BATCH_HANDLE_SCHEMA

    handle = lazy_batch.handle_of(batch) if BATCH_HANDLE_SCHEMA == 1 else None
    return (batch.vertices, batch.faces) if handle is None else (handle, None)


def _flat_plane(inputs) -> bool:
    """CERTIFICATE_FLAT_NATIVE_V1: a flat domain (`PlaneLiftV1`, no cut) the wheel answers (`CERTIFICATE_FLAT_SCHEMA`); anything else stays the oracle's by rule."""

    from . import CERTIFICATE_FLAT_SCHEMA
    from cftuv_envelope.materialize.lift import PlaneLiftV1

    return CERTIFICATE_FLAT_SCHEMA == 1 and type(inputs.plane) is PlaneLiftV1 and inputs.cut is None


def _reach(request, key_slope, scale) -> dict:
    """`{vertex key: (low, high)}` of the cut points of the coverage templates: `_cut_point_limits` by the identity of the slope's objects, resolved by key here."""

    from cftuv_envelope.materialize import parametric

    limits = parametric._cut_point_limits(request.templates, scale)
    reach = {}
    if limits:
        for key, slope in key_slope.items():
            if slope is not None:
                found = limits.get(id(slope[0]))
                if found is not None:
                    reach[key] = found
    return reach


def _certificate_flat(mirror, inputs, batch, interval, request, key_slope, fact_slope, fact_floats, source=None):
    """`parametric._certificate_tail(...)` on a flat domain outside the exact mode (CERTIFICATE_FLAT_NATIVE_V1, `certificate.rs::flat`): the position slopes of the exact plane
    (`_plane_slope`, the floats of `_float`) and the loops of the batch in ONE native call; no cut, no counters. The same `ParametricCertificateV1` or the same
    `ParametricRefusal` by name. The positions are computed natively; the slope source `source` then gets the hits, the misses and the positions memory the oracle's
    `source.position` calls would have given it (`_replay_positions`), with the answer or before the refusal (the oracle's refusals of a flat domain all come after its
    positions loop); a decline of the port leaves it untouched."""

    from cftuv_envelope.materialize import parametric

    if not mirror._clip_bound:
        mirror._bind_clip()
    scale = inputs.scale
    plane = inputs.plane
    window = (float(interval.low), float("inf") if interval.high is None else float(interval.high))
    started = perf_counter_ns()
    status, detail, columns, rate, sizes, _counts, _bits, native, _attempts, _nodes = mirror._session.certificate_flat(
        plane.basis_a, plane.basis_b, *_batch_operands(batch), inputs.points_after, key_slope, _reach(request, key_slope, scale), window, scale,
        fact_floats if inputs.uv_forms is None else (fact_floats, fact_slope, inputs.uv_forms),
    )
    returned = perf_counter_ns()
    mirror.last_certificate_timings = (0, returned - started, 0, *native, 0)
    if status == CERTIFICATE_STATUS_DECLINED:
        raise pin.NativePortUnsupported(f"certificate_core: {detail}")
    name = CORE_REFUSALS.get(status) if status else None
    if status and name is None:
        raise cost.NativeMirrorError(f"the native flat certificate answered the status {status}")
    if name is not None:
        if source is not None:
            # a refusal (rare) carries no floats: the oracle's functions compute those of the new entries
            _replay_positions(source, inputs, batch, key_slope, scale, None, None, None)
        raise parametric.ParametricRefusal(getattr(parametric, name), detail or "")
    certificate = _core_certificate(inputs, scale, columns, rate, sizes)
    if source is not None:
        _replay_positions(source, inputs, batch, key_slope, scale, certificate.position_slopes, None, None)
    return certificate


class _LazySlope:
    """The exact slope of a lifted position in the positions memory of a certificate the native road answered: `parametric._plane_slope(plane, slope)` (`triangle` None)
    or `parametric._triangle_slope(triangle, slope, scale)`, a triple computed by the oracle's own function when first read. No reader of the memory reads it today
    (the exact mode, the only reader of the exact values, has no memory); the entry is there so the memory holds what the oracle's would. It keeps only what its
    function reads: a triangle's slope does not keep the plane (a memory of `MEMO_POSITION_LIMIT` entries would keep a whole `BoundSurfaceLiftV1` alive), a plane's
    slope does not keep the scale."""

    __slots__ = ("_arguments", "_values")

    def __init__(self, plane, triangle, slope, scale) -> None:
        self._arguments = (plane, None, slope, None) if triangle is None else (None, triangle, slope, scale)
        self._values = None

    def _get(self) -> tuple:
        if self._values is None:
            from cftuv_envelope.materialize import parametric

            plane, triangle, slope, scale = self._arguments
            self._values = parametric._plane_slope(plane, slope) if triangle is None else parametric._triangle_slope(triangle, slope, scale)
            self._arguments = None
        return self._values

    def __iter__(self):
        return iter(self._get())

    def __len__(self) -> int:
        return len(self._get())

    def __getitem__(self, index):
        return self._get()[index]

    def __eq__(self, other) -> bool:
        return self._get() == (other._get() if isinstance(other, _LazySlope) else other)

    def __hash__(self) -> int:
        return hash(self._get())

    def __repr__(self) -> str:
        return repr(self._get())


def _replay_positions(source, inputs, batch, key_slope, scale, floats, nodes, stop) -> None:
    """`source.position(...)` of every moving vertex in the order of the oracle's loop (`_certificate_tail`), before `stop` (the vertex an in-loop refusal names):
    the same hits and misses (the `memo` label), the same positions memory (`SlopeMemoV1.positions` by content and identity, `size`, the clear at
    `MEMO_POSITION_LIMIT`). The slope of a vertex is its clip node's (`nodes`, a surface with a cut) or its key slope; on a surface the table is its source
    triangle's (a moving vertex without one is the refusal that stops the loop). A new entry holds the floats the native certificate computed (`floats`: three per
    vertex in the order of `_sorted_vertices`) and its exact slope as a `_LazySlope`; without floats (a refusal) the oracle's functions compute the entry. Mirrors
    `_SlopeSource.position` and the loop of `_certificate_tail` (both in `materialize_hot_op.SHAPE_FUNCTIONS`): CERTIFICATE_FLAT_NATIVE_V1, CERTIFICATE_SURFACE_MEMO_V1."""

    from cftuv_envelope.materialize import parametric

    memo = source.memo
    if memo is None:
        return
    plane = inputs.plane
    triangles = None if isinstance(plane, parametric.PlaneLiftV1) else {item.name: item for item in plane.triangles}
    nodes = nodes or {}
    for index, key in enumerate(lazy_batch.sorted_keys(batch)):
        if key == stop:
            return
        slope = nodes.get(key)
        if slope is None:
            slope = key_slope.get(key)
            if slope is None:
                continue
        name = triangle = None
        if triangles is not None:
            name = inputs.lifted_names.get(key, (None, None))[0]
            triangle = triangles.get(name)
            if triangle is None:
                raise cost.NativeMirrorError(f"vertex {key}: the native certificate answered a vertex the oracle refuses")
        table = source.tables.get(name)
        if table is None:
            content = ("plane", plane.basis_a, plane.basis_b) if triangle is None else ("triangle", triangle.chart, triangle.corners, triangle.twice_area, scale)
            with parametric._MEMO_LOCK:
                table = memo.positions.get(content)
                if table is None:
                    if memo.size >= parametric.MEMO_POSITION_LIMIT:
                        memo.positions.clear()
                        memo.size = 0
                    table = memo.positions[content] = {}
            source.tables[name] = table
        identity = parametric._point_identity(slope)
        if table.get(identity) is not None:
            source.hits += 1
            continue
        source.misses += 1
        if floats is None:
            values = parametric._plane_slope(plane, slope) if triangle is None else parametric._triangle_slope(triangle, slope, scale)
            found = (values, tuple(parametric._float(item) for item in values))
        else:
            found = (_LazySlope(plane, triangle, slope, scale), (floats[3 * index], floats[3 * index + 1], floats[3 * index + 2]))
        with parametric._MEMO_LOCK:
            table[identity] = found
            memo.size += 1


def _core_certificate(inputs, scale, columns, rate, sizes):
    """The oracle's `ParametricCertificateV1` from the native columns (positions, loops, limits, floors), the normal rate and the sizes."""

    from array import array

    from cftuv_envelope.materialize import parametric

    positions, loops, upper, lower = (array("d", item) for item in columns)
    vertex_count, loop_count, moving, nodes, facts = sizes
    return parametric.ParametricCertificateV1(
        parametric.PARAMETRIC_LAW,
        inputs.alpha,
        scale,
        (),
        "",
        vertex_count,
        loop_count,
        positions,
        loops,
        (("PARAMETRIC_MOVING_VERTICES", moving), ("PARAMETRIC_CLIP_NODE_SLOPES", nodes), ("PARAMETRIC_CLIP_FACT_SLOPES", facts)),
        None,
        approximate_rate=rate,
        vertex_limit_widths=upper,
        vertex_floor_widths=lower,
    )
