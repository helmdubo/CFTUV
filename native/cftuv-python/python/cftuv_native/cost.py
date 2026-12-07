"""The cost mirror: what makes a native exact operation cost exactly what the Python one costs.

Equality with the oracle covers the answer AND its side effects on process state: the six articles of the
`ExactWorkBudgetV1`, the `SIGN_COUNTS` counters, `UNBUDGETED_WORK` for a call without a budget, and the four tables
of the canonicalization memory (`_KNOWN_PRIMES` + `_KNOWN_PRIME_SET`, `_FACTORIZATION_MEMO` with its LRU order,
`_SQUAREFREE_MEMO`, `_PRIME_SUPPORT_MEMO`) with their insertion order. The native `Session` owns a mirror of the
tables. This module keeps the REAL Python objects and the mirror equal:

* BEFORE a call (`sync in`): every table is compared, order and values, with what the session last mirrored. The session keeps the very objects of the tables as they
  were after the last call (`native/cftuv-python/src/view.rs`): tables made of the same objects in the same order cost one pointer comparison per entry and no
  allocation, anything else goes through the full comparison over the lists of that view.
  Entries appended since are sent as a tail; anything else (a clear, an eviction, an LRU touch, an isolated block, a
  poisoned value) is a general diff: the kept prefix (a subsequence of the mirror in mirror order) stays, the rest is
  deleted and re-sent. The session never guesses: a sync it cannot apply is a named refusal.
* AFTER a call (`sync out`): the native op-log is replayed on the real containers IN PLACE (never rebinding a module
  global): `insort` + `set.add` for the registry, `d[key] = d.pop(key)` for a touch, `del d[next(iter(d))]` for an
  eviction, `clear()` for a reset. Values have exactly Python's types (tuples of int pairs, `(outside, inside)`,
  tuples of ints). The oldest key an eviction names is checked against the real one.
* The budget: `cap` and the six articles go in; the articles are written back into the real object in place (a
  call without a budget adds its deltas to `UNBUDGETED_WORK`); the exception of an exhaustion is the REAL
  `ExactCanonicalizationWorkBudgetExhausted` built from `budget.exhaustion_detail`, raised AFTER every partial
  effect (articles, counters, tables) is in place, as Python's exception would leave them.

This module imports no extension: it drives a session object (`run(bytes) -> bytes`, `clear()`, `lengths()`) given
by the shim. The mirror assumes nothing else mutates the tables during a call, and the tables are PROCESS state, so every
public method of `CostMirror` runs under ONE process-wide re-entrant lock (`NATIVE_LOCK`): the product calls the native
operations from the alpha-preview worker thread and from the main thread, and two such calls would read and write the same
tables and the same session (the extension releases the GIL while it computes). The lock is held for the whole call: sync in,
the native operation, the replay of its log on the real tables, the settling of the budget and the counters. It guards the
NATIVE calls against each other, not the tables against Python code that mutates them in another thread (the next sync in
would name such a change as a general diff, never guess it).

Adding a native operation that pays budget or touches the memory: either give it an opcode in `codec.OPS` and the Rust
table `script::OPS`, make its Rust answer the cost answer `[outcome, counts, articles, log, state]` (`session.rs`), and run
it through `CostMirror.execute` — the sync, the budget, the log replay and the exception come for free (`OpResult.value`
is the operation's own value) — or, for a WHOLE operation that builds its own Python result and keeps state of its own in the
session (`coverage_at`, the first one), pass the sync and the budget state as plain arguments and take the cost back as
plain tuples (`CostMirror.coverage_at`): the same `_sync_in`, `_apply_entries`, `_settle_*` and `OpResult.raise_for`, without
the script buffers.

A call that raises inside the extension (`ValueError`: a refused buffer; `RuntimeError`: a panic the extension caught)
leaves the real tables as they were before the call and resets the session; the mirror forgets what it held, so the next
call reloads the tables whole.

Two kinds of refusal of a WHOLE operation (`coverage_at`, `clip_geometry`), and what each leaves behind:

* an ORACLE outcome (`ORACLE_STATUSES`: `ExactCanonicalizationWorkBudgetExhausted`, `NegativeRadicandError`, `ZeroSqrtSumDivisorError`, `ArithmeticError` of a
  failed reconstruction, `ValueError`, `OverflowError`, `ZeroDivisionError`, `KeyError`, `MaterializationRefusal`) is what the Python kernel itself raises, after
  the partial effects it leaves: the budget articles, `SIGN_COUNTS` (or `UNBUDGETED_WORK`), the memory tables, the offset normals written into the plane, the
  `store` record and the `traces` filled so far. The native call applies all of them and raises last: a caller that catches the exception sees the state the oracle
  would have left;
* a refusal of the PORT (`NativePortStale`, `NativeUnsupportedPython`, `NativePortUnsupported` whenever it is raised — early or late inside the call —, and
  `NativeDivisionDiverged` from a whole operation) leaves EVERY Python-visible state exactly as it was before the call: the budget articles, `SIGN_COUNTS`,
  `UNBUDGETED_WORK`, the four memory tables (contents and order) with `_KNOWN_PRIME_SET`, `plane._normal_by_position`, the `store`, the `traces`. The extension
  drops the whole outcome of the call before it touches a host object (`native/cftuv-python/src/refusal.rs`), the session forgets its mirror and the shim
  invalidates it too, so the next call reloads the tables whole. The caller may therefore run the oracle on the SAME budget, plane and tables and get what a
  pure oracle run would. Whether a status is an oracle outcome is decided by one closed table: anything that is not in `ORACLE_STATUSES` is a refusal of the
  port, an unknown code included.

Not refusals, and not covered by that guarantee: a failure while the memory log is replayed on the real tables (a `RuntimeError` from the extension, `memlog.rs`; the
tables were changed by someone else during the call, or the mirror is wrong: a bug, and the tables may be partly replayed) and an exception raised by caller-supplied code during the commit
(a `store` whose `__setitem__` raises). An input the extension cannot carry (`TypeError("cftuv_native: ...")`) and a panic it caught (`RuntimeError`) are raised
before any host object is touched, so they leave the state as it was too; they are not part of the named family a caller catches.
"""

from __future__ import annotations

import functools
import threading
import types
from bisect import insort
from fractions import Fraction
from contextlib import contextmanager
from contextvars import ContextVar
from time import perf_counter_ns

from . import codec, pin

#: The one lock of the process for every native call that reads or writes process state (see the module note). Re-entrant: a store
#: that is read through its own methods may call native again from inside a call.
NATIVE_LOCK = threading.RLock()
_ACTIVE_DOMAIN_BINDINGS = ContextVar("cftuv_active_domain_bindings", default=None)


@contextmanager
def domain_coverage_scope(binding):
    token = _ACTIVE_DOMAIN_BINDINGS.set(binding)
    try:
        yield
    finally:
        _ACTIVE_DOMAIN_BINDINGS.reset(token)


#: `Operation::ALL` of the native side, in the order of `ExactWorkOperationV1`.
OPERATION_NAMES = ("PRIME_UNIVERSE", "COPRIME_BASIS", "PRIMALITY", "POLLARD_RHO_BRENT", "SQUAREFREE_SPLIT", "PRIME_SUPPORT", "EXACT_POSITION")
COUNT_KEYS = ("total", "closed_rational_zero", "closed_rational_nonzero", "closed_by_enclosure", "closed_by_conjugation")
ARTICLES = ("modular_squarings", "gcd_operations", "miller_rabin_rounds", "pollard_attempts", "radical_materializations", "exact_position_hydrations")

OPTION_FULL_STATE = 1
#: STATION_RADICALS_NATIVE_V1: the script stops at its first failed operation (`cftuv-core/src/session.rs::OPTION_STOP_AT_FAILURE`).
OPTION_STOP_AT_FAILURE = 2
#: The bits of the tables a call changed: `CLIP_CHANGED` below (the extension names them for a clip), `TABLE_BITS` for the names `_apply_entries` gives.
TABLE_BITS = {"registry": 1, "factorization": 2, "squarefree": 4, "support": 8}
ALL_TABLES = 15
PRIME_UNIVERSE_KEY = "prime-universe"
ZERO_DIVISOR_MESSAGE = "деление на точный ноль"

STATUS_OK = 0
STATUS_EXHAUSTED = 1
STATUS_NEGATIVE_RADICAND = 2
STATUS_ZERO_DIVISOR = 3
STATUS_RECONSTRUCTION = 4
STATUS_INVALID_INPUT = 5
STATUS_DIVERGED = 6
STATUS_INTERNAL = 7
STATUS_MISSING_LINE = 8

#: Outcome codes of `clip_geometry` beyond the exact layer's (1..7): the exceptions the clip stage raises on its own.
CLIP_STATUS_OVERFLOW = 8
CLIP_STATUS_ZERO_DIVISION = 9
CLIP_STATUS_VALUE = 10
CLIP_STATUS_REFUSAL = 11
CLIP_STATUS_UNSUPPORTED = 12
CLIP_STATUS_MISSING_KEY = 13
#: The status codes of a whole operation that are outcomes of the ORACLE (see the module note): 0 ok, 1 exhaustion, 2 negative radicand, 3 zero divisor, 4 failed
#: reconstruction, 8 a face without a supporting line (coverage) or `OverflowError` (clip), 9 `ZeroDivisionError`, 10 `ValueError`, 11 `MaterializationRefusal`,
#: 13 `KeyError`. Every other code (5 invalid mirror input, 6 the generic division did not finish, 7 an internal state, 12 unsupported by the port, an unknown one) is
#: a refusal of the port, applied nowhere. The extension keeps the same table (`refusal.rs`, `_core.oracle_statuses()`).
ORACLE_STATUSES = frozenset({STATUS_OK, STATUS_EXHAUSTED, STATUS_NEGATIVE_RADICAND, STATUS_ZERO_DIVISOR, STATUS_RECONSTRUCTION, STATUS_MISSING_LINE, CLIP_STATUS_OVERFLOW, CLIP_STATUS_ZERO_DIVISION, CLIP_STATUS_VALUE, CLIP_STATUS_REFUSAL, CLIP_STATUS_MISSING_KEY})
#: `OverflowError` texts by kind (`float(int)`; `int / int` and `float(Fraction)`).
OVERFLOW_TEXTS = ("int too large to convert to float", "integer division result too large for a float")
#: The outcomes of `MaterializationRefusal` the clip stage names, and the slots of the classes its result is built from.
CLIP_REFUSAL_OUTCOMES = ("TESSELLATION_DID_NOT_CLOSE", "CLIP_PIECE_LEFT_ITS_TRIANGLE", "BATCH_DID_NOT_VALIDATE", "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE")
CLIPPED_FIELDS = ("polygons", "cycles", "vertex_lists", "extra_lists", "points", "snapped", "lifted", "counters", "note", "memo")
#: The bits of the changed-tables answer of `clip_geometry` (the extension replays the memory log on the real tables itself).
CLIP_CHANGED = ((1, "registry"), (2, "factorization"), (4, "squarefree"), (8, "support"))
LIFT_TRIANGLE_FIELDS = ("name", "chart", "corners", "twice_area", "box", "normals", "face")
#: The slots `coverage.rs` fills (`CoverageV1`: seven, `FaceCoverageV1`: three) and the outcomes it answers with: a slot it does not know would stay unset.
COVERAGE_FIELDS = ("outcome", "alpha", "faces", "doubled_area", "polygon_doubled_area", "detail", "work_budget")
FACE_COVERAGE_FIELDS = ("owner", "points", "doubled_area")
COVERAGE_OUTCOMES = ("EXACT", "PARTITION_IS_NOT_EXACT", "ALPHA_IS_NEGATIVE")

_U64 = (1 << 64) - 1


class NativeMirrorError(RuntimeError):
    """The mirror and the real tables disagree (or the native side refused a sync): a bug, never a silent repair."""


class NativeDivisionDiverged(ArithmeticError):
    """The generic division fallback did not finish (Python's loop would run on): named refusal, not a hang."""


_EXACT: list = []


def _exact():
    """The kernel's `exact_sqrt_sum` (on `sys.path`), resolved on first use."""

    if not _EXACT:
        from cftuv_envelope import exact_sqrt_sum

        _EXACT.append(exact_sqrt_sum)
    return _EXACT[0]


_COVERAGE: list = []


def _coverage():
    """The kernel's `wavefront.coverage` and `wavefront.faces` (on `sys.path`), resolved on first use."""

    if not _COVERAGE:
        from cftuv_envelope.wavefront import coverage, faces

        _COVERAGE.append((coverage, faces))
    return _COVERAGE[0]


_CLIP: list = []


def _clip_kernel():
    """The kernel classes `clip_geometry` is built from (on `sys.path`), resolved on first use."""

    if not _CLIP:
        from cftuv_envelope import numeric
        from cftuv_envelope.contracts.geometry_batch import DecalTopologyLawV1
        from cftuv_envelope.materialize import admit, clip, frames, lift_surface

        _CLIP.append((clip, numeric, DecalTopologyLawV1, admit.MaterializationOutcome, frames.MaterializationRefusal, lift_surface.LiftTriangleV1))
    return _CLIP[0]


#: The sync of a call where nothing changed since the last one (the common case), encoded once.
UNCHANGED_SYNC = codec.Raw(codec.encode_value([[False, [], []] for _ in range(4)]))


def chord_pair(chord):
    """The request's chord budget as the extension reads it (CHORD_BUDGET_FROM_OFFSET_V1): `None` for the reference, else `(numerator, denominator)`."""

    return None if chord is None else (chord.numerator, chord.denominator)


class StoreKey(tuple):
    """The lookup key of a `prime-universe` store, `(name, fractions, hash, plain, seen)`, with its hash taken once.

    `hash(("prime-universe", (Fraction, ...)))` runs Python code per fraction (`Fraction.__hash__`), so a lookup of a partition of 54 faces costs 80 us on 3.11
    and the call itself 1.5 ms. The extension keeps one of these per prepared partition and presents it where it would present `plain` (the key a miss
    writes, so a store never holds this class): `dict` asks it for `hash` (the number `hash(plain)` gave) and, on a hash match with another key, for `==`,
    answered by identity with `plain` first and by the comparison of the two tuples otherwise: the same answer the lookup of `plain` itself gets. A key
    the store holds that is equal to `plain` but is another object (the oracle made it, a pickle brought it) is compared once: `seen` holds it afterwards,
    and a tuple of immutable numbers equal to `plain` stays equal to it.
    """

    __slots__ = ()

    def __hash__(self):
        return self[2]

    def __eq__(self, other):
        plain, seen = self[3], self[4]
        if other is plain or (seen and seen[0] is other):
            return True
        if plain == other:
            seen[:] = (other,)
            return True
        return False

    def __ne__(self, other):
        return not self.__eq__(other)


class OpResult:
    """One operation of a native script: its outcome and the cost it left behind (already applied to the host)."""

    __slots__ = ("status", "value", "detail", "counts", "articles", "log", "state")

    def __init__(self, status, value, detail, counts, articles, log, state) -> None:
        self.status = status
        self.value = value
        self.detail = detail
        self.counts = counts
        self.articles = articles
        self.log = log
        self.state = state

    @property
    def ok(self) -> bool:
        return self.status == STATUS_OK

    def exhaustion(self) -> tuple[str, int]:
        """`(operation name, radicand)` of an exhaustion."""

        return OPERATION_NAMES[self.detail[0]], self.detail[1]

    def raise_for(self, budget) -> None:
        """The Python exception of a refused outcome (no-op for an ok one). Call AFTER the effects were applied."""

        exact = _exact()
        status, detail = self.status, self.detail
        if status == STATUS_OK:
            return
        if status == STATUS_EXHAUSTED:
            operation, radicand = self.exhaustion()
            raise exact.ExactCanonicalizationWorkBudgetExhausted(budget.exhaustion_detail(exact.ExactWorkOperationV1(operation), radicand))
        if status == STATUS_NEGATIVE_RADICAND:
            raise exact.NegativeRadicandError(f"под корнем {Fraction(detail[0], detail[1])}")
        if status == STATUS_ZERO_DIVISOR:
            raise exact.ZeroSqrtSumDivisorError(ZERO_DIVISOR_MESSAGE)
        if status == STATUS_RECONSTRUCTION:
            raise ArithmeticError(f"факторизация {detail[0]} не восстановила исходное число")
        if status == STATUS_DIVERGED:
            raise NativeDivisionDiverged("the generic division fallback did not finish")
        raise NativeMirrorError(f"native exact operation failed with status {status}")


def _record_wire(found) -> list:
    """The wire form of a store record `(universe, delta, price, FactorizationMemoryDeltaV1)` (the memory's squarefree entries flattened)."""

    universe, delta, price, memory = found
    squarefree = [[key, split[0], split[1]] for key, split in memory.squarefree]
    return [list(universe), list(delta), price, [list(memory.factorizations), squarefree, list(memory.supports), list(memory.primes)]]


def _record_of_wire(universe: tuple, record) -> tuple:
    """The store record the oracle writes, from the extension's answer: tuples of ints all the way down and a `FactorizationMemoryDeltaV1`."""

    _universe, delta, price, memory = record
    factorizations, squarefree, supports, primes = memory
    exact = _exact()
    return (
        universe,
        tuple((number, tuple(tuple(pair) for pair in pairs)) for number, pairs in delta),
        None if price is None else tuple(price),
        exact.FactorizationMemoryDeltaV1(
            tuple((key, tuple(tuple(pair) for pair in pairs)) for key, pairs in factorizations),
            tuple((key, (outside, inside)) for key, outside, inside in squarefree),
            tuple((key, tuple(support)) for key, support in supports),
            tuple(primes),
        ),
    )


def exhaustion_detail(budget, result: OpResult) -> str:
    """The detail string of an exhaustion in the middle of a script: the budget as it stood at that operation."""

    exact = _exact()
    shadow = exact.ExactWorkBudgetV1(mode=budget.mode, cap=budget.cap, stage=budget.stage, domain_id=budget.domain_id, superlevel=budget.superlevel)
    for name, value in zip(ARTICLES, result.articles):
        setattr(shadow, name, value)
    operation, radicand = result.exhaustion()
    return shadow.exhaustion_detail(exact.ExactWorkOperationV1(operation), radicand)


# --------------------------------------------------------------------------
# sync in
# --------------------------------------------------------------------------


def _general_diff(mirror_keys: list, mirror_values: list, keys: list, values: list) -> tuple:
    """`(clear, deleted keys, cut)`: keep the longest prefix of `keys` that is a subsequence of the mirror in mirror
    order with equal values; `keys[cut:]` is the tail (new, moved or changed entries)."""

    if 2 * len(keys) < len(mirror_keys):
        # fewer than half of the mirror's entries can be kept, whatever the content: the loop below would end in the same answer
        return True, [], 0
    index = {key: position for position, key in enumerate(mirror_keys)}
    last = -1
    cut = len(keys)
    for position, key in enumerate(keys):
        found = index.get(key)
        if found is None or found <= last or mirror_values[found] != values[position]:
            cut = position
            break
        last = found
    kept = set(keys[:cut])
    deleted = [key for key in mirror_keys if key not in kept]
    if len(deleted) > len(kept):
        return True, [], 0
    return False, deleted, cut


def _entry_factorization(key, value):
    return (key, value)


def _entry_squarefree(key, value):
    return (key, value[0], value[1])


def _entry_support(key, value):
    return (key, value)


def _serialized(function):
    """`function` under `NATIVE_LOCK` (looked up per call, so a harness can swap the lock to prove the lock is what holds the calls apart)."""

    @functools.wraps(function)
    def locked(*arguments, **keywords):
        with NATIVE_LOCK:
            return function(*arguments, **keywords)

    return locked


def serialize_public_methods(cls):
    """Every public method of `cls` (a plain function whose name has no leading underscore) runs under `NATIVE_LOCK`.

    The private helpers are reached only through a public method, so they run under the lock too; static and class methods are pure.
    A method added later is covered without a decorator of its own.
    """

    for name, member in list(vars(cls).items()):
        if isinstance(member, types.FunctionType) and not name.startswith("_"):
            setattr(cls, name, _serialized(member))
    return cls


#: TEMPLATE_RECORD_NATIVE_V1: the functions the recorder of `cftuv-core/src/coverage_template.rs` mirrors, in files the coverage pin does not hold whole
#: (`coverage_template.py` carries the glue of the native recorder too, `_cpython311.py` is the clip pin's), by the sha256 of their source (CRLF as LF).
TEMPLATE_RECORD_FUNCTIONS = (
    ("wavefront.coverage_template", "build_template", "376595ee97760a10e12c93e856d0a4b1f2fa8e6d27b68ba2ea7ccd6def0090cb"),
    ("wavefront.coverage_template", "_face_template", "2b44afa7eff434e809170b8a0625ff9de64709da112ba03743a117e1ad904afe"),
    ("wavefront.coverage_template", "_approximate", "6b2b36da7be5e681e24e51d8bfb6aa13fa247caef2bca4ce5de7d6d453c2ae14"),
    ("wavefront.coverage_template", "_arrival_limits", "d0b5459970b8d0cd8cedf04dbffb0a04d356079d5390670520d134bfce710f00"),
    ("wavefront.coverage_template", "_points_of", "6818d77a754749275d9b4ab2ccc2b84a4b7ce4895b6419a1a54f99ad0d447989"),
    ("wavefront.coverage_template", "CutPointV1.at", "7f155149d9596cebdfdff077f37e24b67cfecadc6de46677307fbf06f0171368"),
    ("_cpython311", "left_fold_sum", "a7ddd6394937db5d0402808d2513b85b6008b509ff8afc8870dbf357401e5754"),
)
_TEMPLATE_ORACLE: list = []

#: RESOLVE_ALPHAS_NATIVE_V1 / SQUARE_CLASS_SYMPY_V1: the functions `cftuv-domain-topology/src/alphas.rs` mirrors, by the sha256 of their source (CRLF as LF; an
#: empty name is the whole module). No pin of this stage holds their files whole: `reference/boundary.py`, `materialize/step.py` and
#: `reference/support_directions_native.py` change for other reasons, and `reference/metric.py`, `reference/boundary_native.py` and `reference/native_exact.py`
#: are pinned for the angular and effective-alpha operations, whose pins the resolver does not read.
RESOLVE_ALPHAS_FUNCTIONS = (
    ("reference.boundary", "resolve_component_alphas", "86fa3bb289e5d01114cfb56560450d023f1f27475c3dee933ec2d0a151e2409c"),
    ("reference.boundary", "_continuous_support_intervals", "85951db3d728040d426212ad01118d49dbc664aca433695cf76bfa25e15cb0a6"),
    ("reference.boundary", "_not_above", "c481afbaee72e44d4abe27eb3712b162ffe82e844a0d121b23db667f8ccab6c4"),
    ("reference.boundary", "_sign_traced", "1414df6c5e0b72034b8352937ebdc49ef83cf8df8bf17671414ce6a77e1af9d6"),
    ("reference.boundary", "_contacts_bounded", "01360aa6e768f7e611a957aada7ccd0f412150cd552729da4f3d5acea0dd5c5f"),
    ("reference.boundary", "_contacts_of", "d25286b5d88ced87713dc48143e8b03b3e9b540ccc480555f255acf331dc4202"),
    ("reference.boundary", "_native_contacts", "6ce76071afddede9a653885f3a2c1f01748db4b44addfde8f0185e20ffd27d06"),
    ("reference.boundary", "_blocking_of", "bc265db78178997f6bdd427762c909f466a506438772dc671c1829918d6090ff"),
    ("reference.boundary", "_source_length", "806036a62dc945c7dd3b2f39f0405235b7dd80c9682fe7a20f9fc7a3fe66f6f5"),
    ("reference.boundary", "_length_of", "622cad07806504042bda468b58344881807b805c81d5b04cfecf156f0847b2fd"),
    ("reference.alpha_bounds", "", "4dc999102b4f5726816ebcfeec374e254309ee8c872a5722a416f51c50cd1359"),
    ("materialize.step", "_contact_window", "e89c17589af61e9de741de16f6198d07c0a3ce74a50cb415b96f5ac0fa295377"),
    ("reference.support_directions_native", "_unit", "bf73ba7d2d9e5a4a3c18350e2610c5d8dfc8cde928153834d68ac412d0d04020"),
    ("reference.support_directions_native", "_project_unit", "9c5c1feac3b73dcd0b00f1b3c47b2bf30505798a96276eef8af1bccf102b651c"),
    ("reference.support_directions_native", "_project", "01df474a437b61e69502575c5fd02450078beca8d814dbb596ad0757b7a1ba7d"),
    ("reference.boundary_native", "", "cbda8279fbaa32eeed3f841527cd8f13e4063a28367eef653da33eb6a16b0c27"),
    ("reference.native_exact", "RadicalSumV1.sqrt_of_rational", "44464963909c62ecf5f657d17bd7da436cd0a2656c32a0280efd2e74ee99b0f4"),
    ("reference.metric", "_native_pair", "f27e1746b638d74e8a2e2835161641783ec7f9a6de926412ea70f3d86373a741"),
    ("reference.metric", "ExactPlanarMetric.covector_g_native", "79df8d1687bc1450906223769e91027e022e6fc54794e108011ba4ea2b5399e7"),
    ("reference.metric", "ExactPlanarMetric.length_g_native", "5e9d9f1b05eccddadaf937f449c6141c3a629084a826f4771f5c5bb23445602f"),
)
_RESOLVE_ALPHAS_ORACLE: list = []

#: DENSITY_BINDINGS_NATIVE_V1: the functions `cftuv-domain-topology/src/supports/bindings.rs` mirrors (the Density binding check of a resident principal
#: fan), by the sha256 of their source (CRLF as LF; an empty name is the whole module). The density pin holds most of their files whole, but a re-pin for
#: another reason must not carry the mirror along, and `direction_binding.py`, `density_binding_values.py`, `density_sign.py`, `angular_fan_native.py`,
#: `support_directions_native.py`, `planar_types.py`, `_density_policy.py` and `density_legacy_laws_v1.py` are in no Rust-product pin.
DENSITY_BINDINGS_FUNCTIONS = (
    ("reference.direction_binding", "verify_huber_density_direction_bindings", "3da158f002cfe768229df2976e98b7f99664ebfa533cb093b319c89f5b25266a"),
    ("reference.adaptive_density_fan", "verify_legacy_density_bindings_factor_free", "707012632b06763f71accb33f1b098664fa5e4b90cbbb6d41794fdb1478859f9"),
    ("reference.adaptive_density_fan", "certify_legacy_density_bindings_factor_free", "d6f6967d8c0030a81d264b8c1ef16c56d826d406e73e6948ba245e4e38993b8d"),
    ("reference.adaptive_density_fan", "_legacy_density_certificate", "421c1d936f337988318dc2783cd560cb781a6e328202f9e70a983f66ca22e818"),
    ("reference.adaptive_density_fan", "_legacy_full_fan_valid", "8395dbb0e7382b2e16f4ebdf1cbbecb86a9edaac26e2eced4aca7caf6f5d810a"),
    ("reference.adaptive_density_fan", "_legacy_authority_budget", "4aead98e4b8873e6ed8976d1d0b7b6db7da8df108ee432f359a1a417b93ebe3f"),
    ("reference.adaptive_density_fan", "_window_envelopes", "300d1296397124b162a8147a183c4fbd46245ad292f07421194e58a12ddbd258"),
    ("reference.adaptive_density_fan", "_covectors", "d5ccea800de11a66da4cf63a2d843413306b0d666112cd8ee3f57bfdb12e6acb"),
    ("reference.adaptive_density_fan", "_objective", "20b00e142d3947866ab054392909afb28c93f4dd91c9caba880bb2573a7c6661"),
    ("reference.adaptive_density_atlas", "preparation_budget", "070cdaaeafc37bfe2f181de962f0c53b2c0ac64cb58e60e1dc087300426972bc"),
    ("reference.adaptive_density_atlas", "DensityExactWorkBudget", "d39f00f4decd081596ff5c77240cf23746aef86685e0964869d1ab696f324c5d"),
    ("reference.adaptive_density_band", "window_neighbours", "58d0e64e676c328971e6027e279605fad41e66a510ccab244ec64970c90ee124"),
    ("reference.adaptive_density_band", "window_triple", "f7ba2d861947a8eb10fb8c84dd03003b92460caf82f3eed311de51e7bbd6f9df"),
    ("reference.density_controller_v1", "resolve_density_laws", "aba1d1ce4a829b18316458fe456760d8811474a83dc0a36afa5eda837ba32ce2"),
    ("reference.density_legacy_laws_v1", "", "9fb233ecd1a2c0935ea3a74e3775c5212684cc09671f23ac839705d6c4b9c47d"),
    ("reference.density_projective", "", "dee0a33af64cc02f782fd22b33b9907bdbeb2eeee046b892403d160cc2d103bc"),
    ("reference.density_residual", "", "ac32cb187bfb0002880a481dc7479a3095e200fe150da490ba7bb806d4c80d9e"),
    ("reference.density_binding_values", "_density_decimal_envelope", "d787534db0aa86fe094a1a4f5c0b417729481f169a93b12a0734faaedbb640d0"),
    ("reference.density_sign", "_density_exact_sign", "02cfffbdef760871c049088666aa2263ab1c0a6da35e7e2b9af38a9af5f567ed"),
    ("reference.planar_types", "exact_quadratic_value", "1c7e562d79234c8dda711209a1e60530065ebf0600b474ba399cd0320b856e3c"),
    ("_density_policy", "density_interval_enclosure", "d67872b7e1ab89466096da59c5f9f440cbeafc2b687292cf4b465dc8cb2a04e9"),
    ("reference.angular_fan_native", "_project_fan", "93d42a1569ab5adc25be1ef1ad02b959a1fc4ae2da8980ac397de14097aecb4e"),
    ("reference.support_directions_native", "_unit", "bf73ba7d2d9e5a4a3c18350e2610c5d8dfc8cde928153834d68ac412d0d04020"),
    ("reference.support_directions_native", "_project_unit", "9c5c1feac3b73dcd0b00f1b3c47b2bf30505798a96276eef8af1bccf102b651c"),
    # the rest of the call graph the reference check runs on a projected fan (traced on both corpora): the projection's reads, the
    # expressions every predicate takes, the residual's square, the work budget and the envelope record
    ("reference.metric", "ExactPlanarMetric.density_expressions", "7fb9ca633581e70a7db460c7c28d29feacf4e76cbe50c7e320c6972492b4a56b"),
    ("reference.adaptive_density_band", "squared", "fdf4f2550cf2e9ba91428123f7fbee7ba5806b9145f755f6b8cd2f7c8c378680"),
    ("reference.adaptive_density_fan", "_preparation_budget", "c3069f6119b12f0df3a20284ae887b38ae85855d0de0804672515c7f136adc90"),
    ("reference.density_vectors", "_density_runtime_vector", "2bb2ac5fd5a9e6b7a5781629600d05acbd842aa6e5ddc62486050466c1de960d"),
    ("reference.density_vectors", "_DensityRuntimeVector", "861abd388e791d5c0314de9e5047f91e7d0a7e36ce89f8a5cddfb5578dab2485"),
    ("reference.angular_fan_native", "ResidentFan.__len__", "63964479df725afa47ffa53e16ed542eb91823e1bc58b6f67f6896463a75902c"),
    ("reference.angular_fan_native", "ResidentFan.__iter__", "868883128cd9729def9c4cfb392ce7b54ba4dd9e3aac4623ff9861fc6deee52e"),
    ("reference.angular_fan_native", "ResidentFan.__getitem__", "8d6036be64eb72ce8cdd0d968b9b8ef71a570de53eabb5e8c638fd612c3f48f6"),
    ("reference.angular_fan_native", "ResidentFan.rays", "0f09f0fb7196710e4eccc4aace3d4fbb203b8bc0f6754eb2fec9bce9dfa23af5"),
    ("reference.angular_fan_native", "ResidentFan.reply", "ca1b08d1147b2ddf6f7b2a86f5db6e624590a58d6e6a64b195c34c1322428112"),
    ("reference.support_directions_native", "_rational", "83801a321bb6c5f5f7faa088251bf833cd857aba1b6e5cbd131be1742952c874"),
    ("reference.density_binding_types", "DirectionBindingCertificateUnproven", "c6555852bec940e338a67b03d80266e6a2a34b5fde5014c1d164851c7f85f928"),
    ("numeric", "CertifiedDecimalIntervalV1", "c20f57753bd0360e53ce86bc6c2704937f0363314fab68efad48cf363551c6f0"),
)
_DENSITY_BINDINGS_ORACLE: list = []

#: DENSITY_TURN_CERTIFIED_V1: the functions `cftuv-snapshot/src/angle.rs` (`density_contains_turn`) mirrors (the angle certificate of a
#: Density-bounded domain and the 160-bit regime of the signs its margin outruns), by the sha256 of their source; no Rust-product pin holds
#: `reference/validation.py`, `density_sign.py`, `_density_policy.py` or `planar_types.py` whole. The rest of the exact path's call graph
#: (traced on both corpora) is the parse of the vectors' scalars (`ExactPlanarVector.expressions`, `ExactScalar.as_expr`), whose result the
#: native check reads too (`density_turn_native` sends `metric.density_expressions`): an input of both, not a mirrored step.
DENSITY_TURN_FUNCTIONS = (
    ("reference.validation", "_density_interval_contains_oriented_support_delta_exact", "395a5beca031b3971a236f1a20b75ea6610e8364312482e677d11ac4e71619d3"),
    ("reference.validation", "_validate_angle_certificates", "0879b8230cbc33855bd16ef2feaba5332b4d25ac389bd9205b9d0935a14e8af8"),
    ("reference.validation", "_support_direction", "3d995b6f38c84cb10714517804f48aa171505dad50c0682313b3b8c005b3366c"),
    ("reference.metric", "ExactPlanarMetric.density_expressions", "7fb9ca633581e70a7db460c7c28d29feacf4e76cbe50c7e320c6972492b4a56b"),
    ("reference.density_sign", "_density_exact_sign", "02cfffbdef760871c049088666aa2263ab1c0a6da35e7e2b9af38a9af5f567ed"),
    ("reference.planar_types", "exact_quadratic_value", "1c7e562d79234c8dda711209a1e60530065ebf0600b474ba399cd0320b856e3c"),
    ("_density_policy", "density_interval_enclosure", "d67872b7e1ab89466096da59c5f9f440cbeafc2b687292cf4b465dc8cb2a04e9"),
)
_DENSITY_TURN_ORACLE: list = []

#: EVALUATION_SUBTURN_LIFT_NATIVE_V1: the reference function whose strict-lift checks `binding_reasons_native._strict_lift` copies (the record's
#: tags, the feasibility and minimality of its counts, read with the reference's own `_lift_count_is_feasible`) and whose turn witness
#: `cftuv-domain-topology/src/supports/reasons.rs` (`lift_witness_holds`) reads on the bound chart, by the sha256 of its source. LIFT_WITNESS_GRAPH_V1:
#: and what that witness replaces, which the function's own digest names only: the covectors and dual dots it imports inside its body
#: (`adaptive_density_fan._covectors`, and `_dual_dot` as that module imports it), the exact sign of the dot with the rest of its call graph
#: (the interval enclosure, the square-root field, the parse of the vectors' scalars) and the record type of `cos^2`. Printed by
#: `python -m cftuv_native.cost`, never written by hand; a definition's digest is `pin.mirrored_digest` of it (`test_binding_reasons_native`).
BINDING_LIFT_FUNCTIONS = (
    ("reference.angular", "_verify_evaluation_subturn_count_lift", "1d6aa7a813f446a0c798f588aba9594770f11c163dce1e8025194844e15335f3"),
    ("reference.angular", "_verify_evaluation_binding_reasons", "01a684bc32287ba3b2e85cd572f4cadf792f7d9624e7658ecaa6991b79218b1a"),
    ("reference.adaptive_density_fan", "_covectors", "d5ccea800de11a66da4cf63a2d843413306b0d666112cd8ee3f57bfdb12e6acb"),
    ("reference.adaptive_density_fan", "_dual_dot", "7d9181e3894be78600c4902cdc1b741aa7927c4d61ce1e55201895e7141a2d39"),
    ("reference.density_sign", "_density_exact_sign", "02cfffbdef760871c049088666aa2263ab1c0a6da35e7e2b9af38a9af5f567ed"),
    ("reference.planar_types", "exact_quadratic_value", "1c7e562d79234c8dda711209a1e60530065ebf0600b474ba399cd0320b856e3c"),
    ("_density_policy", "density_interval_enclosure", "d67872b7e1ab89466096da59c5f9f440cbeafc2b687292cf4b465dc8cb2a04e9"),
    ("reference.metric", "ExactPlanarMetric.density_expressions", "7fb9ca633581e70a7db460c7c28d29feacf4e76cbe50c7e320c6972492b4a56b"),
    ("numeric", "ExactRatioV1", "6ac03e1b0484666e46721f54f58e060e03c43a4bb56f88b04e64f48fe06df6a0"),
)
_BINDING_LIFT_ORACLE: list = []


def oracle_digest(module: str, name: str, parsed: dict | None = None) -> str:
    """The sha256 of the source of `cftuv_envelope.<module>.<name>` as its file writes it (the whole module for an empty name), CRLF as LF, and of what it reads
    from its module (`pin.definition_reads`, MIRRORED_READS_V1).

    The definition is found in the module's source by `ast` (the last one of the name, its decorators included: the text `inspect.getsource` reads
    for it), not through the live attribute: a tool or a test that wraps a mirrored function (a counter, an eager projection) does not move the
    oracle. A name the file does not define is a moved oracle, unless one unconditional `from ... import` of the tree binds it (`_imported_digest`).
    `parsed` keeps each module's source and tree for the next name of the same module.
    """

    import ast
    import hashlib
    import importlib
    import inspect

    if parsed is None:
        parsed = {}
    if module not in parsed:
        parsed[module] = [inspect.getsource(importlib.import_module("cftuv_envelope." + module)).replace("\r\n", "\n"), None]
    source = parsed[module][0]
    if name:
        if parsed[module][1] is None:
            parsed[module][1] = ast.parse(source).body
        lines, body, node = source.splitlines(keepends=True), parsed[module][1], None
        for part in name.split("."):
            found = [item for item in body if isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) and item.name == part]
            if not found:
                return _imported_digest(module, name, parsed) if node is None else "MISSING"
            node = found[-1]
            body = node.body
        first = min([node.lineno, *(item.lineno for item in node.decorator_list)])
        source = "".join(lines[first - 1 : node.end_lineno])
    from . import pin

    # MIRRORED_READS_V1: and what the definition (the whole module for an empty name) reads from its module, in the file and in the live module
    source += pin.definition_reads(importlib.import_module("cftuv_envelope." + module), name)
    return hashlib.sha256(source.encode("utf-8")).hexdigest()


def _imported_digest(module: str, name: str, parsed: dict) -> str:
    """IMPORTED_ORACLE_V1: the digest of a name the module binds by one unconditional `from <module of the tree> import`, as the reference reads
    it through that module (`from .adaptive_density_fan import _dual_dot`): the import (where from, under which name), its live form as
    `pin.definition_reads` writes an import (`imported`, or `rebound` after a tool or a test rebound it; a wrapper that keeps the name is
    the function) and the digest of the definition it names. "MISSING" for any other binding or none."""

    import ast
    import hashlib
    import importlib
    import importlib.util

    from . import pin

    live = importlib.import_module("cftuv_envelope." + module)
    _, _, bound, nested = pin._module_bindings(live)
    statements = bound.get(name, [])
    if len(statements) != 1 or name in nested or not isinstance(statements[0], ast.ImportFrom):
        return "MISSING"
    statement = statements[0]
    alias = next((item for item in statement.names if (item.asname or item.name) == name), None)
    try:
        target = importlib.util.resolve_name("." * statement.level + (statement.module or ""), live.__package__)
    except (ImportError, ValueError):
        return "MISSING"
    if alias is None or not target.startswith("cftuv_envelope."):
        return "MISSING"
    inner = oracle_digest(target[len("cftuv_envelope.") :], alias.name, parsed)
    if inner == "MISSING":
        return "MISSING"
    value = vars(live).get(name, pin._ABSENT)
    frozen = pin.frozen_value(value, own=pin._OWN_PACKAGES)
    if frozen == pin._OPAQUE:
        frozen = "imported" if pin._same(value, pin._import_target(live, statement, name)) else "rebound"
    text = f"# from {target} import {alias.name} as {name}\n# = {pin._packed(frozen)}\n# definition {inner}\n"
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def template_oracle_unchanged() -> bool:
    """The functions of `TEMPLATE_RECORD_FUNCTIONS` are the ones the recorder was compared with (read once per process)."""

    if not _TEMPLATE_ORACLE:
        _TEMPLATE_ORACLE.append(pin.certified() or all(oracle_digest(module, name) == wanted for module, name, wanted in TEMPLATE_RECORD_FUNCTIONS))
    return _TEMPLATE_ORACLE[0]


def resolve_alphas_oracle_unchanged() -> bool:
    """The functions of `RESOLVE_ALPHAS_FUNCTIONS` are the ones the Rust resolver was compared with (read once per process)."""

    if not _RESOLVE_ALPHAS_ORACLE:
        _RESOLVE_ALPHAS_ORACLE.append(pin.certified() or all(oracle_digest(module, name) == wanted for module, name, wanted in RESOLVE_ALPHAS_FUNCTIONS))
    return _RESOLVE_ALPHAS_ORACLE[0]


def reference_packages_pinned() -> bool:
    """SymPy and mpmath are the versions the Density mirrors were compared with (`density_pin.VERSIONS`, the kernel's pin): the square
    classes are SymPy 1.14.0's `factorint`, and the `2^-100` margins outrun the widths of mpmath 1.3.0's 160-bit `iv`."""

    import importlib

    from .density_pin import VERSIONS

    for package, wanted in VERSIONS:
        try:
            if importlib.import_module(package).__version__ != wanted:
                return False
        except (ImportError, AttributeError):
            return False
    return True


def density_bindings_oracle_unchanged() -> bool:
    """The functions of `DENSITY_BINDINGS_FUNCTIONS`, the two constants `bindings.rs` copies (the preparation cap of a Farey sweep, the
    digits of an envelope) and the SymPy and mpmath versions are the ones the native check was compared with (read once per process)."""

    if not _DENSITY_BINDINGS_ORACLE:
        from cftuv_envelope.reference import adaptive_density_atlas, density_binding_types

        constants = adaptive_density_atlas.DENSITY_FAN_PREPARATION_WORK_CAP == 1 << 16 and density_binding_types._DECIMAL_DIGITS == 27
        parsed: dict = {}
        _DENSITY_BINDINGS_ORACLE.append(
            constants
            and reference_packages_pinned()
            and (pin.certified() or all(oracle_digest(module, name, parsed) == wanted for module, name, wanted in DENSITY_BINDINGS_FUNCTIONS))
        )
    return _DENSITY_BINDINGS_ORACLE[0]


def density_turn_oracle_unchanged() -> bool:
    """The functions of `DENSITY_TURN_FUNCTIONS` and the SymPy and mpmath versions are the ones the native angle certificate was compared
    with (read once per process)."""

    if not _DENSITY_TURN_ORACLE:
        parsed: dict = {}
        _DENSITY_TURN_ORACLE.append(
            reference_packages_pinned()
            and (pin.certified() or all(oracle_digest(module, name, parsed) == wanted for module, name, wanted in DENSITY_TURN_FUNCTIONS))
        )
    return _DENSITY_TURN_ORACLE[0]


def binding_lift_oracle_unchanged() -> bool:
    """The functions of `BINDING_LIFT_FUNCTIONS` and the SymPy and mpmath versions (the dot's sign is read from mpmath's 160-bit `iv`, whose
    width `reasons.rs` outruns by its margin) are the ones the native lift witness was compared with (read once per process); otherwise a
    lifted spec is not sent and the reference decides it."""

    if not _BINDING_LIFT_ORACLE:
        parsed: dict = {}
        _BINDING_LIFT_ORACLE.append(
            reference_packages_pinned()
            and (pin.certified() or all(oracle_digest(module, name, parsed) == wanted for module, name, wanted in BINDING_LIFT_FUNCTIONS))
        )
    return _BINDING_LIFT_ORACLE[0]


def _print_binding_lift_functions() -> None:
    """`python -m cftuv_native.cost`: the `BINDING_LIFT_FUNCTIONS` literal of the kernel on the path."""

    parsed: dict = {}
    print("BINDING_LIFT_FUNCTIONS = (")
    for module, name, _ in BINDING_LIFT_FUNCTIONS:
        print(f'    ("{module}", "{name}", "{oracle_digest(module, name, parsed)}"),')
    print(")")

@serialize_public_methods
class CostMirror:
    """Keeps one native session equal to the real process state and runs cost-bearing scripts on it."""

    def __init__(self, session) -> None:
        self._session = session
        self._coverage_bound = False
        self._face_exact = None
        self._clip_bound = False
        self._clip_classes: tuple = ()
        self._skeleton_bound = False
        self._w1_bound = False
        #: Nanoseconds of the last `clip_geometry`: `(sync in, native call, post, total, plane, arguments, compute, result, memory log)`; the last
        #: five are measured inside the extension (see `native/cftuv-python/src/clip.rs`).
        self.last_clip_timings: tuple = ()
        #: Nanoseconds of the last `coverage_at`: `(sync in, native call, post, total, prepare, arguments, compute, result, memory log)`;
        #: the last five are measured inside the extension (see `native/cftuv-python/src/coverage.rs`).
        self.last_timings: tuple = ()
        #: Nanoseconds of the last `build_skeleton`: `(sync in, native call, post, total, arguments, compute, result, memory log)`; the last four are measured inside the extension
        #: (see `native/cftuv-python/src/skeleton.rs`).
        self.last_skeleton_timings: tuple = ()
        #: Nanoseconds of the last W1 call (`exact_mesh` or `canonical_triangles`): `(sync in, native call, post, total, tables, arguments, compute, result, memory log)`; the last five are measured inside the extension
        #: (see `native/cftuv-python/src/materialize_w1.rs`).
        self.last_w1_timings: tuple = ()
        #: Calls whose tables were not provably unchanged by identity (the session's view of the host's tables, `view.rs`) and went through the full comparison.
        self.slow_syncs = 0

    def invalidate(self) -> None:
        """Forget everything the session mirrors and the view of the host's tables it kept: the next call reloads the tables whole."""

        self._session.clear()

    def lengths(self) -> tuple:
        """Native mirror lengths: registry, factorizations, squarefree splits, supports (a debugging view)."""

        return self._session.lengths()

    # ---- sync in ---------------------------------------------------------------------------------------------------

    @staticmethod
    def _registry_sync(primes: list, mirror: list):
        if primes == mirror:
            return None
        present, wanted = set(mirror), set(primes)
        removed = sorted(present - wanted)
        if len(removed) > 32 and 2 * len(removed) > len(mirror):
            return [True, [], list(primes)]
        return [False, removed, sorted(wanted - present)]

    @staticmethod
    def _table_sync(table: dict, entry, mirror: tuple):
        mirror_keys, mirror_values = mirror
        keys, values = list(table), list(table.values())
        if keys == mirror_keys and values == mirror_values:
            return None
        size = len(mirror_keys)
        if len(keys) > size and keys[:size] == mirror_keys and values[:size] == mirror_values:
            clear, deleted, cut = False, [], size
        else:
            clear, deleted, cut = _general_diff(mirror_keys, mirror_values, keys, values)
        tail = [entry(keys[position], values[position]) for position in range(cut, len(keys))]
        return [clear, deleted, tail]

    def _sync_in(self, exact) -> tuple:
        """`(sync, slow)`: what the session's mirror needs to equal the host's tables, and whether the full comparison was needed (then the view is taken anew after the call).

        The session keeps the very objects of the tables it saw after the last call: tables made of the same objects in the same order are unchanged (one pointer
        comparison per entry, in the extension). Anything else is compared in full over the lists of that view, entry by entry, order and values, as it always was.
        """

        registry, factorization, squarefree, support = exact._KNOWN_PRIMES, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO
        session = self._session
        if session.view_matches(registry, factorization, squarefree, support):
            return UNCHANGED_SYNC, False
        self.slow_syncs += 1
        mirror_registry, *mirror_tables = session.view_lists()
        parts = [self._registry_sync(list(registry), mirror_registry)]
        for table, entry, mirror in zip((factorization, squarefree, support), (_entry_factorization, _entry_squarefree, _entry_support), mirror_tables):
            parts.append(self._table_sync(table, entry, mirror))
        if all(part is None for part in parts):
            return UNCHANGED_SYNC, True
        return [part if part is not None else [False, [], []] for part in parts], True

    def _remember(self, exact, mask: int, slow: bool) -> None:
        """The session's view of the host's tables after a call: the tables in `mask` (the call changed them), all of them after a full comparison."""

        if slow:
            mask = ALL_TABLES
        if mask:
            self._session.view_capture(exact._KNOWN_PRIMES, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO, mask)

    # ---- sync out --------------------------------------------------------------------------------------------------

    def _apply_log(self, exact, results: list) -> set:
        """Replays the op-logs of every result on the real tables in place; returns the tables that changed."""

        changed: set = set()
        for result in results:
            changed |= self._apply_entries(exact, result.log)
        return changed

    @staticmethod
    def _apply_entries(exact, entries) -> set:
        """Replays one op-log on the real tables in place; returns the tables that changed."""

        primes, prime_set = exact._KNOWN_PRIMES, exact._KNOWN_PRIME_SET
        factorization, squarefree, support = exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO
        changed: set = set()
        for entry in entries:
            code = entry[0]
            if code == 2:
                insort(primes, entry[1])
                prime_set.add(entry[1])
                changed.add("registry")
            elif code == 4:
                factorization[entry[1]] = tuple(tuple(pair) for pair in entry[2])
                changed.add("factorization")
            elif code == 6:
                squarefree[entry[1]] = (entry[2], entry[3])
                changed.add("squarefree")
            elif code == 7:
                support[entry[1]] = tuple(entry[2])
                changed.add("support")
            elif code == 5:
                factorization[entry[1]] = factorization.pop(entry[1])
                changed.add("factorization")
            elif code == 3:
                if not factorization or next(iter(factorization)) != entry[1]:
                    raise NativeMirrorError("the native eviction names an oldest factorization the real table does not hold")
                del factorization[entry[1]]
                changed.add("factorization")
            elif code == 1:
                primes.clear()
                prime_set.clear()
                changed.add("registry")
            elif code == 0:
                exact.reset_factorization_memory()
                changed.update(("registry", "factorization", "squarefree", "support"))
            else:
                raise NativeMirrorError(f"unknown memory log entry {code}")
        return changed

    # ---- the budget ------------------------------------------------------------------------------------------------

    @staticmethod
    def _budget_value(budget):
        if budget is None:
            return None
        cap = budget.cap
        if cap is not None and (type(cap) is not int or cap < 0 or cap > _U64):
            raise ValueError(f"the native cost mirror takes a cap in 0..2**64, not {cap!r}")
        articles = budget.spent_by_article()
        if any(type(article) is not int or article < 0 or article > _U64 for article in articles):
            raise ValueError(f"the native cost mirror takes budget articles in 0..2**64, not {articles!r}")
        return [cap, *articles]

    # ---- the call --------------------------------------------------------------------------------------------------

    def execute(self, ops, budget=None, *, full_state: bool = False, stop_at_failure: bool = False) -> list:
        """Runs a script of cost operations on the session; every effect is applied to the real objects.

        `ops` is a sequence of `(operation name, arguments)` of the `EXACT_*` family. The outcomes are returned
        per operation (`OpResult`), none is raised: a script runs to its end like a sequence of Python calls
        guarded by the caller. The budget articles written back are those after the LAST operation.

        `stop_at_failure` (STATION_RADICALS_NATIVE_V1): the script stops at its first operation that does not answer `ok`, as an unguarded
        Python loop stops at its first exception; the results are those of the operations that ran (the failed one last), nothing after it
        has an effect.
        """

        exact = _exact()
        sync, slow = self._sync_in(exact)
        options = (OPTION_FULL_STATE if full_state else 0) | (OPTION_STOP_AT_FAILURE if stop_at_failure else 0)
        header = [options, sync, self._budget_value(budget)]
        request = codec.encode_request(ops, cost=header)
        try:
            response = self._session.run(request)
        except BaseException:
            self.invalidate()
            raise
        results = [self._result(entry) for entry in codec.decode_response(response) if entry is not None]
        try:
            changed = self._apply_log(exact, results)
        except BaseException:
            self.invalidate()
            raise
        self._settle(exact, budget, results)
        self._remember(exact, sum(TABLE_BITS[name] for name in changed), slow)
        return results

    @staticmethod
    def _result(entry: list) -> OpResult:
        outcome, counts, articles, log, state = entry
        status = outcome[0]
        value = outcome[1] if status == STATUS_OK else None
        detail = outcome[1:] if status != STATUS_OK else None
        return OpResult(status, value, detail, counts, articles, log, state)

    @classmethod
    def _settle(cls, exact, budget, results: list) -> None:
        for result in results:
            cls._settle_counts(exact, result.counts)
        if results:
            cls._settle_articles(exact, budget, results[-1].articles)

    @staticmethod
    def _settle_counts(exact, counts) -> None:
        counters = exact.SIGN_COUNTS
        for key, delta in zip(COUNT_KEYS, counts):
            if delta:
                counters[key] += delta

    @staticmethod
    def _settle_articles(exact, budget, articles) -> None:
        """The articles after the call go into the real budget; a call without one adds its deltas to the telemetry."""

        if budget is None:
            target = exact.UNBUDGETED_WORK
            for name, delta in zip(ARTICLES, articles):
                if delta:
                    setattr(target, name, getattr(target, name) + delta)
        else:
            for name, value in zip(ARTICLES, articles):
                setattr(budget, name, value)

    # ---- the whole coverage operation -------------------------------------------------------------------------------

    def _bind_coverage(self) -> None:
        """Hands the result classes to the extension, after checking they have the slots the Rust side fills (`NativePortStale` else)."""

        import dataclasses

        coverage, faces = _coverage()
        exact = _exact()
        outcome = coverage.CoverageOutcome
        pin.check_shapes(
            (
                ("wavefront/coverage.py", "CoverageV1 fields", tuple(item.name for item in dataclasses.fields(coverage.CoverageV1)) == COVERAGE_FIELDS),
                ("wavefront/coverage.py", "FaceCoverageV1 fields", tuple(item.name for item in dataclasses.fields(coverage.FaceCoverageV1)) == FACE_COVERAGE_FIELDS),
                ("wavefront/coverage.py", "CoverageOutcome members", all(name in outcome.__members__ for name in COVERAGE_OUTCOMES)),
                ("wavefront/faces.py", "FaceOutcome.EXACT", "EXACT" in faces.FaceOutcome.__members__),
            )
        )
        self._session.bind_coverage(
            exact.SqrtSumV1, Fraction, coverage.CoverageV1, coverage.FaceCoverageV1,
            outcome.EXACT, outcome.PARTITION_IS_NOT_EXACT, outcome.ALPHA_IS_NEGATIVE, faces.FaceOutcome.EXACT, StoreKey, exact.FactorizationMemoryDeltaV1,
        )
        self._face_exact = faces.FaceOutcome.EXACT
        self._coverage_bound = True

    def bind_domain_partitions(self, owner, regions, snapshot_bytes, request_bytes):
        pin.require("coverage")
        if not self._coverage_bound:
            self._bind_coverage()
        partitions = tuple(region.partition for region in regions if region.partition is not None
                           and region.partition.outcome is self._face_exact)
        return self._session.bind_domain_partitions(owner, partitions, snapshot_bytes, request_bytes)

    def coverage_at(self, partition, alpha, work_budget=None, store=None, traces=None):
        """`wavefront.coverage._coverage_at(partition, alpha, work_budget, store)`, whole, with its exact side effects.

        The partition is converted once per session (kept by identity); per call only `alpha`, the memory sync (nothing
        when no table changed), the budget state and the store cross the boundary, and the extension builds the
        `CoverageV1` itself and answers with plain tuples. The two refusals are the oracle's first two statements. Every
        effect (budget articles, counters, memory tables, the `store` entry, the `traces`) is applied before the result is returned or
        the exception of an ORACLE outcome (an exhaustion, a negative radicand, a zero divisor, a failed reconstruction, a face without a line: `ValueError`) raised,
        as the oracle's own exception leaves them.

        State on a refusal of the PORT: `NativePortStale`, `NativeUnsupportedPython` (both before anything is touched), `NativePortUnsupported` (an
        internal state or an invalid mirror input the port cannot answer, however late in the call) and `NativeDivisionDiverged` leave EVERYTHING as it was before the
        call, bit for bit: the budget articles, `SIGN_COUNTS`, `UNBUDGETED_WORK`, the four memory tables with their order and `_KNOWN_PRIME_SET`, the `store` and
        the `traces`. The session mirror is forgotten (the next call reloads the tables whole), so the caller may run `wavefront.coverage._coverage_at` on the
        same budget, tables and store and get exactly the outcome and the state of a pure oracle run. An input the extension cannot carry (`TypeError`) and a native
        panic (`RuntimeError`) are raised before any host object is touched and leave the state as it was as well.

        The budget is the one the caller passes: the product runs the coverage of a domain on a FORK of the preparation's budget
        (`ExactWorkBudgetV1.forked("COVERAGE")`) and under `isolated_factorization_memory()` (a cold memory for the call, the caller's
        memory restored after it); both wrap this call from the CALLER, and the mirror follows them like any other change of the tables
        (the next sync in is a general diff). The `store` holds `(universe, delta, price, memory)` records: a hit of a budgeted call
        pays the recorded price (a record without a price, or one that does not fit under the cap, is computed again and replaced).

        `traces` (the list `wavefront.coverage_template` records its signs and values into on the recording pass) is filled like the oracle
        fills it: one `(signs, values)` per face whose signs were computed, also when a later face (or the same one) ends in an exhaustion.
        """

        pin.require("coverage")
        if traces is not None and type(traces) is not list:
            raise TypeError("cftuv_native: `traces` is a list (the oracle appends to it), not " + type(traces).__name__)
        started = perf_counter_ns()
        if not self._coverage_bound:
            self._bind_coverage()
        if partition.outcome is not self._face_exact:
            return self._session.refused_coverage(partition, alpha, False)
        if alpha < 0:
            return self._session.refused_coverage(partition, alpha, True)
        exact = _exact()
        sync, slow = self._sync_in(exact)
        state = None if work_budget is None else (work_budget.cap, work_budget.spent_by_article())
        real = (exact._KNOWN_PRIMES, exact._KNOWN_PRIME_SET, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO)
        called = perf_counter_ns()
        try:
            args = (partition, alpha, None if sync is UNCHANGED_SYNC else codec.encode_value(sync),
                    state, store, work_budget, real, traces)
            binding = _ACTIVE_DOMAIN_BINDINGS.get()
            if binding is None:
                result, status, detail, counts, articles, bits, native = self._session.coverage_at(*args)
            else:
                result, status, detail, counts, articles, bits, native = self._session.coverage_at(*args, binding)
        except BaseException:
            self.invalidate()
            raise
        returned = perf_counter_ns()
        if status not in ORACLE_STATUSES:
            # a refusal of the port: the extension applied nothing and forgot its mirror; neither do we apply the (zero) cost, and the mirror is forgotten here too
            self.invalidate()
            self.last_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
            raise self._port_refusal(status, detail)
        self._settle_counts(exact, counts)
        self._settle_articles(exact, work_budget, articles)
        self._remember(exact, bits, slow)
        finished = perf_counter_ns()
        self.last_timings = (called - started, returned - called, finished - returned, finished - started, *native)
        if status:
            if status == STATUS_MISSING_LINE:
                raise ValueError(f"у грани {partition.faces[detail[0]].owner} нет несущей прямой")
            OpResult(status, None, detail, counts, articles, (), None).raise_for(work_budget)
        return result

    def recorded_template(self, partition, alpha, after=None):
        """The coverage template the last `coverage_at` of this mirror recorded for `partition` at `alpha` in the same call (TEMPLATE_RECORD_NATIVE_V1,
        `coverage_template.rs`): a tuple per face (`(0,)` behind, `(1,)` ahead, `(2, items)` cut, an item an original point's index or `(base_x, base_y,
        slope_x, slope_y, limits)`), the name of the reason the recorder left it to `build_template` (a `str`), or `None` (another call, nothing recorded,
        an older wheel). Read once. `after` (schema 2): the `coverage_serial` the reader took before its own call; a record of an earlier call is `None`."""

        recorded = getattr(self._session, "recorded_template", None)
        if recorded is None:
            return None
        found = recorded(partition, alpha, after)
        # the record is consumed either way; a template of an oracle that moved since the recorder was compared with it is left to the oracle
        return "ORACLE_MOVED" if type(found) is tuple and not template_oracle_unchanged() else found

    def coverage_serial(self) -> int:
        """The number of `coverage_at` calls the session's coverage host has entered (TEMPLATE_RECORD_NATIVE_V1, schema 2): taken before a recording pass,
        it lets `recorded_template` refuse a record that pass did not make."""

        return self._session.coverage_serial()
    # ---- the whole clip operation -----------------------------------------------------------------------------------

    def _bind_clip(self) -> None:
        """Hands the result classes to the extension, after checking they have the slots the Rust side fills (`NativePortStale` else)."""

        import dataclasses

        clip, numeric, laws, outcomes, refusal, triangle = _clip_kernel()
        pin.check_shapes(
            (
                ("materialize/clip.py", "ClippedV1 fields", tuple(item.name for item in dataclasses.fields(clip.ClippedV1)) == CLIPPED_FIELDS),
                ("numeric.py", "LocalPoint3V1 fields", tuple(item.name for item in dataclasses.fields(numeric.LocalPoint3V1)) == ("x", "y", "z")),
                ("materialize/lift_surface.py", "LiftTriangleV1 fields", tuple(item.name for item in dataclasses.fields(triangle)) == LIFT_TRIANGLE_FIELDS),
                ("materialize/admit.py", "MaterializationOutcome names", all(name in outcomes.__members__ for name in CLIP_REFUSAL_OUTCOMES)),
                ("contracts/geometry_batch.py", "DecalTopologyLawV1 members", hasattr(laws, "PLANAR_POLYGONS_V1") and hasattr(laws, "QUAD_STRIPS_V1")),
            )
        )
        self._session.bind_clip(_exact().SqrtSumV1, Fraction, clip.ClippedV1, numeric.LocalPoint3V1)
        self._clip_classes = (laws.PLANAR_POLYGONS_V1, laws.QUAD_STRIPS_V1, outcomes, refusal)
        self._clip_bound = True

    def clip_geometry(self, plane, budget, *, points, cycles, polygons, law, seam, fans, flows, by_faces, inert=frozenset(), chord=None):
        """`materialize.clip.clip_geometry(plane, budget, ...)`, whole, with its exact side effects (the compute `clip_memo.run_clip` memoizes).

        The plane's triangles are converted once per session (kept by the identity of `plane.triangles`); per call the arguments are
        read from the Python containers by the extension, which builds the `ClippedV1` itself, reusing the objects the oracle would
        return as they are (input points, key strings, triangle names) and writing the offset normals straight into
        `plane._normal_by_position`, in call order, also when the operation fails afterwards. Every effect (budget articles, `SIGN_COUNTS`,
        `UNBUDGETED_WORK`, the four memory tables) is applied before the result is returned or the oracle's exception raised:
        `ExactCanonicalizationWorkBudgetExhausted` (text from `budget.exhaustion_detail`), `MaterializationRefusal`, `OverflowError`,
        `ZeroDivisionError`, `ValueError`, `KeyError`: the ORACLE's outcomes, with the partial effects the oracle's own exception leaves.

        The port refuses by name when the oracle moved past the pin (`NativePortStale`), on an interpreter below the supported floor
        (`NativeUnsupportedPython`, see `pin.py`) and on an input it does not cover (`NativePortUnsupported`, an internal state or an invalid mirror input
        the port cannot answer, `NativeDivisionDiverged`); there is no fallback to Python here. EVERY such refusal leaves every Python-visible state exactly as it was before
        the call, however late in the computation it is met (a zero-vertex polygon, the corner-scan guard, an internal state): the budget articles, `SIGN_COUNTS`,
        `UNBUDGETED_WORK`, the four memory tables with their order and `_KNOWN_PRIME_SET`, `plane._normal_by_position`. The extension drops the whole
        outcome of the call before it touches a host object and forgets the session mirror, and so does the shim (the next call reloads the tables whole), so the
        caller may run `clip.clip_geometry` on the SAME budget, plane and tables and get the outcome and the state of a pure oracle run (this is what the product's fallback
        does). An input the extension cannot carry (`TypeError("cftuv_native: ...")`) and a native panic (`RuntimeError`) are raised before any host object is
        touched and leave the state as it was as well. The sort of `_ordered` and the float fold of the offset normal are the kernel's explicit CPython 3.11
        semantics (`_cpython311.py`), so nothing here depends on the version of the interpreter that runs the host.

        `inert` is the chain station plan's set of face pairs (`frozenset[frozenset[str]]`, only read by a clip by faces): the extension
        reads it in the iteration order of the set the caller passed, which is the order the oracle's `_plan_groups` walks it in.
        `chord` is the request's chord budget (`Fraction`, CHORD_BUDGET_FROM_OFFSET_V1), `None` for the reference law.
        """

        pin.require("clip")
        started = perf_counter_ns()
        if not self._clip_bound:
            self._bind_clip()
        planar, quad, outcomes, refusal = self._clip_classes
        code = 0 if law is planar else 1 if quad is law else 2
        normals = getattr(plane, "_normal_by_position", None)
        if normals is None:
            raise pin.NativePortUnsupported("the plane has no `_normal_by_position` table to write the offset normals into")
        exact = _exact()
        sync, slow = self._sync_in(exact)
        state = None if budget is None else (budget.cap, budget.spent_by_article())
        real = (exact._KNOWN_PRIMES, exact._KNOWN_PRIME_SET, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO)
        called = perf_counter_ns()
        try:
            result, status, detail, counts, articles, bits, native = self._session.clip_geometry(
                plane.triangles, points, cycles, polygons, code, seam, fans, flows, bool(by_faces), inert, chord_pair(chord),
                None if sync is UNCHANGED_SYNC else codec.encode_value(sync), state, normals, real,
            )
        except BaseException:
            self.invalidate()
            raise
        returned = perf_counter_ns()
        if status not in ORACLE_STATUSES:
            # a refusal of the port: the extension applied nothing and forgot its mirror; neither do we apply the (zero) cost, and the mirror is forgotten here too
            self.invalidate()
            self.last_clip_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
            raise self._port_refusal(status, detail)
        self._settle_counts(exact, counts)
        self._settle_articles(exact, budget, articles)
        self._remember(exact, bits, slow)
        finished = perf_counter_ns()
        self.last_clip_timings = (called - started, returned - called, finished - returned, finished - started, *native)
        if status:
            self._raise_clip(status, detail, counts, articles, budget, outcomes, refusal)
        return result

    # ---- the lift of points on a bound surface (SURFACE_LIFT_NATIVE_V1) ---------------------------------------------

    def surface_lift(self, plane, points):
        """`assemble.lift_vertices(points, plane)` on a `BoundSurfaceLiftV1`: `({key: position}, {key: (triangle name, offset normal or None)})`.

        `locate` (window, box prefilter, `_inside` with its signs paid on `plane._budget`) and `lift_known` run in Rust (`cftuv_clip::surface`); the
        counters `locate` and its continuation `_nearest` move (`LOCATIONS`, `CANDIDATES`, `PREDICATES`, `ON_EDGE`, `EXTRAPOLATED`, `AMBIGUOUS`,
        `EXACT_TIES`) go into `plane._tally` and the widest continued exit into `plane._max_outside`, the normal writes into `plane._normal_by_position`
        in point order, the articles into the plane's budget, `SIGN_COUNTS` and the memory tables as the oracle leaves them. A point beyond every
        continuation, an exhaustion and every other failure are a refusal of the PORT (`NativePortUnsupported`): nothing is applied and the caller
        runs the oracle on the same state, which then answers or raises with its own effects.
        """

        pin.require("clip")
        if not self._clip_bound:
            self._bind_clip()
        from cftuv_envelope.materialize import lift_surface

        normals = getattr(plane, "_normal_by_position", None)
        tally = getattr(plane, "_tally", None)
        if type(normals) is not dict or type(tally) is not dict:
            raise pin.NativePortUnsupported("surface_lift: the plane has no `_normal_by_position` / `_tally` dict")
        budget = plane._budget
        exact = _exact()
        sync, slow = self._sync_in(exact)
        state = None if budget is None else (budget.cap, budget.spent_by_article())
        real = (exact._KNOWN_PRIMES, exact._KNOWN_PRIME_SET, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO)
        try:
            result, status, detail, gained, counts, articles, bits = self._session.surface_lift(
                plane.triangles, points, None if sync is UNCHANGED_SYNC else codec.encode_value(sync), state, normals, real,
            )
        except BaseException:
            self.invalidate()
            raise
        if status or result is None:
            # a refusal of the port: the extension applied nothing and forgot its mirror
            self.invalidate()
            raise pin.NativePortUnsupported(f"surface_lift: {detail[0] if detail else status}")
        self._settle_counts(exact, counts)
        self._settle_articles(exact, budget, articles)
        self._remember(exact, bits, slow)
        gained, max_outside = gained
        names = (lift_surface.LOCATIONS, lift_surface.CANDIDATES, lift_surface.PREDICATES, lift_surface.ON_EDGE, lift_surface.EXTRAPOLATED, lift_surface.AMBIGUOUS, lift_surface.EXACT_TIES)
        for name, delta in zip(names, gained):
            if delta:
                tally[name] += delta
        if max_outside is not None:
            # `_nearest`: `self._max_outside = max(self._max_outside, sqrt(float(high)))` per continued point; the max of maxima is the same float
            plane._max_outside = max(plane._max_outside, max_outside)
        return result

    def surface_vertex_facts(self, plane, items, floats: bool):
        """`[parametric._surface_vertex_facts(triangle, point, slope, floats) for (name, point, slope) in items]` (SURFACE_LIFT_NATIVE_V1): pure exact arithmetic,
        no cost; `NativePortUnsupported` when the port does not answer the call (a name the plane does not hold, a float that overflows)."""

        pin.require("clip")
        if not self._clip_bound:
            self._bind_clip()
        found = self._session.surface_vertex_facts(plane.triangles, items, bool(floats))
        if found is None:
            raise pin.NativePortUnsupported("surface_vertex_facts: an item the port does not answer")
        return found

    # ---- the whole skeleton operation ---------------------------------------------------------------------------------

    def build_skeleton(self, polygon, *, split_search=None, work_budget=None, dense_hydration=False):
        """`wavefront.skeleton.build_skeleton(polygon, *, split_search, work_budget, dense_hydration)`, whole, with its exact side effects (the body and the contract: `skeleton_op.py`).

        The articles of `work_budget` and its `superlevel` string, the four memory tables with their order, `SIGN_COUNTS` and `UNBUDGETED_WORK` end as the oracle leaves them; the exceptions
        are the oracle's, with its text. A refusal of the PORT (`NATIVE_REFUSALS`: a stale pin, `python -O`, a split search or a patched bound the port does not carry, an input or an internal
        state it does not answer, a `TypeError` the oracle itself raises) leaves every Python-visible state as it was, so the caller runs the oracle on the same budget and tables.
        """

        from . import skeleton_op

        return skeleton_op.build_skeleton(self, polygon, work_budget=work_budget, split_search=split_search, dense_hydration=dense_hydration)

    def exact_mesh(self, frame_faces, region_ids, layout, table, notes, chord_names, lattice_alpha, budget, chart_cw, law, exact_plane, lap=None, consumed_piece=True):
        """`materialize.mesh.exact_mesh(...)`, whole, with its exact side effects (the body and the contract: `materialize_w1_op.py`)."""

        from . import materialize_w1_op

        return materialize_w1_op.exact_mesh(self, frame_faces, region_ids, layout, table, notes, chord_names, lattice_alpha, budget, chart_cw, law, exact_plane, lap, consumed_piece)

    def canonical_triangles(self, frame_faces, cycles, budget, reverse):
        """`materialize.mesh.canonical_triangles(frame_faces, cycles, budget, reverse)`, whole, with its exact side effects (see `materialize_w1_op.py`)."""

        from . import materialize_w1_op

        return materialize_w1_op.canonical_triangles(self, frame_faces, cycles, budget, reverse)

    def chord_station_values(self, frame_faces, lists, layout, table, budget, tally, chords, anchors):
        """`materialize.mesh.station_values(...)` of the clip stage (chords and anchors), whole, with its exact side effects (see `materialize_w1_op.chord_stations`)."""

        from . import materialize_w1_op

        return materialize_w1_op.chord_stations(self, frame_faces, lists, layout, table, budget, tally, chords, anchors)

    def w1_contour_polygons(self, piece, cycle, budget, reverse, exact_plane, tally, uv, unit=1, in_flow=False, partition=False, affine_known=False):
        """Test seam: `materialize.mesh._contour_polygons` whole, with `uv` a mapping `key -> (s, r)` (see `materialize_w1_op.py`)."""

        from . import materialize_w1_op

        return materialize_w1_op.contour_polygons(self, piece, cycle, budget, reverse, exact_plane, tally, uv, unit, in_flow, partition, affine_known)

    def w1_fan_faces(self, frame_face, cycle, budget, reverse, exact_plane, tally, uv, affine_known=False):
        """Test seam: `materialize.mesh._fan_faces` whole, with `uv` a mapping `key -> (s, r)` (see `materialize_w1_op.py`)."""

        from . import materialize_w1_op

        return materialize_w1_op.fan_faces(self, frame_face, cycle, budget, reverse, exact_plane, tally, uv, affine_known)

    def raw_layouts(self) -> dict:
        """`{slot class: raw access engaged}`: a layout the probe did not confirm is read through the attribute protocol (slower, not wrong). Binds both entry points."""

        if not self._coverage_bound:
            self._bind_coverage()
        if not self._clip_bound:
            self._bind_clip()
        return dict(self._session.raw_layouts())

    def skeleton_raw_layouts(self) -> dict:
        """`{result class: raw access engaged}` of `build_skeleton` (the classes the result is built from; binds the operation)."""

        if not self._skeleton_bound:
            from . import skeleton_op

            skeleton_op.bind(self)
        return dict(self._session.skeleton_raw_layouts())

    def disable_raw(self) -> None:
        """Test-only: every slot through the attribute protocol (the fallback of the raw access); answers and cost are the same."""

        self._session.disable_raw()

    def slot_mode(self) -> str:
        """`raw`, `attr` or `auto`: how this session reads and writes the slots (the process-wide mode unless `new_mirror(slots=...)` said otherwise)."""

        return self._session.slot_mode()

    def force_refusal(self, kind) -> None:
        """Test-only: arms ONE refusal of the port (`unsupported` (a clip), `invalid_input`, `diverged`, `internal`, `panic`; `None` disarms).

        The next `coverage_at` or `clip_geometry` computes in full (so the call has real effects: articles, counters, memory log, normal writes, store record, traces) and
        THEN refuses, instead of answering: what a late refusal of the port looks like, forced on an input that would otherwise be answered. The guarantee under test
        is the one of the module note: a refusal of the port leaves every Python-visible state as it was.
        """

        self._session.force_refusal(kind)

    def round_trip(self, value, *, sum: bool = False):
        """Test-only: a `Fraction` (or, with `sum`, a `SqrtSumV1`) through the boundary conversions and back."""

        if not self._coverage_bound:
            self._bind_coverage()
        return self._session.round_trip(value, sum)

    def clip_cache_size(self) -> int:
        """Planes the extension keeps converted for `clip_geometry` (a debugging view)."""

        return self._session.clip_cache()

    def forget_clip(self) -> None:
        """Drops every converted plane and every cross-call result of `clip_geometry`: the next call starts cold (answers and cost unchanged)."""

        self._session.forget_clip()

    def set_clip_warm_enabled(self, enabled: bool) -> None:
        """Switches the cross-call cache of `clip_geometry` on or off (a harness knob: answers and cost are the same either way)."""

        self._session.set_clip_warm_enabled(enabled)

    def clear_clip_warm(self) -> None:
        """Drops the cross-call results of `clip_geometry` and keeps the converted planes (the next call is the first alpha on a known plane)."""

        self._session.clear_clip_warm()

    def clip_warm_stats(self) -> tuple:
        """`(crossing hits, crossings stored, crossing entries, value hits, lift hits)` of the cross-call cache of exact results (a debugging view)."""

        return self._session.clip_warm_stats()

    def set_clip_warm_limit(self, limit: int) -> None:
        """Test knob: the size at which the cross-call cache drops everything."""

        self._session.set_clip_warm_limit(limit)

    @staticmethod
    def _port_refusal(status, detail) -> Exception:
        """The named refusal for a status that is no outcome of the oracle (the exception to raise; nothing was applied)."""

        if status == STATUS_DIVERGED:
            return NativeDivisionDiverged("the generic division fallback did not finish")
        if status == CLIP_STATUS_UNSUPPORTED:
            return pin.NativePortUnsupported(detail[0])
        if status in (STATUS_INVALID_INPUT, STATUS_INTERNAL):
            kind = "an invalid mirror input" if status == STATUS_INVALID_INPUT else "an internal state"
            return pin.NativePortUnsupported(f"the native port met {kind} it does not answer: {detail[0] if detail else 'no detail'}")
        return pin.NativePortUnsupported(f"the native port answered with the outcome code {status}, which is no outcome of the Python oracle")

    @staticmethod
    def _raise_clip(status, detail, counts, articles, budget, outcomes, refusal) -> None:
        """The oracle's exception for a refused clip (after every effect was applied); only the outcomes in `ORACLE_STATUSES` come here."""

        if status == CLIP_STATUS_OVERFLOW:
            raise OverflowError(OVERFLOW_TEXTS[detail[0]])
        if status == CLIP_STATUS_ZERO_DIVISION:
            raise ZeroDivisionError(detail[0])
        if status == CLIP_STATUS_VALUE:
            raise ValueError(detail[0])
        if status == CLIP_STATUS_REFUSAL:
            raise refusal(outcomes[detail[0]], detail[1])
        if status == CLIP_STATUS_MISSING_KEY:
            raise KeyError(detail[0])
        OpResult(status, None, detail, counts, articles, (), None).raise_for(budget)

    # ---- one operation ----------------------------------------------------------------------------------------------

    def run_one(self, name: str, arguments, budget):
        """One cost operation as a Python call: effects applied, the exception raised, the value returned."""

        result = self.execute([(name, arguments)], budget)[0]
        if not result.ok:
            result.raise_for(budget)
        return result.value

    def sign(self, value, *, filter_bits: int = 64, budget=None) -> int:
        """`SqrtSumV1.sign(filter_bits=..., budget=...)`."""

        return self.run_one("EXACT_SIGN", (value, filter_bits), budget)

    def difference_sign(self, left, right, budget=None) -> int:
        """`left.difference_sign(right, budget)`: the sign of `left - right` (integer filter first, then the exact sign)."""

        return self.run_one("EXACT_DIFFERENCE_SIGN", (left, right), budget)

    def divided_by(self, numerator, denominator, budget=None):
        """`numerator.divided_by(denominator, budget)`."""

        return self.run_one("EXACT_DIVIDED_BY", (numerator, denominator), budget)

    def divided_by_generic(self, numerator, denominator, budget=None):
        """`_divided_by_generic(numerator, denominator, budget)`: the fallback of the integer loop, as an operation of its own."""

        return self.run_one("EXACT_DIVIDED_BY_GENERIC", (numerator, denominator), budget)

    def divide_with_prime_universe(self, numerator, denominator, prime_universe, budget=None):
        """`_divide_with_prime_universe(numerator, denominator, prime_universe, budget)`."""

        return self.run_one("EXACT_DIVIDE_WITH_UNIVERSE", (numerator, denominator, list(prime_universe)), budget)

    def radical(self, coefficient, radicand, budget=None):
        """`SqrtSumV1.radical(coefficient, radicand, budget)`."""

        return self.run_one("EXACT_RADICAL", (coefficient, radicand), budget)

    def radicals(self, radicands, budget=None) -> list:
        """`[SqrtSumV1.radical(1, value, budget) for value in radicands]` with ONE native operation (STATION_RADICALS_NATIVE_V1, the list form
        STATION_RADICALS_LIST_V1): the same values in the same order, every effect applied as the loop would apply it; the first failure is the
        loop's exception, raised after the effects of the radicals before it and of itself, nothing after it run (`exact_sqrt_sum.py` is pinned
        whole: the key and the hit without effect below are its `radical` and `squarefree_split`)."""

        # STATION_RADICALS_LIST_V1: `radical(1, v)` has one effect, `squarefree_split` of its key (`p*q` of `v = p/q`; `1/|d|^2` and `|d|^2` share it) on a
        # memory miss; a hit, a repeat, 0 and 1 have none. So ONE list operation runs the first misses in the loop's order (and stops at the first refusal
        # with the effects before it), then the loop itself runs on the warm memory: the same values, and a negative radicand raises where it did.
        exact = _exact()
        memo = exact._SQUAREFREE_MEMO
        keys: list = []
        seen: set = set()
        for value in radicands:
            key = value.numerator * value.denominator if isinstance(value, Fraction) and value.denominator != 1 else int(value)
            if key < 0:
                break
            if key > 1 and key not in memo and key not in seen:
                seen.add(key)
                keys.append(key)
        if keys:
            (result,) = self.execute([("EXACT_SQUAREFREE_SPLITS", (keys,))], budget)
            if not result.ok:
                raise NativeMirrorError(f"the squarefree list answered the status {result.status}")
            ran, failure = result.value
            if failure is not None:
                status, *detail = failure
                OpResult(status, None, detail, None, None, None, None).raise_for(budget)
            if ran != len(keys) or any(key not in memo for key in keys):
                raise NativeMirrorError(f"the squarefree list ran {ran} of {len(keys)} keys")
        radical = exact.SqrtSumV1.radical
        return [radical(1, value, budget) for value in radicands]

    def radical_sum(self, parts, budget=None):
        """`radical_sum(parts, budget)`."""

        return self.run_one("EXACT_RADICAL_SUM", ([list(part) for part in parts],), budget)

    def squarefree_split(self, n: int, budget=None) -> tuple:
        """`squarefree_split(n, budget)`: `(outside, inside)`."""

        outside, inside = self.run_one("EXACT_SQUAREFREE_SPLIT", (n,), budget)
        return outside, inside

    def prime_support(self, radicand: int, budget=None) -> tuple:
        """`prime_support(radicand, budget)`."""

        return tuple(self.run_one("EXACT_PRIME_SUPPORT", (radicand,), budget))

    def reset_memory(self) -> None:
        """`reset_factorization_memory()`: the four tables (and the two pure caches Python clears with them)."""

        self.run_one("EXACT_RESET_MEMORY", (), None)

    def prime_universe_remembered(self, q_values, budget=None, store=None) -> tuple:
        """`prime_universe_remembered(q_values, budget, store)` (the default `build`): the universe; on a store miss (or a hit the budget
        could not afford) the `(universe, delta, price, memory)` record is written into `store` — only after the call succeeded, as Python
        does. A stored tuple of another length than four is no record: a miss, replaced."""

        q_values = tuple(q_values)
        if store is None:
            argument = None
        else:
            key = (PRIME_UNIVERSE_KEY, tuple(Fraction(value) for value in q_values))
            found = store.get(key)
            argument = False if found is None or len(found) != 4 else _record_wire(found)
        result = self.execute([("EXACT_PRIME_UNIVERSE", (list(q_values), argument))], budget)[0]
        if not result.ok:
            result.raise_for(budget)
        universe, record = result.value
        universe = tuple(universe)
        if record is not None:
            store[key] = _record_of_wire(universe, record)
        return universe


if __name__ == "__main__":
    _print_binding_lift_functions()
