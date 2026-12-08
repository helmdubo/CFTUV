"""Read a Density fan from the two physical supports held on the native chart."""

import json
from fractions import Fraction

from .._lazy_sympy import sp

from ..contracts.analysis import TurnOrientation
from .density_vectors import _density_runtime_vector
from .support_directions_native import _ratio, _rational, _response, _unit


def _project_fan(metric, row):
    incoming = _unit(row["incoming"], True, row["incoming_tangent_squared"])
    outgoing = _unit(row["outgoing"], True, row["outgoing_tangent_squared"])
    first_id, last_id = row["support_ids"]
    if not row["turns"]:
        return first_id, last_id, (incoming, outgoing)

    # Preserve the expression tree of J(unit_in). A large unsimplified radical
    # can survive in the DTO even when its Gram length is exactly one.
    ix, iy = incoming.expressions()
    gram = metric.gram
    scale = metric.owner_orientation_sign / sp.sqrt(_rational(row["left_unit_norm_squared"]))
    lx = -(gram[1][0] * ix + gram[1][1] * iy) * scale
    ly = (gram[0][0] * ix + gram[0][1] * iy) * scale
    orientation = row["orientation"]
    mode = row["mode"]
    if mode == "principal":
        squared = _rational(row["cosine_squared"])
        turn = sp.atan2(sp.sqrt(1 - squared), row["dot_sign"] * sp.sqrt(squared))
    elif mode == "canonical":
        turn = sp.pi
    elif mode != "table":
        raise ValueError("DOMAIN_ANGULAR_FAN_RESPONSE_INVALID")
    hidden = []
    for step in row["turns"]:
        if mode == "table":
            a, b = map(int, step)
            length = sp.sqrt(a * a + b * b)
            x = (a * ix + orientation * b * lx) / length
            y = (a * iy + orientation * b * ly) / length
        else:
            angle = _rational(step) * turn
            cosine, sine = sp.cos(angle), orientation * sp.sin(angle)
            x, y = cosine * ix + sine * lx, cosine * iy + sine * ly
        hidden.append(_density_runtime_vector(x, y))
    return first_id, last_id, (incoming, *hidden, outgoing)


#: The wheel's `RESIDENT_FAN_SCHEMA` this module reads: `OwnedSupports.fan_handle` and the `OwnedAngularFan` questions.
RESIDENT_FAN_SCHEMA = 1


class ResidentFan:
    """The rays `(incoming, hidden..., outgoing)` of one resident fan, projected into SymPy on the first read of a ray.

    Rust computes (and refuses) the fan when `owned_fan` asks; SymPy expressions are built only for a consumer that still
    reads them, once, by `_project_fan` with the metric of the context that asked first (ARRIVAL_LAWS_NATIVE_V1). Behaves as
    the tuple it stands for: length, indexing, slicing, iteration, equality.

    With a wheel of `RESIDENT_FAN_SCHEMA` the fan itself stays in Rust (`handle`, an `OwnedAngularFan`): its consumers ask the
    handle (`resident_rays_rational`, `resident_sectors_hold`, `resident_rotation_holds`, `resident_turn_witness`, the arrival
    supports) and the wire `reply` is decoded only for a projection (RESIDENT_FAN_NATIVE_V1). A pickle carries the wire.
    """

    __slots__ = ("key", "handle", "metric", "_reply", "_rays", "_size")

    def __init__(self, key, reply, metric, handle=None):
        self.key = key
        self.handle = handle
        self.metric = metric
        self._reply = reply
        self._rays = None
        self._size = (len(reply["turns"]) if handle is None else handle.hidden_count()) + 2

    @property
    def reply(self) -> dict:
        if self._reply is None:
            self._reply = json.loads(self.handle.reply())
        return self._reply

    def rays(self) -> tuple:
        if self._rays is None:
            self._rays = _project_fan(self.metric, self.reply)[2]
        return self._rays

    def __reduce__(self):
        return ResidentFan, (self.key, self.reply, self.metric)

    def __len__(self):
        return self._size

    def __getitem__(self, index):
        return self.rays()[index]

    def __iter__(self):
        return iter(self.rays())

    def __eq__(self, other):
        return self.rays() == (other.rays() if isinstance(other, (ResidentFan, ResidentNormals)) else other)

    def __hash__(self):
        return hash(self.rays())


def resident_turn_witness(ideal):
    """`(dot sign, cos^2)` of the turn from the incoming to the outgoing support of a resident fan, as Rust computed it.

    `compile._exact_turn_witness` reads the same two numbers in SymPy from the two boundary rays: the sign of `n_in·G·n_out`
    and `(n_in·G·n_out)^2 / (|n_in|^2 |n_out|^2)`. A boundary ray is `v / sqrt(q)` with a rational `v`, so the SymPy quotient
    is always `Rational` and equals the exact one (TURN_WITNESS_NATIVE_V1). `None` - not a resident fan with a turn.
    """

    if type(ideal) is not ResidentFan:
        return None
    if ideal.handle is not None:
        witness = ideal.handle.turn_witness()
        return None if witness is None else (int(witness[0]), Fraction(int(witness[1]), int(witness[2])))
    if ideal.reply.get("cosine_squared") is None:
        return None
    numerator, denominator = ideal.reply["cosine_squared"]
    return int(ideal.reply["dot_sign"]), Fraction(int(numerator), int(denominator))


def _handle(ideal):
    return ideal.handle if type(ideal) is ResidentFan else None


def resident_rays_rational(ideal):
    """`all(has_rational_density_support_direction(ray) for ray in ideal[1:-1])` answered by the Rust fan, in the same
    order; `None` - not a resident fan, or a ray Rust cannot decide comes first (RESIDENT_FAN_NATIVE_V1)."""

    handle = _handle(ideal)
    return None if handle is None else handle.rays_rational()


def resident_sectors_hold(ideal, q: int):
    """`canonical_sectors_hold` of a resident canonical fan in the quarter-turn set, else `None` (RESIDENT_FAN_NATIVE_V1)."""

    handle = _handle(ideal)
    return None if handle is None or not 2 <= q <= 6 else handle.sectors_hold(q)


def resident_rotation_holds(ideal, expected: int, denominator: int):
    """`True` when every hidden ray of a resident canonical fan is the exact `_rotate_q` image of the ray before it (the
    loop of `_verify_canonical_subturn_fan`); `None` - the reference decides (RESIDENT_FAN_NATIVE_V1)."""

    handle = _handle(ideal)
    if handle is None or expected not in (-1, 1) or not 2 <= denominator <= 6:
        return None
    return handle.rotation_holds(expected, denominator)


class ResidentNormals:
    """A resident fan whose hidden normals at some ordinals are bound covectors (`angular._angular_support_data_uncached`).

    `bound` maps an ordinal to `(integer covector or None, the reference's SymPy normal as a thunk)`; each item is projected
    on its first read only. The arrival laws read the covectors in Rust (`wavefront.arrival_native`).
    PREPARATION_PICKLES_AS_VALUES_V1: a pickle carries the projected normals as the plain tuple the reference builds (the thunks are
    closures of this process).
    """

    __slots__ = ("fan", "bound", "_items")

    def __reduce__(self):
        return tuple, (self.rays(),)

    def __init__(self, fan, bound):
        self.fan = fan
        self.bound = bound
        self._items = {}

    def vectors(self) -> dict:
        return {ordinal: vector for ordinal, (vector, _) in self.bound.items() if vector is not None}

    def _item(self, index):
        size = len(self.fan)
        position = index + size if index < 0 else index
        if not 0 <= position < size:
            raise IndexError("tuple index out of range")
        if position not in self.bound:
            return self.fan[position]
        if position not in self._items:
            self._items[position] = self.bound[position][1]()
        return self._items[position]

    def rays(self) -> tuple:
        return tuple(self._item(position) for position in range(len(self.fan)))

    def __len__(self):
        return len(self.fan)

    def __getitem__(self, index):
        if isinstance(index, slice):
            return tuple(self._item(position) for position in range(*index.indices(len(self.fan))))
        return self._item(index)

    def __iter__(self):
        return iter(self.rays())

    def __eq__(self, other):
        return self.rays() == (other.rays() if isinstance(other, (ResidentFan, ResidentNormals)) else other)

    def __hash__(self):
        return hash(self.rays())


def with_bound_normals(ideal, bound: dict):
    """`ideal` with the hidden normals of `bound` (`{ordinal: (covector or None, thunk)}`) put in place.

    A tuple is rebuilt at once, thunks in ordinal order, exactly as the reference did. A resident fan stays lazy; a thunk that
    could refuse (a zero covector, a normal without a covector) runs here, so a refusal keeps its place and its order.
    """

    if isinstance(ideal, ResidentFan) and any(not 0 <= ordinal < len(ideal) for ordinal in bound):
        ideal = ideal.rays()  # the list assignment below refuses an ordinal outside the fan, as the reference did
    if not isinstance(ideal, ResidentFan):
        normals = list(ideal)
        for ordinal, (_, make) in bound.items():
            normals[ordinal] = make()
        return tuple(normals)
    lazy = ResidentNormals(ideal, bound)
    for ordinal, (vector, _) in bound.items():
        if vector is None or not any(vector):
            lazy[ordinal]
    return lazy


def _matches(context, view, use_id):
    from .angular import _strip_of_chain_use

    use = context.uses_by_id.get(use_id)
    chain = None if use is None else context.chains_by_id.get(use.physical_chain_id)
    if chain is None or not view.matches(context, use_id, use, chain):
        return False
    if not chain.is_closed and len(chain.ordered_source_vertex_ids) < 2:
        return False
    if sum(c.chain_use_id == use_id for c in context.compilation.front_components) != 1:
        return False
    try:
        strip = _strip_of_chain_use(context, use_id)
    except StopIteration:
        return False
    return strip.envelope_spec_id.value in context.provenance_by_spec_id


def _fan_handle(owner):
    """`owner.fan_handle` when the wheel answers `RESIDENT_FAN_SCHEMA`, else `None` (the JSON wire is read)."""

    from ..backend import _native

    try:
        module, _ = _native()
    except Exception:  # noqa: BLE001 - no extension: the wire path refuses by its own name
        return None
    if getattr(module, "RESIDENT_FAN_SCHEMA", None) != RESIDENT_FAN_SCHEMA:
        return None
    return getattr(owner, "fan_handle", None)


def _refuse(code, detail):
    """The refusal `support_directions_native._response` raises for the same code and detail."""

    from ..ids import SourceVertexId
    from .common import ReferenceGeometryError
    from .contracts import ReferenceOutcome

    if code == "ValueError":
        raise ValueError(detail)
    if code == "KeyError":
        raise KeyError(SourceVertexId(detail))
    if code == "IndexError":
        raise IndexError(detail)
    raise ReferenceGeometryError(ReferenceOutcome(code), detail)


def owned_fan(context, first, last, anchor, count, turn_orientation, canonical, rays):
    view = context.native_support_view
    if not _matches(context, view, first) or not _matches(context, view, last):
        return None
    orientation = 1 if turn_orientation is TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION else -1
    source = context.compilation.evaluation_geometry_binding is None
    key = (first, last, anchor, source, count, orientation, canonical, rays)
    cache = view.geometry.angular_fans
    if key not in cache:
        owner = view.owner(context)
        arguments = (first.value, last.value, anchor.value, source, count, orientation,
                     None if canonical is None else _ratio(canonical), rays)
        ask = _fan_handle(owner)
        if ask is None:
            reply = _response(owner, "angular_fan", *arguments)
            if reply["turns"] and reply["mode"] not in ("principal", "canonical", "table"):
                raise ValueError("DOMAIN_ANGULAR_FAN_RESPONSE_INVALID")  # where `_project_fan` would refuse it
            cache[key] = ResidentFan(key, reply, context.metric)
        else:
            from .support_directions_native import _call

            handle, refusal = _call(owner, "fan_handle", *arguments)
            if handle is None:
                _refuse(*refusal)
            cache[key] = ResidentFan(key, None, context.metric, handle)
    fan = cache[key]
    first_id, last_id = fan.reply["support_ids"] if fan.handle is None else fan.handle.support_ids()
    return first_id, last_id, fan
