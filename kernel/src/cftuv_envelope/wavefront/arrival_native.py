"""Arrival laws read on the resident supports in Rust (ARRIVAL_LAWS_NATIVE_V1).

`conveyor._arrival_laws` reads the law `n·p = c + t·s` of every strip support segment and `_one_fan` the integer supports of
every fan through SymPy: the unit normal is projected into expressions, its covector and constant are built, and the record is
read back as fractions (`_read_arrival_law`, `_integer_normal`). When the segments and the fan come from the resident chart
(`support_directions_native.ResidentSupportSegment`, `angular_fan_native.ResidentNormals`), Rust reads the same records from
the same exact numbers (`native/cftuv-domain-topology/src/supports/arrival.rs`) and the SymPy normals are never built.

The native path answers only where its answer is the reference's by construction: a Density-bounded chart, unit front speed,
every strip segment resident, every hidden ray of a fan a bound integer covector. Anything else (`None`) is read by the frozen
reference, unchanged, and so are the names and texts of its refusals. A wheel without `ARRIVAL_LAWS_SCHEMA` keeps the old path.
"""

from __future__ import annotations

import json
from dataclasses import replace
from fractions import Fraction

from .bridge import PlainArrivalLawV1
from .wall_creep import _rational_point

SCHEMA = 1


def _owner(context, method):
    """The resident support owner of a Density-bounded context whose wheel answers `method`, else `None`."""

    from ..backend import _native

    view = context.native_support_view
    if view is None or not context._density_bounded():
        return None
    try:
        module, _ = _native()
    except Exception:  # noqa: BLE001 - no extension: the reference reads the laws
        return None
    if getattr(module, "ARRIVAL_LAWS_SCHEMA", None) != SCHEMA:
        return None
    owner = view.owner(context)
    return owner if callable(getattr(owner, method, None)) else None


def _ask(owner, operation, *args) -> dict:
    from ..reference.support_directions_native import _call

    return json.loads(_call(owner, operation, *args))


def _fraction(pair) -> Fraction:
    return Fraction(int(pair[0]), int(pair[1]))


def _wire(value) -> list[str]:
    value = Fraction(str(value))
    return [str(value.numerator), str(value.denominator)]


class _ResidentMotion:
    """`with_support_extent`'s `motion` of a resident segment: `(float(n_x), float(n_y))` of its SymPy unit normal, built
    only if the wall creep reads it (the float is SymPy's own rounding, which Rust does not reproduce)."""

    __slots__ = ("_segment", "_metric", "_value")

    def __init__(self, segment, metric):
        self._segment = segment
        self._metric = metric
        self._value = None

    def _read(self) -> tuple[float, float]:
        if self._value is None:
            nx, ny = self._metric.density_expressions(self._segment.owner_normal)
            self._value = (float(nx), float(ny))
        return self._value

    def __getitem__(self, index):
        return self._read()[index]

    def __iter__(self):
        return iter(self._read())

    def __len__(self):
        return 2

    def __eq__(self, other):
        return self._read() == (other._read() if isinstance(other, _ResidentMotion) else other)

    def __hash__(self):
        return hash(self._read())

    def __repr__(self):
        return repr(self._read())


def resident_strip_laws(context, use_id, name: str, sources, speed_squared):
    """`(laws, rescaled count)` of the strip `name` over its segments `sources`, read in Rust; `None` - the reference reads."""

    from ..reference.support_directions_native import ResidentSupportSegment

    if speed_squared != 1 or not sources or any(type(item) is not ResidentSupportSegment for item in sources):
        return None
    owner = _owner(context, "strip_laws")
    if owner is None:
        return None
    reply = _ask(owner, "strip_laws", use_id.value, context.compilation.evaluation_geometry_binding is None)
    if reply.get("outcome") != "EXACT" or len(reply["laws"]) != len(sources):
        return None
    metric = context.metric
    laws = []
    rescaled = 0
    for source, row in zip(sources, reply["laws"]):
        nx, ny, constant, squared = map(_fraction, row["law"])
        law = PlainArrivalLawV1(name=name, normal_x=nx, normal_y=ny, constant=constant, speed_squared=squared)
        start, end = _rational_point(source.start, metric), _rational_point(source.end, metric)
        span = None if start is None or end is None else (start, end)
        laws.append(replace(law, span=span, motion=_ResidentMotion(source, metric)))
        rescaled += not row["plain"]
    return laws, rescaled


def resident_fan_supports(context, spec, point, speed_squared, normals):
    """`(integer supports, rescaled count)` of one fan whose hidden rays are bound covectors, read in Rust; else `None`."""

    from ..reference.angular_fan_native import ResidentNormals

    if speed_squared != 1 or type(normals) is not ResidentNormals:
        return None
    count = spec.resolved_hidden_edge_count
    vectors = normals.vectors()
    if count < 1 or any(ordinal not in vectors for ordinal in range(1, count + 1)):
        return None
    owner = _owner(context, "fan_laws")
    if owner is None:
        return None
    inverse = context.metric.inverse_gram
    facts = {
        "count": count,
        "point": [_wire(point[0]), _wire(point[1])],
        "inverse_gram": [_wire(inverse[0][0]), _wire(inverse[0][1]), _wire(inverse[1][0]), _wire(inverse[1][1])],
        "bound": [[ordinal, [int(vectors[ordinal][0]), int(vectors[ordinal][1])]] for ordinal in range(1, count + 1)],
    }
    reply = _ask(owner, "fan_laws", json.dumps(facts, separators=(",", ":")).encode())
    if reply.get("outcome") != "EXACT" or len(reply["supports"]) != count:
        return None
    supports = tuple((int(item["a"]), int(item["b"]), _fraction(item["q"])) for item in reply["supports"])
    return supports, sum(bool(item["rescaled"]) for item in reply["supports"])
