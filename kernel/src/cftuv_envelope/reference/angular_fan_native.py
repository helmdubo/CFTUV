"""Read a Density fan from the two physical supports held on the native chart."""

import sympy as sp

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


def owned_fan(context, first, last, anchor, count, turn_orientation, canonical, rays):
    view = context.native_support_view
    if not _matches(context, view, first) or not _matches(context, view, last):
        return None
    orientation = 1 if turn_orientation is TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION else -1
    source = context.compilation.evaluation_geometry_binding is None
    key = (first, last, anchor, source, count, orientation, canonical, rays)
    cache = view.geometry.angular_fans
    if key not in cache:
        reply = _response(view.owner(context), "angular_fan", first.value, last.value, anchor.value,
                          source, count, orientation, None if canonical is None else _ratio(canonical), rays)
        cache[key] = _project_fan(context.metric, reply)
    return cache[key]
