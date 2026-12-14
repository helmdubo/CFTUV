"""Bind the native Seam Bevel analysis to the current Scaffold source only."""

from __future__ import annotations

from dataclasses import replace
from itertools import islice
from math import isfinite

from . import bevel_native
from .bevel_faces import BEVEL_SELECT_FACE_STRENGTH


def _messages(items):
    lines = [str(item)[:240] for item in islice(items, 33)]
    if len(lines) > 32:
        lines[-1] = "…"
    return lines


class UVTrace:
    """Keep the accepted solve separate from attempts that may still roll back."""

    def __init__(self, capture):
        self.capture = capture
        self.attempts = []
        self.choice = None

    def start(self, name):
        self.attempts.append(dict(name=name, status="PENDING"))

    def skip(self, name, reason):
        self.attempts.append(dict(name=name, status="SKIPPED", reason=reason))

    def reject(self, reason):
        self.attempts[-1].update(status="REJECTED", reason=str(reason)[:240])

    def measure(self, **values):
        self.attempts[-1].update({key: v if isfinite(v) else None for key, v in values.items()})

    def accept(self, plan, binding, result, reason, *, belt=None):
        if self.choice is not None:
            raise ValueError("SCAFFOLD_UV_DUPLICATE_RESULT")
        self.choice = self.attempts[-1]
        self.choice.update(status="ACCEPTED", reason=reason)
        self.plan, self.binding, self.result, self.belt = plan, binding, result, belt

    def publish(self, info, rows, warnings, summary):
        layout = info.get("layout") or {}
        height = {k: layout[k] for k in ("mode", "aligned", "unsupported", "max_error") if k in layout}
        height["diagnostics"] = _messages(layout.get("diagnostics", ()))
        fill = (f"{key} {code}" for key, code in info.get("conformal", {}).items())
        meta = dict(outcome=self.choice["name"], attempts=self.attempts, summary=summary,
                    warnings=_messages(warnings), layout=height, rows=_messages(rows or ()),
                    notes=_messages(self.result.diagnostics), guides=_messages(info.get("guide_notes", ())),
                    conformal=_messages(fill))
        self.capture.update(plan=self.plan, binding=self.binding, result=self.result, meta=meta, belt=self.belt)


def _without_isolated(mesh, roles, keep):
    """A chain without contacts shares no edge with another role component."""
    split = roles.split
    t = split.topology
    if (t.interrupted or t.opened or t.bisected or len(t.rails) != len(t.chains)
            or not keep < set(range(len(t.chains)))
            or {j for _, j, _ in t.contacts} != set(range(len(t.junctions)))
            or roles.cuts != {e for _, _, shared in t.contacts for e in shared}):
        return None
    ids = {old: new for new, old in enumerate(sorted(keep))}
    removed = {f for i, group in enumerate(t.chains) if i not in ids for f in group}
    edges = {mesh.loops[k].edge_index for f in removed for k in mesh.polygons[f].loop_indices}
    if not roles.cuts.isdisjoint(edges):
        return None
    kept = replace(t, chains=tuple(t.chains[i] for i in ids), rails=tuple(t.rails[i] for i in ids),
                   contacts=tuple((ids[i], j, side) for i, j, side in t.contacts))
    print(f"[CFTUV][Scaffold] BEVEL_SKIPPED_ISOLATED strips={len(t.chains) - len(ids)} faces={len(removed)}")
    return replace(roles, split=replace(split, strip=split.strip - removed, topology=kept),
                   boundary=roles.boundary - edges)


def query(obj, automatic, warnings, *, trace=None):
    """Only an inferred network may be retried without virtual cuts."""
    try:
        roles = bevel_native.whole_mesh_roles(obj)
    except RuntimeError as exc:
        if not automatic or str(exc) != "BEVEL_NATIVE_UNAVAILABLE":
            raise
        print(f"[CFTUV][Scaffold] {exc} using mesh seams")
        warnings.append("Bevel detection unavailable")
        if trace is not None:
            trace.skip("JOIN_BEVELS", str(exc))
        return None, False
    if not automatic:
        return roles, False
    split = roles.split
    if not (split.strip or split.node):
        if trace is not None:
            trace.skip("JOIN_BEVELS", "No bevel strips or junctions detected")
        return None, False
    if roles.source == BEVEL_SELECT_FACE_STRENGTH:
        return roles, False
    topology = split.topology
    contacts = {strip for strip, _, _ in topology.contacts}
    confirmed = {face for face, role in roles.overrides.items() if role > 0}
    marked = {i for i, chain in enumerate(topology.chains) if not confirmed.isdisjoint(chain)}
    authored = bool(marked or not confirmed.isdisjoint(split.node))
    # A role confirms its own strip, never unrelated geometric candidates.
    keep = contacts | marked
    if keep and keep == set(range(len(topology.chains))):
        if authored:
            return roles, False
        if not roles.ambiguous and not bevel_native.selection_problem(split):
            return roles, True
    elif keep and not roles.ambiguous and not bevel_native.selection_problem(split):
        subset = _without_isolated(obj.data, roles, keep)
        if subset is not None:
            if authored:
                warnings.append("Skipped unconfirmed bevel strips")
            return subset, not authored
    if authored:
        warnings.append("Incomplete bevel network, using mesh seams")
    if trace is not None:
        trace.skip("JOIN_BEVELS", f"BEVEL_UNCONFIRMED contacts={len(contacts)}/{len(topology.chains)} "
                   f"ambiguous={len(roles.ambiguous)} unresolved={len(split.unresolved)}")
    print(f"[CFTUV][Scaffold] BEVEL_UNCONFIRMED using mesh seams, "
          f"strips with contacts={len(contacts)}/{len(topology.chains)} marked={len(marked)} "
          f"ambiguous={len(roles.ambiguous)} unresolved={len(split.unresolved)}")
    return None, False


def prepare(api, source, roles):
    """Project missing boundaries onto the immutable input. Keep every artist seam."""
    if problem := bevel_native.selection_problem(roles.split):
        raise ValueError(f"{problem[0]} - {problem[1]}")
    boundary = roles.boundary | roles.cuts
    kinds = api.mark_kind
    present = {m.target_id for m in source.marks if m.value and m.kind in (kinds.SEAM, kinds.USER)}
    missing = {f"e{i}" for i in boundary} - present
    if not missing <= source.edges.keys():
        raise ValueError("BEVEL_BIND_UNKNOWN_EDGE")
    if missing:
        extra = tuple(api.mark(kinds.USER, edge, "CFTUV_BEVEL") for edge in sorted(missing))
        source = replace(source, marks=(*source.marks, *extra))
    return source, len(missing)


def bind(api, base, roles):
    """Translate source IDs only. A mismatch must fail before any UV write."""
    topology = roles.split.topology

    def faces(groups):
        return tuple(frozenset(f"f{i}" for i in group) for group in groups)

    def edges(indices):
        return tuple(f"e{i}" for i in indices)

    return api.bind_bevels(
        base, strips=faces(topology.chains), junctions=faces(topology.junctions),
        rails=tuple((kind, edges(a), edges(b), edges(start), edges(end))
                    for kind, a, b, start, end in topology.rails),
        contacts=tuple((s, j, edges(shared)) for s, j, shared in topology.contacts),
    )


def status(binding, roles, added):
    count = len(roles.ambiguous)
    print(f"[CFTUV][Scaffold] {roles.source} overrides={len(roles.overrides)} "
          f"contacts={len(binding.contacts)} virtual_edges={added} ambiguous_faces={count} "
          f"events={dict(roles.split.events)}")
    review = f", {count} ambiguous faces skipped" if count else ""
    return f" | Bevels: {len(binding.strips)} strips, {len(binding.junctions)} junctions{review}"


def finish_join(api, mesh, context, binding, solution, report, trace):
    def log(note):
        print(f"[CFTUV][Scaffold] {note}")
        if trace is not None:
            report.setdefault("guide_notes", []).append(note)

    guides, diagnostics = api.guides(context, binding, solution)
    for note in diagnostics:
        log(note)
    charts = report.get("layout", {}).get("charts", {})
    for key in tuple(guides):
        if charts.get(key, {}).get("aligned"):
            del guides[key]
            log(f"JOINED_GUIDES {key} REFUSED HEIGHT_ALIGNED")
    if not guides:
        return ""
    marks, count, messages = api.refine_joined(mesh, solution, guides, centered=bool(charts))
    for note in messages:
        log(note)
    report["strip_marks"] = (*report.get("strip_marks", ()), *marks)
    return f" | Straightened {count}/{len(guides)} joined strips"
