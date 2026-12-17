"""Bind the native Seam Bevel analysis to the current Scaffold source only."""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import replace
from itertools import islice
from math import isfinite

from . import bevel_native
from .bevel_faces import BEVEL_SELECT_FACE_STRENGTH, BEVEL_SELECT_GEOMETRIC, BevelTopology


_SEAM_NETWORK = "BEVEL_SEAM_NETWORK"


def _seam_request(roles):
    """Remove all speculative boundaries before asking about the artist's original seams."""
    if roles.source != BEVEL_SELECT_GEOMETRIC or roles.overrides or roles.ambiguous or roles.split.unresolved:
        return None
    split = replace(roles.split, strip=frozenset(), node=frozenset(), topology=BevelTopology((), (), (), (), ()))
    return replace(roles, split=split, boundary=frozenset(), cuts=frozenset(), source=_SEAM_NETWORK)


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

    def accept(self, plan, binding, result, reason, *, belt=None, quilt_plan=None):
        if self.choice is not None:
            raise ValueError("SCAFFOLD_UV_DUPLICATE_RESULT")
        self.choice = self.attempts[-1]
        self.choice.update(status="ACCEPTED", reason=reason)
        self.plan, self.binding, self.result, self.belt = plan, binding, result, belt
        self.quilt_plan = quilt_plan

    def publish(self, info, rows, warnings, summary):
        layout = info.get("layout") or {}
        height = {k: layout[k] for k in ("mode", "aligned", "unsupported", "max_error") if k in layout}
        # Each chart has its own outcome. Truncating by order hides later quilts.
        height["diagnostics"] = list(layout.get("diagnostics", ()))
        fill = (f"{key} {code}" for key, code in info.get("conformal", {}).items())
        meta = dict(outcome=self.choice["name"], attempts=self.attempts, summary=summary,
                    warnings=_messages(warnings), layout=height, rows=_messages(rows or ()),
                    notes=_messages(self.result.diagnostics), guides=_messages(info.get("guide_notes", ())),
                    conformal=_messages(fill), quality=info.get("quality", {}),
                    self_seams=info.get("self_seams", []))
        self.capture.update(plan=self.plan, binding=self.binding, result=self.result, meta=meta,
                            belt=self.belt, quilt_plan=self.quilt_plan)


def _authored(roles):
    assigned = {f for f, role in roles.overrides.items() if role > 0}
    if roles.source == BEVEL_SELECT_FACE_STRENGTH:
        return assigned | roles.split.strip | roles.split.node
    return assigned


def _components(topology):
    """Strip and junction contacts are indivisible when projecting virtual cuts."""
    n = len(topology.chains)
    graph = {i: set() for i in range(n + len(topology.junctions))}
    for i, j, _ in topology.contacts:
        graph[i].add(n + j)
        graph[n + j].add(i)
    seen = set()
    for start in graph:
        if start in seen:
            continue
        stack, component = [start], set()
        while stack:
            i = stack.pop()
            if i not in component:
                component.add(i)
                stack.extend(graph[i] - component)
        seen.update(component)
        yield {i for i in component if i < n}, {i - n for i in component if i >= n}


def _scope_index(mesh, roles):
    """Index the original contact order and incident faces once per review."""
    split = roles.split
    t = split.topology
    if (t.interrupted or t.opened or t.bisected or len(t.rails) != len(t.chains)
            or roles.cuts != {e for _, _, shared in t.contacts for e in shared}):
        return None
    by_strip, by_node = defaultdict(list), defaultdict(list)
    for k, (s, j, _) in enumerate(t.contacts):
        by_strip[s].append(k)
        by_node[j].append(k)
    unknown = split.unresolved | roles.ambiguous
    by_face, incident = {}, defaultdict(list)
    for f in split.strip | split.node | unknown:
        by_face[f] = tuple(mesh.loops[k].edge_index for k in mesh.polygons[f].loop_indices)
        for e in by_face[f]:
            incident[e].append(f)
    return by_strip, by_node, by_face, incident, unknown


def _subset(mesh, roles, keep, nodes, index=None):
    """Keep complete components only. Never carry a removed role's virtual seam."""
    split, t = roles.split, roles.split.topology
    lookup = index if index is not None else _scope_index(mesh, roles)
    if lookup is None:
        return None
    by_strip, by_node, by_face, incident, unknown = lookup
    contacts = {k for s in keep for k in by_strip.get(s, ())}
    if contacts != {k for j in nodes for k in by_node.get(j, ())}:
        return None
    ids = {old: new for new, old in enumerate(sorted(keep))}
    js = {old: new for new, old in enumerate(sorted(nodes))}
    strips = frozenset(f for i in ids for f in t.chains[i])
    junctions = frozenset(f for i in js for f in t.junctions[i])
    active = strips | junctions
    boundary = {e for f in active for e in by_face[f]}
    # A common outer edge belongs to both sides. It stays a boundary of
    # the surviving component. An internal contact cannot be projected.
    if not active.isdisjoint(unknown) or any(f not in active for e in boundary - roles.boundary for f in incident[e]):
        return None
    selected = (t.contacts[k] for k in sorted(contacts))
    kept = replace(t, chains=tuple(t.chains[i] for i in ids), rails=tuple(t.rails[i] for i in ids),
                   junctions=tuple(t.junctions[j] for j in js),
                   contacts=tuple((ids[i], js[j], side) for i, j, side in selected))
    cuts = frozenset(e for _, _, shared in kept.contacts for e in shared)
    if cuts != roles.cuts & boundary:
        return None
    overrides = {f: roles.overrides[f] for f in active if f in roles.overrides}
    if index is None:  # The final projection also reports excluded faces outside the strips.
        overrides.update((f, role) for f, role in roles.overrides.items() if role < 0)
    return replace(roles, split=replace(split, strip=strips, node=junctions, topology=kept, unresolved=frozenset()),
                   overrides=overrides, cuts=cuts, boundary=roles.boundary & boundary, ambiguous=unknown)


_LOCAL_FAILURE = ("BEVEL_BIND_", "BEVEL_JOIN_", "SCAFFOLD_UV_INVALID_STRUCTURE ")


class LocalRefusals(ValueError):
    """One batch of independently rejected virtual boundaries before solve."""

    def __init__(self, subset, failures):
        super().__init__(str(failures[0]))
        self.subset = subset
        self.failures = failures


class RoleReview:
    """Validate disconnected proposals on one common topology and one pass-3 snapshot."""

    def __init__(self, mesh, roles):
        self.mesh = mesh
        self.roles = roles
        self.groups = list(_components(roles.split.topology))
        self.accepted = []
        self.failures = []

    def existing_network(self, api, source):
        """A truncated strip can end at a triangle inside a complete artist seam loop."""
        t = self.roles.split.topology
        if not t.chains or len(t.contacts) == 2 * len(t.chains) or not t.contacts:
            return None
        request = _seam_request(self.roles)
        if request is None:
            return None
        seams = {m.target_id for m in source.marks if m.value and m.kind in (api.mark_kind.USER, api.mark_kind.SEAM)}
        if not all(f"e{e}" in seams for _, _, contact in t.contacts for e in contact):
            return None
        first = api.passes.run_pass_0(source)
        if first.diagnostics.has_blocking:
            return None
        base = api.passes.run_pass_1_relations(first)
        if base.diagnostics.has_blocking:
            return None
        binding = bind(api, base, request)
        if not binding.strips:
            return None
        strips = {f for s in binding.strips for f in s.patch.source_face_ids}
        nodes = {f for p in binding.junctions for f in p.source_face_ids}
        if (not all(f"f{i}" in strips for i in self.roles.split.strip)
                or not all(f"f{i}" in nodes for i in self.roles.split.node)):
            return None
        self.roles, self.groups = request, []
        return replace(base, bound_bevel_roles=binding.feature_roles), status(binding, request, 0), binding

    def prepare(self, api, source):
        """Only discard a whole set of independently refuted, inferred joins."""
        if self.roles.source == _SEAM_NETWORK or self.roles.ambiguous or _authored(self.roles):
            return api.passes.run_pass_0(source)
        parts = [self.roles]
        if len(self.groups) > 1:
            lookup = _scope_index(self.mesh, self.roles)
            if lookup is None:
                return api.passes.run_pass_0(source)
            parts = [_subset(self.mesh, self.roles, strips, nodes, lookup) for strips, nodes in self.groups]
            if None in parts:
                return api.passes.run_pass_0(source)
        components = [_binding_arguments(part) for part in parts]
        first, failures = api.passes.prepare_inferred_joins(source, components)
        if failures:
            raise LocalRefusals(None, failures)
        return first

    def _review(self, api, error, pipeline=None):
        if len(self.groups) < 2 or not str(error).startswith(_LOCAL_FAILURE):
            raise error
        authored = _authored(self.roles)
        self.accepted = []
        lookup = _scope_index(self.mesh, self.roles)
        if lookup is None:
            raise error
        for strips, junctions in self.groups:
            part = _subset(self.mesh, self.roles, strips, junctions, lookup)
            if part is None:
                raise error
            try:
                binding = bind(api, self.base, part, self.index)
                if pipeline is not None and binding.strips:
                    api.check_bevel_scope(pipeline, binding)
            except ValueError as exc:
                if (not authored.isdisjoint(part.split.strip | part.split.node)
                        or not str(exc).startswith(_LOCAL_FAILURE)):
                    raise
                self.failures.append(exc)
            else:
                self.accepted.append((strips, junctions, binding))
        if not self.failures:
            raise error

    def _kept(self):
        if not self.accepted:
            return None
        strips = set().union(*(s for s, _, _ in self.accepted))
        nodes = set().union(*(j for _, j, _ in self.accepted))
        subset = _subset(self.mesh, self.roles, strips, nodes)
        if subset is None:
            raise ValueError("BEVEL_BIND_COMPONENT_SCOPE")
        return subset

    def bind(self, api, base):
        self.base = base
        self.index = api.bevel_index(base) if len(self.groups) > 1 else None
        try:
            return bind(api, base, self.roles, self.index)
        except ValueError as exc:
            self._review(api, exc)
        if not self.accepted:
            self.finish()
        return bind(api, base, self._kept(), self.index)

    def prepare_quilts(self, api, pipeline, binding):
        if not self.failures:
            try:
                return api.prepare_quilts(pipeline, binding)
            except ValueError as exc:
                self._review(api, exc, pipeline)
        else:
            authored = _authored(self.roles)
            for item in tuple(self.accepted):
                strips, nodes, part = item
                if not part.strips:
                    continue
                try:
                    api.check_bevel_scope(pipeline, part)
                except ValueError as exc:
                    t = self.roles.split.topology
                    if (not str(exc).startswith(_LOCAL_FAILURE)
                            or any(not authored.isdisjoint(t.chains[i]) for i in strips)
                            or any(not authored.isdisjoint(t.junctions[j]) for j in nodes)):
                        raise
                    self.failures.append(exc)
                    self.accepted.remove(item)
        self.finish()

    def finish(self):
        if self.failures:
            raise LocalRefusals(self._kept(), self.failures)


def retry_local(roles, inferred, action, warnings, error, trace):
    """Rebuild once, only after subtracting all failed inferred scopes."""
    if isinstance(error, LocalRefusals):
        subset, failures = error.subset, error.failures
    else:
        split = getattr(roles, "split", None)
        if (not inferred or not str(error).startswith(_LOCAL_FAILURE)
                or split and len(list(_components(split.topology))) > 1):
            raise error
        subset, failures = None, [error]
    counts = Counter(str(exc) for exc in failures)
    notes = []
    for reason, count in counts.items():
        message = f"{reason} (x{count})" if count > 1 else reason
        if trace is not None:
            trace.start("INFERRED_BEVELS")
            trace.reject(message)
        print(f"[CFTUV][Scaffold] Skipped inferred bevel component: {message}")
        notes.append(message)
    return action(subset, inferred and subset is not None, [*warnings, *notes])


def _candidate_scope(mesh, topology, confirmed, warnings):
    """A role needs its own author or a contact. No two networks own a common edge."""
    marked = {i for i, chain in enumerate(topology.chains) if not confirmed.isdisjoint(chain)}
    authored_nodes = {j for j, group in enumerate(topology.junctions) if not confirmed.isdisjoint(group)}
    components, declined = [], Counter()
    for strips, junctions in _components(topology):
        explicit = bool(strips & marked or junctions & authored_nodes)
        if any(i < len(topology.rails) and topology.rails[i][0] == "BRANCHED" for i in strips):
            if explicit:
                raise ValueError("BEVEL_CHAIN_RAILS_UNRESOLVED authored network")
            declined["BEVEL_CHAIN_RAILS_UNRESOLVED"] += 1
            continue
        if not explicit and not (strips and junctions):
            continue
        faces = [f for i in strips for f in topology.chains[i]]
        faces.extend(f for j in junctions for f in topology.junctions[j])
        # Test every incident edge: a rail can meet the other strip's end,
        # and an independent junction must not occupy the same edge either.
        edges = ({mesh.loops[k].edge_index for f in faces for k in mesh.polygons[f].loop_indices}
                 if len(topology.rails) == len(topology.chains) else set())
        components.append((strips, junctions, explicit, edges))
    claims = Counter(e for _, _, _, edges in components for e in edges)
    keep, nodes = set(), set()
    for strips, junctions, explicit, edges in components:
        if not explicit and any(claims[e] > 1 for e in edges):
            declined["BEVEL_BIND_RAIL_NEIGHBOR"] += 1
        else:
            keep.update(strips)
            nodes.update(junctions)
    for code, count in declined.items():
        warnings.append(code + (f" (x{count})" if count > 1 else ""))
    return keep, nodes, bool(marked or authored_nodes), len(marked)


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
    split = roles.split
    confirmed = _authored(roles)
    if missing := confirmed - split.strip - split.node:
        raise ValueError(f"BEVEL_BIND_AUTHORED_SCOPE face={min(missing)}")
    for f, role in roles.overrides.items():
        if role == 1 and f not in split.strip or role == 2 and f not in split.node:
            raise ValueError(f"BEVEL_BIND_AUTHORED_ROLE face={f}")
    if not automatic:
        return roles, False
    if not (split.strip or split.node):
        if request := _seam_request(roles):
            return request, True
        if trace is not None:
            trace.skip("JOIN_BEVELS", "No bevel strips or junctions detected")
        return None, False
    if roles.source == BEVEL_SELECT_FACE_STRENGTH:
        return roles, False
    topology = split.topology
    contacts = {strip for strip, _, _ in topology.contacts}
    keep, nodes, authored, marked = _candidate_scope(obj.data, topology, confirmed, warnings)
    if ((keep or nodes) and len(keep) == len(topology.chains) and len(nodes) == len(topology.junctions)
            and not roles.ambiguous and not split.unresolved):
        if authored:
            return roles, False
        if not bevel_native.selection_problem(split):
            return roles, True
    elif keep or nodes:
        subset = _subset(obj.data, roles, keep, nodes)
        if subset is not None and not bevel_native.selection_problem(subset.split):
            if authored:
                warnings.append("Skipped unconfirmed bevel strips")
            if trace is not None:
                trace.skip("INFERRED_BEVELS", f"BEVEL_UNCONFIRMED strips={len(topology.chains) - len(keep)} "
                           f"junctions={len(topology.junctions) - len(nodes)} ambiguous={len(subset.ambiguous)}")
            return subset, not authored
    if authored:
        raise ValueError("BEVEL_BIND_AUTHORED_SCOPE incomplete role projection")
    if not contacts and (request := _seam_request(roles)):
        return request, True
    if trace is not None:
        trace.skip("JOIN_BEVELS", f"BEVEL_UNCONFIRMED contacts={len(contacts)}/{len(topology.chains)} "
                   f"ambiguous={len(roles.ambiguous)} unresolved={len(split.unresolved)}")
    print(f"[CFTUV][Scaffold] BEVEL_UNCONFIRMED using mesh seams, "
          f"strips with contacts={len(contacts)}/{len(topology.chains)} marked={marked} "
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


def _binding_arguments(roles):
    topology = roles.split.topology

    def faces(groups):
        return tuple(frozenset(f"f{i}" for i in group) for group in groups)

    def edges(indices):
        return tuple(f"e{i}" for i in indices)

    return dict(
        strips=faces(topology.chains), junctions=faces(topology.junctions),
        authored_faces=frozenset(f"f{i}" for i in _authored(roles)),
        rails=tuple((kind, edges(a), edges(b), edges(start), edges(end))
                    for kind, a, b, start, end in topology.rails),
        contacts=tuple((s, j, edges(shared)) for s, j, shared in topology.contacts),
    )


def bind(api, base, roles, index=None):
    """Translate source IDs only. A mismatch must fail before any UV write."""
    arguments = _binding_arguments(roles)
    if roles.source == _SEAM_NETWORK:
        arguments["infer_from_seams"] = True
    return api.bind_bevels(base, index=index, **arguments)


def status(binding, roles, added):
    if roles.source == _SEAM_NETWORK and not binding.strips:
        print("[CFTUV][Scaffold] BEVEL_SEAM_NETWORK_UNPROVEN")
        return ""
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
    outcomes = report.setdefault("joined_guides", {})
    for note in diagnostics:
        log(note)
    charts = report.get("layout", {}).get("charts", {})
    for key in tuple(guides):
        if charts.get(key, {}).get("aligned"):
            del guides[key]
            outcomes[key] = "REFUSED HEIGHT_ALIGNED"
            log(f"JOINED_GUIDES {key} REFUSED HEIGHT_ALIGNED")
    if not guides:
        return ""
    marks, accepted, messages = api.refine_joined(mesh, solution, guides, centered=bool(charts))
    outcomes.update(accepted)
    count = sum(s == "APPLIED" for s in accepted.values())
    for note in messages:
        log(note)
    report["strip_marks"] = (*report.get("strip_marks", ()), *marks)
    return f" | Straightened {count}/{len(guides)} joined strips"
