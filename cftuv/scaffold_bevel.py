"""Bind the native Seam Bevel analysis to the current Scaffold source only."""

from __future__ import annotations

from array import array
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
        self.found = None  # the faces of every strip the detector finds, read or not
        self.told = []  # what became of the marks and the roles of the user, as the status says it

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
    return {f for f, role in roles.overrides.items() if role > 0} | roles.marked & (roles.split.strip | roles.split.node)


def _components(topology):
    """Strip and junction contacts are indivisible when projecting virtual cuts, and so are two strips end to end."""
    n = len(topology.chains)
    graph = {i: set() for i in range(n + len(topology.junctions))}
    for i, j, _ in topology.contacts:
        graph[i].add(n + j)
        graph[n + j].add(i)
    at = {}  # the end of a strip: the first strip that ends there
    for i, (_, _, _, start, end) in enumerate(topology.rails):
        for edge in (*start, *end):
            other = at.setdefault(edge, i)
            graph[i].add(other)
            graph[other].add(i)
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


def _faces(topology, *groups):
    return frozenset().union(*(topology.chains[i] for strips, _ in groups for i in strips),
                             *(topology.junctions[j] for _, junctions in groups for j in junctions))


def _marked(roles):
    """The networks the user speaks of: a mark or a role on one piece is said of the whole network."""
    said, t = _authored(roles), roles.split.topology
    return [group for group in _components(t) if not said.isdisjoint(_faces(t, group))] if said else []


def _scope_index(mesh, roles):
    """Index the original contact order and incident faces once per review."""
    split = roles.split
    t = split.topology
    if (t.opened or t.bisected or len(t.rails) != len(t.chains)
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


def _subset(mesh, roles, keep, nodes, index=None, left=frozenset()):
    """Keep complete components only. Never carry a removed role's virtual seam, but for the faces in left: the user marked
    a bevel there. They count as excluded and their borders stay, as those of the networks that left before."""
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
                   contacts=tuple((ids[i], js[j], side) for i, j, side in selected),
                   interrupted=tuple(e for e in t.interrupted if e in boundary))
    cuts = frozenset(e for _, _, shared in kept.contacts for e in shared)
    if cuts != roles.cuts & boundary:
        return None
    # The excluded faces lie outside the strips: a junction beside one of them asks for it in any part.
    overrides = {f: role for f, role in roles.overrides.items() if f in active or role < 0} | dict.fromkeys(left, -1)
    stay = (roles.boundary | roles.cuts).difference(*(by_face[f] for f in (split.strip | split.node) - left))
    return replace(roles, split=replace(split, strip=strips, node=junctions, topology=kept, unresolved=frozenset()),
                   overrides=overrides, cuts=cuts, boundary=(roles.boundary & boundary) | stay, ambiguous=unknown)


_STRONG = 16384  # the mark that Blender gives a face that is no bevel
_BELT = "WALL_BELT_SCOPE_CONFLICT"
_LOCAL_FAILURE = ("BEVEL_BIND_", "BEVEL_JOIN_", "SCAFFOLD_UV_INVALID_STRUCTURE ", _BELT)
_WHY = {  # Why a network of the user is not read, in the words of the report. The console has the code.
    _BELT: "with them the outer and the inner walls would lie on each other",
    "BEVEL_JOIN_CLOSED": "a bevel runs in a ring", "BEVEL_JOIN_INCOMPLETE": "a junction has a side that no bevel ends at",
    "BEVEL_JOIN_PARTIAL_SIDE": "a side of a bevel ends inside a border of a patch",
    "BEVEL_JOIN_INCOMPATIBLE_SIDE": "a side of a bevel turns, or walls and floors share it",
}


class LocalRefusals(ValueError):
    """One batch of independently rejected virtual boundaries before solve. left: the networks of the user, each with its refusal."""

    def __init__(self, subset, failures, left=()):
        super().__init__(str((*failures, *(why for _, why in left))[0]))
        self.subset = subset
        self.failures = failures
        self.left = left


class RoleReview:
    """Validate disconnected proposals on one common topology and one pass-3 snapshot."""

    def __init__(self, mesh, roles):
        self.mesh = mesh
        self.roles = roles
        self.groups = list(_components(roles.split.topology))
        self.marked = _marked(roles)
        self.accepted = []
        self.failures = []
        self.left = []  # the marked networks that are refused, each with its refusal

    def unsaid(self):
        """How many bevels have no role of their own: that of another one in the network speaks for them."""
        chains = self.roles.split.topology.chains
        return sum(_authored(self.roles).isdisjoint(chains[i]) for strips, _ in self.marked for i in strips)

    def _refuse(self, group, error):
        if not str(error).startswith(_LOCAL_FAILURE):
            raise error
        self.left.append((group, error)) if group in self.marked else self.failures.append(error)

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
        if self.roles.source == _SEAM_NETWORK or self.roles.ambiguous:
            return api.passes.run_pass_0(source)
        parts = [self.roles] * (not self.marked)
        if len(self.groups) > 1:
            lookup = _scope_index(self.mesh, self.roles)
            if lookup is None:
                return api.passes.run_pass_0(source)
            parts = [_subset(self.mesh, self.roles, *group, lookup) for group in self.groups if group not in self.marked]
            if None in parts:
                return api.passes.run_pass_0(source)
        components = [_binding_arguments(part) for part in parts]
        first, failures = api.passes.prepare_inferred_joins(source, components)
        if failures:
            self.accepted, self.failures = [(*group, None) for group in self.marked], failures
            self.finish()
        return first

    def _review(self, api, error, pipeline=None):
        if not self.groups or not str(error).startswith(_LOCAL_FAILURE):
            raise error
        rigidity, self.accepted = None, []
        if len(self.groups) == 1:
            return self._refuse(self.groups[0], error)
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
                    rigidity = rigidity or api.rigidity(pipeline)
                    api.check_bevel_scope(pipeline, binding, rigidity)
            except ValueError as exc:
                self._refuse((strips, junctions), exc)
            else:
                self.accepted.append((strips, junctions, binding))
        if self.marked and not self.failures and not self.left:  # each is sound alone: the plan says whose the seam is
            self._leave(self.base, getattr(error, "patch_ids", ()), self.groups, error)
            self.finish()  # the rest is asked again, it has no bindings of its own yet
        if not self.failures and not self.left:
            raise error

    def _kept(self):
        strips = set().union(*(s for s, _, _ in self.accepted))
        nodes = set().union(*(j for _, j, _ in self.accepted))
        left = _faces(self.roles.split.topology, *(group for group, why in self.left if str(why) != _BELT))
        subset = _subset(self.mesh, self.roles, strips, nodes, left=left)
        if not self.accepted and not (subset and subset.boundary):  # no network is left, nor the borders of one
            return None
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
        if self.left or not self.accepted:
            self.finish()
        return bind(api, base, self._kept(), self.index)

    def _leave(self, context, patches, groups, error):
        """Refuse those of the groups that have a bevel among these patches."""
        faces = {f for p in patches for f in context.topology_snapshot.patches[p].source_face_ids}
        guilty = [g for g in groups if not faces.isdisjoint(f"f{i}" for i in _faces(self.roles.split.topology, g))]
        for group in guilty:
            self._refuse(group, error)
        self.accepted = [(*group, None) for group in self.groups if group not in guilty]

    def prepare_quilts(self, api, pipeline, binding):
        if not self.failures:
            try:
                prepared = api.prepare_quilts(pipeline, binding)
            except ValueError as exc:
                self._review(api, exc, pipeline)
            else:
                # Beside a pair of walls that the plan gave up a marked network leaves: the pair lies as without the word.
                plan = prepared.unsaid or prepared  # the pair is given up before the plan hears what lies apart
                lost = {p for d in plan.context.filter_snapshot.diagnostics if d.code == _BELT for p in d.entity_ids}
                scopes = [q.scope.patch_ids for q in plan.proposals if q.scope.kind == "JOIN_BEVELS"]
                near = set().union(*(patches for patches in scopes if lost.intersection(patches)))
                self._leave(plan.context, near, self.marked, ValueError(_BELT))
                if not self.left:
                    return prepared
        else:
            checked = [item for item in self.accepted if item[2].strips]
            rigidity = api.rigidity(pipeline) if checked else None
            for item in checked:
                strips, nodes, part = item
                try:
                    api.check_bevel_scope(pipeline, part, rigidity)
                except ValueError as exc:
                    self._refuse((strips, nodes), exc)
                    self.accepted.remove(item)
        self.finish()

    def finish(self):
        if self.failures or self.left:
            raise LocalRefusals(self._kept(), self.failures, self.left)


def _some(faces):
    return ", ".join(faces[:5]) + (f" +{len(faces) - 5} more" if len(faces) > 5 else "")


def _tell(line, warnings, trace):
    warnings.append(line)
    if trace is not None:
        trace.told.append(line)


def retry_local(roles, inferred, warnings, error, trace):
    """What to ask next, without all the failed networks: fewer at every step, so the steps before the assembly end."""
    if isinstance(error, LocalRefusals):
        subset, failures, left = error.subset, error.failures, error.left
    else:
        # No network owns this refusal, so the whole guess goes. It never takes the unwrap with it.
        if not inferred or not str(error).startswith(_LOCAL_FAILURE):
            raise error
        subset, failures, left = None, [error], ()
    counts = Counter(str(exc) for exc in failures)
    notes = []
    for reason, count in counts.items():
        message = f"{reason} (x{count})" if count > 1 else reason
        if trace is not None:
            trace.start("INFERRED_BEVELS")
            trace.reject(message)
        print(f"[CFTUV][Scaffold] Skipped inferred bevel component: {message}")
        notes.append(message)
    warnings, told = [*warnings, *notes], defaultdict(list)
    for (strips, junctions), why in left:  # one face of each piece, those with a role first
        t, said = roles.split.topology, _authored(roles)
        pieces = [*(t.chains[i] for i in sorted(strips)), *(t.junctions[j] for j in sorted(junctions))]
        names = [f"f{min(p & said or p)}" for p in sorted(pieces, key=said.isdisjoint)]
        print(f"[CFTUV][Scaffold] Skipped marked bevels {' '.join(names)}: {why}")
        told[_WHY.get(str(why).split()[0], "their sides and ends do not fit the faces beside them")] += names
    for why, names in told.items():
        _tell(f"Bevels not read, laid as plain faces: {_some(names)} ({why})", warnings, trace)
    return subset, inferred and subset is not None, warnings


def _candidate_scope(mesh, topology, confirmed, warnings):
    """A role needs its own author or a contact. No two networks own a common edge."""
    marked = {i for i, chain in enumerate(topology.chains) if not confirmed.isdisjoint(chain)}
    authored_nodes = {j for j, group in enumerate(topology.junctions) if not confirmed.isdisjoint(group)}
    components, declined = [], Counter()
    for strips, junctions in _components(topology):
        explicit = bool(strips & marked or junctions & authored_nodes)
        if not explicit and any(i < len(topology.rails) and topology.rails[i][0] == "BRANCHED" for i in strips):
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


def _unread(obj, roles):
    """The marked faces at a junction or at the end of a strip that are read as neither. Blender marks a wall beside a new
    bevel STRONG, so these are bevels too; a wall far from every bevel can have no mark at all, and so can one beside a
    network without marks."""
    split, t = roles.split, roles.split.topology
    if not (told := _marked(replace(roles, overrides={}))):
        return []
    strips, nodes = (set().union(*pieces) for pieces in zip(*told))
    marks = array("i", bevel_native._attributes(obj)[0])
    edges = [{obj.data.loops[k].edge_index for k in p.loop_indices} for p in obj.data.polygons]
    ends = {e for i, (*_, start, end) in enumerate(t.rails) if i in strips for e in (*start, *end)}.union(
        *(edges[f] for j in nodes for f in t.junctions[j]))
    known = split.strip | split.node | roles.overrides.keys()
    return [f for f, mark in enumerate(marks) if mark < _STRONG and f not in known and not ends.isdisjoint(edges[f])]


def query(obj, warnings, *, trace=None):
    """What Unwrap asks about. Networks that are refused later are here too: the borders of those the user marked stay."""
    try:
        roles = bevel_native.whole_mesh_roles(obj)
    except RuntimeError as exc:
        if str(exc) != "BEVEL_NATIVE_UNAVAILABLE":
            raise
        print(f"[CFTUV][Scaffold] {exc} using mesh seams")
        warnings.append("Bevel detection unavailable")
        if trace is not None:
            trace.skip("JOIN_BEVELS", str(exc))
        return None, False
    split = roles.split
    if trace is not None:
        trace.found = split.topology.chains
    if wrong := sorted(f for f, role in roles.overrides.items() if role > 0 and f not in (split.strip if role == 1 else split.node)):
        _tell(f"Not a bevel, its role is not used: {_some([f'f{f}' for f in wrong])}", warnings, trace)
        roles = replace(roles, overrides={f: role for f, role in roles.overrides.items() if f not in wrong})
    return _asked_with(obj, roles, warnings, trace)


def _asked_with(obj, read, warnings, trace):
    """The answer by the marks and, where a marked bevel cannot be told from its neighbours, that without any mark."""
    roles, split, confirmed = read, read.split, _authored(read)
    before, told = [*warnings], [*trace.told] if trace is not None else []
    if not (split.strip or split.node):
        if request := _seam_request(roles):
            return request, True
        if trace is not None:
            trace.skip("JOIN_BEVELS", "No bevel strips or junctions detected")
        return None, False
    if left := _unread(obj, roles):
        _tell(f"Bevels not read, laid as plain faces: {_some([f'f{f}' for f in left])}", warnings, trace)
        roles = replace(roles, overrides=roles.overrides | dict.fromkeys(left, -1))  # as those of a network that left
    if roles.source == BEVEL_SELECT_FACE_STRENGTH:
        if split.unresolved:  # read as neither beside a strip that the user excluded: the others are asked about without it
            roles = replace(roles, split=replace(split, unresolved=frozenset()), ambiguous=roles.ambiguous | split.unresolved)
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
    elif (keep or nodes) and (authored or not topology.interrupted):  # without a word the seams answer for a strip cut through
        subset = _subset(obj.data, roles, keep, nodes)
        if subset is not None and (authored or not bevel_native.selection_problem(subset.split)):
            if authored:
                warnings.append("Skipped unconfirmed bevel strips")
            if trace is not None:
                trace.skip("INFERRED_BEVELS", f"BEVEL_UNCONFIRMED strips={len(topology.chains) - len(keep)} "
                           f"junctions={len(topology.junctions) - len(nodes)} ambiguous={len(subset.ambiguous)}")
            return subset, not authored
    if authored:
        if not read.marked:
            raise ValueError("BEVEL_BIND_AUTHORED_SCOPE incomplete role projection")
        warnings[:] = before  # a mark is no role of the user and refuses no object, and what was said by the marks is unsaid
        if trace is not None:
            trace.told[:] = told
        _tell("The bevel marks are not used, a marked bevel has no border to a face beside it", warnings, trace)
        return _asked_with(obj, replace(read, marked=frozenset()), warnings, trace)
    if not contacts and (request := _seam_request(roles)):
        return request, True
    if trace is not None:
        trace.skip("JOIN_BEVELS", f"BEVEL_UNCONFIRMED contacts={len(contacts)}/{len(topology.chains)} "
                   f"ambiguous={len(roles.ambiguous)} unresolved={len(split.unresolved)}")
    print(f"[CFTUV][Scaffold] BEVEL_UNCONFIRMED using mesh seams, "
          f"strips with contacts={len(contacts)}/{len(topology.chains)} marked={marked} "
          f"ambiguous={len(roles.ambiguous)} unresolved={len(split.unresolved)}")
    return None, False


def asked(obj):
    """The faces of every strip and junction that Unwrap asks about and Select Corners reads, whether a seam runs around them or
    not. None where their reading is refused, as for roles of an older mesh: the seams answer, and Unwrap says why."""
    try:
        roles, _ = query(obj, [])
    except ValueError as exc:
        print(f"[CFTUV][Scaffold] {exc} using mesh seams")
        return ()
    return (*roles.split.topology.chains, *roles.split.topology.junctions) if roles else ()


def prepare(api, source, roles):
    """Project missing boundaries onto the immutable input. Keep every artist seam."""
    # A strip that branches, or beside a word of the user one that is cut through, is refused with its network when it is bound.
    owned = {"BEVEL_CHAIN_RAILS_UNRESOLVED"} | ({"BEVEL_INTERRUPTED_STRIP"} if _authored(roles) else set())
    if (problem := bevel_native.selection_problem(roles.split)) and problem[0] not in owned:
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
        authored_faces=frozenset(f"f{i}" for i in _faces(topology, *_marked(roles))),
        excluded_faces=frozenset(f"f{f}" for f, role in roles.overrides.items() if role < 0),
        rails=tuple((kind, edges(a), edges(b), edges(start), edges(end))
                    for kind, a, b, start, end in topology.rails),
        contacts=tuple((s, j, edges(shared)) for s, j, shared in topology.contacts),
    )


def bind(api, base, roles, index=None):
    """Translate source IDs only. A mismatch must fail before any UV write."""
    if cut := roles.split.topology.interrupted:
        raise ValueError(f"BEVEL_BIND_INTERRUPTED edge=e{cut[0]}")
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
