"""
Layer: pipeline

Rules:
- Project the supplied final snapshots and solve only. Never rerun a trial.
- Directed edges name inputs. Cyclic navigation belongs in refs.
- Lattice vertices are boundary endpoint occurrences joined by loops and actual stitches only.
- Recognition and filter intent cannot establish a stitch or a solved target.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import asdict
from math import isfinite

from scaffold_core.ids import PatchChainId
from scaffold_core.layer_1_topology.model import SurfaceModel
from scaffold_core.layer_1_topology.queries import patch_chain_vertices
from scaffold_core.layer_3_relations.patch_chain_incidence import build_chain_patch_chain_incidence_index
from scaffold_core.layer_4_features.model import WindowProfile
from scaffold_core.layer_5_runtime.axis_solve import RESIDUAL_TOLERANCE
from scaffold_core.layer_5_runtime.constraints import ladder_transfer_status, run_transfer_status
from scaffold_core.layer_5_runtime.pins import SolveResult
from scaffold_core.pipeline.bevel_binding import BevelBinding
from scaffold_core.pipeline.chain_plane import oriented_segments, start_offset
from scaffold_core.pipeline.chain_relations import patch_chain_roles
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.inspection import inspect_semantics


def _plain(value):
    """Detach arrays and mappings. An unavailable measurement has no numeric value."""
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, (set, frozenset)):
        return [_plain(v) for v in sorted(value)]
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    return None if isinstance(value, float) and not isfinite(value) else value


def _edge_label(edges):
    if not edges:
        return "—"
    return edges[0] if len(edges) == 1 else f"{edges[0]} +{len(edges) - 1}"


def _ref(node, target, role):
    node["refs"].append(dict(id=target, role=role))


def patch_chain_labels(top: SurfaceModel) -> dict[PatchChainId, str]:
    """Number patches by id and their occurrences across all loops in boundary order."""
    labels = {}
    for number, patch_id in enumerate(sorted(top.patches), 1):
        index = 0
        for loop_id in top.patches[patch_id].loop_ids:
            for i, uid in enumerate(top.loops[loop_id].patch_chain_ids):
                use = top.patch_chains[uid]
                if (uid in labels or use.loop_id != loop_id or use.patch_id != patch_id
                        or use.position_in_loop != i):
                    raise ValueError(f"UV_GRAPH_LOOP_OCCURRENCE {uid}")
                index += 1
                labels[uid] = f"{number}P{index}C"
    if labels.keys() != top.patch_chains.keys():
        raise ValueError("UV_GRAPH_MISSING_OCCURRENCE")
    return labels


def _lattice(top, ids, incidence, result, relations):
    """A directed edge per use, including both sides of a stitched chain and closed single-use loops."""
    islands = result.assembly.island_by_patch_id
    parent = {(uid, end): (uid, end) for uid in ids for end in (0, 1)}

    def root(site):
        while site != parent[site]:
            parent[site] = parent[parent[site]]
            site = parent[site]
        return site

    def join(a, b):
        left, right = root(a), root(b)
        if left != right:
            parent[right] = left

    labels = patch_chain_labels(top)
    if labels.keys() != ids.keys():
        raise ValueError("UV_GRAPH_MISSING_OCCURRENCE")
    for uid in labels:
        use = top.patch_chains[uid]
        previous = top.loops[use.loop_id].patch_chain_ids[use.position_in_loop - 1]
        if patch_chain_vertices(top, previous)[1] == patch_chain_vertices(top, uid)[0]:
            join((previous, 1), (uid, 0))

    for chain in sorted(result.stitched_chain_ids):
        pair = incidence.get(chain, ())
        if len(pair) != 2 or islands[pair[0].patch_id] != islands[pair[1].patch_id]:
            raise ValueError(f"UV_GRAPH_STITCH_SIDES {chain}")
        a, b = pair
        reverse = int(a.orientation_sign != b.orientation_sign)
        join((a.id, 0), (b.id, reverse))
        join((a.id, 1), (b.id, 1 - reverse))

    vertices, edges = {}, []
    cuts = set(result.uv_cut_chain_ids)
    for uid, label in labels.items():
        use = top.patch_chains[uid]
        quilt = islands[use.patch_id]
        ends = []
        for end in (0, 1):
            key = root((uid, end))
            if key not in vertices:
                vertices[key] = dict(id=f"v{len(vertices) + 1}", quilt=quilt)
            ends.append(vertices[key]["id"])
        chain = use.chain_id
        state = "JOIN" if chain in result.stitched_chain_ids else "CUT" if chain in cuts else "BOUNDARY"
        edges.append({"id": ids[uid], "from": ends[0], "to": ends[1], "quilt": quilt, "state": state,
                      "label": label, "twin": ids.get(relations[uid].twin)})
    return dict(vertices=list(vertices.values()), edges=edges), labels


def _occurrences(context, structure, semantics, ids, labels, islands, add):
    top, geometry = context.topology_snapshot, context.geometry_facts
    relations, traits, groups = semantics
    structure_roles = patch_chain_roles(structure)
    shapes = defaultdict(list)
    for piece in context.relation_snapshot.patch_chain_shape_relations:
        shapes[piece.patch_chain_id].append(piece.kind.value)
    roles = defaultdict(list)
    for r in structure.bevel_roles:
        roles[r.use.id].append(dict(role=r.role.value, slot=r.slot, strip=r.strip_index,
                                    junction=r.junction_index, edges=r.edge_ids))
    classes = {c.patch_id: c for c in context.filter_snapshot.patch_classes} if context.filter_snapshot else {}
    for number, loop in enumerate(structure.loops, 1):
        surface_lines = loop.surface_lines
        for i, use in enumerate(loop.uses):
            uid, chain, patch, sign = use.id, use.chain_id, use.patch_id, use.orientation_sign
            edges, vertices, faces, normals = oriented_segments(top, geometry, use)
            attrs = dict(patch_chain_id=uid, chain_id=chain, patch_id=patch, loop_id=use.loop_id,
                         loop_kind=loop.loop.kind.value, position_in_loop=use.position_in_loop,
                         orientation_sign=sign, start_vertex_id=use.start_vertex_id, end_vertex_id=use.end_vertex_id,
                         source_edge_ids=edges, source_face_ids=faces,
                         source_vertex_ids=vertices, normals=normals,
                         length=loop.lengths[i], angle_radians=loop.angles[i], side_status=loop.side_status[i],
                         length_error=loop.length_errors[i], angle_error_radians=loop.angle_errors[i],
                         loop_status=loop.status, loop_reason=loop.reason, rectangular=loop.rectangular)
            rel = relations[uid]
            attrs.update(surface_line=surface_lines[i], structure_roles=structure_roles.get(uid, ()), constraint_status=[],
                         patch_traits=traits[patch]["tags"], twin_status=rel.twin_status,
                         surface_pieces=shapes[uid], twin_surface_pieces=shapes.get(rel.twin, ()),
                         path_reason=rel.reason, outer_loops=rel.outer_loops, opening_loops=rel.opening_loops)
            if uid in roles:
                attrs["bevel_roles"] = roles[uid]
            if rel.enclosure_slit:
                attrs["enclosure_role"] = "RETURNING_SLIT"
            if patch in classes:
                c = classes[patch]
                attrs.update(filter_class=c.patch_class.value, class_rule=c.rule.value, angle_to_up=c.angle_degrees,
                             angle_error_degrees=c.angle_error_degrees, face_angle_range_degrees=c.face_angle_range_degrees,
                             supporting_patch_ids=c.supporting_patch_ids)
            tag = roles[uid][0]["role"] if uid in roles else loop.side_status[i]
            face = next((f for f in faces if f is not None), patch)
            node = add(ids[uid], "pChain", f"{labels[uid]} · {_edge_label(edges)}",
                       f"{face} · {sign:+d} · {tag}", "FACT", attrs, quilts=[islands[patch]])
            for target, role in ((rel.previous, "Previous"), (rel.next, "Next"), (rel.opposite, "Across")):
                if target is not None:
                    _ref(node, ids[target], role)
            for targets, role in ((rel.twin_candidates, "Twin" if rel.twin else "Shared Chain"),
                                  (rel.continues, "Continues"), (rel.ambiguous, "Ambiguous"),
                                  (rel.common_support, "Common support"), (rel.orthogonal, "Orthogonal"),
                                  (rel.parallel, "Parallel"), (rel.across_bevel, "Across bevel"),
                                  (rel.bevel_contacts, "Bevel contact"), (rel.through_opening, "Through opening"), (rel.ribs, "Local rib")):
                for target in targets:
                    _ref(node, ids[target], role)
        members = [ids[use.id] for use in loop.uses]
        kind = loop.loop.kind.value
        add(f"loop{number}", "Loop", f"Loop {number} · {kind}", f"{loop.status} · {len(members)} pChains",
            "FACT", dict(loop_id=loop.loop.id, patch_id=loop.loop.patch_id, loop_kind=kind, members=members,
                         status=loop.status, reason=loop.reason, rectangular=loop.rectangular,
                         traits=traits[loop.loop.patch_id]),
            [(uid, "Boundary") for uid in members])

    for i, group in enumerate(groups, 1):
        members = [ids[k] for k in group.members]
        label = group.kind.replace("_", " ").title()
        add(f"compound{i}", "Compound", f"{label} {i}", f"{len(members)} pChains", "OBSERVED",
            dict(kind=group.kind, members=members, levels=group.levels), [(k, "Member") for k in members])


def _structure(structure, ids, labels, incidence, nodes, add):
    for i, link in enumerate(structure.links, 1):
        a, b, c = ids[link.before.id], ids[link.after.id], link.crossing
        status = link.semantic_status
        precision = dict(precision_status=link.status) if status != link.status else {}
        if c is None:
            # Plain turns already have a Next reference and a measured angle.
            facts = nodes[a]["attrs"]
            if link.hinge is None:
                facts["turn_to_next"] = status
                if link.local:
                    facts["turn_to_next_intervals"] = _plain([part.key if part else None
                                                              for part in (link.before_span, link.after_span)])
                if precision:
                    facts["turn_to_next_precision_status"] = link.status
            else:
                facts["across_hinge"] = _plain(dict(after=b, chain=link.hinge, status=status, angle=link.angle,
                                                     angle_error_radians=link.angle_error_radians, **precision))
            continue
        inputs = [(a, "Before"), (b, "After")]
        if link.hinge is not None:
            inputs.extend((ids[u.id], "Hinge") for u in incidence[link.hinge])
        attrs = dict(status=status, before=a, after=b, hinge=link.hinge, angle_radians=link.angle,
                     angle_error_radians=link.angle_error_radians,
                     plane=link.plane.status, plane_normal=link.plane.normal, **precision)
        attrs.update(crossing=c.kind, node=c.scaffold_node_id, junction=c.run_endpoint_junction_id,
                     measured_angle_radians=c.measured_angle_radians, normal_dot=c.transported_normal_dot,
                     direction_dot=c.transported_direction_dot, dihedral_radians=c.signed_dihedral_radians)
        if link.local:
            attrs.update(before_span=link.before_span.key if link.before_span else None,
                         after_span=link.after_span.key if link.after_span else None)
        label = f"{labels[link.before.id]} → {labels[link.after.id]}"
        add(f"link{i}", "Relation", label, status, "OBSERVED", attrs, inputs)

    spines = {}
    count = 0
    for spine in structure.spines:
        plane = spine.plane
        members = [ids[u.id] for u in spine.uses]
        if len(members) == 1:
            nodes[members[0]]["attrs"]["path_status"] = spine.status
            continue
        count += 1
        inputs = [(key, "Member") for key in members] + [(ids[u.id], "Rib") for u in spine.ribs]
        attrs = dict(status=spine.status, members=members, plane=plane.status, plane_normal=plane.normal,
                     plane_reason=plane.reason, deviation=plane.deviation, roundoff=plane.roundoff,
                     deviations=[ids[u.id] for u in spine.deviations], straighten_candidate=spine.straighten_candidate)
        if spine.member_spans or spine.rib_spans:
            attrs["intervals"] = [dict(use=ids[u.id], endpoints=z.endpoints, edges=z.terminal_edges, role=role)
                                  for role in ("Member", "Rib") for u, z in spine.portions(role == "Rib") if z]
        node = add(f"spine{count}", "Spine", f"Spine {count}", f"{spine.status} · {len(members)} pChains",
                   "OBSERVED", attrs, inputs)
        for use, span in spine.portions():
            if span is None:
                spines[use.id] = node
    for x, y in structure.opposite_spines:
        if len(x.uses) == 1:
            continue
        a, b = spines[x.uses[0].id], spines[y.uses[0].id]
        _ref(a, b["id"], "Across")
        _ref(b, a["id"], "Across")
    rail_sections = defaultdict(list)
    for i, section in enumerate(structure.spine_sections, 1):
        a, b = spines[section.first.id], spines[section.second.id]
        inputs = [(ids[getattr(section, role).id], role.title()) for role in ("first", "second", "start", "end")]
        node = add(f"section{i}", "Relation", f"Section {i}", f'{a["label"]} ↔ {b["label"]}', "OBSERVED",
                   dict(loop_id=section.first.loop_id), inputs)
        for spine in (a, b):
            _ref(node, spine["id"], "Spine")
            _ref(spine, node["id"], "Section")
        for rail in (section.start, section.end):
            rail_sections[rail.chain_id].append(node)

    confirmed = 0
    for i, opening in enumerate(structure.openings, 1):
        if opening.status == "NOT_INNER_CONTOUR":
            continue
        pair = opening.pair
        centers = [belt.center for belt in pair.belts if belt.center]
        inputs = [(ids[u], "Center") for loop in centers for u in loop.patch_chain_ids]
        inputs.extend((ids[step.profile.end_use.id], "Profile") for belt in pair.belts
                      for step in belt.steps if step.profile.end_use is not None)
        inputs.extend((ids[u], "Reveal") for s in pair.supports for u in s.loop.patch_chain_ids
                      if opening.status == "THROUGH_OPENING")
        attrs = dict(status=opening.status, pair_status=pair.status, centers=[loop.id for loop in centers],
                     reveals=[p.id for p in opening.reveals], sides=[(ids[a.id], ids[b.id]) for a, b in opening.sides])
        if opening.status == "THROUGH_OPENING":
            confirmed += 1
            add(f"opening{confirmed}", "Opening", f"Opening {confirmed}", opening.status, "OBSERVED", attrs, inputs)
        else:
            add(f"contour{i}", "Relation", f"Contour {i}", opening.status, "OBSERVED", attrs, inputs)
    return rail_sections, spines


def _seams(context, result, ids, incidence, rail_sections, spines, belts, add):
    """Use the same chain + unordered patch pair as island assembly."""
    directives = {}
    filters = context.filter_snapshot
    belt_by_chain = {}
    for belt in belts:
        requests = {d.chain_id: d.kind.value for d in filters.directives} if filters else {}
        if (not belt.outer_cuts.issubset(result.uv_cut_chain_ids)
                or not belt.rejoined.issubset(result.stitched_chain_ids)
                or any(requests.get(c) != "SPLIT" for c in belt.outer_cuts)
                or any(requests.get(c) != "JOIN" for c in belt.rejoined)):
            raise ValueError("UV_GRAPH_BELT_CUT_MISMATCH")
        belt_by_chain.update(dict.fromkeys(belt.outer_cuts | belt.rejoined, belt))
    for i, d in enumerate(filters.directives if filters else (), 1):
        patches = frozenset((d.first_patch_id, d.second_patch_id))
        edges = context.topology_snapshot.chains[d.chain_id].source_edge_ids
        inputs = [(ids[u.id], "Side") for u in incidence[d.chain_id] if u.patch_id in patches]
        key = f"directive{i}"
        attrs = dict(chain_id=d.chain_id, kind=d.kind.value, rule=d.rule, source_edge_ids=edges)
        belt = belt_by_chain.get(d.chain_id)
        if belt:
            inputs.extend((spines[head]["id"], "Belt spine") for head in belt.spine_heads)
            attrs.update(previous_cut=belt.previous_cut, members=sorted(belt.members), anchors=belt.anchors,
                         anchor_use_ids=belt.anchor_use_ids, spine_heads=belt.spine_heads,
                         outer_cuts=sorted(belt.outer_cuts), rejoined=sorted(belt.rejoined))
            if belt.wall_use_ids:
                attrs.update(wall_pairs=belt.wall_use_ids, bevel_pairs=belt.profile_use_ids,
                             shared_ribs=belt.support_use_ids)
                for a, b in belt.wall_use_ids + belt.profile_use_ids:
                    inputs.extend(((ids[a], "Row"), (ids[b], "Row")))
                inputs.extend((ids[uid], "Shared rib") for uid in belt.support_use_ids)
        node = add(key, "Directive", f"{d.kind.value} · {_edge_label(edges)}", d.rule, "REQUESTED", attrs, inputs)
        if belt:
            for u in incidence[belt.previous_cut]:
                _ref(node, ids[u.id], "Previous cut")
            for uid in belt.anchor_use_ids:
                _ref(node, ids[uid], "Anchor")
        directives[d.chain_id, patches] = key, d

    adjacencies = {a.chain_id: a for a in context.relation_snapshot.patch_adjacencies.values()}
    decisions = {d.chain_id: d for d in result.assembly.decisions}
    cuts = set(result.uv_cut_chain_ids)
    self_seams = {j.matched_chain_id for j in context.relation_snapshot.scaffold_junctions
                  if j.kind.value == "SELF_SEAM"}
    self_seams.update(edge.chain_id for edge in result.self_seam_edges)
    focus = None
    priority = -1
    for i, chain in enumerate(dict.fromkeys((*decisions, *result.uv_cut_chain_ids)), 1):
        d = decisions.get(chain)
        edges = context.topology_snapshot.chains[chain].source_edge_ids
        state = "JOIN" if d and d.accepted else "CUT"
        if (chain in cuts) != (state == "CUT") or (chain in result.stitched_chain_ids) != (state == "JOIN"):
            raise ValueError(f"UV_GRAPH_STITCH_MISMATCH {chain}")
        reason = d.reason if d else "UV cut set · " + ("SELF_SEAM" if chain in self_seams else "no stitch decision")
        attrs = dict(chain_id=chain, source_edge_ids=edges, reason=reason, accepted=d.accepted if d else None)
        if d:
            attrs.update(outcome=d.outcome.value, sides=(d.first_patch_chain_id, d.second_patch_chain_id),
                         original=asdict(d.original_directive) if d.original_directive else None,
                         final=asdict(d.directive) if d.directive else None,
                         changes=[asdict(change) for change in d.directive_history],
                         gate=dict(accepted=d.gate_accepted, reason=d.gate_reason,
                                   vertices=d.gate_vertex_ids, bypassed=d.gate_bypassed),
                         overlap_checked=d.overlap_checked, overlap_patches=d.overlap_patch_ids,
                         contact_roundoff=d.contact_roundoff,
                         corner_support=d.corner_support, blocked_by=d.blocked_by, priority_tie=d.priority_tie,
                         closure=asdict(d.closure) if d.closure else None)
        if d and d.vertex_defects:
            attrs["vertex_defects"] = dict(d.vertex_defects)
        if chain in adjacencies:
            a = adjacencies[chain]
            attrs.update(dihedral=a.dihedral_kind.value, signed_angle_radians=a.signed_angle_radians,
                         dihedral_status=a.dihedral_status, segment_dihedrals=[asdict(s) for s in a.segment_dihedrals])
        request = directives.get((chain, frozenset((d.first_patch_id, d.second_patch_id)))) if d else None
        inputs = [(request[0], "Directive")] if request else [(ids[u.id], "Side") for u in incidence[chain]]
        key = f"stitch{i}"
        node = add(key, "Stitch", f"{state} · {_edge_label(edges)}", reason, state, attrs, inputs)
        # Structural context is navigable even for a stitch made without a belt rule.
        sections = rail_sections.get(chain, ())
        for section in sections:
            _ref(node, section["id"], "Section")
            _ref(section, key, "Stitch")
        for spine in dict.fromkeys(r["id"] for s in sections for r in s["refs"] if r["role"] == "Spine"):
            _ref(node, spine, "Spine")
        score = 0
        if state == "CUT":
            rule = request[1].rule if request else ""
            inclined = any(chain == b.cut for b in belts) if belts else "inclined belt support" in rule
            score = 3 if inclined else 2 if request else 1
        if score > priority:
            priority, focus = score, key
    return focus


def _constraint_status(side, scope, kind, status):
    """Summarize distinct outcomes on this use. Detailed evidence stays on the constraint nodes."""
    entry = dict(scope=scope, kind=kind, status=status)
    if entry not in side["constraint_status"]:
        side["constraint_status"].append(entry)


def _decisions(plan, result, ids, nodes, add):
    """Link each accepted planning scope back to occurrences and the actual cut set."""
    stitches = {n["attrs"]["chain_id"]: n["id"] for n in nodes.values() if n["kind"] == "Stitch"}
    records = {
        "CYCLE_CUT": iter(map(asdict, plan.cycle_openings)),
        "BELT_CUT": iter(dict(previous=b.previous_cut, cut=b.cut, splits=b.outer_cuts, joins=b.rejoined,
                              anchors=b.anchors, anchor_uses=b.anchor_use_ids) for b in plan.belt_cuts),
        "WALL_BELT": iter(map(asdict, plan.wall_belts)),
        "SLOPE_BAND": iter(map(asdict, plan.slopes)),
        "PROFILE_RAIL": iter(map(asdict, plan.profiles.proposals)),
    }
    outcomes = {s.island_id: s for s in result.profile_outcomes}
    decisions = {d.chain_id: d for d in result.assembly.decisions}
    for i, scope in enumerate(plan.scopes, 1):
        data = next(records[scope.kind]) if scope.kind in records else {}
        state = "APPLIED"
        if scope.kind == "JOIN_BEVELS":
            requested = set()
            for c in scope.chain_ids:
                if d := decisions.get(c):
                    command = next((h.after for h in d.directive_history if h.stage == "bevel_joins"), d.directive)
                    if command and command.kind.value == "JOIN":
                        requested.add(c)
            sewn = requested & result.stitched_chain_ids
            missing = requested - sewn
            data = dict(requested=requested, sewn=sewn, missing=missing)
            if missing:
                superseded = all(decisions[c].directive and decisions[c].directive.kind.value == "SPLIT"
                                 for c in missing)
                state = "SUPERSEDED" if superseded else "PARTIAL" if sewn else "REJECTED"
        if scope.kind == "CYCLE_CUT" and data["cut"] in result.stitched_chain_ids:
            state = "SUPERSEDED"
        if scope.kind == "PROFILE_RAIL":
            outcome = outcomes.get(data["island_id"])
            data["transfer"] = asdict(outcome) if outcome else None
            state = ("REQUESTED" if outcome is None else
                     "APPLIED" if outcome.status == "APPLIED" else "REJECTED")
        inputs = [(ids[u], "Side") for u in sorted(scope.patch_chain_ids)]
        for key, _ in inputs:
            _constraint_status(nodes[key]["attrs"], "PLAN", scope.kind, state)
        inputs.extend((stitches[c], "Stitch") for c in sorted(scope.chain_ids) if c in stitches)
        attrs = dict(proposal=scope.kind, scope=asdict(scope), decision=data)
        add(f"proposal{i}", "Constraint", scope.kind, scope.shell_id, state, attrs, inputs)


def _frame_transfers(transitions, assembly, ids, nodes, add):
    """An accepted chart does not imply every contact carried its frame."""
    if not transitions:
        return
    developed = {p for q in assembly.islands if q.frame for p, _ in q.frame.developments}
    refused = dict(assembly.transfer_refusals)
    contacts = {u: d for d in assembly.decisions for u in (d.first_patch_chain_id, d.second_patch_chain_id)}
    for i, t in enumerate(transitions, 1):
        state = "APPLIED" if t.patch_id in developed else "OBSERVED"
        attrs = dict(feature_id=t.id, origin=t.origin, patch_id=t.patch_id, target_lengths=t.target_lengths,
                     rail_a_supports=t.rail_a_supports, rail_b_supports=t.rail_b_supports, contacts=[])
        if t.patch_id in refused:
            state = "REJECTED"
            attrs["reason"] = refused[t.patch_id]
        if isinstance(t.reading, WindowProfile):
            attrs.update(hole_loop_ids=t.reading.hole_loop_ids, rail_a=t.reading.rail_a_patch_chain_ids,
                         rail_b=t.reading.rail_b_patch_chain_ids)
        for uid in t.patch_chain_ids:
            d = contacts.get(uid)
            status = state
            if d and not d.accepted:
                status = "REJECTED"
            elif state == "APPLIED" and not (d and d.overlap_checked and d.closure is None):
                status = "OBSERVED"
            _constraint_status(nodes[ids[uid]]["attrs"], "FEATURE", t.kind.value, status)
            attrs["contacts"].append(dict(side=uid, transfer=status, stitch=d.outcome.value if d else None))
        add(f"transfer{i}", "Constraint", t.kind.value, t.patch_id, state, attrs,
            [(ids[u], "Feature side") for u in t.patch_chain_ids])


def _constraints(context, result, ids, nodes, add, quality):
    transfers = {}
    pins = {(p.vertex_id, p.patch_id): p for p in result.vertices if p.pinned}
    ladders = {island.ladder_pins[0].patch_id: ladder_transfer_status(island, pins)
               for island in result.constraints if island.ladder_pins}
    features = {}
    if context.feature_snapshot:
        _frame_transfers(context.feature_snapshot.transitions, result.assembly, ids, nodes, add)
        for i, feature in enumerate(context.feature_snapshot.constraints, 1):
            key = f"feature{i}"
            features[feature.patch_id] = key
            attrs = dict(feature_id=feature.id, target_lengths=feature.target_lengths, patch_id=feature.patch_id)
            transfer = state = "REQUESTED"
            if feature.kind.value == "STRAIGHT_LADDER" and feature.patch_id in ladders:
                attrs["transfer"] = transfer = ladders[feature.patch_id]
                state = transfer if transfer in {"APPLIED", "REJECTED"} else "OBSERVED"
            for uid in feature.patch_chain_ids:
                _constraint_status(nodes[ids[uid]]["attrs"], "FEATURE", feature.kind.value, transfer)
            add(key, "Constraint", feature.kind.value, feature.patch_id, state, attrs,
                [(ids[u], "Feature side") for u in feature.patch_chain_ids])

    for i, island in enumerate(result.constraints, 1):
        readback = quality.get(island.island_id, {})
        released = set(readback.get("released_runs", ()))
        runs = {}
        row_runs = {r.run_id for r in (*island.rows_a, *island.rows_b)}
        for j, run in enumerate(island.runs, 1):
            side = nodes[ids[run.patch_chain_id]]["attrs"]
            transfer = ("RELEASED_BY_REFINEMENT" if run.run_id in released
                        else run_transfer_status(run, pins, island, ladder_status=ladders.get(run.start.patch_id)))
            transfers[run.run_id] = island.frame, run, transfer
            _constraint_status(side, "RUN", run.released_kind or run.kind, transfer)
            if island.profile_grid_pinned:
                side["transfer"] = "PROFILE_RAIL_RECTANGLE"
            if (run.kind == "OBLIQUE" and not run.issues and run.delta_a is None and run.delta_b is None
                    and run.run_id not in row_runs):
                side["oblique_runs"] = side.get("oblique_runs", 0) + 1
                continue
            start, end = run.start, run.end
            inputs = [(ids[run.patch_chain_id], "Run")]
            if island.frame in ("STRIP", "LADDER") and start.patch_id in features:
                inputs.append((features[start.patch_id], "Layout"))
            attrs = dict(run_id=run.run_id, kind=run.kind, frame=island.frame, line_id=run.line_id,
                         axis_role=run.axis_role, source_edge_ids=run.source_edge_ids,
                         start_node=start.node_id, end_node=end.node_id,
                         start_ab=(start.a, start.b), end_ab=(end.a, end.b),
                         pinned_ends=[(v.vertex_id, v.patch_id) in pins for v in (start, end)],
                         delta_a=run.delta_a, delta_b=run.delta_b, unmeasured=run.unmeasured,
                         delta_a_available=run.delta_a_available, delta_b_available=run.delta_b_available,
                         issues=run.issues)
            if run.stations:
                attrs["stations"] = [s.vertex_id if s is not None else None for s in run.stations]
            attrs["transfer"] = transfer
            state = transfer if transfer in {"APPLIED", "REJECTED", "FREE"} else "OBSERVED"
            if run.released_kind:
                attrs["released_kind"] = run.released_kind
            if run.run_id in released:
                attrs["refinement"] = readback.get("refinement")
            if state == "APPLIED" and run.kind in ("SHARED_A", "SHARED_B"):
                attrs["scope"] = f"Shared {run.kind[-1]} only · skeleton before UV transfer"
            key = f"run{i}.{j}"
            runs[run.run_id] = key, run
            add(key, "Constraint", f"{run.kind} · {_edge_label(run.source_edge_ids)}",
                f"{run.axis_role or '—'} · {island.frame}", state, attrs, inputs)

        for axis, rows in (("A", island.rows_a), ("B", island.rows_b)):
            for j, row in enumerate(rows, 1):
                key, support = runs[row.run_id]
                target = pins.get((row.vertex_id, row.patch_id))
                target_pinned = target is not None and target.source not in ("LADDER_TIE", "PROFILE_GRID")
                kind = f"SHARED_{axis}"
                supported = support.kind == kind and nodes[key]["state"] == "APPLIED"
                state, detail = "OBSERVED", "Skeleton only · support or target released"
                if supported and target_pinned:
                    anchor = pins[support.start.vertex_id, support.start.patch_id]
                    index = 0 if axis == "A" else 1
                    if abs(target.uv[index] - anchor.uv[index]) <= RESIDUAL_TOLERANCE:
                        state, detail = "APPLIED", "Already aligned" if row.already_aligned else "Aligned"
                    else:
                        state, detail = "REJECTED", "Target pin off row"
                _constraint_status(nodes[ids[support.patch_chain_id]]["attrs"], "ROW", kind, state)
                add(f"row{i}.{axis}.{j}", "Constraint", f"Row {axis} · {row.edge_id}", detail, state,
                    dict(axis=axis, face_id=row.face_id, extension_edge_id=row.extension_edge_id,
                         edge_id=row.edge_id, vertex_id=row.vertex_id, source_vertex_id=row.source_vertex_id,
                         patch_id=row.patch_id, left=row.left, right=row.right, already_aligned=row.already_aligned,
                         scope="Structural skeleton row before UV transfer", target_pinned=target_pinned,
                         supported=supported),
                    [(key, "Row")])

        applied = {k for k in island.applied_ladder_keys if k in pins and pins[k].source == "LADDER_TIE"}
        for j, tie in enumerate(island.ladder_ties, 1):
            add(f"tie{i}.{j}", "Constraint", f"Profile · {tie.source_vertex_id}", island.frame,
                "APPLIED" if tie.key in applied else "REQUESTED",
                dict(key=tie.key, partner=tie.partner, corners=tie.corners, t=tie.t, along_index=tie.along_index),
                [(features[tie.key[1]], "Ladder")])
    return transfers


def _run_support(context, ids, nodes, transfers, structure, station_support):
    """Local G3 contacts coexist with G5 transfers. Neither implies a compound path."""
    g3, top = context.relation_snapshot, context.topology_snapshot
    local = structure.span_roles
    measured_uses = {uid for uid, _ in station_support}
    contacts = defaultdict(set)
    for corner in g3.run_corner_relations:
        if corner.kind.value == "RIGHT":
            contacts[corner.first_directional_evidence_id].add("RIGHT")
            contacts[corner.second_directional_evidence_id].add("RIGHT")
    for corner in g3.run_bridged_corner_relations:
        contacts[corner.arriving_directional_evidence_id].add("BRIDGED_SIDE")
        contacts[corner.bridge_directional_evidence_id].add("BRIDGE")
        contacts[corner.leaving_directional_evidence_id].add("BRIDGED_SIDE")
    by_use = defaultdict(list)
    for piece in g3.patch_chain_directional_evidence:
        by_use[piece.patch_chain_id].append(piece)
    for uid in ids:
        attrs = nodes[ids[uid]]["attrs"]
        use = top.patch_chains[uid]
        sign, count = use.orientation_sign, len(attrs["source_edge_ids"])
        facts = context.geometry_facts.chain_facts.get(use.chain_id)
        offset = start_offset(top, use, facts.source_vertex_run[::sign] if facts else (), count)
        # Segment slots survive repeated edge IDs, reversal and a rotated closed seam.
        order = list(range(count))[::sign]
        slots = {k: i for i, k in enumerate(order[offset:] + order[:offset])}
        spans, applied = [], set()
        for piece in by_use[uid]:
            frame, run, status = transfers.get(piece.id, (None, None, "NO_RUN"))
            kind = (run.released_kind or run.kind) if run else None
            indices = [slots[k] for k in piece.segment_indices[::sign]]
            if status == "APPLIED":
                applied.update(indices)
            spans.append(dict(segments=indices, frame=frame, kind=kind, status=status,
                              relations=sorted(contacts[piece.id])))
            if (status == "APPLIED" and kind in ("BRIDGE", "SHARED_A", "SHARED_B")
                    and len(indices) > 1 and not run.stations):
                spans[-1]["endpoints_only"] = True
        missing = sorted(set(slots.values()).difference(i for s in spans for i in s["segments"]))
        if missing:
            spans.append(dict(segments=missing, frame=None, kind=None, status="NO_RUN", relations=[]))
        attrs["run_coverage"] = dict(applied=len(applied), total=count, spans=sorted(spans, key=lambda s: s["segments"]))
        if uid in local:
            attrs["structure_intervals"] = _plain([
                dict(segments=[slots[i] for i in part.segment_indices], endpoints=part.endpoints,
                     terminal_edges=part.terminal_edges, role=role)
                for (_, role), part in local[uid].items()])
        if uid in structure.boundary_spans or uid in measured_uses:
            attrs["boundary_spans"] = [
                dict(segments=[slots[k] for k in s.segment_indices], kind=s.kind.value,
                     turn_after=s.turn_after.value if s.turn_after else None,
                     station_support=station_support.get((uid, s.segment_indices[::sign])),
                     applied=sum(slots[k] in applied for k in s.segment_indices))
                for s in g3.patch_chain_spans[uid]
            ]


def build_uv_graph(context: PipelineContext, binding: BevelBinding | None, result: SolveResult, *,
                   belt=None, quilt_plan=None, self_seams=(), quality=None) -> dict:
    """Return a detached JSON projection in dependency order. A/B are the solve frame before transfer."""
    top = context.topology_snapshot
    if quilt_plan and (quilt_plan.context is not context or quilt_plan.topology.assembly is not result.assembly):
        raise ValueError("UV_GRAPH_PLAN_MISMATCH")
    structure = (quilt_plan and quilt_plan.structure) or inspect_chain_structure(context, binding)
    if binding is not None and binding is not structure.bevel_binding:
        raise ValueError("UV_GRAPH_PLAN_MISMATCH binding")
    islands = result.assembly.island_by_patch_id
    quilts = [dict(id=q.id, label=f"Quilt {i}", patch_ids=list(q.patch_ids),
                   source_face_ids=[f for p in q.patch_ids for f in top.patches[p].source_face_ids])
              for i, q in enumerate(result.assembly.islands, 1)]
    ids = {uid: f"p{i}" for i, uid in enumerate(sorted(top.patch_chains), 1)}
    nodes, edges = {}, []

    def add(key, kind, label, detail, state, attrs, inputs=(), *, quilts=()):
        # Every source must already exist, so only refs can form cycles.
        if key in nodes:
            raise ValueError(f"UV_GRAPH_DUPLICATE {key}")
        owners = set(quilts)
        for source, role in dict.fromkeys(inputs):
            owners.update(nodes[source]["quilts"])
            edges.append(dict(source=source, target=key, role=role))
        node = dict(id=key, kind=kind, label=label, detail=detail, state=state,
                    quilts=sorted(owners), attrs=_plain(attrs), refs=[])
        nodes[key] = node
        return node

    incidence = {chain: sorted(uses, key=lambda use: use.id)
                 for chain, uses in build_chain_patch_chain_incidence_index(top).items()}
    semantics = inspect_semantics(context, structure)
    lattice, labels = _lattice(top, ids, incidence, result, semantics[0])
    _occurrences(context, structure, semantics, ids, labels, islands, add)
    rail_sections, spines = _structure(structure, ids, labels, incidence, nodes, add)
    belts = quilt_plan.belt_cuts if quilt_plan else (belt,) if belt else ()
    focus = _seams(context, result, ids, incidence, rail_sections, spines, belts, add)
    if self_seams:
        by_chain = defaultdict(list)
        for reading in self_seams:
            by_chain[reading["chain_id"]].append(reading)
        for node in nodes.values():
            if node["kind"] == "Stitch" and node["attrs"]["chain_id"] in by_chain:
                node["attrs"]["self_seams"] = _plain(by_chain[node["attrs"]["chain_id"]])
    if quilt_plan:
        _decisions(quilt_plan, result, ids, nodes, add)
    transfers = _constraints(context, result, ids, nodes, add, quality or {})
    # A station family can replace all original run pins. Its measured
    # supports remain in use even when no original run was transferred.
    station_support = {}
    if quilt_plan and quilt_plan.station_plans:
        axes = {q.island_id: q.station_axis for q in result.constraints}
        for proposal in quilt_plan.station_plans:
            active = all(axes.get(chart.id) == proposal.axis for chart in proposal.charts)
            state = "APPLIED" if active else "REQUESTED"
            for side in proposal.supports:
                station_support[side.patch_chain_id, side.segment_indices] = state
            heights = dict(proposal.stations)
            for step in proposal.spans:
                attrs = nodes[ids[step.use]]["attrs"]
                attrs.setdefault("station_steps", []).append(dict(
                    state=state, start=step.start, end=step.end,
                    levels=[heights[step.start], heights[step.end]],
                    own=step.own, inherited=step.inherited, ratio=step.ratio,
                    residual=step.residual, over_budget=step.over_budget))
    _run_support(context, ids, nodes, transfers, structure, station_support)
    if focus is None:
        focus = next((n["id"] for n in nodes.values() if n["state"] == "APPLIED"), next(iter(nodes), None))
    graph = dict(nodes=list(nodes.values()), edges=edges, quilts=quilts, focus=focus, lattice=lattice)
    if quilt_plan:
        graph["plan"] = dict(route=quilt_plan.route, notes=list(quilt_plan.notes),
                             profile_notes=list(quilt_plan.profiles.diagnostics),
                             profiles=[asdict(x) for x in result.profile_outcomes],
                             pin_changes=[_plain(dict(action=x.action, **asdict(x))) for x in result.pin_changes])
    return graph
