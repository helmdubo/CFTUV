"""
Layer: tests

Rules:
- Guard the decisions the lattice already keeps: a noise-free reference
  against float32 noise, translation and rotation inside the program
  envelope R <= 3000, where R is the distance of the farthest vertex from the
  mesh origin over the shortest edge. A mesh outside it is no test.
- relation_signature is phase I: Layers 2-4 only, no filter, plan or solver
  mode. plan_signature is phase II: it shows the lattice reached the plan.
  Each guard compares relations first, then the plan.
- Compare record by record, never as a set: a record twice is a fault.
- A noise-free reference carries its own expected values: every line of a
  right corner has a group, one corner never joins one group, the strongest
  support is group 0, and the L4 record names its rails and lengths.
- Rule C promises: a relation that differs between two placements is marked
  UNCERTAIN in at least one of them. A guard compares two placements up to
  the relations a mark covers (unmarked_differences), and their plans only
  when no relation differs. clear_of_tau stays a premise of single tests.
- A threshold of the solver is found by bisection, never written as a constant.
- A field left out of a guard is a red test in test_lattice_gaps, or noise
  beyond the tolerance.
- No production logic here.
"""

import sys
from collections import Counter
from contextlib import contextmanager
from dataclasses import replace
from functools import cache
from math import cos, dist, fsum, isclose, radians, sin, sqrt, tan
from random import Random
from struct import pack, unpack

import pytest

from scaffold_core.layer_3_relations.chain_refinement import side_status_index
from scaffold_core.layer_3_relations import line_lattice
from scaffold_core.layer_3_relations.loop_sides import loop_sides
from scaffold_core.layer_3_relations.roundoff import STRUCTURAL_TOLERANCE
from scaffold_core.layer_3_relations.surface_paths import surface_links
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.display.spines import surface_spines
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_noisy_hinges import _ring
from scaffold_core.tests.test_rounded_paths import _rounded
from scaffold_core.tests.test_support_axes import _wall
from scaffold_core.user_filters.model import FilterOptions

AXIS = (.7, -.3, 2.)  # the rotation axis of both external audits
ENVELOPE = 3000.  # R of the program: the farthest vertex from the origin over the shortest edge
UNREACHED = "UNREACHED"  # a line the partition never decided: no group and no conflict
CLEAR = .3  # rule C promises invariance only for residuals at least 0.3 tau away from tau
MICRON = 1.e-6
RECORDS = ("shapes", "corners", "bridged", "links", "spines", "features", "inside", "pairs", "defects")


def premise(condition, what):
    """A precondition of a test. Its failure is real, never an expected one."""
    if not condition:
        pytest.fail(f"premise moved: {what}", pytrace=False)


def turned(point, degrees):
    """Rotate a point about AXIS through the origin."""
    norm = sqrt(sum(a * a for a in AXIS))
    u, v, w = (a / norm for a in AXIS)
    c, s = cos(radians(degrees)), sin(radians(degrees))
    x, y, z = point
    d = u * x + v * y + w * z
    return (u * d * (1 - c) + x * c + (-w * y + v * z) * s,
            v * d * (1 - c) + y * c + (w * x - u * z) * s,
            w * d * (1 - c) + z * c + (-v * x + u * y) * s)


def envelope_ratio(source):
    """R of a mesh: its farthest vertex from the origin over its shortest edge."""
    position = {key: vertex.position for key, vertex in source.vertices.items()}
    far = max(sqrt(sum(c * c for c in p)) for p in position.values())
    return far / min(dist(position[a], position[b]) for a, b in (e.vertex_ids for e in source.edges.values()))


def enveloped(source):
    """The mesh itself once it lies inside the envelope; never an expected failure."""
    ratio = envelope_ratio(source)
    if ratio > ENVELOPE:
        raise ValueError(f"R = {ratio:.0f} is outside the envelope R <= {ENVELOPE:.0f}")
    return source


def moved(source, degrees=0., offset=0., microns=0., seed=0):
    """Noise, rotation about AXIS, the offset added to every coordinate, float32 storage like Blender."""
    noise = Random(seed)

    def place(point):
        if microns:
            point = tuple(c + microns * 1.e-6 * noise.uniform(-1., 1.) for c in point)
        if degrees:
            point = turned(point, degrees)
        return unpack("fff", pack("fff", *(c + offset for c in point)))

    vertices = {k: replace(v, position=place(v.position)) for k, v in sorted(source.vertices.items())}
    return replace(source, vertices=vertices)


@contextmanager
def tau_residuals():
    """Record residual / tau of every tolerance predicate the code decides inside the block."""
    seen, patched = [], []
    for name, module in list(sys.modules.items()):
        if not name.startswith("scaffold_core.") or name.startswith("scaffold_core.tests"):
            continue
        for predicate in ("structural_match", "roundoff_match"):
            original = module.__dict__.get(predicate)
            if callable(original):
                def recorded(residual, error, original=original):
                    seen.append(residual / STRUCTURAL_TOLERANCE)
                    return original(residual, error)
                setattr(module, predicate, recorded)
                patched.append((module, predicate, original))
    try:
        yield seen
    finally:
        for module, predicate, original in reversed(patched):
            setattr(module, predicate, original)


def near_tau(residuals):
    """The residuals inside the band of rule C around tau, where no invariance is promised."""
    return sorted(round(x, 3) for x in residuals if abs(x - 1.) < CLEAR)


def lattice_of(context, relations=None):
    """The lattice of the mesh (G0 DD-56), built on demand as pass 1 builds it."""
    relations = context.relation_snapshot if relations is None else relations
    return line_lattice.mesh_lattice(relations, context.geometry_facts, context.topology_snapshot,
                                     context.source_snapshot)


def damaged(context, **records):
    """The context with some relation records replaced and the lattice rebuilt from them, as pass 1 builds it."""
    changed = replace(context.relation_snapshot, **records)
    return replace(context, relation_snapshot=replace(changed, line_lattice=lattice_of(context, changed)))


def without_step(context, run):
    """The context whose lattice does not let this run go on (MeshLattice.following); every pair keeps its relation."""
    rel = context.relation_snapshot
    following = {a: step for a, step in rel.line_lattice.following.items() if a != run}
    assert len(following) == len(rel.line_lattice.following) - 1
    return replace(context, relation_snapshot=replace(rel, line_lattice=replace(rel.line_lattice, following=following)))


def relations(source):
    """Passes 0-2 only: relations, structures and L4 records. No filter, plan or solver."""
    return run_pass_2_features(run_pass_1_relations(run_pass_0(enveloped(source))))


def up(degrees=0.):
    """The vertical of a mesh that moved() turned by degrees, as a button reads it from the scene."""
    return FilterOptions(world_up=turned((0., 0., 1.), degrees))


def solve(source, filters=FilterOptions()):
    """The path of the U/S button without its fill: pass 3, one frozen plan, structural rows. A button gives up()."""
    context = run_pass_3_filters(relations(source), filters)
    plan = plan_quilts(context)
    result, _ = solve_quilts(plan, structural_rows=True)
    return context, plan, result


def clear_of_tau(build, source, what=""):
    """build(source) whose every decided residual lies at least CLEAR tau from tau, as a premise."""
    with tau_residuals() as residuals:
        built = build(source)
    premise(not near_tau(residuals), f"{what} residuals {near_tau(residuals)[:6]} tau lie within {CLEAR} tau of tau")
    return built


def marks(context):
    """What rule C marks UNCERTAIN in one placement, by kind: records, views and counters.

    shape: uses with a marked piece; corner: marked run pairs; link: marked use pairs; loop: uses of a
    marked four-sided loop; chain: uses of a marked hinge axis or coplanar adjacency; contact: uses of a
    marked contact; patch: patches of a marked profile or flatness; pair: run pairs of a marked lattice
    relation, in a patch or at a node; defect: vertices of a marked angle defect; support and region: runs of
    a support whose seed, or a region whose root, a marked length tier chose (LAT-4). Each set names what it
    marks.
    """
    relations, top = context.relation_snapshot, context.topology_snapshot
    loops = loop_sides(context)
    links = surface_links(context, loops)
    mesh = lattice_of(context, relations)
    paired = (*(r for p in mesh.patches for r in p.relations), *(r for rs in mesh.node_relations.values() for r in rs))
    lattices = {p.patch_id: p for p in mesh.patches}
    found = {
        "shape": {s.patch_chain_id for s in relations.patch_chain_shape_relations if s.uncertain},
        "corner": {(c.first_directional_evidence_id, c.second_directional_evidence_id)
                   for c in relations.run_corner_relations if c.uncertain},
        "link": {(link.before.id, link.after.id) for link in links if link.uncertain},
        "loop": {u.id for loop in loops if loop.uncertain for u in loop.uses},
        "pair": {(r.first_run_id, r.second_run_id) for r in paired if r.uncertain},
        "defect": {d.source_vertex_id for d in mesh.defects if d.uncertain},
        "support": {run for p in mesh.patches for s in p.supports if s.uncertain for run in _support_runs(p, s)},
        "region": {run for region in mesh.regions if region.uncertain for patch, i in region.supports
                   for run in _support_runs(lattices[patch], lattices[patch].supports[i])},
        "chain": set(), "contact": set(), "patch": set(),
    }
    features = context.feature_snapshot.diagnostics if context.feature_snapshot else ()
    for diagnostic in (*relations.diagnostics, *features):
        if diagnostic.code != "STRUCTURAL_UNCERTAIN":
            continue
        for entity in diagnostic.entity_ids:
            if entity in top.patch_chains:
                found["contact"].add(entity)
            elif entity in top.patches:
                found["patch"].add(entity)
            elif entity in relations.patch_adjacencies:
                pair = relations.patch_adjacencies[entity]
                found["chain"] |= {pair.first_patch_chain_id, pair.second_patch_chain_id}
            else:
                found["chain"] |= {u.id for u in top.patch_chains.values() if u.chain_id == entity}
    found["run_use"] = {e.id: e.patch_chain_id for e in relations.patch_chain_directional_evidence}
    return found


def _joined(first, second):
    """The marks of two placements together."""
    return {kind: (first[kind] | second[kind]) if kind != "run_use" else {**second[kind], **first[kind]}
            for kind in first}


def _excused(key, item, m):
    """Whether a differing record of a signature is marked, itself or through the records it is made from.

    A run's shape comes from its use's pieces; corners and lines from runs; links and sides from loop sides;
    spines from links; L4 records from profiles, flatness, contacts and shapes.
    The lattice also from its own relations: the groups of a patch and of the skeleton, the pairs inside a patch
    and at a node and the rings from the marked pairs (pair), a defect from its own mark (defect); the seed and
    the groups of a support from its tier (support), the root and the skeleton groups of a region from its tier
    (region).
    """
    use = m["run_use"].get
    corner_runs = {run for pair in m["corner"] for run in pair}
    paired = {run for pair in m["pair"] for run in pair}
    shaped = m["shape"] | m["loop"]
    if key == "shapes":
        return use(item[0]) in m["shape"]
    if key in ("corners", "bridged"):
        return tuple(item[:2]) in m["corner"] or any(use(run) in m["shape"] for run in item[:2])
    if key == "lines":
        return any(run in corner_runs or use(run) in m["shape"] | m["chain"] for run in item)
    if key in ("inside", "pairs"):  # inside a patch, or at the node item names first
        pair = item[:2] if key == "inside" else item[1:3]
        return not m["pair"].isdisjoint((pair, pair[::-1])) or any(
            run in corner_runs or use(run) in m["shape"] | m["chain"] for run in pair)
    if key in ("lattice", "skeleton", "rings", "regions", "supports"):
        tiered = m["support"] if key in ("lattice", "supports") else m["region"] if key != "rings" else set()
        return any(run in corner_runs | paired | tiered or use(run) in m["shape"] | m["chain"]
                   for run in (item[0] if key == "regions" else item))
    if key == "defects":
        return item[0] in m["defect"]
    if key == "links":
        return tuple(item[:2]) in m["link"] or any(u in shaped for u in item[:2])
    if key == "spines":
        linked = {u for pair in m["link"] for u in pair}
        return any(u in linked | shaped for u in item[1])
    if key == "sides":
        return item in shaped
    if key == "features":
        return item[2] in m["patch"] or any(u in m["contact"] | m["shape"] for u in item[3])
    return False


def unmarked_differences(reference, actual, marked, *, skip=(), swap=False):
    """The relation records that differ between two placements and that no mark excuses (_excused).

    Records are compared as multisets; the lattice and the sides by their keys. marked=None excuses nothing.
    """
    if swap:
        reference = {**reference, "lattice": labels_up_to_a_swap(reference["lattice"])}
        actual = {**actual, "lattice": labels_up_to_a_swap(actual["lattice"])}
    excused = (lambda key, item: False) if marked is None else (lambda key, item: _excused(key, item, marked))
    found = []
    for key in (k for k in reference if k not in skip):
        a, b = reference[key], actual[key]
        if key == "lattice":
            for patch in sorted(set(a) | set(b)):
                left, right = a.get(patch, {}), b.get(patch, {})
                found += [(key, patch, sorted(line)) for line in set(left) | set(right)
                          if left.get(line) != right.get(line) and not excused(key, line)]
        elif isinstance(a, dict):
            found += [(key, k) for k in set(a) | set(b) if a.get(k) != b.get(k) and not excused(key, k)]
        else:
            gone, new = Counter(a) - Counter(b), Counter(b) - Counter(a)
            found += [(key, "only in one", item) for item in (*gone, *new) if not excused(key, item)]
    return found


def alike(reference, placed, *, skip=(), swap=False):
    """A placement against its reference, both solved: the relation records no mark covers, then the plan.

    The plan may differ only where a relation differs, and every relation that differs is marked.
    """
    (context_a, *solved_a), (context_b, *solved_b) = reference, placed
    a, b = relation_signature(context_a), relation_signature(context_b)
    faults = unmarked_differences(a, b, _joined(marks(context_a), marks(context_b)), skip=skip, swap=swap)
    same = not unmarked_differences(a, b, None, skip=skip, swap=swap)
    if same and plan_signature(context_a, *solved_a) != plan_signature(context_b, *solved_b):
        faults.append(("plan", "differs while every relation agrees"))
    return faults


def planarity_threshold(frame_free, low, high, step=MICRON):
    """Bisect [low, high] down to a pair at most step apart: rigid at low, frame-free at high."""
    premise(not frame_free(low) and frame_free(high), f"rigid at {low}, frame-free at {high}")
    while high - low > step:
        middle = (low + high) / 2
        low, high = (low, middle) if frame_free(middle) else (middle, high)
    return low, high


def patch_lattice(context, patch_id):
    """The lattice of one patch by Layer 3 (G0 DD-56): its rail lines and their two groups.

    No quilt is chosen, so no Chain stays joined. Each component of carrying
    relations has its own support and groups relative to it; None is a named
    conflict, UNREACHED a line in no support. The lattice reads no drift, so
    no chord vetoes a RIGHT corner (the solver's veto is in skeleton.py).
    """
    return patch_lattices(context)[patch_id]


def patch_lattices(context, mesh=None):
    """patch_lattice of every patch, from one lattice of the mesh."""
    mesh = (lattice_of(context) if mesh is None else mesh)
    return {lattice.patch_id: {frozenset(line.run_ids): UNREACHED if line.support is None else line.group
                               for line in lattice.lines} for lattice in mesh.patches}


def _support_runs(lattice, support):
    """The runs of the lines of one support."""
    lines = {line.id: line for line in lattice.lines}
    return [run for line in support.line_ids for run in lines[line].run_ids]


def mesh_signature(mesh):
    """The lattice of a mesh beyond the lines of its patches, keyed by stable ids: the carrying relations inside
    each patch, the seed of each support, the nodes, the relation of every pair at a node, the skeleton colouring,
    its regions and rings, and the angle defects (by the corner tolerance)."""
    runs = {line.id: frozenset(line.run_ids) for lattice in mesh.patches for line in lattice.lines}
    return {
        "inside": tuple(sorted((*sorted((r.first_run_id, r.second_run_id)), r.kind.value)
                               for p in mesh.patches for r in p.relations)),
        "supports": {frozenset(_support_runs(p, s)): tuple(sorted(runs[s.seed_line_id]))
                     for p in mesh.patches for s in p.supports},
        "nodes": tuple(sorted(mesh.node_relations)),
        "pairs": tuple(sorted(
            (node, r.first_run_id, r.second_run_id, r.kind.value, r.angle_kind and r.angle_kind.value, r.carries,
             r.hinge_chain_id or "", r.dihedral_kind and r.dihedral_kind.value or "")
            for node, pairs in mesh.node_relations.items() for r in pairs)),
        "skeleton": {runs[line]: group for line, group in mesh.group_by_line.items()},
        "regions": tuple(sorted((tuple(sorted(runs[region.seed_line_id])), len(region.supports),
                                 region.odd_cycle is not None) for region in mesh.regions)),
        "rings": tuple(sorted(tuple(sorted(run for line in ring.line_ids for run in runs[line]))
                              for ring in mesh.rings)),
        "defects": tuple(sorted((d.source_vertex_id, d.node_id or "", d.present) for d in mesh.defects)),
    }


def relation_signature(context):
    """Phase I: the relations, structures and L4 records of a mesh, keyed by stable ids; the lattice of the
    mesh with its nodes, pair relations, skeleton, conflicts and defects (mesh_signature).

    Every record field is a sorted tuple that keeps duplicates: a record twice
    differs from a record once.
    """
    relations = context.relation_snapshot
    structure = inspect_chain_structure(context)
    patches = sorted({e.patch_id for e in relations.patch_chain_directional_evidence})
    mesh = lattice_of(context, relations)
    every = patch_lattices(context, mesh)
    lattice = {patch: every[patch] for patch in patches}
    features = context.feature_snapshot
    return {
        **mesh_signature(mesh),
        "sides": side_status_index(context),
        "shapes": tuple(sorted((e.id, e.shape_kind.value) for e in relations.patch_chain_directional_evidence)),
        "corners": tuple(sorted((c.first_directional_evidence_id, c.second_directional_evidence_id, c.kind.value)
                                for c in relations.run_corner_relations)),
        "bridged": tuple(sorted((b.arriving_directional_evidence_id, b.leaving_directional_evidence_id)
                                for b in relations.run_bridged_corner_relations)),
        "links": tuple(sorted((link.before.id, link.after.id, link.status) for link in structure.links)),
        "spines": tuple(sorted((spine.status, tuple(u.id for u in spine.uses)) for spine in surface_spines(context, structure))),
        "lines": tuple(sorted(tuple(sorted(line)) for patch in patches for line in lattice[patch])),
        "lattice": lattice,
        "features": tuple(sorted(
            (type(record).__name__, str(record.patch_id), tuple(record.patch_chain_ids),
             record.rail_a_supports, record.rail_b_supports)
            for record in features.transitions)),
        "forms": tuple(sorted((form.patch_id, form.rails) for form in features.forms)),
    }


def lattice_faults(context, signature):
    """What a noise-free reference must never show; empty when it is sound.

    A record twice; a line of a Layer 3 right corner, plain or bridged,
    without a group; one group on both sides of a right corner; the longest
    lines of a corner outside group 0 when they share a group.
    """
    runs = {e.id: e for e in context.relation_snapshot.patch_chain_directional_evidence}
    pairs = [(a, b) for a, b, kind in signature["corners"] if kind == "RIGHT"] + list(signature["bridged"])
    faults = [(key, "twice", record) for key in RECORDS for record, n in Counter(signature[key]).items() if n > 1]
    for patch, groups in signature["lattice"].items():
        line_of = {run: line for line in groups for run in line}
        crossing = [(line_of[a], line_of[b]) for a, b in pairs
                    if a in line_of and b in line_of and line_of[a] != line_of[b]]
        cornered = {line for pair in crossing for line in pair}
        faults += [(patch, "no group", sorted(line)) for line in cornered if groups[line] not in (0, 1)]
        faults += [(patch, "one group across a right corner", sorted(a)) for a, b in crossing
                   if groups[a] == groups[b] and groups[a] in (0, 1)]
        if cornered:
            size = {line: fsum(runs[run].length for run in line) for line in cornered}
            # Supports within tau of each other tie (LAT-4 decides a tie by source order): no fault then.
            strongest = {groups[line] for line in cornered
                         if isclose(size[line], max(size.values()), rel_tol=STRUCTURAL_TOLERANCE)}
            if len(strongest) == 1 and strongest != {0}:
                faults.append((patch, "the strongest support is not group 0", strongest))
    return faults


def plan_signature(context, plan, result):
    """Phase II: what the plan made of the lattice."""
    return {
        "quilts": frozenset(frozenset(island.patch_ids) for island in result.assembly.islands),
        "cuts": frozenset(result.uv_cut_chain_ids),
        "seams": {d.chain_id: d.outcome for d in result.assembly.decisions},
        "pins": frozenset((v.patch_id, v.vertex_id) for v in result.vertices if v.pinned),
    }


def labels_up_to_a_swap(lattice):
    """Groups of each patch up to exchanging 0 and 1: what a tie of equal supports may flip (LAT-4)."""
    canonical = {}
    for patch, groups in lattice.items():
        first = next((groups[line] for line in sorted(groups, key=sorted) if groups[line] in (0, 1)), 0)
        canonical[patch] = {line: group ^ first if group in (0, 1) else group for line, group in groups.items()}
    return canonical


@cache
def _exact_ring(rows=2):
    return _ring(rows, 0, 0).source_snapshot


def _f32(point):
    return unpack("fff", pack("fff", *point))


def _bent_ring(microns, seed, offset, bend=.3):
    """test_noisy_hinges._ring whose wall f0 is pushed out by 30 cm in its middle column: not rigid."""
    source = _ring(2, microns, seed, offset).source_snapshot

    def push(key, vertex):
        x, y, z = vertex.position
        return replace(vertex, position=_f32((x, y - bend, z))) if int(key) % 8 == 1 else vertex

    return replace(source, vertices={k: push(k, v) for k, v in source.vertices.items()})


@cache
def _exact_rounded(k, bump):
    return _rounded(k, bump).source_snapshot


def _stair(width, left, right, bump, turn=None):
    """test_support_axes._wall as a source: a sloping or peaked top, interior vertices bumped."""
    n = 4 if turn is None else 3
    points, faces = {}, {}
    for j in range(3):
        for i in range(n):
            t = i / (n - 1)
            peak = width / 2 * tan(radians(turn / 2)) if turn is not None and i == 1 else 0.
            a = j * n + i
            height = (left + (right - left) * t + peak) * j / 2
            points[str(a)] = (t * width, bump if j == 1 and 0 < i < n - 1 else 0., height)
            if j < 2 and i < n - 1:
                faces[str(a)] = tuple(map(str, (a, a + 1, a + n + 1, a + n)))
    return _mesh("stair", points, faces)


# --------------------------------------------------------------------------- E6: the ring of four walls


@pytest.mark.parametrize("degrees,offset", [(d, o) for d in (0., 13., 40., 77., 190.) for o in (0., 64., 200.)][1:])
def test_ring_relations_and_plan_are_independent_of_placement(degrees, offset):
    # The 3 x 3 m walls tie their sides: exact labels are LAT-4 (test_lattice_gaps). R 240 at 200 m.
    reference = solve(_exact_ring(), up())
    signature = relation_signature(reference[0])
    assert sum(status == "CLOSED" for status, _ in signature["spines"]) == 2
    assert lattice_faults(reference[0], signature) == []
    assert alike(reference, solve(moved(_exact_ring(), degrees, offset), up(degrees)), swap=True) == []


@pytest.mark.parametrize("seed", (11, 23, 61))
def test_ring_relations_and_plan_survive_micron_noise(seed):
    # Labels of tied sides are LAT-4 (test_lattice_gaps). Sides (R1) and L4 records (L4F) agree since LAT-3.
    reference = solve(_exact_ring(), up())
    assert lattice_faults(reference[0], relation_signature(reference[0])) == []
    for microns, offset in [(m, o) for m in (1, 10) for o in (0., 64., 200.)]:
        noisy = solve(moved(_exact_ring(), 0., offset, microns, seed), up())
        assert alike(reference, noisy, swap=True) == [], f"{microns} um at {offset} m"


# --------------------------------------------------------------------------- the class boundary in ten places


# Degrees about AXIS and a shift, all within 250 m of the origin: the place may mark a class, never choose it.
TEN_PLACES = [(0., (0., 0., 0.)), (0., (50., 0., 0.)), (0., (200., 0., 0.)), (0., (0., 200., 0.)), (0., (50., 50., 50.)),
              (13., (0., 0., 0.)), (77., (0., 0., 0.)), (13., (140., 140., 140.)), (77., (140., 140., 140.)),
              (30., (0., 0., 200.))]


def _chamfer(lean):
    """A wall, a 10 cm chamfer lean degrees steeper than 45 and a roof, 30 cm long."""
    angle = radians(45. + lean)
    x, z = .1 * cos(angle), .1 * sin(angle)
    profile = [(0., 0.), (0., 3.), (x, 3. + z), (x + 3., 3. + z)]
    return _mesh("chamfer", {f"v{i}_{j}": (px, .3 * j, pz) for i, (px, pz) in enumerate(profile) for j in (0, 1)},
                 {str(i): (f"v{i}_0", f"v{i}_1", f"v{i+1}_1", f"v{i+1}_0") for i in range(3)},
                 [(f"v{i}_0", f"v{i}_1") for i in (1, 2)])


@pytest.mark.parametrize("lean,cuts", [(.01, 1), (-.01, 1), (.002, 0)])
def test_a_chamfer_at_the_class_boundary_keeps_its_plan_in_ten_places(lean, cuts):
    # tau is 0.0057 degrees: beyond it the chamfer has a class of its own, within it wall and roof contradict.
    plans, marks = [], set()
    for degrees, shift in TEN_PLACES:
        source = _chamfer(lean)
        place = lambda p: _f32(tuple(a + b for a, b in zip(turned(p, degrees), shift)))
        source = replace(source, vertices={k: replace(v, position=place(v.position)) for k, v in source.vertices.items()})
        solved = solve(source, up(degrees))
        plans.append(plan_signature(*solved) | {"classes": [c.patch_class for c in solved[0].filter_snapshot.patch_classes]})
        marks |= {c.uncertain for c in solved[0].filter_snapshot.patch_classes}
    assert len(plans[0]["cuts"]) == cuts
    assert all(plan == plans[0] for plan in plans)
    assert marks == {False, True}


# --------------------------------------------------------------------------- E1: the stair wall, wide and tall


@pytest.mark.parametrize("width,left,right", [(3., 1., 3.), (2., 4., 5.)])
def test_stair_wall_keeps_its_relations_and_plan_through_an_interior_bump(width, left, right):
    planar, bumped = (solve(moved(_stair(width, left, right, bump)), up()) for bump in (0., .15))
    assert [r.skeletons[0].frame for _, _, r in (planar, bumped)] == ["UNFOLDED", "FRAME_FREE"]
    reference = relation_signature(planar[0])
    assert lattice_faults(planar[0], reference) == []
    assert relation_signature(bumped[0]) == reference
    assert plan_signature(*bumped) == plan_signature(*planar)


@pytest.mark.parametrize("bump", (0., .15))
def test_tall_stair_wall_keeps_its_relations_and_plan_under_noise_translation_and_rotation(bump):
    # The wide wall ties its base with its right side: its labels are LAT-4. R 530 at 200 m.
    source = _stair(2., 4., 5., bump)
    reference = solve(moved(source), up())
    assert lattice_faults(reference[0], relation_signature(reference[0])) == []
    cases = [(m, 0., o) for m in (1, 10) for o in (0., 64., 200.)]
    cases += [(0, d, o) for d in (13., 40., 77., 190.) for o in (0., 64., 200.)]
    for microns, degrees, offset in cases:
        placed = solve(moved(source, degrees, offset, microns, 3), up(degrees))
        assert alike(reference, placed) == [], f"{microns} um, {degrees} deg, {offset} m"


# --------------------------------------------------------------------------- E2: the lattice along a growing peak


def _axis_edges(context):
    """The group of each boundary edge of a one-patch mesh in its lattice."""
    runs = {e.id: e for e in context.relation_snapshot.patch_chain_directional_evidence}
    patch, = {e.patch_id for e in runs.values()}
    return {edge: group for line, group in patch_lattice(context, patch).items()
            for run in line for edge in runs[run].source_edge_ids}


@pytest.mark.parametrize("bump", (0., .15))
def test_peaked_top_loses_its_axis_once(bump):
    # The bump tilts the faces at the peak: its intrinsic angle differs by 0.1 degree, so the two
    # walls cross the corner windows at slightly different turns. Each wall is monotone on its own.
    previous = None
    for turn in [.25 * k for k in range(49)]:
        axes = {edge for edge, group in _axis_edges(relations(moved(_stair(3., 2., 2., bump, turn)))).items()
                if group in (0, 1)}
        assert previous is None or axes <= previous
        previous = axes
        assert turn or len(axes) == 8
    assert previous == {"e_0_1", "e_1_2", "e_2_5", "e_5_8", "e_0_3", "e_3_6"}  # the peak lost its axis


# --------------------------------------------------------------------------- E3: rounded profile, k = 2 ... 6


@pytest.mark.parametrize("k", (2, 3, 4, 5, 6))
@pytest.mark.parametrize("bump", (0., .3))
def test_rounded_profile_keeps_its_relations_and_plan_under_noise_translation_and_rotation(k, bump):
    # Rotation or noise at 200 m (R 760-2240) and roundings of 2-3 cm segments are LAT-3
    # (test_lattice_gaps). R reaches 2240 for k = 6 at 200 m here. 100 um on these
    # 0.16-0.46 m segments is 2-6 tau: beyond the tolerance, no target.
    source = _exact_rounded(k, bump)
    reference = solve(moved(source), up())
    signature = relation_signature(reference[0])
    assert len(signature["bridged"]) == 4
    assert lattice_faults(reference[0], signature) == []
    for microns, degrees, offset in ((1, 0., 0.), (10, 0., 0.), (1, 0., 64.), (10, 0., 64.),
                                     (0, 13., 0.), (0, 77., 64.), (0, 190., 64.), (0, 0., 200.)):
        placed = solve(moved(source, degrees, offset, microns, 5), up(degrees))
        assert alike(reference, placed) == [], f"{microns} um, {degrees} deg, {offset} m"


# --------------------------------------------------------------------------- sheared panels near the envelope


@pytest.mark.parametrize("degrees,offset,microns,seed", [
    (0., 256.18248336009935, 0, 937),  # R 1977: the error reaches 8 tau, residuals clear of the 0.3 tau band
    (84.40, 370.298, 1, 729), (0., 307.886, 3, 993), (127.16, 145.752, 10, 145),
])
def test_sheared_panels_differ_between_placements_only_where_rule_c_marks(degrees, offset, microns, seed):
    # The 2 mm/m shear of test_surface_precision (20 tau). Far from the origin the error of a turn exceeds
    # tau: rule C still decides by tau, the decision may flip with the placement, and the flip is marked.
    from scaffold_core.tests.test_surface_precision import _panels
    base = _panels(.15, shear=.002, offset=(0, 0, 0)).source_snapshot
    reference, placed = relations(moved(base)), relations(moved(base, degrees, offset, microns, seed))
    a, b = relation_signature(reference), relation_signature(placed)
    premise(unmarked_differences(a, b, None, swap=True), "the placement changes a relation of the panels")
    assert unmarked_differences(a, b, _joined(marks(reference), marks(placed)), swap=True) == []


# --------------------------------------------------------------------------- a length tie far from the origin


def _chamfered(spread):
    """A 2 x 1 m wall of three quads with 2 cm chamfers at two opposite corners, one wider by spread (relative).
    The two chamfer lines are parallel: one support, whose seed their length tier chooses (LAT-4)."""
    a, b = .02, .02 * (1. + spread)
    points = {"A": (a, 0., 0.), "B": (2., 0., 0.), "B2": (2., b, 0.), "C": (2., 1. - b, 0.), "D": (2. - b, 1., 0.),
              "E": (0., 1., 0.), "E2": (0., 1. - a, 0.), "F": (0., a, 0.)}
    return _mesh("chamfered", points, {"f0": ["F", "A", "B", "B2"], "f1": ["F", "B2", "C", "E2"],
                                       "f2": ["E2", "C", "D", "E"]})


@pytest.mark.parametrize("spread,degrees,offset", [(1.e-4, 13., 20.), (1.5e-4, 0., 20.)])
def test_a_seed_chosen_by_a_length_tie_differs_between_placements_only_where_rule_c_marks(spread, degrees, offset):
    # 2.8 cm chamfers about 30 m out (R near 2600): the float32 error of a chamfer length reaches tau times it.
    # The tier still decides by tau, the seed may flip with the placement, and the flip is marked in one of them.
    base = _chamfered(spread)
    reference, placed = relations(moved(base)), relations(moved(base, degrees, offset))
    a, b = relation_signature(reference), relation_signature(placed)
    premise(a["supports"] != b["supports"], "the placement changes the seed of the chamfer support")
    assert unmarked_differences(a, b, _joined(marks(reference), marks(placed)), swap=True) == []


def _seed(lengths, errors, order, component):
    """The seed _snap gives a component, the longest tier first and a tie by source order, and its mark."""
    tops, tier_marks = {}, {}
    strength = line_lattice._snap(lengths, errors, tops, tier_marks)
    seed = min(component, key=lambda key: (-strength[key], order.index(key)))
    return seed, tier_marks[tops[seed]]


# The advisor's case (LAT-4, second round): b moves within its error of 0.5 tau and swaps the tier it ties with.
# Against the tops alone neither placement is marked; b's tie with the longer c lies within their errors of tau.
TAU = STRUCTURAL_TOLERANCE
SWAPPED_TIE = {"a": (1., .01 * TAU), "b": ((1. - .45 * TAU, 1. - 1.4 * TAU), .5 * TAU), "c": (1. - 1.05 * TAU, .01 * TAU)}


@pytest.mark.parametrize("order", ["abc", "acb", "bac", "bca", "cab", "cba"])
@pytest.mark.parametrize("component", ["ab", "ac", "bc", "abc"])
def test_a_seed_that_changes_with_a_length_within_its_error_is_marked_in_both_placements(order, component):
    errors = {key: error for key, (_, error) in SWAPPED_TIE.items()}
    seeds = []
    for placement in (0, 1):
        lengths = {key: length if key != "b" else length[placement] for key, (length, _) in SWAPPED_TIE.items()}
        tops, tier_marks = {}, {}
        line_lattice._snap(lengths, errors, tops, tier_marks)
        tiers = sorted(sorted(key for key in tops if tops[key] == top) for top in set(tops.values()))
        assert tiers == ([["a", "b"], ["c"]] if placement == 0 else [["a"], ["b", "c"]])
        seeds.append(_seed(lengths, errors, list(order), list(component)))
    (first, first_mark), (second, second_mark) = seeds
    assert first == second or first_mark and second_mark


def test_a_seed_flip_within_the_length_errors_is_never_unmarked():
    # The advisor's search (snap_search.py) in small, about the case above: three or four lengths 0.45 to 1.05 tau
    # apart, errors of 0.01 or 0.5 tau, each length moved within its error in two placements, a random source
    # order and component; a seed that differs is marked in one placement at least (marking against the tops
    # alone leaves two of these flips unmarked).
    rng, flips = Random(0), 0
    for _ in range(3000):
        true = {"k0": 1.}
        for i in range(1, rng.randint(3, 4)):
            true[f"k{i}"] = true[f"k{i - 1}"] * (1. - (rng.choice((.45, .6, 1.05)) + rng.uniform(-.05, .05)) * TAU)
        errors = {key: rng.choice((.01, .5)) * TAU * value for key, value in true.items()}
        order, component = rng.sample(list(true), len(true)), rng.sample(list(true), rng.randint(2, len(true)))
        placed = [_seed({key: value + rng.uniform(-1., 1.) * errors[key] for key, value in true.items()}, errors,
                        order, component) for _ in (0, 1)]
        (first, first_mark), (second, second_mark) = placed
        flips += first != second
        assert first == second or first_mark or second_mark, (true, placed)
    premise(flips > 0, "some placements flip the seed")


# --------------------------------------------------------------------------- the L4 record of the bent wall


@pytest.mark.parametrize("degrees,offset", [(0., 0.), (13., 0.), (40., 64.), (77., 200.), (190., 64.)])
def test_bent_wall_keeps_the_rails_and_lengths_of_its_frame_transfer_record(degrees, offset):
    # Noise on this ring is K1 (test_lattice_gaps). R 240 at 200 m.
    source = moved(_bent_ring(0, 0, 0.), degrees, offset)
    transfer, = relations(source).feature_snapshot.transitions
    assert (transfer.patch_id, transfer.origin) == ("patch:seed:f0", "GEOMETRY")
    assert transfer.patch_chain_ids == ("patch_chain:patch:seed:f0:0:3", "patch_chain:patch:seed:f0:0:1")
    assert (transfer.rail_a_supports, transfer.rail_b_supports) == (("patch:seed:f6",), ("patch:seed:f2",))
    rows = [[source.vertices[v].position for v in row] for row in transfer.reading.profile_vertex_ids]
    rail, profile = dist(rows[0][0], rows[-1][0]), fsum(dist(p, q) for p, q in zip(rows[0], rows[0][1:]))
    premise(profile - rail > .5, "the bent profile is longer than the rail: an exchange shows")
    assert transfer.target_lengths == pytest.approx((rail, profile), rel=1.e-6)


# --------------------------------------------------------------------------- M4: the mode sets only the metric


@pytest.mark.parametrize("right,twist", [(1.082, 0.), (1 + 3 * tan(radians(3)), .001)])
def test_simple_wall_coordinates_do_not_move_through_the_planarity_threshold(right, twist):
    # M4, a green guard of phase II: here the mode already sets only the metric. The first wall is the one
    # of the 82 mm jump. test_support_axes checks distances only.
    below, above = planarity_threshold(lambda bump: _wall(3, 1, right, bump, twist=twist)[0] == "FRAME_FREE", .03, .1)
    walls = (_wall(3, 1, right, bump, twist=twist) for bump in (below, above))
    (frame_a, roles_a, pins_a), (frame_b, roles_b, pins_b) = walls
    assert (frame_a, frame_b) == ("UNFOLDED", "FRAME_FREE")
    assert roles_b == roles_a and pins_b.keys() == pins_a.keys()
    assert max(dist(pins_a[k], pins_b[k]) for k in pins_a) <= MICRON
