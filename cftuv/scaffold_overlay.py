"""Object Mode inspection of Scaffold structure. No mesh edits or analysis in draw callbacks."""

from collections import Counter
from colorsys import hsv_to_rgb
from itertools import product
from math import degrees, pi

import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

from . import envelope_wall_cut as bridge, scaffold_graph, scaffold_uv_operator as uv

# One fill per patch, in display priority order. Count all compatible traits.
_PATCH_STYLES = {
    "BEVEL_STRIP": "Bevel strip", "BEVEL_JUNCTION": "Junction",
    "CYLINDRICAL": "Cylinder", "CONICAL": "Cone", "VARIABLE_RADIUS": "Var. radius",
    "BRIDGED_CORNERS": "Bridged corners",
    "PROJECTED_CONTOURS": "Inner contours",
    "PLANAR_WITH_OPENINGS": "Holed", "TRAPEZOID": "Trapezoid", "RECTANGLE": "Rect",
    "STRIP": "Strip", "BAND": "Band", "PLANAR": "Planar",
}
# The pChain style of a surface piece (G0 DD-48): a side is drawn by its pieces, a side that is one surface
# line whose turns are measurable as Line · bends.
_PIECE_STYLES = {"SURFACE_LINE": "Line", "SURFACE_CURVE": "Turns"}
# Each style belongs to one eye. Width zero means translucent triangles.
_LAYERS = {
    "Joints": ("Can sew", "Must cut", "Cut by rule", "Sewn by rule"),
    "Quilts": (),
    "Patches": tuple(_PATCH_STYLES.values()),
    "pChains": ("Line", "Line · bends", "Turns", "Unknown"),
    "Spines": ("Spine", "Rib", "Free", "Inexact"),
    # Drawn first, so the wider seed stays visible under the group of each run.
    "Lattice": ("Seed", "Group 0", "Group 1", "No group", "Node pairs"),
    "Conflicts": ("Odd cycle", "Ring"),
    "Nodes": ("Node", "Bend", "Border", "Defect +", "Defect −"),
    "Uncertain": ("Corner", "Shape piece", "Lattice pair", "Link"),
    "Openings": ("Reveal", "Rim"),
}
# Legend icon, RGBA and width in screen pixels.
_STYLE = {
    # One stroke per joint on the edge itself, wider than a pChain: what the angles and the rules say of the seam.
    "Can sew": ("COLLECTION_COLOR_04", (.1, .85, .25, 1.), 6),
    "Must cut": ("COLLECTION_COLOR_01", (1., .1, .08, 1.), 6),
    "Cut by rule": ("COLLECTION_COLOR_05", (.1, .25, 1., 1.), 6),
    "Sewn by rule": ("COLLECTION_COLOR_05", (.35, .85, 1., 1.), 6),
    "Bevel strip": ("COLLECTION_COLOR_05", (.12, .55, .98, .65), 0),
    "Junction": ("COLLECTION_COLOR_06", (.72, .28, 1., .78), 0),
    "Cylinder": ("COLLECTION_COLOR_04", (.11, .8, .37, .56), 0),
    "Cone": ("COLLECTION_COLOR_03", (.99, .84, .2, .56), 0),
    "Var. radius": ("COLLECTION_COLOR_01", (.98, .23, .21, .56), 0),
    "Bridged corners": ("COLLECTION_COLOR_04", (.08, .63, .55, .66), 0),
    "Inner contours": ("COLLECTION_COLOR_05", (.24, .37, .81, .48), 0),
    "Holed": ("COLLECTION_COLOR_08", (.65, .41, .21, .56), 0),
    "Trapezoid": ("COLLECTION_COLOR_02", (.98, .46, .14, .56), 0),
    "Rect": ("DOT", (.68, .76, .8, .42), 0),
    "Strip": ("COLLECTION_COLOR_07", (1., .32, .69, .56), 0),
    "Band": ("COLLECTION_COLOR_05", (.16, .82, .86, .56), 0),
    "Planar": ("DOT", (.4, .46, .5, .32), 0),
    "Line": ("COLLECTION_COLOR_05", (.14, .62, 1., 1.), 2),
    "Line · bends": ("COLLECTION_COLOR_05", (.52, .9, 1., 1.), 2),
    "Turns": ("COLLECTION_COLOR_07", (1., .32, .69, 1.), 2),
    "Unknown": ("DOT", (.72, .72, .72, 1.), 2),
    # The roles of the lattice: a line of two or more sides, a line of one side that stands square to another, a
    # piece nothing ties. Inexact marks, on both sides of a joint, a tie whose closure is not exact.
    "Spine": ("COLLECTION_COLOR_03", (1., .88, .14, 1.), 7),
    "Rib": ("COLLECTION_COLOR_02", (1., .45, .09, 1.), 4),
    "Free": ("DOT", (.72, .72, .72, 1.), 2),
    "Inexact": ("COLLECTION_COLOR_05", (.1, .95, 1., 1.), 4),
    # The lattice runs lie on an inner track, coloured by the skeleton. Group 0 is the group of the seed of
    # its skeleton region. Node pairs are a count only: no stroke.
    "Seed": ("COLLECTION_COLOR_04", (.72, 1., .8, 1.), 7),
    "Group 0": ("COLLECTION_COLOR_04", (0., .78, .45, 1.), 3),
    "Group 1": ("COLLECTION_COLOR_06", (.62, .32, 1., 1.), 3),
    "No group": ("DOT", (.5, .5, .5, 1.), 2),
    "Node pairs": ("NONE", (0., 0., 0., 0.), 1),
    # Conflicts the lattice names and does not cut: wide halos under the lattice track.
    "Odd cycle": ("COLLECTION_COLOR_01", (1., .2, .1, 1.), 9),
    "Ring": ("COLLECTION_COLOR_03", (1., .75, 0., 1.), 9),
    # Every node of the lattice: a solid marker inside the mesh, a smaller one at a bend inside a pChain, a hollow
    # one on the mesh border captioned by the turn of the border (pi minus the face angles); a star where the
    # lattice shows an angle defect, its arms as long as the defect.
    "Node": ("DOT", (.92, .95, 1., .85), 0),
    "Bend": ("DOT", (.55, .78, 1., .85), 0),
    "Border": ("COLLECTION_COLOR_03", (1., .9, .35, 1.), 2),
    "Defect +": ("COLLECTION_COLOR_02", (1., .5, .1, 1.), 3),
    "Defect −": ("COLLECTION_COLOR_05", (.2, .6, 1., 1.), 3),
    # What rule C marks UNCERTAIN, each on its own track beside the stroke it marks: corners, pieces and links
    # between the edge and the pChain track, lattice pairs between the pChain and the lattice tracks.
    "Corner": ("COLLECTION_COLOR_07", (1., .12, .85, 1.), 4),
    "Shape piece": ("COLLECTION_COLOR_03", (1., .9, .1, 1.), 4),
    "Lattice pair": ("COLLECTION_COLOR_05", (.1, .95, 1., 1.), 4),
    "Link": ("COLLECTION_COLOR_02", (1., .55, .05, 1.), 4),
    "Reveal": ("COLLECTION_COLOR_04", (.08, .85, .42, .56), 0),
    "Rim": ("COLLECTION_COLOR_04", (.31, .98, .37, 1.), 2),
}
_active = None
_MASK = "_cftuv_structure_mask_v1"


def _loop_segments(loop, facts, coords, inside, pad, limit=.16):
    # Inset one oriented patch loop at a time. Its two incident pChains share
    # the same corner, even where their roles differ. The twin has its own loop.
    ids, ends = [], []
    for use in loop.uses:
        run = facts[use.chain_id].source_vertex_run[::use.orientation_sign]
        ids.extend(int(v[1:]) for v in run[:-1])
        ends.append(len(ids))
    if not ids:
        return
    shifts = []
    for i, a in enumerate(ids):
        b = ids[(i + 1) % len(ids)]
        edge = (coords[b] - coords[a]).normalized()
        side = coords[inside[a, b]] - coords[a]
        side -= edge * edge.dot(side)
        shifts.append(side * min(limit, pad / max(side.length, 1e-12)))
    line = [coords[v] + (shifts[i - 1] + shifts[i]) * .5 for i, v in enumerate(ids)]
    line.append(line[0])
    start = 0
    for end in ends:
        yield [p for i in range(start, end) for p in (line[i], line[i + 1])]
        start = end


def _geometry(obj, base, graph, traits, names, roles, openings):
    """Use the original oriented occurrences, including the two readings of a shared edge."""
    mesh, top = obj.data, base.topology_snapshot
    coords = [v.co.copy() for v in mesh.vertices]
    points = {key: [] for key in _STYLE}
    counts = Counter()
    faces = {}
    for patch in top.patches.values():
        tags = traits[patch.id]["tags"]
        if tags:
            counts.update(_PATCH_STYLES[tag] for tag in tags)
            fill = next(style for tag, style in _PATCH_STYLES.items() if tag in tags)
            faces.update((int(f[1:]), fill) for f in patch.source_face_ids)
    holes = [o for o in openings if o.status == "THROUGH_OPENING"]
    reveals = {int(f[1:]) for o in holes for p in o.reveals for f in p.source_face_ids}
    inside = {}
    for tri in mesh.loop_triangles:
        a, b, c = tri.vertices
        inside[a, b], inside[b, c], inside[c, a] = c, a, b
        face = tri.polygon_index
        if face in faces:
            points[faces[face]].extend((coords[a], coords[b], coords[c]))
        if face in reveals:
            points["Reveal"].extend((coords[a], coords[b], coords[c]))

    pad = (Vector(obj.bound_box[6]) - Vector(obj.bound_box[0])).length * .003
    rims = {u.id for o in holes for pair in o.sides for u in pair}
    labels, slots = [], {}
    spans_of = base.relation_snapshot.patch_chain_spans
    for loop in graph.loops:
        lines = _loop_segments(loop, base.geometry_facts.chain_facts, coords, inside, pad)
        for use, status, segments in zip(loop.uses, loop.side_status, lines, strict=True):
            # A side is drawn by its surface pieces (G0 DD-48), on the same inset and original edge slots, even across
            # the loop origin: its shape, and its role in the lattice. One line whose turns are measurable bends.
            spans = spans_of.get(use.id, ())
            slots[use.id] = pairs = list(zip(segments[::2], segments[1::2]))[::use.orientation_sign]
            pieces = [(_PIECE_STYLES.get(span.kind.value, "Unknown"), role or "Free",
                       [p for i in span.segment_indices for p in pairs[i]])
                      for span, role in zip(spans, roles.pieces.get(use.id, ()), strict=True)]
            layers = frozenset(("pChains", "Spines", "Openings") if use.id in rims else ("pChains", "Spines"))
            if use.id in rims:
                points["Rim"].extend(segments)
            for number, (style, role, part) in enumerate(pieces or [("Unknown", "Free", segments)], 1):
                if style == "Line" and len(pieces) == 1 and status == "SIDE_TURNS":
                    style = "Line · bends"
                points[style].extend(part)
                points[role].extend(part)
                if role != "Spine":  # the layer counts the compound lines, not their pieces
                    counts[role] += 1
                labels.append((names[use.id] + (f".{number}" if len(pieces) > 1 else ""), part, layers))
    for tie in roles.inexact:
        for use, i, last in tie:
            # A short stroke from the corner along each of the two runs the tie joins.
            near, far = slots[use][i][::-1 if last else 1]
            points["Inexact"].extend((near, near + (far - near) * min(.45, pad * 2.5 / max((far - near).length, 1e-12))))

    counts.update(Patches=sum(bool(t["tags"]) for t in traits.values()), PatchTotal=len(top.patches),
                  pChains=len(top.patch_chains), Spines=roles.compound, Inexact=len(roles.inexact),
                  Openings=len(holes))
    labels.sort(key=lambda item: -len(item[2]))
    return points, counts, labels


def _tracks(obj, base, graph, scale, limit):
    """Each use's track inset by scale of the bounding diagonal: its edge slots in physical Chain order."""
    mesh = obj.data
    coords = [v.co.copy() for v in mesh.vertices]
    inside = {}
    for tri in mesh.loop_triangles:
        a, b, c = tri.vertices
        inside[a, b], inside[b, c], inside[c, a] = c, a, b
    pad = (Vector(obj.bound_box[6]) - Vector(obj.bound_box[0])).length * scale
    pairs = {}
    for loop in graph.loops:
        tracks = _loop_segments(loop, base.geometry_facts.chain_facts, coords, inside, pad, limit)
        for use, segments in zip(loop.uses, tracks, strict=True):
            # The original edge slots in physical Chain order, as for intervals.
            pairs[use.id] = list(zip(segments[::2], segments[1::2]))[::use.orientation_sign]
    return pairs


def _octahedron(centre, radius, wire):
    """A marker at a point: the edges of an octahedron (a hollow marker) or its faces (a solid one)."""
    x, y, z = Vector((radius, 0, 0)), Vector((0, radius, 0)), Vector((0, 0, radius))
    if wire:
        return [p for a, b in ((x, y), (y, z), (z, x)) for s, t in product((1, -1), repeat=2)
                for p in (centre + a * s, centre + b * t)]
    return [p for s, t, u in product((1, -1), repeat=3) for p in (centre + x * s, centre + y * t, centre + z * u)]


def _nodes(obj, base, markers):
    """Every node of the lattice at its source vertex (markers: inspection.inspect_nodes): solid inside the mesh,
    smaller at a bend inside a pChain, hollow on the mesh border with the turn of the border as its caption; a
    star where the lattice shows a defect, its arms as long as the defect. Computed here, once: the draw callback
    only draws these points."""
    diagonal = (Vector(obj.bound_box[6]) - Vector(obj.bound_box[0])).length
    sizes = {"NODE": ("Node", diagonal * .004, False), "BEND": ("Bend", diagonal * .0025, False),
             "BORDER": ("Border", diagonal * .005, True)}
    points, counts, labels = {key: [] for key in _LAYERS["Nodes"]}, Counter(), []
    for marker in markers:
        # The source snapshot holds the mesh coordinates by source vertex id, whatever form the id takes.
        centre = Vector(base.source_snapshot.vertices[marker.source_vertex_id].position)
        key, radius, wire = sizes[marker.kind]
        drawn = _octahedron(centre, radius, wire)
        points[key].extend(drawn)
        counts[key] += 1
        if marker.turn is not None:
            turn = round(degrees(marker.turn))  # a straight border reads 0 without the sign of its noise
            labels.append((f"{turn:+d}°" if turn else "0°", drawn, frozenset({"Nodes"})))
        if marker.defect is not None:
            star = "Defect +" if marker.defect > 0 else "Defect −"
            arm = diagonal * .06 * abs(marker.defect) / pi
            for axis in (Vector((arm, 0, 0)), Vector((0, arm, 0)), Vector((0, 0, arm))):
                points[star].extend((centre - axis, centre + axis))
            counts[star] += 1
    counts["Nodes"] = len(markers)
    return points, +counts, labels


def _lattice(obj, base, graph, view):
    """The lattice of the mesh on an inner track: each run in the group of the skeleton colouring, the seeds
    of the skeleton regions; the runs of each odd cycle and ring.

    A line is captioned by its number, the same where it goes on through a hinge; a ring by its holonomy: the rotation
    of its closure in mrad and its drift in parts per million of its perimeter. Everything is computed here,
    once: the draw callback only draws these points.
    """
    pairs = _tracks(obj, base, graph, .0075, .3)
    runs = {e.id: e for e in base.relation_snapshot.patch_chain_directional_evidence}
    group, numbers = view.mesh.group_by_run, view.line_numbers
    seeds = set(view.seed_line_ids)
    points = {key: [] for key in _LAYERS["Lattice"] + _LAYERS["Conflicts"]}
    counts, labels, track = Counter(), [], {}
    for lattice in view.mesh.patches:
        for line in lattice.lines:
            style = "No group" if group.get(line.run_ids[0]) is None else f"Group {group[line.run_ids[0]]}"
            drawn = []
            for run in line.run_ids:
                e = runs[run]
                track[run] = part = [p for i in e.segment_indices for p in pairs[e.patch_chain_id][i]]
                points[style].extend(part)
                drawn.extend(part)
            if line.id in seeds:
                points["Seed"].extend(drawn)
            counts[style] += 1
            labels.append((f"L{numbers[line.run_ids[0]]}", drawn, frozenset({"Lattice"})))
    for key, conflicts in (("Odd cycle", view.odd_cycle_runs), ("Ring", view.ring_runs)):
        for conflict in conflicts:
            points[key].extend(p for run in conflict for p in track[run])
        counts[key] = len(conflicts)
    for runs_of_ring, (rotation, drift) in zip(view.ring_runs, view.ring_holonomy, strict=True):
        text = "ring ?" if rotation is None else f"ring {rotation * 1e3:+.2f} mrad · {drift * 1e6:+.0f} ppm"
        labels.append((text, [p for run in runs_of_ring for p in track[run]], frozenset({"Conflicts"})))
    counts.update(Lattice=sum(len(lattice.supports) for lattice in view.mesh.patches), Seed=len(seeds),
                  Conflicts=counts["Odd cycle"] + counts["Ring"])
    counts["Node pairs"] = view.node_pair_count
    return points, +counts, labels


def _uncertain(obj, base, graph, view):
    """What rule C marks UNCERTAIN (view: the edge slots of each marked record), each kind on its own track:
    corners, pieces and links beside the pChain track, lattice pairs beside the lattice track. Computed here,
    once: the draw callback only draws these points."""
    chains, lattice = _tracks(obj, base, graph, .0015, .08), _tracks(obj, base, graph, .005, .23)
    points, counts = {key: [] for key in _LAYERS["Uncertain"]}, Counter()
    for key, items, track in (("Corner", view.corners, chains), ("Shape piece", view.pieces, chains),
                              ("Lattice pair", view.pairs, lattice), ("Link", view.links, chains)):
        for item in items:
            points[key].extend(p for use, i in item for p in track[use][i])
        counts[key] = len(items)
    counts["Uncertain"] = sum(counts.values())
    return points, +counts


def _joints(base, joints):
    """Every joint once, along its Chain on the edges themselves (joints: inspection.inspect_joints), captioned by the
    shapes of its two sides and, where a rule cuts it, by the rule if its name fits along an edge. Computed here,
    once: the draw callback only draws these points."""
    vertices, chains = base.source_snapshot.vertices, base.geometry_facts.chain_facts
    points, counts, labels = {key: [] for key in _LAYERS["Joints"]}, Counter(Joints=len(joints)), []
    for joint in joints:
        key = joint.kind.replace("_", " ").capitalize()
        drawn = [Vector(vertices[v].position) for edge in chains[joint.chain_id].segments
                 for v in (edge.start_source_vertex_id, edge.end_source_vertex_id)]
        points[key].extend(drawn)
        counts[key] += 1
        rule = joint.rule if joint.kind == "CUT_BY_RULE" and len(joint.rule) <= 30 else ""
        labels.append((" | ".join(joint.shapes) + (f" · {rule}" if rule else ""), drawn, frozenset({"Joints"})))
    return points, counts, labels


def _quilt_triangles(mesh, ownership):
    """One flat colour per accepted island, using Blender's source tessellation."""
    if ownership.keys() != set(range(len(mesh.polygons))):
        raise ValueError("SCAFFOLD_QUILT_COVERAGE")
    # Space neighbouring colours around the hue circle without a palette limit.
    colors = {key: (*hsv_to_rgb((.55 + i * .61803398875) % 1, .63, .68), 1.)
              for i, key in enumerate(sorted(set(ownership.values())))}
    coords = [v.co.copy() for v in mesh.vertices]
    positions, rgba = [], []
    for tri in mesh.loop_triangles:
        positions.extend(coords[i] for i in tri.vertices)
        rgba.extend([colors[ownership[tri.polygon_index]]] * 3)
    tree = BVHTree.FromPolygons(coords, [t.vertices[:] for t in mesh.loop_triangles], all_triangles=True)
    return {"pos": positions, "color": rgba}, len(colors), tree


def _inspect(context):
    api = bridge._scaffold(inspection=True, graph=True)
    _, prepared, _, _, warnings = uv._prepare(
        context, straighten_strips=uv.inspection_mode(context.active_object.data), automatic=True, inspection_api=api)
    base, graph = prepared.context, prepared.structure
    names = api.chain_labels(base.topology_snapshot)
    traits = api.patch_traits(base, graph)
    obj = context.active_object
    points, counts, labels = _geometry(
        obj, base, graph, traits, names, api.patch_chain_roles(base.relation_snapshot), api.openings(base, graph))
    view = None
    try:
        view = api.lattice(base, graph)
        lattice_points, lattice_counts, lattice_labels = _lattice(obj, base, graph, view)
    except Exception as exc:
        # The lattice is inspection only: without it the other layers are still drawn.
        print(f"[CFTUV] Patch lattice skipped: {type(exc).__name__}: {exc}", flush=True)
        lattice_points = {key: [] for key in _LAYERS["Lattice"] + _LAYERS["Conflicts"]}
        lattice_counts, lattice_labels = Counter(), []
    try:
        # The nodes are inspection only too; they read the lattice.
        node_points, node_counts, node_labels = _nodes(obj, base, api.nodes(base, view))
    except Exception as exc:
        print(f"[CFTUV] Nodes skipped: {type(exc).__name__}: {exc}", flush=True)
        node_points, node_counts, node_labels = {key: [] for key in _LAYERS["Nodes"]}, Counter(), []
    try:
        # The marks are inspection only too; without the lattice they show no lattice pair.
        uncertain_points, uncertain_counts = _uncertain(obj, base, graph, api.uncertain(base, graph, view))
    except Exception as exc:
        print(f"[CFTUV] Uncertain marks skipped: {type(exc).__name__}: {exc}", flush=True)
        uncertain_points, uncertain_counts = {key: [] for key in _LAYERS["Uncertain"]}, Counter()
    try:
        # The joints are inspection only too.
        joint_points, joint_counts, joint_labels = _joints(base, api.joints(base))
    except Exception as exc:
        print(f"[CFTUV] Joints skipped: {type(exc).__name__}: {exc}", flush=True)
        joint_points, joint_counts, joint_labels = {key: [] for key in _LAYERS["Joints"]}, Counter(), []
    points.update(joint_points)
    points.update(lattice_points)
    points.update(node_points)
    points.update(uncertain_points)
    counts.update(joint_counts)
    counts.update(lattice_counts)
    counts.update(node_counts)
    counts.update(uncertain_counts)
    for layer in ("Joints", "Lattice", "Conflicts", "Nodes", "Uncertain"):
        counts.setdefault(layer, 0)
    return points, counts, labels + lattice_labels + node_labels + joint_labels, warnings


def _restore(layer):
    marker = layer.get(_MASK)
    if marker is None:
        return
    obj, selected = marker["source"], marker["selected"]
    del layer[_MASK]
    if obj is not None and layer.objects.get(obj.name) == obj:
        obj.hide_set(False, view_layer=layer)
        if selected and layer.objects.active == obj:
            obj.select_set(True, view_layer=layer)


@bpy.app.handlers.persistent
def _recover(*_args):
    # Undo and recovery files can contain a hidden Base after the overlay closed.
    for scene in bpy.data.scenes:
        for layer in scene.view_layers:
            if _MASK in layer:
                _restore(layer)


def recovery_handlers(enable):
    h = bpy.app.handlers
    for hooks in (h.undo_post, h.redo_post, h.load_post):
        if enable and _recover not in hooks:
            hooks.append(_recover)
        elif not enable and _recover in hooks:
            hooks.remove(_recover)


class _Overlay:
    def __init__(self, context, points, counts, labels):
        self.obj, self.layer = context.active_object, context.view_layer
        self.mesh = self.obj.data
        self.straighten = uv.inspection_mode(self.mesh)
        self.selected = self.obj.select_get(view_layer=self.layer)
        self.masked = False
        self.labels, self.quilts, self.surface = labels, None, None
        self.points, self.counts = points, counts
        self.hidden, self.batches = {"Joints", "Quilts"}, {}
        self.error = ""
        space = bpy.types.SpaceView3D
        self.handle = space.draw_handler_add(self.draw, (False,), "WINDOW", "POST_VIEW")
        try:
            self.text_handle = space.draw_handler_add(self.draw, (True,), "WINDOW", "POST_PIXEL")
        except Exception:
            space.draw_handler_remove(self.handle, "WINDOW")
            raise

    def toggle(self, context, layer):
        if layer == "Quilts" and self.quilts is None:
            faces = scaffold_graph.quilt_faces(context)
            self.quilts, self.counts[layer], tree = _quilt_triangles(self.mesh, faces)
            diagonal = (Vector(self.obj.bound_box[6]) - Vector(self.obj.bound_box[0])).length
            self.surface = tree, diagonal * .0004
        self.hidden.symmetric_difference_update((layer,))

    def current(self, context):
        return (context.mode == "OBJECT" and context.view_layer == self.layer
                and self.layer.objects.active == self.obj and self.obj.data == self.mesh
                and self.straighten == uv.inspection_mode(self.mesh)
                and context.scene.hotspotuv_decal_mesh.uv_mapping_mode == "SCAFFOLD")

    def mask_source(self, hide):
        if self.masked == hide:
            return
        if hide:
            self.layer[_MASK] = {"source": self.obj, "selected": self.selected}
            self.masked = True
            self.obj.hide_set(True, view_layer=self.layer)
        else:
            self.masked = False
            _restore(self.layer)

    def draw(self, text=False):
        ctx = bpy.context
        if self.error or not ctx.space_data.overlay.show_overlays:
            return
        try:
            if self.masked and self.current(ctx) and (
                    not ctx.space_data.local_view or self.obj.local_view_get(ctx.space_data)):
                if text:
                    from . import scaffold_overlay_labels
                    surface = None if "Quilts" in self.hidden else self.surface
                    scaffold_overlay_labels.draw(ctx, self.obj, self.labels, self.hidden, surface)
                else:
                    self._draw(ctx)
        except Exception as exc:
            self.error = f"Structure overlay failed: {exc}"
            print(f"[CFTUV] {self.error}", flush=True)
            bpy.app.timers.register(lambda: close() if _active is self else None)

    def _draw(self, ctx):
        import gpu
        from gpu_extras.batch import batch_for_shader

        state = gpu.state
        depth, mask, blend = state.depth_test_get(), state.depth_mask_get(), state.blend_get()
        with gpu.matrix.push_pop():
            gpu.matrix.multiply_matrix(self.obj.matrix_world)
            try:
                state.depth_test_set("LESS_EQUAL")
                filled = "Quilts" not in self.hidden
                if filled:
                    if "Quilts" not in self.batches:
                        shader = gpu.shader.from_builtin("SMOOTH_COLOR")
                        self.batches["Quilts"] = shader, batch_for_shader(shader, "TRIS", self.quilts)
                    shader, batch = self.batches["Quilts"]
                    state.depth_mask_set(True)
                    state.blend_set("NONE")
                    # Bias only fill depth so coplanar inset lines stay legible.
                    with gpu.matrix.push_pop_projection():
                        proj = gpu.matrix.get_projection_matrix()
                        if ctx.region_data.is_perspective:
                            proj[2][3] *= .9995
                        else:
                            proj[2][3] += abs(proj[2][2]) * self.obj.dimensions.length * .0004
                        gpu.matrix.load_projection_matrix(proj)
                        shader.bind()
                        batch.draw(shader)
                state.depth_mask_set(False)
                state.blend_set("ALPHA")
                # The joints last: a patch fill over their strokes would mix the colours that carry the answer.
                for layer, styles in sorted(_LAYERS.items(), key=lambda item: item[0] == "Joints"):
                    if layer in self.hidden:
                        continue
                    for key in styles:
                        # A node marker is no fill of the surface: the quilt fill does not replace it.
                        if not self.points[key] or (filled and not _STYLE[key][2] and layer != "Nodes"):
                            continue
                        _, color, width = _STYLE[key]
                        if key not in self.batches:
                            shader = gpu.shader.from_builtin("POLYLINE_UNIFORM_COLOR" if width else "UNIFORM_COLOR")
                            batch = batch_for_shader(shader, "LINES" if width else "TRIS", {"pos": self.points[key]})
                            self.batches[key] = shader, batch
                        shader, batch = self.batches[key]
                        shader.bind()
                        if width:
                            shader.uniform_float("viewportSize", (ctx.region.width, ctx.region.height))
                            shader.uniform_float("lineWidth", width * ctx.preferences.system.pixel_size)
                        shader.uniform_float("color", color)
                        batch.draw(shader)
            finally:
                state.blend_set(blend)
                state.depth_mask_set(mask)
                state.depth_test_set(depth)


def _redraw():
    for area in getattr(bpy.context.screen, "areas", ()):
        if area.type == "VIEW_3D":
            area.tag_redraw()


def close(*_args):
    global _active
    view, _active = _active, None
    for hooks, fn in _hooks():
        if fn in hooks:
            hooks.remove(fn)
    if view is not None:
        bpy.types.SpaceView3D.draw_handler_remove(view.handle, "WINDOW")
        bpy.types.SpaceView3D.draw_handler_remove(view.text_handle, "WINDOW")
        try:
            view.mask_source(False)
        except ReferenceError:
            pass  # The object or its view layer was deleted.
        _redraw()


def _before_save(*_args):
    if _active:
        _active.mask_source(False)


def _after_save(*_args):
    if _active:
        _active.mask_source(True)


def _updated(_scene, depsgraph):
    if _active is None or scaffold_graph.inspecting:
        return
    try:
        if (not _active.current(bpy.context)
                or (_active.masked and not _active.obj.hide_get(view_layer=_active.layer))
                or any(u.is_updated_geometry and u.id.original in (_active.obj, _active.mesh)
                       for u in depsgraph.updates)):
            close()
    except ReferenceError:
        close()


def _hooks():
    h = bpy.app.handlers
    hooks = [(h.load_pre, close), (h.undo_pre, close), (h.redo_pre, close), (h.depsgraph_update_post, _updated),
             (h.save_pre, _before_save), (h.save_post, _after_save)]
    if hasattr(h, "save_post_fail"):
        hooks.append((h.save_post_fail, _after_save))
    return hooks


class HOTSPOTUV_OT_StructureOverlay(bpy.types.Operator):
    bl_idname = "hotspotuv.structure_overlay"
    bl_label = "Structure Overlay"
    bl_description = "Temporarily hide the active mesh and inspect its structure. Close to restore the mesh"

    layer: bpy.props.StringProperty(options={"HIDDEN", "SKIP_SAVE"})

    @classmethod
    def poll(cls, context):
        if _active is not None and _active.current(context):
            return True  # In the viewport context a hidden active object reads as None.
        obj = context.active_object
        return (context.mode == "OBJECT" and obj is not None and obj.type == "MESH"
                and context.scene.hotspotuv_decal_mesh.uv_mapping_mode == "SCAFFOLD"
                and obj.visible_get())

    def execute(self, context):
        global _active
        if self.layer:
            if _active is None or self.layer not in _LAYERS:
                return {"CANCELLED"}
            try:
                _active.toggle(context, self.layer)
            except Exception as exc:
                self.report({"ERROR"}, f"Structure layer failed: {exc}")
                return {"CANCELLED"}
        elif _active is not None and _active.current(context):
            close()
        else:
            close()
            try:
                points, counts, labels, warnings = _inspect(context)
                _active = _Overlay(context, points, counts, labels)
                _active.mask_source(True)
                for hooks, fn in _hooks():
                    hooks.append(fn)
            except Exception as exc:
                close()
                self.report({"ERROR"}, f"Structure overlay failed: {exc}")
                return {"CANCELLED"}
            if warnings:
                self.report({"WARNING"}, " | ".join(warnings))
        _redraw()
        return {"FINISHED"}


def draw_panel(layout, context):
    active = _active is not None and _active.current(context)
    op = HOTSPOTUV_OT_StructureOverlay.bl_idname
    layout.operator(op, icon="OVERLAY", depress=active)
    if not active:
        return
    if _active.error:
        layout.label(text=_active.error, icon="ERROR")
    if context.space_data and not context.space_data.overlay.show_overlays:
        layout.label(text="Enable viewport overlays", icon="INFO")
    box = layout.box()
    for name, styles in _LAYERS.items():
        row = box.row(align=True)
        count = _active.counts.get(name)
        filled = "Quilts" not in _active.hidden
        # These rows are enabled by what they draw: grey lines of a mesh without supports can be hidden.
        drawn = (any(_active.points[key] for key in styles)
                 if name in ("Spines", "Lattice", "Conflicts", "Nodes", "Uncertain") else count != 0)
        row.enabled = drawn and not (name == "Patches" and filled)
        icon = "HIDE_ON" if name in _active.hidden or not row.enabled else "HIDE_OFF"
        label = {"Spines": "Compound spines", "Lattice": "Patch lattice"}.get(name, name)
        if name == "Patches":
            label = f"Patches with traits  ·  {count}/{_active.counts['PatchTotal']}"
        elif count is not None:
            label += f"  ·  {count}"
        row.operator(op, text=label, icon=icon).layer = name
        if not row.enabled or not styles:
            continue
        legend = (box.grid_flow(row_major=True, columns=2, even_columns=True, align=True)
                  if len(styles) > 3 else box.row(align=True))
        legend.enabled = name not in _active.hidden
        legend.scale_y = .8
        for key in styles:
            total = _active.counts.get(key)
            if (_active.points[key] or total) and (not filled or _STYLE[key][2] or name == "Nodes"):
                legend.label(text=f"{key} · {total}" if total else key, icon=_STYLE[key][0] if _active.points[key] else "NONE")
