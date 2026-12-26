"""
Layer: tests

Rules:
- A bevel is a bridge (gate bevel-bridge): the walls on its two sides lie in one piece where the strip unfolds onto both.
- What lies together is read off the assembled plan by the names of the faces, never off the directives.
- Beside each case where the bridge joins stands the case where it must not, with the answer of a mesh without a bridge.
- No production logic here.
"""

from collections import Counter
from dataclasses import replace
from math import cos, dist, pi, radians, sin, sqrt
from unittest.mock import patch

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_2_geometry.measures import unfold_faces
from scaffold_core.layer_4_features.form import form_relations
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime import frame_free
from scaffold_core.layer_5_runtime.islands import StitchOutcome, build_islands
from scaffold_core.pipeline import quilt_plan
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.bevel_patches import make_mitred_walls
from scaffold_core.tests.fixtures.planning import measured
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_apart_word import _meshes, _quilts, _walls, _word
from scaffold_core.tests.test_bevel_joins import _apart
from scaffold_core.tests.test_declared_form import CASES, _solve
from scaffold_core.tests.test_filter_switches import UP, _planned
from scaffold_core.tests.test_lattice_invariance import moved, turned
from scaffold_core.user_filters.model import FilterOptions, SeamDirective, SeamDirectiveKind

HELD, OVERLAP, SPLIT, TREE = (StitchOutcome.CUT_BEFORE_DETACH, StitchOutcome.OVERLAP, StitchOutcome.SPLIT, StitchOutcome.TREE)


def _bound(source, roles, up=UP, straighten=False, **options):
    """Pass 3 with the strips bound, as the add-on does it."""
    context = run_pass_1_relations(run_pass_0(source))
    binding = bind_bevels(context, **roles)
    features = run_pass_2_features(replace(context, bound_bevel_roles=binding.feature_roles),
                                   FeatureOptions(straighten_strips=straighten))
    return run_pass_3_filters(features, FilterOptions(up, **options)), binding


def _plan(source, roles, up=UP, **options):
    return _planned(*_bound(source, roles, up, **options))


def _rails(plan):
    """How many of its two rails each strip is sewn by."""
    sewn = plan.topology.stitched_chain_ids
    return [sum(any(r.use.chain_id in sewn for r in rail) for rail in (s.rail_a, s.rail_b)) for s in plan.binding.strips]


def _corner(angle):
    """Two walls that meet at an angle."""
    way = radians(180. - angle)
    return (-3., 0.), (0., 0.), (3. * cos(way), 3. * sin(way))


def _tapered(source, taper):
    """The walls lean in towards the axis over the point 2, 2."""
    at = {key: vertex.position for key, vertex in source.vertices.items()}
    return replace(source, vertices={key: replace(vertex, position=(
        *(2. + (c - 2.) * (1. - taper * at[key][2]) for c in at[key][:2]), at[key][2])) for key, vertex in source.vertices.items()})


# --------------------------------------------------------------------------- the bridge


@pytest.mark.parametrize("degrees, offset", [(0., 0.), (37., 60.)])
@pytest.mark.parametrize("segments", [1, 2, 5])
@pytest.mark.parametrize("angle", [90., 120., 270.])
def test_two_walls_beside_a_strip_with_mitred_ends_lie_together(angle, segments, degrees, offset):
    """As they do where the strip ends square, and where the strip has one flat segment."""
    for top in ((2., 0., 0.), (2., .2, .1)):
        source, roles = make_mitred_walls(_corner(angle), segments, closed=False, top=top)
        plan = _plan(moved(source, degrees, offset), roles, turned(UP, degrees))
        assert _walls(_quilts(plan)) == "strip1wall0wall1" and _rails(plan) == [2]


@pytest.mark.parametrize("bulge", [1., .97])
@pytest.mark.parametrize("levels", [1, 3])
def test_a_house_with_a_sloping_top_is_one_ring_of_walls(levels, bulge):
    """One seam opens the ring; a profile shorter at the mitre than at the foot changes nothing."""
    source, roles = make_mitred_walls(levels=levels, bulge=bulge)
    context, binding = _bound(source, roles)
    assert {t.layout for t in context.feature_snapshot.transitions} == {"PARALLEL_RAILS"}
    plan = _planned(context, binding)
    assert len(_quilts(plan)) == 1 and sorted(_rails(plan)) == [1, 2, 2, 2, 2, 2]


@pytest.mark.parametrize("taper", [1e-3, .05])
@pytest.mark.parametrize("segments", [2, 5])
def test_the_walls_of_a_tapered_house_lie_along_both_rails_of_each_strip(segments, taper):
    """The two rails of a strip run together to the top: laid parallel, neither would be the line of its wall."""
    source, roles = make_mitred_walls(((0., 0.), (4., 0.), (4., 4.), (0., 4.)), segments, top=(2., 0., 0.))
    context, binding = _bound(_tapered(source, taper), roles)
    assert [t.layout for t in context.feature_snapshot.transitions] == ["FACE_BY_FACE"] * 4
    plan = _planned(context, binding)
    assert len(_quilts(plan)) == 1 and sorted(_rails(plan)) == [1, 2, 2, 2]


@pytest.mark.parametrize("segments", [2, 5])
def test_a_strip_that_follows_an_arc_is_no_bridge_and_says_so(segments):
    """Its rails are lines on their surfaces and no lines of the mesh."""
    source, roles = make_mitred_walls(_corner(90.), segments, closed=False, levels=segments, top=(2., 0., 0.))
    vertices = {}
    for key, vertex in source.vertices.items():
        x, y, z = vertex.position
        vertices[key] = replace(vertex, position=(x, (y + 1.) * cos(z) - 1., (y + 1.) * sin(z)))
    context, _ = _bound(replace(source, vertices=vertices), roles)
    assert not context.feature_snapshot.transitions
    assert {d.message for d in context.feature_snapshot.diagnostics if d.code == "FRAME_TRANSFER_UNPROVEN"} <= {
        "VARIABLE_PROFILE", "OBLIQUE_PROFILE"}


def test_a_rail_with_a_bend_is_no_rail_of_a_bridge():
    """0.3 mm in the middle of 2 m: the strip still unfolds within the assembly budget, its rail is no line any more."""
    source, roles = make_mitred_walls(_corner(90.), closed=False, levels=2, top=(2., .2, 0.))
    for microns, layouts in ((50., ["PARALLEL_RAILS"]), (300., [])):
        x, y, z = source.vertices["c1p0z1"].position
        bent = replace(source, vertices={**source.vertices, "c1p0z1": replace(source.vertices["c1p0z1"], position=(x, y + microns * 1e-6, z))})
        assert unfold_faces(bent, tuple(f for f in bent.faces if f.startswith("strip")))
        context, _ = _bound(bent, roles)
        assert [t.layout for t in context.feature_snapshot.transitions] == layouts


def test_without_a_role_the_same_strip_is_read_as_before():
    source, roles = make_mitred_walls(_corner(90.), closed=False)
    context, _ = _bound(source, {**roles, "authored_faces": None})
    assert not context.feature_snapshot.transitions
    assert [d.message for d in context.feature_snapshot.diagnostics if d.code == "FRAME_TRANSFER_UNPROVEN"] == [
        "VARIABLE_PROFILE"]


def test_with_walls_apart_off_a_mitred_strip_keeps_no_frame():
    """And the map of a house with square strips does not ask."""
    for top, layouts in (((2., .4, 0.), 0), ((2., 0., 0.), 6)):
        source, roles = make_mitred_walls(top=top)
        context, binding = _bound(source, roles, walls_apart=False)
        assert len(context.feature_snapshot.transitions) == 6
        plan = _planned(context, binding)
        assert len(plan.structure.transitions) == layouts
        assert (len(_quilts(plan)) == 1) is bool(layouts)
        assert layouts or _rails(plan) == [1] * 6


def test_cut_inner_corners_cuts_through_a_strip():
    source, roles = make_mitred_walls()
    before, plan = (_plan(source, roles, cut_inner_corners=on) for on in (False, True))
    inner = 3  # the one corner of the L that turns inwards
    assert _rails(before)[inner] == 2 and _rails(plan)[inner] < 2
    assert all(_rails(plan)[i] for i in range(6) if i != inner)


def _arched():
    """Two walls and a strip; behind the far side of the first wall a flat arch turns up: Straighten Strips lays it."""
    source, roles = make_mitred_walls(_corner(90.), closed=False)
    points = {k: v.position for k, v in source.vertices.items()}
    faces, seams = {k: f.vertex_ids for k, f in source.faces.items()}, [source.edges[m.target_id].vertex_ids for m in source.marks]
    end = "c0p0z0", "c0p0z1"
    height = points[end[1]][2]
    seams.append(end)
    for i in range(1, 5):
        turn, ring = pi / 8 * i, (f"o{i}", f"i{i}")
        for key, radius in zip(ring, (1. + height, 1.)):
            points[key] = (-3. - radius * sin(turn), 0., height + 1. - radius * cos(turn))
        faces[f"arch_{i}"], end = (ring[0], *end, ring[1]), ring
    points.update({key + "t": (points[key][0], 0., points[key][2] + 1.) for key in end})
    faces["cap"] = (end[0] + "t", *end, end[1] + "t")
    return _mesh("arched", points, faces, seams + [end]), roles


def test_a_bridge_and_a_strip_laid_as_a_form_lie_in_one_quilt():
    source, roles = _arched()
    for straighten in (False, True):
        context, binding = _bound(source, roles, straighten=straighten)
        plan = _planned(context, binding)
        assert _walls(_quilts(plan)) == "archcapstrip1wall0wall1" and _rails(plan) == [2]
        result, _ = solve_quilts(plan, structural_rows=True)
        skeleton, = result.skeletons
        assert [f.patch_id for f in skeleton.laid_forms] == ["patch:seed:arch_1"] * straighten
        pinned = {v.patch_id for v in result.vertices if v.pinned}
        assert {"patch:seed:wall0_0", "patch:seed:strip1_0_0", "patch:seed:wall1_0"} <= pinned


# --------------------------------------------------------------------------- the walls behind it


def _pinned(result):
    """The pinned corners of every patch."""
    return {(v.patch_id, v.source_vertex_id): v.uv for v in result.vertices if v.pinned}


@pytest.mark.parametrize("microns", [0., 10.])
@pytest.mark.parametrize("segments, levels", [(2, 1), (5, 1), (2, 3)])
def test_every_upright_wall_behind_a_mitred_strip_keeps_its_corners(segments, levels, microns):
    """With a mitre at both ends no row of the strip is square to its rails: only the pair of rails carries the
    direction over. All the walls stand upright, each corner at its height."""
    source, roles = make_mitred_walls(segments=segments, levels=levels, foot=(0., -.1, .2))
    source = moved(source, 0., 0., microns, 1)
    plan = _plan(source, roles)
    result, _ = solve_quilts(plan, structural_rows=True)
    pins, at = _pinned(result), {k: v.position for k, v in source.vertices.items()}
    walls = [p for p in plan.context.topology_snapshot.patches.values() if "wall" in p.id]
    assert len(walls) == 6
    for wall in walls:
        corners = {v for f in wall.source_face_ids for v in source.faces[f].vertex_ids}
        assert all((wall.id, v) in pins for v in corners)
        own = {v: pins[wall.id, v] for v in corners}
        upright = [(v, f"{v[:-1]}{levels}") for v in corners if v.endswith("z0")]
        assert len(upright) == 2
        for low, high in upright:
            across = sorted(abs(a - b) for a, b in zip(own[low], own[high]))
            assert across == pytest.approx([0., dist(at[low], at[high])], abs=1e-4 if microns else 1e-6)


def test_the_arch_keeps_its_form_beside_strips_that_are_bridges():
    """A recorded mesh with marked bevels: three of its strips carry a frame now, and Straighten Strips lays the arch."""
    context, result = _solve(load_source_snapshot(CASES / "c_arch_s2.capture.json"))
    assert sorted(t.origin for t in context.feature_snapshot.transitions) == ["BEVEL"] * 3 + ["GEOMETRY"] * 2
    assert [(form.patch_id, form.status) for form in result.form_outcomes] == [("patch:seed:f26", "APPLIED")]
    assert sum(v.pinned for v in result.vertices) == 96


def test_only_the_rails_of_a_strip_by_role_are_read_as_one_direction(monkeypatch):
    """And only where its ends are mitred: the rows of a square one carry the direction, and its map stays. Under noise
    only the strips that kept their frame."""
    asked, groups = [], frame_free.island_groups
    monkeypatch.setattr(frame_free, "island_groups", lambda *args, rails, **rest: asked.append(rails) or groups(*args, rails=rails, **rest))
    for top, role, origin, count in (((2., .2, 0.), True, "BEVEL", 2), ((2., 0., 0.), True, "BEVEL", 0), ((2., 0., 0.), False, "GEOMETRY", 0)):
        source, roles = make_mitred_walls(_corner(90.), closed=False, top=top)
        context, binding = _bound(source, roles if role else {**roles, "authored_faces": None})
        assert [t.origin for t in context.feature_snapshot.transitions] == [origin]
        asked.clear()
        _planned(context, binding)
        assert asked and {len(rails) for rails in asked} == {count}
    source, roles = make_mitred_walls(levels=3)
    context, binding = _bound(moved(source, 0., 0., 60., 1), roles)
    asked.clear()
    islands = _planned(context, binding).topology.assembly.islands
    framed = {patch for island in islands if island.frame for patch, _ in island.frame.developments}
    assert 0 < len(framed) < len(context.feature_snapshot.transitions) == 6
    assert set().union(*(rails.values() for rails in asked)) == framed


def test_rails_that_run_together_are_not_read_as_one_direction(monkeypatch):
    """Over the length of the shorter one the drift of the island does not hold them parallel."""
    pairs, beside = [], frame_free._beside

    def record(*args):
        *_, rails = args
        found = list(beside(*args))
        pairs.extend(pair for pair in found if None is not rails.get(pair[0]) == rails.get(pair[1]))
        return found

    monkeypatch.setattr(frame_free, "_beside", record)
    source, roles = make_mitred_walls()
    for taper, tied in ((0., 6), (.05, 0)):
        pairs.clear()
        solve_quilts(_plan(_tapered(source, taper), roles), structural_rows=True)
        assert len(set(pairs)) == tied


# --------------------------------------------------------------------------- both banks


@pytest.mark.parametrize("microns", [30., 100., 300.])
@pytest.mark.parametrize("segments", [2, 5])
def test_a_wall_that_leaves_its_plane_keeps_its_bridges(segments, microns):
    """The map is flat: a corner that stands off the plane of its wall leaves no gap between the wall and the strip."""
    source, roles = make_mitred_walls(segments=segments)
    for seed in range(4):
        plan = _plan(moved(source, 0., 0., microns, seed), roles)
        assert sorted(_rails(plan)) == [1, 2, 2, 2, 2, 2] and not any("REFUSED" in note for note in plan.notes)


@pytest.mark.parametrize("names", [(), ("jambl",), ("jambr",), ("facade",)])
def test_nothing_comes_over_the_strips_of_a_facade_that_leaves_its_plane(names):
    """Two strips fill the door and no jamb finds room. A strip that lost its frame there would hide its place."""
    source, roles = _door(.09, .2)
    lies = _lain(source, roles, *names)[0]
    assert lies == ("facade jamblstripl jambrstripr" if names == ("facade",) else "facadestriplstripr jambl jambr")
    assert {_lain(moved(source, 0., 0., microns, seed), roles, *names)[0]
            for microns in (60., 100., 300.) for seed in range(4)} == {lies}


@pytest.mark.parametrize("microns", [10., 60., 100., 1000., 3000.])
@pytest.mark.parametrize("segments, levels", [(2, 1), (2, 3), (5, 3)])
def test_noise_never_leaves_a_strip_without_a_wall(segments, levels, microns):
    """A rail of several edges that does not lie on its wall takes the frame of the strip, by name, and the strip hangs
    on one wall. A rail of one edge always lies on it. From 1 mm on a rail of three is no line: no frame is offered."""
    source, roles = make_mitred_walls(segments=segments, levels=levels)
    given_up = 0
    for seed in range(4):
        plan = _plan(moved(source, 37., 0., microns, seed), roles, turned(UP, 37.))
        assert min(_rails(plan)) >= 1 and len(_quilts(plan)) <= 6
        framed = {patch for island in plan.topology.assembly.islands if island.frame for patch, _ in island.frame.developments}
        named = {note.split()[1] for note in plan.notes if note.endswith(" RAIL_OFF_ITS_WALL")}
        assert named == {t.patch_id for t in plan.structure.transitions} - framed
        given_up += len(named)
    assert bool(given_up) is (levels == 3 and microns in (60., 100.))


@pytest.mark.parametrize("levels", [1, 3])
def test_under_noise_a_strip_hangs_on_the_other_wall_when_the_first_is_detached(levels):
    """With a frame that fits one wall only it would lie apart: it gives the frame up before the first seam."""
    source, roles = make_mitred_walls(levels=levels)
    noisy = moved(source, 0., 0., 100., 1)
    assert 1 in _rails(_plan(noisy, roles))
    for wall in range(6):
        plan = _plan(_word(noisy, {f"wall{wall}_{level}": 1 for level in range(levels)}), roles)
        assert min(_rails(plan)) == 1


def test_only_a_strip_by_role_is_asked_for_its_banks():
    """Any other keeps its frame and is refused by the rail alone, as on a mesh without bevels."""
    source, roles = make_mitred_walls(levels=3)
    plan = _plan(moved(source, 0., 0., 100., 2), roles)
    for origin, named in (("BEVEL", 4), ("GEOMETRY", 0)):
        transitions = tuple(replace(t, origin=origin) for t in plan.structure.transitions)
        assembly = build_islands(plan.context, form_relations(plan.context), plan.structure.rigidity, transitions=transitions)
        assert [reason for _, reason in assembly.transfer_refusals] == ["RAIL_OFF_ITS_WALL"] * named


def test_a_strip_cut_on_both_sides_keeps_its_frame():
    """Only for lack of room does a strip give it up: a cut takes none from it."""
    source, roles = make_mitred_walls()
    plan = _plan(source, roles)
    for strip in plan.binding.strips:
        rails = {r.use.chain_id for rail in (strip.rail_a, strip.rail_b) for r in rail}
        assembly = build_islands(plan.context, form_relations(plan.context), plan.structure.rigidity,
                                 transitions=plan.structure.transitions, kept=rails)
        assert not assembly.transfer_refusals and not any(d.accepted for d in assembly.decisions if d.chain_id in rails)


def test_the_ring_opens_at_the_detached_strip():
    """The rail where the ring was open is cut for the ring, not for lack of room: beside the word it is sewn."""
    source, roles = make_mitred_walls()
    assert _rails(_plan(source, roles)) == [2, 1, 2, 2, 2, 2]
    for strip in range(6):
        rails = _rails(_plan(_word(source, {f"strip{strip}_{step}_0": 1 for step in (0, 1)}), roles))
        assert rails == [2 * (i != strip) for i in range(6)]


@pytest.mark.parametrize("levels, taper, microns, seed", [(3, 0., 60., 5), (3, 0., 100., 2), (3, .05, 100., 2), (6, .05, 60., 10)])
def test_under_noise_no_name_and_no_order_decides_which_walls_a_bridge_joins(levels, taper, microns, seed):
    """Of the rails of several edges some lie on their walls and some do not, whichever end is laid first. On which of
    its two walls a strip that is no bridge hangs is a tie of two equal rails: there the order decides, with or without
    bridges."""
    source, roles = make_mitred_walls(levels=levels)
    noisy, answers = moved(_tapered(source, taper), 0., 0., microns, seed), set()
    for mesh, was in _meshes(noisy):
        new = {f: g for g, f in was.items()}
        edges = {frozenset(new_edge.vertex_ids): key for key, new_edge in mesh.edges.items()}
        vertex = {v: w for g, f in was.items() for v, w in zip(noisy.faces[f].vertex_ids, mesh.faces[g].vertex_ids)}
        again = lambda ids: tuple(edges[frozenset(vertex[v] for v in noisy.edges[e].vertex_ids)] for e in ids)
        rows = dict(roles, strips=tuple(frozenset(map(new.get, s)) for s in roles["strips"]),
                    rails=tuple((kind, *map(again, sides)) for kind, *sides in roles["rails"]),
                    authored_faces=frozenset(map(new.get, roles["authored_faces"])))
        plan = _plan(mesh, rows)
        assert min(_rails(plan)) == 1
        off = {note.split()[1] for note in plan.notes if note.endswith(" RAIL_OFF_ITS_WALL")}
        answers.add((frozenset(frozenset(f for f in quilt if f.startswith("wall")) for quilt in _quilts(plan, was)),
                     frozenset(was[f] for patch in off for f in plan.context.topology_snapshot.patches[patch].source_face_ids)))
    (walls, off), = answers
    assert 1 < len(walls) <= 6 and off


# --------------------------------------------------------------------------- no room


def _door(half, depth, width=.1):
    """A facade with a door down to its foot, open for 2 half, a strip and a jamb of the given depth on each side."""
    points = {"a": (-3., 0., 0.), "b": (3., 0., 0.), "c": (3., 0., 3.), "d": (-3., 0., 3.)}
    faces, seams, strips, rails, share = {}, [], [], [], 1. - sqrt(.5)

    def edge(a, b):
        return "e_{}_{}".format(*sorted((a, b)))

    for side, n in ((-1., "l"), (1., "r")):
        rows = ((half + width, 0., 2. + width), (half + share * width, share * width, 2. + share * width),
                (half, width, 2.), (half, depth, 2.))
        for i, (x, y, top) in enumerate(rows):
            points[f"{n}{i}"], points[f"{n}{i}t"] = (side * x, y, 0.), (side * x, y, top)
        quads = [(f"{n}{i}", f"{n}{i + 1}", f"{n}{i + 1}t", f"{n}{i}t")[::-int(side)] for i in range(3)]
        faces.update(zip((f"strip{n}_0", f"strip{n}_1", f"jamb{n}"), quads))
        strips.append(frozenset((f"strip{n}_0", f"strip{n}_1")))
        seams += [(f"{n}0", f"{n}0t"), (f"{n}2", f"{n}2t")]
        rails.append(("OPEN", (edge(f"{n}0", f"{n}0t"),), (edge(f"{n}2", f"{n}2t"),),
                      tuple(edge(f"{n}{i}", f"{n}{i + 1}") for i in (0, 1)),
                      tuple(edge(f"{n}{i}t", f"{n}{i + 1}t") for i in (0, 1))))
    faces["facade"] = ("a", "l0", "l0t", "r0t", "r0", "b", "c", "d")
    return _mesh("door", points, faces, seams), dict(
        strips=tuple(strips), junctions=(), rails=tuple(rails), contacts=(), authored_faces=frozenset().union(*strips))


def _outcomes(plan):
    """The outcome of each rail: its side and l at the facade, r at the jamb."""
    return {d.chain_id.split("_")[1]: d.outcome for d in plan.topology.assembly.decisions}


def _lain(source, roles, *names):
    """What lies together after the word on the faces of these patches, and the outcome of each rail."""
    plan = _plan(_word(source, {f: 1 for f in source.faces if f.partition("_")[0] in names}), roles)
    solve_quilts(plan, structural_rows=True)
    return _walls(_quilts(plan)), _outcomes(plan), plan.notes


def test_two_jambs_lie_in_a_wide_door_and_one_in_a_narrow_one():
    assert _lain(*_door(.45, .2))[0] == "facadejambljambrstriplstripr"
    lies, rails, _ = _lain(*_door(.45, .6))
    assert lies == "facadejambrstriplstripr jambl" and list(rails.values()).count(OVERLAP) == 1


def test_a_rail_that_found_no_room_stays_cut_beside_the_word():
    """Detach of one strip or jamb frees the place: the other jamb does not move into it, so Attach gives the map back.
    Where the word cuts the rail that holds the strip, the strip takes the other one."""
    door = _door(.45, .6)
    lies, before, _ = _lain(*door)
    assert before == {"l0": TREE, "l2": OVERLAP, "r0": TREE, "r2": TREE}
    lies, rails, _ = _lain(*door, "stripr")
    assert lies == "facadestripl jambl jambr stripr" and rails == {"l0": TREE, "l2": HELD, "r0": SPLIT, "r2": SPLIT}
    lies, rails, _ = _lain(*door, "jambr")
    assert lies == "facadestriplstripr jambl jambr" and rails == {"l0": TREE, "l2": HELD, "r0": TREE, "r2": SPLIT}
    lies, rails, _ = _lain(*door, "facade")
    assert lies == "facade jamblstripl jambrstripr" and rails == {"l0": SPLIT, "l2": TREE, "r0": SPLIT, "r2": TREE}
    lies, rails, _ = _lain(*_door(.45, .2), "stripr")  # nothing was refused: nothing is held
    assert lies == "facadejamblstripl jambr stripr" and HELD not in rails.values()


def _slots(slot=-.02):
    """A strip between two walls. Each wall goes on behind a slot half as wide as the strip. The slot of the first wall ends at
    slot; where that is wide, a flap of the wall, a patch of its own, fills it up to there."""
    rails = ((-.1, 0., 2.1), (-.1 * (1. - sqrt(.5)), .1 * (1. - sqrt(.5)), 2.05), (0., .1, 2.))
    points = {f"s{i}{end}": (x, y, z if end else 0.) for i, (x, y, z) in enumerate(rails) for end in ("", "t")}
    points.update({f"a{i}": (x, 0., z) for i, (x, z) in enumerate(((slot, 2.1), (slot, 0.), (3., 0.), (3., 3.), (-3., 3.), (-3., 0.)))})
    points.update({f"b{i}": (0., y, z) for i, (y, z) in enumerate(((3., 0.), (3., 3.), (-3., 3.), (-3., 0.), (.02, 0.), (.02, 2.)))})
    faces = {"strip_0": ("s0", "s1", "s1t", "s0t"), "strip_1": ("s1", "s2", "s2t", "s1t"),
             "walla": ("s0", "s0t", *(f"a{i}" for i in range(6))), "wallb": ("s2", *(f"b{i}" for i in range(6)), "s2t")}
    seams = [("s0", "s0t"), ("s2", "s2t")]
    if slot > 0.:
        points.update(f0=(.01, 0., 0.), f1=(.01, 0., 2.1))
        faces["flap"] = ("f0", "a1", "a0", "f1")
        seams.append(("a0", "a1"))
    return _mesh("slots", points, faces, seams), dict(
        strips=(frozenset(("strip_0", "strip_1")),), junctions=(), contacts=(), authored_faces=frozenset(("strip_0", "strip_1")),
        rails=(("OPEN", ("e_s0_s0t",), ("e_s2_s2t",), ("e_s0_s1", "e_s1_s2"), ("e_s0t_s1t", "e_s1t_s2t")),))


def test_a_strip_without_room_on_both_sides_lies_apart_by_name_with_the_word_and_without():
    """On either of the walls it would cover the wall."""
    source, roles = _slots()
    context, _ = _bound(source, roles)
    assert [t.layout for t in context.feature_snapshot.transitions] == ["PARALLEL_RAILS"]
    lies, rails, notes = _lain(source, roles)
    assert lies == "strip walla wallb" and rails == {"s0": OVERLAP, "s2": OVERLAP}
    assert notes == ("BEVEL_JOIN_APART patch:seed:strip_0 chain:e_s0_s0t OVERLAP would overlap the island "
                     "chain:e_s2_s2t OVERLAP would overlap the island",)
    lies, rails, notes = _lain(source, roles, "walla")
    assert lies == "strip walla wallb" and rails == {"s0": SPLIT, "s2": HELD}
    assert "BEVEL_JOIN_APART_BY_USER patch:seed:strip_0 chain:e_s2_s2t CUT_BEFORE_DETACH" in notes


@pytest.mark.parametrize("taper", [0., .05])
def test_a_strip_that_lies_apart_is_unrolled_by_its_role_and_a_wall_by_its_own_lines(taper):
    """Both ends are cut at an angle, so no end tells the strip its frame. Only the strip by role keeps one of the plan."""
    source, roles = make_mitred_walls(_corner(90.), closed=False, top=(2., .2, .1), foot=(0., .5, 0.))
    source = _tapered(source, taper)
    plan = _plan(_word(source, {f: 1 for f in source.faces if f.startswith("strip")}), roles)
    strip, = [q for q in plan.topology.assembly.islands if q.frame]
    assert strip.patch_ids == ("patch:seed:strip1_0_0",) and len(_quilts(plan)) == 3
    result, _ = solve_quilts(plan, structural_rows=True)
    pins = {v.source_vertex_id: v.uv for v in result.vertices if v.patch_id in strip.patch_ids}
    for rail in roles["rails"][0][1:3]:  # one of them stands along an axis with its own length, the other may lean
        ends = {v for e in rail for v in source.edges[e].vertex_ids}
        if ends <= set(pins):
            (a, b), at = (pins[v] for v in ends), [source.vertices[v].position for v in ends]
            assert min(abs(a[0] - b[0]), abs(a[1] - b[1])) < 1e-9 and dist(a, b) == pytest.approx(dist(*at))
            break
    else:
        raise AssertionError(pins)


def test_a_strip_that_is_read_by_its_form_alone_keeps_no_frame_when_it_lies_apart():
    """The same strip with square ends, without its role and with it."""
    source, roles = make_mitred_walls(_corner(90.), closed=False, top=(2., 0., 0.))
    source = _word(source, {f: 1 for f in source.faces if f.startswith("strip")})
    alone = _planned(run_pass_3_filters(run_pass_2_features(run_pass_1_relations(run_pass_0(source)), FeatureOptions()), FilterOptions(UP)))
    for plan, origin in ((alone, "GEOMETRY"), (_plan(source, roles), "BEVEL")):
        assert [t.origin for t in plan.structure.transitions] == [origin] and len(_quilts(plan)) == 3
        assert any(q.frame for q in plan.topology.assembly.islands) is (origin == "BEVEL")


def test_a_strip_that_lay_apart_stays_apart_beside_the_word():
    """Detach of the flap frees the place in the first wall. The strip does not move into it: the word only takes stitches away,
    and Attach gives the map back."""
    lies, rails, _ = _lain(*_slots(.3))
    assert lies == "flapwalla strip wallb" and rails == {"a0": TREE, "s0": OVERLAP, "s2": OVERLAP}
    lies, rails, notes = _lain(*_slots(.3), "flap")
    assert lies == "flap strip walla wallb" and rails == {"a0": SPLIT, "s0": HELD, "s2": HELD}
    note, = (n for n in notes if n.startswith("BEVEL_JOIN_APART"))
    assert note.startswith("BEVEL_JOIN_APART patch:seed:strip_0 ") and note.count("CUT_BEFORE_DETACH") == 2


def _decisions(plan):
    return {d.chain_id: d for d in plan.topology.assembly.decisions}


def _pinched(first, second, cut=False, fold=False, swap=False):
    """Two walls and a strip of two faces between them. The middle of each rail is moved into its wall: there the angles
    of the strip and of the wall no longer make a full turn. `cut` parts the second wall, so its rail is two Chains. `fold` turns
    the upper part of it on the rail and brings it down past the lower one: flat, there is room for one of them. `swap`: the
    two ends of the second rail exchange their names."""
    points = {f"a{i}": (-.1 - first * (i == 1), 0., float(i)) for i in range(3)}
    points.update({f"b{i}": (0., .1 + second * (i == 1), float(i)) for i in range(3)})
    points.update({f"c{i}": (-3., 0., float(i)) for i in (0, 2)} | {f"d{i}": (0., 3., float(i)) for i in range(3)})
    faces = {"strip_0": ("a0", "b0", "b1", "a1"), "strip_1": ("a1", "b1", "b2", "a2"), "walla": ("a0", "a1", "a2", "c2", "c0"),
             "wallb_0": ("b0", "d0", "d1", "b1"), "wallb_1": ("b1", "d1", "d2", "b2")}
    rails = [[(f"{n}{i}", f"{n}{i + 1}") for i in (0, 1)] for n in "ab"]
    if fold:
        points.update({f"g{i}": (r * .5, .1 + r * sqrt(.75), z) for i, (r, z) in enumerate(((1., 1.), (1., .5), (3., .5), (3., 2.)))})
        faces["wallb_1"] = ("b1", "g0", "g1", "g2", "g3", "b2")
    name = {"b0": "b2", "b2": "b0"} if swap else {}
    points = {name.get(p, p): place for p, place in points.items()}
    faces = {f: tuple(name.get(p, p) for p in corners) for f, corners in faces.items()}
    rails = [[(name.get(p, p), name.get(q, q)) for p, q in rail] for rail in rails]
    source = _mesh("pinched", points, faces, sum(rails, []) + [("b1", "d1")] * (cut and not fold))
    strip, ends = frozenset(("strip_0", "strip_1")), [("a0", rails[1][0][0]), ("a2", rails[1][1][1])]
    return source, dict(strips=(strip,), junctions=(), contacts=(), authored_faces=strip, rails=(
        ("OPEN", *(tuple("e_{}_{}".format(*sorted(pair)) for pair in rail) for rail in (*rails, ends[:1], ends[1:]))),))


def test_a_strip_lies_apart_where_the_angles_of_both_walls_refuse_it():
    plan = _plan(*_pinched(.02, 0.))
    assert _walls(_quilts(plan)) == "stripwallb walla" and not _apart(plan)
    with patch.object(quilt_plan, "build_islands", wraps=build_islands) as built:
        plan = _plan(*_pinched(.02, .02))
    assert [call.kwargs["spare"] for call in built.call_args_list] == [[]]  # the plan joins both: there is no other rail
    note, = _apart(plan)
    assert _walls(_quilts(plan)) == "strip walla wallb" and note.startswith("BEVEL_JOIN_APART patch:seed:strip_0 ")
    assert note.count("GATE angle defect exceeds stitch limit") == 2


@pytest.mark.parametrize("cut", [False, True], ids=("one Chain", "two Chains"))
def test_a_strip_refused_by_its_floor_goes_to_its_wall_unless_the_artist_cut_it_there(cut):
    """The first wall is a floor here: the plan joins the strip to it alone. The other rail is tried when that one is lost."""
    floor = (0., 1., 0.)
    plan = _plan(*_pinched(0., 0., cut), up=floor)
    assert [q for q in _walls(_quilts(plan)).split() if "strip" in q] == ["stripwalla"] and not _apart(plan)
    source, roles = _pinched(.02, 0., cut)
    plan = _plan(source, roles, up=floor)
    first, other = ({r.use.chain_id for r in rail} for rail in (plan.binding.strips[0].rail_a, plan.binding.strips[0].rail_b))
    sewn = {k for k, d in _decisions(plan).items() if d.accepted}
    assert other <= sewn and first.isdisjoint(sewn) and len(other) == 1 + cut and not _apart(plan)
    plan = _plan(_word(source, {"wallb_0": 1, "wallb_1": 1}), roles, up=floor)
    note, = _apart(plan)
    assert note.startswith("BEVEL_JOIN_APART_BY_USER patch:seed:strip_0 ")
    assert {_decisions(plan)[k].outcome for k in other} == {SPLIT}


def test_of_two_chains_of_the_other_rail_the_seams_and_not_the_names_say_which_is_sewn_first():
    """There is room for one of them."""
    seen = []
    for swap in (False, True):
        plan = _plan(*_pinched(.02, 0., True, fold=True, swap=swap), up=(0., 1., 0.))
        other = sorted(r.use.chain_id for r in plan.binding.strips[0].rail_b)
        assert Counter(_decisions(plan)[k].outcome for k in other) == {TREE: 1, OVERLAP: 1}
        assert [note.split()[0] for note in _apart(plan)] == ["BEVEL_JOIN_PARTIAL_RAIL"]
        seen.append([f for quilt in _quilts(plan) for f in sorted(quilt) if "strip_0" in quilt])
    assert seen[0] == seen[1]


def test_the_seams_and_not_the_strips_say_which_other_rail_is_tried_first():
    """Both strips lose their jambs. The door is too narrow for two: one of them goes to the facade."""
    source, roles = _door(.05, .2)
    context, _ = _bound(source, roles)
    seams = {a.chain_id.split("_")[1]: a for a in context.relation_snapshot.patch_adjacencies.values()}
    said = tuple(SeamDirective(a.chain_id, a.first_patch_id, a.second_patch_id,
                               SeamDirectiveKind.JOIN if name[1] == "2" else SeamDirectiveKind.SPLIT, "TEST") for name, a in seams.items())
    context = replace(context, filter_snapshot=replace(context.filter_snapshot, directives=said))
    pairs = [({seams[f"{n}2"].chain_id}, {seams[f"{n}0"].chain_id}) for n in "lr"]
    lost, seen = {seams["l2"].chain_id, seams["r2"].chain_id}, []
    for spare in (pairs, pairs[::-1]):
        assembly = build_islands(context, *measured(context), transitions=context.feature_snapshot.transitions, kept=lost, spare=spare)
        seen.append({d.chain_id.split("_")[1]: d.outcome for d in assembly.decisions})
        assert len(assembly.decisions) == 4
    assert seen[0] == seen[1] and Counter(seen[0].values()) == {HELD: 2, TREE: 1, OVERLAP: 1}


def _doorway(thick, segments, half=.8, width=.1):
    """A door down to the foot of a thick wall: a facade on each side, two jambs and a lintel, every edge between them a
    bevel of one face or two, and a junction at each of the four upper corners."""
    share, rows = 1. - sqrt(.5), (0, 1, 2) if segments == 2 else (0, 2)
    away, near = {0: width, 1: share * width, 2: 0.}, {0: 0., 1: share * width, 2: width}
    points, faces, seams, strips, rails, contacts, nodes, row_of = {}, {}, [], [], [], [], [], {}

    def add(name, corners, turned):
        faces[name] = tuple(corners)[::-1] if turned else tuple(corners)

    def strip(name, columns, turned, ends):
        """columns: the points of each row from rail to rail, at the start and at the end."""
        start, end = columns
        for i in range(segments):
            add(f"{name}_{i}", (start[i], start[i + 1], end[i + 1], end[i]), turned)
        sides = [[(row[i], row[i + 1]) for i in range(segments)] for row in columns]
        rail = [(start[0], end[0]), (start[-1], end[-1])]
        seams.extend(rail + [pair for side in sides for pair in side])
        for side, node in zip(sides, ends):
            if node:
                contacts.append((len(strips), node, tuple(map(edge, side))))
        rails.append(("OPEN", (edge(rail[0]),), (edge(rail[1]),), *(tuple(map(edge, side)) for side in sides)))
        strips.append(frozenset(f"{name}_{i}" for i in range(segments)))

    def edge(pair):
        return "e_{}_{}".format(*sorted(pair))

    for e in "fk":
        back = e == "k"
        for side, n in ((-1., "l"), (1., "r")):
            at = f"{e}{n}"

            def put(name, x, y, z):
                points[at + name] = (side * x, thick - y if back else y, z)

            put("a", 3., 0., 0.), put("c", 3., 0., 3.)
            for i in rows:
                foot = half + away[i], near[i]
                put(f"{i}", *foot, 0.), put(f"{i}t", *foot, 2. + width * (1 - i))
            put("L", half - width, width, 2.)
            if segments == 2:
                put("u", half, near[1], 2. + away[1]), put("v", half - near[1], width, 2. - away[1])
            upright, over, along = [at + f"{i}t" for i in rows], ["0t", "u", "L"], ["2t", "v", "L"]
            over, along = ([at + x for x in row if x in ("0t", "2t", "L") or segments == 2] for row in (over, along))
            row_of[at] = over, along
            add(f"node{at}", upright + along[1:] + over[-2:0:-1], (side > 0) != back)
            nodes.append(frozenset((f"node{at}",)))
            strip(f"upright{at}", ([at + f"{i}" for i in rows], upright), (side > 0) != back, (None, at))
        add(f"wall{e}", [f"{e}{x}" for x in ("la", "l0", "l0t", "r0t", "r0", "ra", "rc", "lc")], back)
    for e in "fk":
        strip(f"over{e}", (row_of[f"{e}r"][0], row_of[f"{e}l"][0]), e == "f", (f"{e}r", f"{e}l"))
    for n in "lr":
        strip(f"along{n}", (row_of[f"f{n}"][1], row_of[f"k{n}"][1]), n == "l", (f"f{n}", f"k{n}"))
        add(f"jamb{n}", (f"f{n}2", f"k{n}2", f"k{n}2t", f"f{n}2t"), n == "r")
    add("lintel", ("frL", "flL", "klL", "krL"), False)
    order = [next(iter(node))[4:] for node in nodes]
    return _mesh("doorway", points, faces, seams), dict(
        strips=tuple(strips), junctions=tuple(nodes), rails=tuple(rails), authored_faces=frozenset().union(*strips, *nodes),
        contacts=tuple((i, order.index(node), edges) for i, node, edges in contacts))


def _upright(plan):
    """Which walls lie together."""
    found = (" ".join(sorted({f.partition("_")[0] for f in quilt if f.startswith(("wall", "jamb", "lintel"))})) for quilt in _quilts(plan))
    return sorted(filter(None, found))


@pytest.mark.parametrize("thick", [.5, .8])
@pytest.mark.parametrize("segments", [1, 2])
@pytest.mark.parametrize("word", ["", "lintel", "wallf", "wallk", "jambl", "jambr"])
def test_no_strip_beside_the_cut_lies_apart(thick, segments, word):
    """A strip that the user cut from one of its walls has only the other: it lies there before a bridge brings two walls
    together. Two strips do not fit into an inner corner between walls that lie together."""
    source, roles = _doorway(thick, segments)
    plan = _plan(_word(source, {word: 1} if word else {}), roles)
    solve_quilts(plan, structural_rows=True)
    assert min(_rails(plan)) == 1 and not any("BEVEL_JOIN_APART" in note for note in plan.notes)
    assert word in ("", *_upright(plan))
    if word in ("", "lintel"):
        assert _upright(plan) == (["jambl", "jambr", "lintel", "wallf", "wallk"] if word else ["jambl jambr wallk", "lintel", "wallf"])


def _ringed(source, names, rings):
    """These faces of four corners cut into rings inside their border: the same patches of more faces."""
    points, faces = {k: v.position for k, v in source.vertices.items()}, {k: f.vertex_ids for k, f in source.faces.items()}
    for name in names if rings else ():
        row = faces.pop(name)
        middle = [sum(points[v][i] for v in row) / 4 for i in range(3)]
        for ring in range(1, rings + 1):
            inner = tuple(f"{name}q{ring}{i}" for i in range(4))
            points.update({q: tuple(p + (m - p) / (rings + 2) for p, m in zip(points[v], middle)) for q, v in zip(inner, row)})
            faces.update({f"{name}_{ring}{i}": (row[i - 1], row[i], inner[i], inner[i - 1]) for i in range(4)})
            row = inner
        faces[f"{name}_0"] = row
    return _mesh("ringed", points, faces, [source.edges[m.target_id].vertex_ids for m in source.marks])


@pytest.mark.parametrize("rings", [0, 3])
@pytest.mark.parametrize("word", ["wallf", "wallk"])
def test_a_strip_beside_the_cut_wants_clear_room(word, rings):
    """The strip that a wall leaves on a jamb is as high as the door in the other wall. Laid through that door it would
    touch the wall over it, and lie on it wherever the map is not exact. Which of the two has more faces, and so which
    is brought to the other, changes nothing."""
    source, roles = _doorway(.5, 2)
    source = _ringed(source, ("jambl", "jambr"), rings)
    assert _upright(_plan(_word(source, {word: 1}), roles)) == ["jambl", "jambr", "lintel", "wallf", "wallk"]


def _beside(monkeypatch, plan):
    """The rails that each assembly of a plan was told the user's cut leaves to a strip."""
    told, real = [], quilt_plan.build_islands
    monkeypatch.setattr(quilt_plan, "build_islands", lambda *a, **k: told.append(k["beside"]) or real(*a, **k))
    plan()
    return told


def test_only_the_cut_of_the_user_leaves_a_strip_one_rail(monkeypatch):
    """The plan too cuts a strip from one of its walls, where the wall meets a floor or a lintel. That is no cut of the
    user: the order of the seams and the room a strip needs stay as they were."""
    source, roles = _doorway(.5, 2)
    said = _word(source, {"lintel": 1})
    assert _beside(monkeypatch, lambda: _plan(source, roles)) == [{}]
    without, beside = _beside(monkeypatch, lambda: _plan(said, roles))
    assert not without and {patch.split(":")[-1].partition("_")[0]: rails for patch, rails in beside.items()} == {
        "overf": {"chain:e_fl0t_fr0t"}, "overk": {"chain:e_kl0t_kr0t"},
        "alongl": {"chain:e_fl2t_kl2t"}, "alongr": {"chain:e_fr2t_kr2t"}}


def _house_beside_a_tower():
    """The house with an inner corner, and apart from it a square tower with a bevel at one corner and seams at three."""
    (house, first), (tower, second) = make_mitred_walls(), make_mitred_walls(
        ((20., 0.), (22., 0.), (22., 2.)), top=(2., 0., 0.), closed=False)
    points = {k: v.position for k, v in house.vertices.items()}
    points.update({f"t{k}": v.position for k, v in tower.vertices.items()})
    seams = [house.edges[m.target_id].vertex_ids for m in house.marks]
    seams += [tuple(f"t{v}" for v in tower.edges[m.target_id].vertex_ids) for m in tower.marks]
    points.update(tfar0=(20., 2., 0.), tfar1=(20., 2., 2.))
    corners = [("tc2p0z0", "tc2p0z1"), ("tfar0", "tfar1"), ("tc0p0z0", "tc0p0z1")]
    # A ring of equal corners opens at the first in the source: here at one without a bevel.
    faces = {f"twall{i}_0": (a, b, up_b, up_a) for i, ((a, up_a), (b, up_b)) in enumerate(zip(corners, corners[1:]), 2)}
    faces.update({f"t{k}": tuple(f"t{v}" for v in f.vertex_ids) for k, f in tower.faces.items()})
    faces.update({k: f.vertex_ids for k, f in house.faces.items()})

    def named(edges):
        return tuple("e_{}_{}".format(*sorted(f"t{v}" for v in tower.edges[e].vertex_ids)) for e in edges)

    kind, *sides = second["rails"][0]
    strips = first["strips"] + tuple(frozenset(f"t{f}" for f in strip) for strip in second["strips"])
    return _mesh("house_and_tower", points, faces, seams + corners), dict(
        strips=strips, junctions=(), contacts=(), rails=(*first["rails"], (kind, *map(named, sides))),
        authored_faces=frozenset().union(*strips))


def test_a_ring_opens_where_the_plan_opens_it_beside_a_cut_elsewhere():
    """Cut Inner Corners cuts a strip of the house. The seam where the plan opens the tower is sewn after its bridge all
    the same: the tower opens at a corner without a bevel."""
    source, roles = _house_beside_a_tower()
    before, plan = (_plan(source, roles, cut_inner_corners=on) for on in (False, True))
    assert (_rails(before)[3], _rails(plan)[3]) == (2, 1)  # the strip at the inner corner of the house
    for each in (before, plan):
        assert _rails(each)[-1] == 2 and "chain:e_tfar0_tfar1" not in each.topology.stitched_chain_ids
