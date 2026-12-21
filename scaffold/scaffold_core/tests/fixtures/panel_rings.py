"""
Layer: tests fixtures

Rules:
- Rings of panels (G0 DD-55): rigid panels linked only through patches without a frame. A thick rounded
  wall (ends f0 and f85, two curved walls, caps) and its variants; boxes with four or one rounded corners.
- Every patch boundary is a seam. Each face carries the name of its patch.
- No production logic here.
"""

from __future__ import annotations

from math import cos, pi, radians, sin

from scaffold_core.tests.fixtures.quad_ladders import _mesh

# rounded_wall.001 of the user's scene: a quarter arc after a straight run at
# the f0 end; the top of f0 leans along the walls by LEAN.
OUTER, INNER, HEIGHT, RUN_OUTER, RUN_INNER, LEAN, ARC = 3.868, 3.32, 4.354, 1.07, .88, .355, 8


def _lean(p, face, *, scale=None, shift=None, side=None):
    """An end (b0, b1, t1, t0): keep `scale` of its lean along its normal, lean it by `shift`, shear it by `side`."""
    b0, b1, t1, t0 = face
    edge = [x - y for x, y in zip(p[b1], p[b0])]
    edge = [x / sum(e * e for e in edge) ** .5 for x in edge]
    normal = (edge[1], -edge[0], 0.)
    leans = [sum((x - y) * n for x, y, n in zip(p[t], p[b0], normal)) for t in (t0, t1)]
    for t, d in zip((t0, t1), leans):
        move = (-(1 - scale) * d if scale is not None else 0.) + (shift - d if shift is not None else 0.)
        p[t] = tuple(x + move * n + (side or 0.) * e for x, n, e in zip(p[t], normal, edge))
    return sum(leans) / 2


def rounded_wall(variant="rounded", value=None, shift=None):
    """The source and the patch name of every face, in the source order; `shift` moves the whole mesh."""
    p, last = {}, ARC + 1
    for side, radius, run in (("o", OUTER, RUN_OUTER), ("i", INNER, RUN_INNER)):
        plan = [(-radius, -run)] + [(radius * cos(pi - pi / 2 * k / ARC), radius * sin(pi - pi / 2 * k / ARC))
                                    for k in range(last)]
        for k, (x, y) in enumerate(plan):
            p[f"{side}b{k}"], p[f"{side}t{k}"] = (x, y, 0.), (x, y + (LEAN if k == 0 else 0.), HEIGHT)
    f0, f85 = ("ob0", "ib0", "it0", "ot0"), (f"ib{last}", f"ob{last}", f"ot{last}", f"it{last}")
    lean = _lean(p, f0, scale=1.)
    if variant in ("s", "f85norm", "f85side", "rhomb", "trap", "noise", "ramp"):
        _lean(p, f0, scale=value if variant == "s" else 0.)
    if variant in ("f85norm", "both", "split"):  # split: both ends lean, or an end half of a wall is a Transition
        _lean(p, f85, shift=lean)
    if variant in ("f85side", "rhomb"):
        _lean(p, f85, side=abs(lean) if variant == "f85side" else value * HEIGHT)
    if variant == "trap":
        middle = [(a + b) / 2 for a, b in zip(p[f85[2]], p[f85[3]])]
        for t in f85[2:]:
            p[t] = tuple(m + .7 * (x - m) for x, m in zip(p[t], middle))
    if variant == "noise":
        p[f"ot{last - 1}"] = (*p[f"ot{last - 1}"][:2], HEIGHT + .005)
    if variant == "ramp":
        p = {k: (x, y, z and 2. + (y + RUN_OUTER) / (OUTER + RUN_OUTER)) for k, (x, y, z) in p.items()}
    faces, roles = [], []
    for k in range(last):
        faces += [(f"ob{k}", f"ot{k}", f"ot{k + 1}", f"ob{k + 1}"), (f"ib{k}", f"ib{k + 1}", f"it{k + 1}", f"it{k}")]
        roles += ["outer", "inner"]
    rims = [[f"{z}{k}" for k in range(last + 1)] for z in ("ob", "ib", "it", "ot")]
    faces += [f0, f85, (*rims[0], *rims[1][::-1]), (*rims[2], *rims[3][::-1])]
    roles += ["f0", "f85", "bottom", "top"]
    seams = [(a, b) for rim in rims for a, b in zip(rim, rim[1:])]
    seams += [(a, b) for f in (f0, f85) for a, b in zip(f, f[1:] + f[:1])]
    if variant == "split":
        seams.append((f"ob{last // 2}", f"ot{last // 2}"))
    if variant == "rot":
        c, s = cos(radians(37.)), sin(radians(37.))
        p = {k: (x * c - y * s + 50., x * s + y * c - 30., z + 10.) for k, (x, y, z) in p.items()}
    if shift:
        p = {k: tuple(x + d for x, d in zip(v, shift)) for k, v in p.items()}
    return _source(f"rounded_wall_{variant}", p, faces, roles, seams, reverse=variant == "rev")


def box(corners=4, size=4., height=3., radius=.5, segments=4):
    """F1..F4 flat; the first `corners` corners are quarter cylinders Q1.. of triangles (a quad ladder that is a
    clean extrusion would be a Transition and carry a frame)."""
    p, faces, roles, seams, rims = {}, [], [], [], []
    for c in range(4):
        sx, sy = (1, -1, -1, 1)[c], (1, 1, -1, -1)[c]
        steps = range(segments + 1) if c < corners else (None,)
        rims.append([f"c{c}_{k}" for k in range(len(steps))])
        for key, k in zip(rims[-1], steps):
            t = pi / 2 * (c + (k or 0) / segments)
            x, y = ((sx * (size / 2 - radius) + radius * cos(t), sy * (size / 2 - radius) + radius * sin(t))
                    if k is not None else (sx * size / 2, sy * size / 2))
            p[key + "b"], p[key + "t"] = (x, y, 0.), (x, y, height)
    for c, rim in enumerate(rims):
        for a, b in zip(rim, rim[1:]):
            faces += [(a + "b", b + "b", b + "t"), (a + "b", b + "t", a + "t")]
            roles += [f"Q{c + 1}"] * 2
        b = rims[(c + 1) % 4][0]
        faces.append((rim[-1] + "b", b + "b", b + "t", rim[-1] + "t"))
        roles.append(f"F{c + 1}")
        seams += [(rim[-1] + "b", rim[-1] + "t"), (b + "b", b + "t")]
    loop = [k for rim in rims for k in rim]
    faces += [tuple(k + "b" for k in reversed(loop)), tuple(k + "t" for k in loop)]
    roles += ["bottom", "top"]
    seams += [(a + z, b + z) for z in "bt" for a, b in zip(loop, loop[1:] + loop[:1])]
    return _source(f"box{corners}", p, faces, roles, seams)


def hanging_fin(ring, height=3., radius=2.):
    """An upright panel f0 closed by a wall without a frame: a straight run, a half circle of triangles and a
    straight tail, split at the top into w1 and w2 (`ring`: by a flat panel g instead). The flat fin f85 hangs
    under the middle of the tail of w2 on one seam."""
    turns = [(radius, -radius), (radius, -radius / 2)] + [(radius * cos(radians(a)), radius * sin(radians(a)))
                                                          for a in range(0, 181, 15)]
    turns += [(-radius, -radius / 4), (-radius, -3 * radius / 4), (-radius, -radius)]
    if ring:  # g: one flat quad from 60 to 120 degrees
        del turns[7:10]
    cuts = (6, 7) if ring else (8,)  # the profile points where w1 ends and w2 begins
    names = [f"k{i}" for i in range(len(turns))]
    p = {f"{k}{z}": (x, y, h) for k, (x, y) in zip(names, turns) for z, h in (("b", 0.), ("t", height))}
    faces, roles, seams = [], [], []
    for i, (a, b) in enumerate(zip(names, names[1:])):
        role = "w1" if i < cuts[0] else "g" if i < cuts[-1] else "w2"
        if role == "g":
            faces.append((a + "b", b + "b", b + "t", a + "t"))
        else:
            faces += [(a + "b", b + "b", b + "t"), (a + "b", b + "t", a + "t")]
        roles += [role] * (1 if role == "g" else 2)
    faces.append((names[-1] + "b", names[0] + "b", names[0] + "t", names[-1] + "t"))
    roles.append("f0")
    seams += [(names[i] + "b", names[i] + "t") for i in (0, *cuts, len(names) - 1)]
    top, low = names[-3], names[-2]  # the fin hangs under the edge between them
    p[top + "l"], p[low + "l"] = (*turns[-3], -1.), (*turns[-2], -1.)
    faces.append((low + "b", top + "b", top + "l", low + "l"))
    roles.append("f85")
    seams.append((top + "b", low + "b"))
    return _source(f"hanging_fin_{ring}", p, faces, roles, seams)


def figure_eight(height=2., gap=1., radius=2., panels=1):
    """Two rings of upright walls, one over the other, that meet only in the frameless wall X: a D of a flat panel P
    and a half circle of triangles Wa, X, Wb. X runs through both rings and the gap between them; elsewhere the gap
    is open. Each ring holds one panel, P1 below and P2 above (`panels` 2: and a flat panel G from 120 to 150 degrees
    between X and Wb, G1 and G2)."""
    turns = [(radius * cos(radians(a)), radius * sin(radians(a))) for a in range(0, 181, 15)]
    if panels == 2:
        del turns[9]
    levels = (0., height, height + gap, 2 * height + gap)
    p = {f"k{i}_{z}": (x, y, h) for i, (x, y) in enumerate(turns) for z, h in enumerate(levels)}
    faces, roles, seams = [], [], []
    for ring, (low, high) in enumerate(((0, 1), (2, 3)), 1):
        for i in range(len(turns) - 1):
            role = f"Wa{ring}" if i < 4 else "X" if i < 8 else f"G{ring}" if i == 8 and panels == 2 else f"Wb{ring}"
            spans = ((0, 1), (1, 2), (2, 3)) if role == "X" and ring == 1 else () if role == "X" else ((low, high),)
            for a, b in spans:
                if role[0] == "G":
                    faces.append((f"k{i}_{a}", f"k{i + 1}_{a}", f"k{i + 1}_{b}", f"k{i}_{b}"))
                    roles.append(role)
                    continue
                faces += [(f"k{i}_{a}", f"k{i + 1}_{a}", f"k{i + 1}_{b}"), (f"k{i}_{a}", f"k{i + 1}_{b}", f"k{i}_{b}")]
                roles += [role] * 2
        last = len(turns) - 1
        faces.append((f"k{last}_{low}", f"k0_{low}", f"k0_{high}", f"k{last}_{high}"))
        roles.append(f"P{ring}")
        seams += [(f"k{i}_{low}", f"k{i}_{high}") for i in (0, 4, 8, *(9,) * (panels == 2), last)]
    return _source("figure_eight" + "_2" * (panels == 2), p, faces, roles, seams)


def _source(name, points, faces, roles, seams, reverse=False):
    if reverse:
        points, faces, roles = dict(reversed(points.items())), [f[1:] + f[:1] for f in faces[::-1]], roles[::-1]
    rename = {k: f"v{i}" for i, k in enumerate(points)}
    source = _mesh(name, {rename[k]: v for k, v in points.items()}, [tuple(rename[v] for v in f) for f in faces],
                   tuple((rename[a], rename[b]) for a, b in seams))
    return source, {f"f{i}": role for i, role in enumerate(roles)}
