use super::super::{analyze, Input, Report};
use super::*;

fn mesh(coords: Vec<Point>, faces: Vec<Vec<usize>>) -> Mesh {
    let mut table = BTreeMap::<Edge, Vec<usize>>::new();
    for (f, cycle) in faces.iter().enumerate() {
        for e in edges(cycle) {
            table.entry(e).or_default().push(f);
        }
    }
    let ids = table.keys().enumerate().map(|(i, &e)| (e, i)).collect();
    Mesh {
        coords,
        hidden: vec![false; faces.len()],
        seams: vec![],
        faces,
        table,
        ids,
    }
}

fn extrusion(profile: &[[f64; 2]], closed: bool) -> Mesh {
    let coords = profile
        .iter()
        .flat_map(|&[x, y]| [[x, y, 0.0], [x, y, 2.0]])
        .collect();
    let n = profile.len();
    let mut faces = Vec::new();
    for i in 0..if closed { n } else { n - 1 } {
        let a = i * 2;
        let b = ((i + 1) % n) * 2;
        faces.push(vec![a, b, b + 1, a + 1]);
    }
    if closed {
        faces.push((0..n).rev().map(|i| 2 * i).collect());
        faces.push((0..n).map(|i| 2 * i + 1).collect());
    }
    mesh(coords, faces)
}

fn corner(segments: usize, panel: f64) -> Mesh {
    let r = 0.04;
    let mut points = vec![[-1.0, 0.0]];
    for s in 0..=segments {
        let a = std::f64::consts::FRAC_PI_2 * s as f64 / segments as f64;
        points.push([r * (a.sin() - 1.0), r * (1.0 - a.cos())]);
    }
    let y = r + panel;
    let top = y + 0.5 * 3.0f64.sqrt();
    points.extend([[0.0, y], [-0.5, top], [-1.0, top]]);
    extrusion(&points, true)
}

type Steps = Vec<(f64, f64)>;

/// The chords of Blender's bevel on a corner of `corner` degrees: a quarter of a circle
/// carried onto the setbacks `a` and `b`, so an ellipse where they differ. Direction, length.
fn chords(a: f64, b: f64, corner: f64, segments: usize) -> Steps {
    let (s, c) = corner.to_radians().sin_cos();
    let point = |i: usize| {
        let q = std::f64::consts::FRAC_PI_2 * i as f64 / segments as f64;
        let (u, v) = (a * q.sin(), b * (1.0 - q.cos()));
        [u + v * c, v * s]
    };
    (0..segments)
        .map(|i| {
            let ([x, y], [z, w]) = (point(i), point(i + 1));
            ((w - y).atan2(z - x).to_degrees(), (z - x).hypot(w - y))
        })
        .collect()
}

/// A closed prism on the steps, the first and the last of them being the supports.
fn prism(steps: &[(f64, f64)]) -> Mesh {
    let mut points = vec![[0.0, 0.0]];
    for &(degrees, length) in steps {
        let [x, y] = points[points.len() - 1];
        let (s, c) = degrees.to_radians().sin_cos();
        points.push([x + length * c, y + length * s]);
    }
    extrusion(&points, true)
}

/// As it stands, turned by 37 degrees about a slanted axis, moved by 60 m, twice as large.
fn poses(m: &Mesh) -> [(&'static str, Mesh, f64); 4] {
    let (s, c) = 37_f64.to_radians().sin_cos();
    let turn = |[x, y, z]: Point| {
        let [x, y] = [x * c - y * s, x * s + y * c];
        [x, y * c - z * s, y * s + z * c]
    };
    let posed = |f: &dyn Fn(Point) -> Point| {
        mesh(m.coords.iter().map(|&p| f(p)).collect(), m.faces.clone())
    };
    [
        ("stands", posed(&|p| p), 1.0),
        ("turned", posed(&turn), 1.0),
        ("moved", posed(&|p| p.map(|v| v + 60.0)), 1.0),
        ("doubled", posed(&|p| p.map(|v| 2.0 * v)), 2.0),
    ]
}

/// The strip of the profile in every pose, from both ends and with either winding.
fn assert_strip(steps: &[(f64, f64)], wanted: &[usize], what: &str) {
    let last = steps.len() - 1;
    let back = |&(d, l): &(f64, f64)| (steps[last].0 - d, l);
    let back = steps.iter().rev().map(back).collect::<Vec<_>>();
    for (steps, wanted) in [
        (steps, wanted.iter().copied().collect::<BTreeSet<_>>()),
        (&back[..], wanted.iter().map(|&i| last - i).collect()),
    ] {
        for (pose, mut m, scale) in poses(&prism(steps)) {
            for _ in 0..2 {
                let found = detect(&m, 0.25 * scale, None);
                assert_eq!(found.strip, wanted, "{what}, {pose}");
                assert!(found.node.is_empty());
                m.faces.iter_mut().for_each(|cycle| cycle.reverse());
            }
        }
    }
}

#[test]
fn a_wide_end_face_that_keeps_turning_is_not_a_segment_and_one_that_flattens_is() {
    // A chamfer of 0.06 beside a face twice as wide. At 80 degrees the two are read as an
    // ellipse, as before: 5 mm off one. It is by shares of the setbacks: in metres the narrow
    // chord alone misses by less.
    for (tilt, bevel, trimmed) in [(60.0, &[1][..], 1), (80.0, &[1, 2][..], 0)] {
        let steps = [(0.0, 0.8), (45.0, 0.06), (tilt, 0.12), (90.0, 0.8)];
        assert_strip(&steps, bevel, &format!("{tilt} degrees"));
        let events = detect(&prism(&steps), 0.25, None).events;
        let uneven = events.get("BEVEL_ROW_UNEVEN_FACE").copied();
        assert_eq!(uneven.unwrap_or(0), trimmed);
    }
}

#[test]
fn a_sloped_sill_is_no_segment_of_the_bevel_below_it() {
    // A wall, its bevel and the sill of a window, sloped to the outside.
    // The setbacks of the bevel differ by a tenth: an exact arc stands out without the rule.
    for segments in [1, 2, 3, 5] {
        for (tilt, sill) in [(7.0, 0.2), (10.0, 0.2), (15.0, 0.2), (25.0, 0.1)] {
            let bevel = chords(0.033, 0.03, 90.0 - tilt, segments);
            let mut steps = vec![(0.0, 0.3), (tilt, sill)];
            steps.extend(bevel.iter().map(|&(d, l)| (d + tilt, l)));
            steps.push((90.0, 1.0));
            let wanted = (2..2 + segments).collect::<Vec<_>>();
            let what = format!("{segments} segments, {tilt} degrees");
            assert_strip(&steps, &wanted, &what);
        }
    }
}

#[test]
fn two_rows_equally_far_from_a_bevel_are_told_apart_by_what_is_left_of_them() {
    // Either row misses the symmetric profile by 0.15 of a setback: no constant parts them.
    let bevel = [(0.0, 0.8), (45.0, 0.06), (75.0, 0.12), (90.0, 0.8)];
    assert_strip(&bevel, &[1, 2], "a bevel");
    let sill = [(0.0, 0.3), (7.0, 0.09), (47.0, 0.0295), (90.0, 1.0)];
    assert_strip(&sill, &[2], "a chamfer below a sill");
}

#[test]
fn an_elliptic_bevel_keeps_its_wide_outer_face() {
    // One setback up to 4 times the other: the outer chord is as wide and as flat as a sill.
    let mut wide = 0;
    for segments in [2, 3, 5] {
        for corner in [60.0, 90.0, 120.0] {
            for ratio in [1.0, 2.0, 4.0] {
                let bevel = chords(0.03 * ratio, 0.03, corner, segments);
                let uneven = bevel[1..].iter().all(|c| bevel[0].1 >= 1.75 * c.1);
                wide += usize::from(uneven);
                let steps = [&[(0.0, 1.0)][..], &bevel, &[(corner, 1.0)]].concat();
                let wanted = (1..=segments).collect::<Vec<_>>();
                let what = format!("{segments} segments, {corner} degrees, 1 : {ratio}");
                assert_strip(&steps, &wanted, &what);
            }
        }
    }
    assert!(wide >= 4, "{wide} profiles have a wide outer face");
}

#[test]
fn exclude_a_narrow_reveal_on_either_end_of_a_tangent_profile() {
    for segments in [1, 2, 3, 4] {
        for panel in [0.02, 0.08, 0.15, 0.3] {
            let mut shape = corner(segments, panel);
            let wanted = (1..=segments).collect::<BTreeSet<_>>();
            for _ in 0..2 {
                let found = detect(&shape, 0.25, None);
                assert_eq!(found.strip, wanted, "segments {segments} panel {panel}");
                assert!(found.node.is_empty());
                for seed in 1..=segments {
                    assert_eq!(detect(&shape, 0.25, Some(&[seed])).strip, wanted);
                }
                // Changing the winding reverses the signed turn.
                for cycle in &mut shape.faces {
                    cycle.reverse();
                }
            }
        }
    }
}

#[test]
fn open_single_segment_is_an_owner_decision() {
    let m = extrusion(&[[-1.0, 0.0], [-0.04, 0.0], [0.0, 0.04], [0.0, 1.0]], false);
    let guess = detect(&m, 0.25, None);
    assert!(guess.node.is_empty() && guess.strip.is_empty());
    assert_eq!(guess.ambiguous, BTreeSet::from([1]));
    assert_eq!(guess.events["BEVEL_OPEN_PROFILE_AMBIGUOUS"], 1);
    assert_eq!(detect(&m, 0.25, Some(&[1])).strip, BTreeSet::from([1]));
    assert!(detect(&m, 0.25, Some(&[0])).strip.is_empty());
}

#[test]
fn support_can_be_hidden_while_a_hidden_segment_interrupts_growth() {
    let mut m = corner(3, 0.08);
    m.hidden[0] = true;
    assert_eq!(detect(&m, 0.25, None).strip, BTreeSet::from([1, 2, 3]));
    m.hidden[2] = true;
    assert_eq!(detect(&m, 0.25, Some(&[1])).strip, BTreeSet::from([1]));
    assert!(detect(&m, 0.25, Some(&[2])).strip.is_empty());
}

#[test]
fn non_manifold_rails_are_not_crossed() {
    let m = corner(1, 0.08);
    let mut faces = m.faces;
    faces.push(vec![2, 3, 7]);
    let m = mesh(m.coords, faces);
    assert!(!detect(&m, 0.25, None).strip.contains(&1));
    assert!(detect(&m, 0.25, Some(&[1])).strip.is_empty());
}

#[test]
fn distant_profiles_keep_independent_width_limits() {
    let mut m = corner(3, 0.08);
    let n = corner(1, 0.08);
    let shift = m.coords.len();
    let wide = m.faces.len() + 1;
    m.coords.extend(
        n.coords
            .iter()
            .map(|&[x, y, z]| [20.0 * x + 50.0, 20.0 * y, 20.0 * z]),
    );
    m.faces.extend(
        n.faces
            .into_iter()
            .map(|face| face.into_iter().map(|v| v + shift).collect::<Vec<_>>()),
    );
    let m = mesh(m.coords, m.faces);
    let narrow_only = detect(&m, 0.25, Some(&[1]));
    let wide_only = detect(&m, 0.25, Some(&[wide]));
    assert_eq!(narrow_only.strip, BTreeSet::from([1, 2, 3]));
    assert_eq!(wide_only.strip, BTreeSet::from([wide]));
    for pair in [[1, wide], [wide, 1]] {
        let combined = detect(&m, 0.25, Some(&pair));
        assert_eq!(combined.strip, &narrow_only.strip | &wide_only.strip);
        assert!(combined.node.is_empty());
    }
}

#[test]
fn symmetric_middle_of_a_curved_wall_has_no_isolated_setbacks() {
    // Equal-length chords, mirrored turn sequence in the middle, but both
    // outer faces continue the bend. A plain pick cannot prove a wide bevel.
    let mut points = vec![[0., 0.]];
    let mut heading = 0_f64;
    for turn in [0., 4.6, 8.5, 11., 12., 12., 11., 8.5, 6.5] {
        heading += turn;
        let [x, y] = *points.last().unwrap();
        let (s, c) = heading.to_radians().sin_cos();
        points.push([x + 0.56 * c, y + 0.56 * s]);
    }
    let wall = extrusion(&points, false);
    let g = Geometry::new(&wall);
    let p = &g.profiles[g.profile_of[&4]];
    assert_eq!(p.row.faces, [2, 3, 4, 5, 6]);
    assert!(p.continuous_wall);
    let m = corner(3, 0.08);
    let g = Geometry::new(&m);
    assert!(!g.profiles[g.profile_of[&2]].continuous_wall);
}

#[test]
fn a_closed_cylinder_cannot_be_a_row() {
    let points = (0..32)
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / 32.0;
            [a.cos(), a.sin()]
        })
        .collect::<Vec<_>>();
    let m = extrusion(&points, true);
    let found = detect(&m, 0.25, None);
    assert!(found.strip.is_empty() && found.node.is_empty());
    assert_eq!(found.events["BEVEL_ROW_WRAPS"], 1);
}

#[test]
fn clamped_support_restores_a_whole_short_column() {
    let m = extrusion(
        &[
            [-1.0, 0.0],
            [-0.04, 0.0],
            [-0.04, 0.0],
            [-0.02, 0.005],
            [-0.005, 0.02],
            [0.0, 0.04],
            [0.0, 1.0],
        ],
        false,
    );
    let g = Geometry::new(&m);
    assert!(g.normal[1].is_none());
    let mut result = Detection {
        node: BTreeSet::from([2, 3, 4]),
        ..Detection::default()
    };
    restore_clamped_strips(&g, &mut result);
    assert_eq!(result.strip, BTreeSet::from([2, 3, 4]));
    assert!(result.node.is_empty());
    assert_eq!(result.events["BEVEL_STRIP_CLAMPED_SUPPORT"], 3);
}

#[test]
fn short_or_tapered_end_requires_an_existing_strip_at_the_same_scale() {
    for (end, x, y, event) in [
        (1.16, 0.1, 0.1, "BEVEL_ROW_SHORT_STRIP"),
        (1.3, 0.05, 0.1, "BEVEL_FACE_TAPERED"),
        (2.0, 0.1, 0.3, "BEVEL_END_PIECE_WIDER"),
    ] {
        let section = |z, x, y| [[1.0, 0.0, z], [x, 0.0, z], [0.0, y, z], [0.0, 1.0, z]];
        let coords = [
            section(0.0, 0.1, 0.1),
            section(1.0, 0.1, 0.1),
            section(end, x, y),
        ]
        .concat();
        let faces = [0, 4]
            .into_iter()
            .flat_map(|i| (i..i + 3).map(|j| vec![j, j + 4, j + 5, j + 1]))
            .collect();
        let m = mesh(coords, faces);
        let found = detect(&m, 0.25, None);
        let wanted = if event == "BEVEL_END_PIECE_WIDER" {
            BTreeSet::from([1])
        } else {
            BTreeSet::from([1, 4])
        };
        assert_eq!(found.strip, wanted, "{event}");
        assert_eq!(found.events[event], 1);
        assert!(found.node.is_empty());
    }
}

#[test]
fn a_flat_inset_and_a_returning_ledge_do_not_make_a_bevel() {
    for (profile, event) in [
        (
            [[-1.0, 0.0], [0.0, 0.0], [0.05, 0.0], [1.0, 0.0]],
            "BEVEL_ROW_TRIMMED_FLAT_END",
        ),
        (
            [[-1.0, 0.0], [0.0, 0.0], [0.0, 0.1], [-1.0, 0.1]],
            "BEVEL_ROW_REJECTED",
        ),
    ] {
        let m = extrusion(&profile, false);
        let found = detect(&m, 0.25, None);
        assert!(found.strip.is_empty() && found.ambiguous.is_empty());
        assert_eq!(found.events[event], 1);
    }
}

#[test]
fn inverse_profile_is_atomic_under_the_search_limit_and_seams_are_optional() {
    let mut m = corner(6, 0.02);
    let wanted = (1..=6).collect::<BTreeSet<_>>();
    for outer in [false, true] {
        m.seams = vec![0; m.ids.len()];
        m.seams[m.ids[&edge(2, 3)]] = u8::from(outer);
        m.seams[m.ids[&edge(6, 7)]] = 1;
        let full = detect(&m, 0.04, None);
        assert_eq!(full.strip, wanted);
        assert_eq!(full.events.contains_key("BEVEL_PROFILE_SEAM_HINT"), outer);
        let small = detect(&m, 0.03, None);
        assert!(small.strip.is_empty());
        assert_eq!(small.events["BEVEL_PROFILE_OVER_WIDTH"], 1);
        for seed in 1..=6 {
            assert_eq!(detect(&m, 0.03, Some(&[seed])).strip, wanted);
        }
    }
}

#[test]
fn ordinary_subdivisions_of_a_sharp_corner_are_not_a_fillet() {
    let m = extrusion(
        &[[-1., 0.], [-0.1, 0.], [0., 0.], [0., 0.1], [0., 1.]],
        false,
    );
    assert!(detect(&m, 0.25, None).strip.is_empty());
    assert!(detect(&m, 0.25, Some(&[1])).strip.is_empty());
}

#[test]
fn grow_uses_band_units_for_its_local_limit_even_at_an_acute_corner() {
    let bend = 168_f64.to_radians();
    let mut points = vec![[-1., 0.]];
    for i in 0..=6 {
        let a = bend * i as f64 / 6.;
        points.push([0.02 * a.sin(), 0.02 * (1. - a.cos())]);
    }
    let &[x, y] = points.last().unwrap();
    points.push([x + bend.cos(), y + bend.sin()]);
    let m = extrusion(&points, false);
    let want = (1..=6).collect::<BTreeSet<_>>();
    assert_eq!(detect(&m, 0.25, None).strip, want);
    assert_eq!(detect(&m, 0.01, Some(&[4])).strip, want);
}

#[test]
fn a_uniform_wall_does_not_split_into_single_chamfers() {
    let points = (0..=9)
        .map(|i| {
            let a = (i as f64 * 6.).to_radians();
            [a.cos(), a.sin()]
        })
        .collect::<Vec<_>>();
    let m = extrusion(&points, false);
    for limit in [0.15, 1.] {
        let d = detect(&m, limit, None);
        assert!(d.strip.is_empty() && d.node.is_empty());
        assert_eq!(d.events["BEVEL_CONTINUOUS_ARC"], 1);
    }
    assert!(detect(&m, 1., Some(&[3])).strip.is_empty());
}

/// A convex solid, each edge bevelled by one segment. `setback` says how far from edge `e`
/// face `f` ends. The faces of the solid come first, then its strips, then its junctions.
struct Bevelled {
    mesh: Mesh,
    strip: BTreeSet<usize>,
    node: BTreeSet<usize>,
    /// The strip of each edge of the solid.
    of: BTreeMap<Edge, usize>,
}

fn bevelled(
    points: &[Point],
    solid: &[Vec<usize>],
    setback: impl Fn(Edge, usize) -> f64,
) -> Bevelled {
    let mut coords = Vec::new();
    let mut id = BTreeMap::new();
    let mut side = BTreeMap::new();
    let mut faces = Vec::new();
    for (f, cycle) in solid.iter().enumerate() {
        let n = cycle.len();
        let mut inner = Vec::new();
        for i in 0..n {
            let (before, v, after) = (cycle[(i + n - 1) % n], cycle[i], cycle[(i + 1) % n]);
            let along = |w: usize| unit(sub(points[w], points[v])).unwrap();
            let (a, b) = (along(before), along(after));
            let sine = length(cross(a, b));
            let (from_a, from_b) = (setback(edge(before, v), f), setback(edge(v, after), f));
            id.insert((f, v), coords.len());
            inner.push(coords.len());
            coords.push(std::array::from_fn(|k| {
                points[v][k] + (a[k] * from_b + b[k] * from_a) / sine
            }));
            side.insert((v, after), f);
        }
        faces.push(inner);
    }
    let mut of = BTreeMap::new();
    for (&(a, b), &f) in &side {
        if a < b {
            let g = side[&(b, a)];
            of.insert((a, b), faces.len());
            faces.push(vec![id[&(f, b)], id[&(f, a)], id[&(g, a)], id[&(g, b)]]);
        }
    }
    let first = faces.len();
    for v in 0..points.len() {
        // The face that leaves `v` along an edge follows the one that arrives by it.
        let next = side
            .iter()
            .filter(|(&(a, _), _)| a == v)
            .map(|(&(a, b), &f)| (side[&(b, a)], f))
            .collect::<BTreeMap<_, _>>();
        let start = *next.keys().next().unwrap();
        let mut cycle = vec![id[&(start, v)]];
        let mut f = next[&start];
        while f != start {
            cycle.push(id[&(f, v)]);
            f = next[&f];
        }
        faces.push(cycle);
    }
    Bevelled {
        strip: (solid.len()..first).collect(),
        node: (first..faces.len()).collect(),
        mesh: mesh(coords, faces),
        of,
    }
}

/// A prism of height 2 on a regular base, its corners at distance `radius` from the axis.
fn drum(sides: usize, radius: f64) -> (Vec<Point>, Vec<Vec<usize>>) {
    let points = (0..2 * sides)
        .map(|i| {
            let a = std::f64::consts::TAU * ((i % sides) as f64 + 0.5) / sides as f64;
            let z = if i < sides { -1.0 } else { 1.0 };
            [radius * a.cos(), radius * a.sin(), z]
        })
        .collect();
    let mut solid = vec![(0..sides).rev().collect(), (sides..2 * sides).collect()];
    solid.extend((0..sides).map(|i| {
        let j = (i + 1) % sides;
        vec![i, j, j + sides, i + sides]
    }));
    (points, solid)
}

fn cube(setback: impl Fn(Edge, usize) -> f64) -> Bevelled {
    let (points, solid) = drum(4, 2_f64.sqrt());
    bevelled(&points, &solid, setback)
}

/// Both meshes in one, the second 5 m aside. The number its faces are shifted by.
fn beside(a: &Mesh, b: &Mesh) -> (Mesh, usize) {
    let (v, f) = (a.coords.len(), a.faces.len());
    let aside = b.coords.iter().map(|&[x, y, z]| [x + 5.0, y, z]);
    let moved = b.faces.iter().map(|c| c.iter().map(|i| i + v).collect());
    let coords = a.coords.iter().copied().chain(aside).collect();
    (
        mesh(coords, a.faces.iter().cloned().chain(moved).collect()),
        f,
    )
}

fn shifted(faces: &BTreeSet<usize>, by: usize) -> BTreeSet<usize> {
    faces.iter().map(|f| f + by).collect()
}

#[test]
fn a_bevelled_cube_is_twelve_strips_and_eight_junctions() {
    let c = cube(|_, _| 0.1);
    assert_eq!((c.strip.len(), c.node.len()), (12, 8));
    let found = detect(&c.mesh, 0.25, None);
    assert_eq!((found.strip, found.node), (c.strip, c.node));
    assert!(found.ambiguous.is_empty());
}

#[test]
fn a_seed_grows_the_bevel_of_its_own_cube_and_a_flat_one_grows_nothing() {
    let c = cube(|_, _| 0.1);
    let (m, by) = beside(&c.mesh, &c.mesh);
    let (strip, node) = (shifted(&c.strip, by), shifted(&c.node, by));
    let far = *strip.first().unwrap();
    for seeds in [&[far][..], &[*node.first().unwrap()], &[0, far]] {
        let found = detect(&m, 0.25, Some(seeds));
        assert_eq!((&found.strip, &found.node), (&strip, &node), "{seeds:?}");
    }
    let flat = detect(&m, 0.25, Some(&[0]));
    assert!(flat.strip.is_empty() && flat.node.is_empty());
}

#[test]
fn a_bevel_of_another_offset_beyond_a_junction_is_not_taken() {
    // The upright edges are taken off by 0.1 on both sides, the level ones by 0.02 on the wall.
    let level = |e: Edge| e.0 / 4 == e.1 / 4;
    let c = cube(|e, f| if level(e) && f >= 2 { 0.02 } else { 0.1 });
    let all = detect(&c.mesh, 0.25, None);
    assert_eq!((&all.strip, &all.node), (&c.strip, &c.node));
    let top = (4..8).map(|i| c.of[&edge(i, 4 + (i + 1) % 4)]).collect();
    let ring = detect(&c.mesh, 0.25, Some(&[c.of[&(4, 5)]]));
    assert_eq!(ring.strip, top);
    assert_eq!(ring.node, c.node.iter().copied().skip(4).collect());
    assert_eq!(ring.events["BEVEL_SEED_OFFSET_MISMATCH"], 4);
    let upright = c.of[&(0, 4)];
    let post = detect(&c.mesh, 0.25, Some(&[upright]));
    assert_eq!(post.strip, BTreeSet::from([upright]));
    assert_eq!(post.node.len(), 2);
    assert_eq!(post.events["BEVEL_SEED_OFFSET_MISMATCH"], 4);
}

#[test]
fn one_offset_is_one_bevel_however_its_chords_differ() {
    // The edges of an octagonal post turn by 45 degrees and by 90: chords 0.083 and 0.064.
    let (points, solid) = drum(8, 1.0);
    let c = bevelled(&points, &solid, |_, _| 0.045);
    for seed in [c.of[&(0, 8)], c.of[&(0, 1)]] {
        let found = detect(&c.mesh, 0.25, Some(&[seed]));
        assert_eq!((&found.strip, &found.node), (&c.strip, &c.node));
        assert!(!found.events.contains_key("BEVEL_SEED_OFFSET_MISMATCH"));
    }
}

/// Each junction a fan of three triangles about its middle, `rise` out of its plane.
fn fanned(c: &Bevelled, rise: f64) -> (Mesh, BTreeSet<usize>) {
    let mut coords = c.mesh.coords.clone();
    let mut faces = c.mesh.faces.clone();
    let mut node = BTreeSet::new();
    for &f in &c.node {
        let cycle = faces[f].clone();
        let middle: Point =
            std::array::from_fn(|k| cycle.iter().map(|&v| coords[v][k]).sum::<f64>() / 3.0);
        let out = unit(middle).unwrap();
        let apex = coords.len();
        coords.push(std::array::from_fn(|k| middle[k] + rise * out[k]));
        faces[f] = vec![cycle[0], cycle[1], apex];
        node.extend([f, faces.len(), faces.len() + 1]);
        faces.push(vec![cycle[1], cycle[2], apex]);
        faces.push(vec![cycle[2], cycle[0], apex]);
    }
    (mesh(coords, faces), node)
}

#[test]
fn a_corner_whose_faces_touch_one_strip_each_is_one_junction_unless_it_is_flat() {
    let c = cube(|_, _| 0.1);
    let (m, node) = fanned(&c, 0.01);
    let raised = detect(&m, 0.25, None);
    assert_eq!((&raised.strip, &raised.node), (&c.strip, &node));
    assert_eq!(raised.events["BEVEL_NODE_CLUSTER"], 24);
    let (m, _) = fanned(&c, 0.0);
    let flat = detect(&m, 0.25, None);
    assert_eq!(flat.strip, c.strip);
    assert!(flat.node.is_empty());
    assert_eq!(flat.events["BEVEL_NODE_FLAT_EDGE"], 24);
}

#[test]
fn a_face_between_junctions_is_measured_by_the_smaller_of_them() {
    // The cap of a post, 0.33 across. Two of its neighbours are junctions, no strip is near.
    let post = extrusion(&[[0.0, 0.0], [0.26, 0.0], [0.26, 0.2], [0.0, 0.2]], true);
    let g = Geometry::new(&post);
    let cap = 4;
    for (strip, node, taken) in [
        (vec![], vec![(0, 0.06), (1, 0.09)], false),
        (vec![], vec![(0, 0.09), (1, 0.09)], true),
        (vec![(2, 0.2)], vec![(0, 0.06)], true),
    ] {
        let mut found = Found {
            rows: Vec::new(),
            strip: BTreeMap::from_iter(strip),
            node: BTreeMap::from_iter(node),
            events: Events::new(),
        };
        found.grow_nodes(&g);
        assert_eq!(found.node.contains_key(&cap), taken, "{:?}", found.node);
    }
}

#[test]
fn a_turn_is_signed_by_the_order_of_the_edge_not_by_the_middle_of_the_face() {
    // A wall under the inner corner of an L: the middle of the L lies beyond that edge.
    let coords = [
        [0., 0., 1.],
        [2., 0., 1.],
        [2., 0.6, 1.],
        [0.6, 0.6, 1.],
        [0.6, 2., 1.],
        [0., 2., 1.],
        [0.6, 0.6, 0.],
        [2., 0.6, 0.],
        [0., 0., 0.],
        [2., 0., 0.],
    ];
    let walls = [vec![3, 2, 7, 6], vec![1, 0, 8, 9]];
    let top = vec![0, 1, 2, 3, 4, 5];
    for faces in [
        vec![walls[0].clone(), walls[1].clone(), top.clone()],
        vec![top.clone(), walls[0].clone(), walls[1].clone()],
    ] {
        let m = mesh(coords.to_vec(), faces);
        let g = Geometry::new(&m);
        assert!((g.turns[&(2, 3)] - 90.0).abs() < 1e-9);
        assert!((g.turns[&(0, 1)] - 90.0).abs() < 1e-9);
    }
}

#[test]
fn a_strip_beside_a_face_that_clamp_overlap_collapsed_is_found_through_it() {
    let bevel = chords(0.1, 0.1, 90.0, 2);
    let steps = [(0.0, 0.9), bevel[0], (45.0, 0.0), bevel[1], (90.0, 0.9)];
    let m = prism(&steps);
    assert!(Geometry::new(&m).normal[2].is_none());
    let found = detect(&m, 0.25, None);
    assert_eq!(found.strip, BTreeSet::from([1, 3]));
    assert!(found.node.is_empty());
    assert_eq!(found.events["BEVEL_EDGE_THROUGH_DEGENERATE_FACE"], 2);
}

#[test]
fn a_row_whose_outer_rail_turns_slightly_against_it_stays_whole() {
    let row = [(0.0, 0.05), (30.0, 0.05), (60.0, 0.05)];
    for (floor, whole) in [(6.0, true), (20.0, false)] {
        let steps = [&[(floor, 0.8)][..], &row, &[(90.0, 0.8)]].concat();
        let found = detect(&prism(&steps), 0.25, None);
        assert_eq!(found.strip == BTreeSet::from([1, 2, 3]), whole, "{floor}");
        let counter = found.events.get("BEVEL_ROW_END_COUNTER_TURN").copied();
        assert_eq!(counter.unwrap_or(0), usize::from(whole));
    }
}

#[test]
fn a_row_whose_rails_fan_out_towards_a_corner_stays_whole() {
    // A miter turns the rails by 3 degrees a face: each is parallel to the next, not to all.
    let m = prism(
        &[
            &[(0.0, 0.9)][..],
            &chords(0.1, 0.1, 90.0, 3),
            &[(90.0, 0.9)],
        ]
        .concat(),
    );
    let mut fan = extrusion(&[[0.0; 2]; 6], false);
    for i in 0..6 {
        let a = (3.0 * (i as f64 - 1.0).clamp(0.0, 3.0)).to_radians();
        let [x, y, z] = m.coords[2 * i];
        fan.coords[2 * i] = [x, y, z];
        fan.coords[2 * i + 1] = [x + a.sin(), y, z + a.cos()];
    }
    let found = detect(&fan, 0.25, None);
    assert_eq!(found.strip, BTreeSet::from([1, 2, 3]));
    assert!(!found.events.contains_key("BEVEL_BAND_NOT_PARALLEL"));
}

#[test]
fn a_profile_wider_than_the_limit_is_not_found_in_parts() {
    for segments in [1, 2, 4] {
        let bevel = chords(0.2, 0.2, 90.0, segments);
        let m = prism(&[&[(0.0, 0.8)][..], &bevel, &[(90.0, 0.8)]].concat());
        let wide = detect(&m, 0.5, None);
        assert_eq!(wide.strip, (1..=segments).collect(), "{segments}");
        let narrow = detect(&m, 0.15, None);
        assert!(narrow.strip.is_empty(), "{segments}: {:?}", narrow.strip);
    }
}

/// The whole answer about `selected` faces: roles, chains, borders and cuts.
fn ask(m: &Mesh, mode: &str, selected: &BTreeSet<usize>, strength: &[i32]) -> Report {
    ask_with(m, mode, selected, strength, &BTreeSet::new())
}

/// The same with seams, the edges by their numbers.
fn ask_with(
    m: &Mesh,
    mode: &str,
    selected: &BTreeSet<usize>,
    strength: &[i32],
    seams: &BTreeSet<usize>,
) -> Report {
    let ints = |v: Vec<usize>| v.into_iter().map(|i| i as i32).collect::<Vec<_>>();
    let mut by_id = m.ids.iter().map(|(&e, &i)| (i, e)).collect::<Vec<_>>();
    by_id.sort_unstable();
    let chosen = (0..m.faces.len()).map(|f| u8::from(selected.contains(&f)));
    let sewn = (0..by_id.len()).map(|i| u8::from(seams.contains(&i)));
    let sewn = sewn.collect::<Vec<_>>();
    let input = Input {
        xyz: m.coords.as_flattened(),
        edge_vertices: &ints(by_id.iter().flat_map(|&(_, (a, b))| [a, b]).collect()),
        loops: &ints(m.faces.concat()),
        sizes: &ints(m.faces.iter().map(Vec::len).collect()),
        flags: &chosen.collect::<Vec<_>>(),
        seams: &sewn,
        strength,
        overrides: &[],
    };
    analyze(input, mode, 0.25).unwrap()
}

fn set(rows: &[usize]) -> BTreeSet<usize> {
    rows.iter().copied().collect()
}

/// What Bevel writes with Face Strength All: strong, medium, weak.
fn strength(c: &Bevelled) -> Vec<i32> {
    let mark = |f| match () {
        _ if c.strip.contains(&f) => 0,
        _ if c.node.contains(&f) => -16384,
        _ => 16384,
    };
    (0..c.mesh.faces.len()).map(mark).collect()
}

#[test]
fn the_selected_bevel_of_a_cube_is_one_network_of_borders_and_contacts() {
    let c = cube(|_, _| 0.1);
    let r = ask(&c.mesh, "ROLES", &(&c.strip | &c.node), &[]);
    assert_eq!(
        (set(&r.strips), set(&r.junctions)),
        (c.strip.clone(), c.node.clone())
    );
    assert!(r.unresolved.is_empty() && !r.strength);
    let t = &r.topology;
    assert_eq!(
        (t.chains.len(), t.junctions.len(), t.contacts.len()),
        (12, 8, 24)
    );
    let contacts = t.contacts.iter().flat_map(|c| c.2.clone()).collect();
    assert_eq!((r.boundary.len(), set(&r.cuts)), (24, contacts));
    assert!(r.cuts.iter().all(|e| !r.boundary.contains(e)));
}

#[test]
fn a_single_selected_junction_ends_on_its_whole_boundary() {
    let c = cube(|_, _| 0.1);
    let node = *c.node.first().unwrap();
    let r = ask(&c.mesh, "ROLES", &BTreeSet::from([node]), &[]);
    assert_eq!((r.strips.len(), &r.junctions[..]), (0, &[node][..]));
    let around = edges(&c.mesh.faces[node]).map(|e| c.mesh.ids[&e]).collect();
    assert_eq!(set(&r.boundary), around);
}

#[test]
fn a_selected_face_without_a_profile_is_unresolved_and_the_bevel_is_still_read() {
    let c = cube(|_, _| 0.1);
    let coords = (0..16)
        .map(|i| [(i % 4) as f64, (i / 4) as f64, 0.0])
        .collect();
    let quad = |i: usize| vec![i, i + 1, i + 5, i + 4];
    let quads = (0..9).map(|f| quad(f / 3 * 4 + f % 3)).collect();
    let (m, by) = beside(&c.mesh, &mesh(coords, quads));
    let bevel = &c.strip | &c.node;
    let r = ask(&m, "ROLES", &(&bevel | &BTreeSet::from([by + 4])), &[]);
    assert_eq!(r.unresolved, [by + 4]);
    assert_eq!((set(&r.strips), set(&r.junctions)), (c.strip, c.node));
    let alone = ask(&m, "ROLES", &BTreeSet::from([by + 4]), &[]);
    assert!(alone.strips.is_empty() && alone.junctions.is_empty());
}

#[test]
fn a_strip_beside_a_corner_under_a_noisy_top_is_a_strip() {
    // The corner of a wall. The far corner of the face over the first piece of the strip is
    // lifted: the normal of that whole face leans away, the face is level at the rail.
    for rise in [0.0, 0.25] {
        let (w, a, b, end, low) = (0.1, 0.5, 0.6, 1.3, -1.0);
        let named: [&[Point]; 9] = [
            &[[w, w, 0.], [w, 0., -w], [0., w, -w]],
            &[[w, w, 0.], [a, w, 0.], [a, 0., -w], [w, 0., -w]],
            &[[a, w, 0.], [end, w, 0.], [end, 0., -w], [a, 0., -w]],
            &[[w, w, 0.], [0., w, -w], [0., b, -w], [w, b, 0.]],
            &[[w, 0., -w], [w, 0., low], [0., w, low], [0., w, -w]],
            &[[w, w, 0.], [w, b, 0.], [a, b, rise], [a, w, 0.]],
            &[[a, w, 0.], [a, b, rise], [end, b, 0.], [end, w, 0.]],
            &[
                [w, 0., -w],
                [a, 0., -w],
                [end, 0., -w],
                [end, 0., low],
                [w, 0., low],
            ],
            &[[0., w, -w], [0., w, low], [0., b, low], [0., b, -w]],
        ];
        let mut coords = Vec::<Point>::new();
        let mut faces = Vec::new();
        for face in named {
            let number = |p: &Point| {
                coords.iter().position(|q| q == p).unwrap_or_else(|| {
                    coords.push(*p);
                    coords.len() - 1
                })
            };
            faces.push(face.iter().map(number).collect());
        }
        let m = mesh(coords, faces);
        let r = ask(&m, "ROLES", &(0..5).collect(), &[]);
        assert_eq!(
            (&r.strips[..], &r.junctions[..]),
            (&[1, 2, 3, 4][..], &[0][..]),
            "{rise}"
        );
        assert_eq!(r.topology.chains.len(), 3);
        let corner = edges(&m.faces[0]).map(|e| m.ids[&e]).collect();
        assert_eq!(set(&r.cuts), corner);
        let across = m.ids[&edge(m.faces[2][0], m.faces[2][3])];
        assert!(!r.boundary.contains(&across));
    }
}

#[test]
fn strip_borders_are_both_sides_and_the_open_ends_without_the_inner_edges() {
    let m = prism(
        &[
            &[(0.0, 0.8)][..],
            &chords(0.2, 0.2, 90.0, 4),
            &[(90.0, 0.8)],
        ]
        .concat(),
    );
    let m = mesh(m.coords, m.faces[..6].to_vec());
    let r = ask(&m, "STRIP_BOUNDARIES", &(1..5).collect(), &[]);
    assert_eq!((r.strips.len(), r.boundary.len()), (4, 10));
    assert!((2..5).all(|i| !r.boundary.contains(&m.ids[&(2 * i, 2 * i + 1)])));
}

#[test]
fn face_strength_all_is_exact_where_the_shape_says_nothing() {
    // Every strip is cut into triangles: no quad crosses the bevel, only the marks tell it.
    let mut c = cube(|_, _| 0.1);
    let mut marks = strength(&c);
    let mut faces = c.mesh.faces.clone();
    for f in c.strip.clone() {
        let quad = faces[f].clone();
        faces[f] = quad[..3].to_vec();
        c.strip.insert(faces.len());
        faces.push(vec![quad[0], quad[2], quad[3]]);
        marks.push(0);
    }
    let one = mesh(c.mesh.coords, faces);
    let (m, by) = beside(&one, &one);
    let marks = marks.repeat(2);
    let seed = BTreeSet::from([by + c.strip.first().unwrap()]);
    let grown = ask(&m, "GROW", &seed, &marks);
    assert_eq!(set(&grown.strips), shifted(&c.strip, by));
    assert_eq!(set(&grown.junctions), shifted(&c.node, by));
    assert!(grown.strength);
    let all = ask(&m, "SELECT", &BTreeSet::new(), &marks);
    assert_eq!((all.strips.len(), all.junctions.len()), (48, 16));
    assert!(ask(&m, "SELECT", &BTreeSet::new(), &[]).strips.is_empty());
    let flat = ask(&m, "GROW", &BTreeSet::from([0]), &marks);
    assert!(flat.strips.is_empty() && flat.junctions.is_empty());
    assert_eq!(flat.events["BEVEL_SEED_NOT_BEVEL"], 1);
}

#[test]
fn a_mark_is_said_of_the_faces_it_proves_and_not_of_the_mesh() {
    // A second bevel with Face Strength All makes the first one strong. A joined mesh without
    // marks is all zero. In both the marks of the other bevel are as good as before.
    let c = cube(|_, _| 0.1);
    let (m, by) = beside(&c.mesh, &c.mesh);
    let bevel = &c.strip | &c.node;
    let both = &bevel | &shifted(&bevel, by);
    let marks = strength(&c);
    for other in [16384, 0] {
        let mixed = [marks.clone(), vec![other; by]].concat();
        for (mode, chosen) in [("SELECT", BTreeSet::new()), ("PATCHES", both.clone())] {
            let r = ask(&m, mode, &chosen, &mixed);
            assert_eq!(&set(&r.strips) | &set(&r.junctions), both);
            assert_eq!((set(&r.trusted), r.strength), (bevel.clone(), false));
        }
    }
    let whole = ask(&m, "SELECT", &BTreeSet::new(), &marks.repeat(2));
    assert_eq!((set(&whole.trusted), whole.strength), (both.clone(), true));
    // Strong on every face by hand proves nothing, nor do marks that are not there.
    for silent in [vec![16384; 2 * by], vec![]] {
        let r = ask(&m, "SELECT", &BTreeSet::new(), &silent);
        assert_eq!(&set(&r.strips) | &set(&r.junctions), both);
        assert!(r.trusted.is_empty() && !r.strength);
    }
}

#[test]
fn a_mark_does_not_make_a_strip_of_a_triangle_among_quads() {
    // The marks of a joined mesh can be stale: in a group of quads each face needs a profile.
    let c = cube(|_, _| 0.1);
    let mut marks = strength(&c);
    let cut = *c.strip.first().unwrap();
    let mut faces = c.mesh.faces.clone();
    let half = vec![faces[cut][0], faces[cut][2], faces[cut][3]];
    faces[cut].pop();
    faces.push(half);
    marks.push(0);
    let m = mesh(c.mesh.coords, faces);
    let r = ask(&m, "SELECT", &BTreeSet::new(), &marks);
    assert_eq!(set(&r.strips), &c.strip - &BTreeSet::from([cut]));
    assert_eq!(set(&r.junctions), c.node);
}

#[test]
fn both_halves_of_a_strip_in_two_triangles_are_unresolved_without_marks() {
    let c = cube(|_, _| 0.1);
    let cut = *c.strip.first().unwrap();
    let mut faces = c.mesh.faces.clone();
    let half = vec![faces[cut][0], faces[cut][2], faces[cut][3]];
    faces[cut].remove(3);
    let halves = BTreeSet::from([cut, faces.len()]);
    faces.push(half);
    let m = mesh(c.mesh.coords.clone(), faces);
    let rest = &c.strip - &halves;
    let r = ask(&m, "ROLES", &(&(&c.strip | &c.node) | &halves), &[]);
    assert_eq!(
        (set(&r.strips), set(&r.junctions)),
        (rest.clone(), c.node.clone())
    );
    assert_eq!(set(&r.unresolved), halves);
    let r = ask(&m, "SELECT", &BTreeSet::new(), &[]);
    assert_eq!((set(&r.strips), set(&r.junctions)), (rest, c.node));
}

#[test]
fn a_mark_that_the_shape_contradicts_is_named_and_the_shape_holds() {
    let c = cube(|_, _| 0.1);
    let mut marks = strength(&c);
    marks[*c.strip.first().unwrap()] = -16384;
    let r = ask(&c.mesh, "ROLES", &(&c.strip | &c.node), &marks);
    assert_eq!(
        (set(&r.strips), set(&r.junctions)),
        (c.strip.clone(), c.node.clone())
    );
    assert_eq!(r.events["BEVEL_STRENGTH_CONFLICT"], 1);
    assert!(!r.strength);
}

#[test]
fn weak_faces_without_strong_ones_prove_nothing() {
    // Face Strength New marks the junctions alone: strips and walls are both zero.
    let c = cube(|_, _| 0.1);
    let alone = mesh(
        vec![[0.; 3], [0.1, 0., 0.], [0., 0.1, 0.]],
        vec![vec![0, 1, 2]],
    );
    let (m, by) = beside(&c.mesh, &alone);
    let mut marks = strength(&c).iter().map(|&w| w.min(0)).collect::<Vec<_>>();
    marks[*c.node.first().unwrap()] = 0;
    marks.push(-16384);
    let r = ask(&m, "SELECT", &BTreeSet::new(), &marks);
    assert_eq!((set(&r.strips), set(&r.junctions)), (c.strip, c.node));
    assert!(!r.strength && !r.junctions.contains(&by));
}

/// A closed bar on the steps in two lengths, 0.9 and 1.1. The first `steps` faces are the
/// first length of each step, the next ones the second; vertex `3 * i + k` is station `k`.
fn bar(steps: &[(f64, f64)]) -> Mesh {
    let whole = prism(steps);
    let n = steps.len() + 1;
    let coords = (0..n).flat_map(|i| {
        let [x, y, _] = whole.coords[2 * i];
        [0.0, 0.9, 2.0].map(|z| [x, y, z])
    });
    let mut faces = Vec::new();
    for k in 0..2 {
        for i in 0..n {
            let (a, b) = (3 * i + k, 3 * ((i + 1) % n) + k);
            faces.push(vec![a, b, b + 1, a + 1]);
        }
    }
    faces.push((0..n).rev().map(|i| 3 * i).collect());
    faces.push((0..n).map(|i| 3 * i + 2).collect());
    mesh(coords.collect(), faces)
}

#[test]
fn a_seam_across_a_strip_parts_the_patches_and_not_the_decal() {
    let m = bar(&[
        &[(0.0, 0.8)][..],
        &chords(0.1, 0.1, 90.0, 2),
        &[(90.0, 0.8)],
    ]
    .concat());
    let n = 5;
    let bevel = BTreeSet::from([1, 2, n + 1, n + 2]);
    let id = |a: usize, b: usize| m.ids[&edge(a, b)];
    let across = [id(4, 7), id(7, 10)];
    let along = [id(6, 7), id(7, 8)];
    let ask = |mode: &str, seams: &[usize]| ask_with(&m, mode, &bevel, &[], &set(seams));
    let whole = vec![vec![1, 2, n + 1, n + 2]];
    for seams in [
        &[][..],
        &across[..1],
        &across,
        &along,
        &[across, along].concat(),
    ] {
        let decal = ask("ROLES", seams);
        assert_eq!(decal.topology.chains, whole, "{seams:?}");
        let patches = ask("PATCHES", seams);
        assert_eq!(patches.strips, decal.strips);
        assert_eq!(patches.cuts, decal.cuts);
        // The seam that parts two pieces of a strip is a border of both, so either is taken alone.
        let parts = if seams.len() == 1 { &[][..] } else { seams };
        assert_eq!(set(&patches.boundary), &set(&decal.boundary) | &set(parts));
        assert_eq!(patches.boundary.len(), decal.boundary.len() + parts.len());
        assert_eq!(
            patches
                .events
                .get("BEVEL_INTERNAL_SEAM_PRESERVED")
                .copied()
                .unwrap_or(0),
            seams.len()
        );
        let parts = match seams.len() {
            // A seam that does not reach across leaves one strip.
            0 | 1 => whole.clone(),
            2 if seams == across => vec![vec![1, 2], vec![n + 1, n + 2]],
            2 => vec![vec![1, n + 1], vec![2, n + 2]],
            _ => vec![vec![1], vec![2], vec![n + 1], vec![n + 2]],
        };
        assert_eq!(patches.topology.chains, parts, "{seams:?}");
        assert!(patches.topology.contacts.is_empty() && patches.topology.junctions.is_empty());
    }
    let t = ask("PATCHES", &across).topology;
    for (status, _, _, start, end) in &t.rails {
        assert_eq!(status, "OPEN");
        let ends = [start, end].map(|e| set(e));
        assert!(ends.contains(&set(&across)), "{ends:?}");
    }
    let borders = |seams: &[usize]| ask("STRIP_BOUNDARIES", seams).boundary;
    assert_eq!(borders(&across), borders(&[]));
}

#[test]
fn a_seam_inside_a_junction_leaves_it_one_junction() {
    let c = cube(|_, _| 0.1);
    let (m, node) = fanned(&c, 0.01);
    let bevel = &c.strip | &node;
    let inside = m
        .table
        .iter()
        .filter(|(_, f)| f.iter().all(|f| node.contains(f)));
    let seams = inside.map(|(e, _)| m.ids[e]).collect::<BTreeSet<_>>();
    assert_eq!(seams.len(), 24);
    let r = ask_with(&m, "PATCHES", &bevel, &[], &seams);
    assert_eq!(
        (r.topology.chains.len(), r.topology.junctions.len()),
        (12, 8)
    );
    assert_eq!(r.topology.contacts.len(), 24);
}
