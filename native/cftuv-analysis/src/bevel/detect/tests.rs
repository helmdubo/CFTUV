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
    // A chamfer of 0.06 beside a face twice as wide. At 80 degrees the two are an ellipse:
    // by shares of the setbacks, not in metres, where the narrow chord alone misses by less.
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
