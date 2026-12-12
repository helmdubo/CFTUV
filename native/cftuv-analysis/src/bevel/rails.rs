use super::*;

pub(super) fn rails(mesh: &Mesh, chain: &[usize], nodes: &Faces) -> RailPair {
    match trace(mesh, chain, nodes) {
        Ok(pair) => pair,
        Err(status) => (status.to_owned(), vec![], vec![], vec![], vec![]),
    }
}

const BRANCH: &str = "BRANCHED";
const UNKNOWN: &str = "UNRESOLVED";

fn trace(mesh: &Mesh, chain: &[usize], nodes: &Faces) -> Result<RailPair, &'static str> {
    let &root = chain.first().ok_or(UNKNOWN)?;
    if chain.iter().any(|&f| mesh.faces[f].len() != 4) {
        return Err(UNKNOWN);
    }
    let contains = |f| chain.binary_search(&f).is_ok();
    // A rectangular quad grid has two edge families. Propagate them
    // topologically so curves and changes of face winding do not swap sides.
    let mut family = BTreeMap::new();
    let mut boundary = BTreeMap::new();
    let mut perimeter = [0.0; 2];
    let mut terminal = None;
    let mut seen = Faces::new();
    let mut stack = vec![(root, edge(mesh.faces[root][0], mesh.faces[root][1]), 0usize)];
    while let Some((f, entry, axis)) = stack.pop() {
        if !seen.insert(f) {
            continue;
        }
        let c = &mesh.faces[f];
        let pos = edges(c).position(|e| e == entry).ok_or(UNKNOWN)?;
        for (i, e) in edges(c).enumerate() {
            let side = (axis + i + pos) % 2;
            if family.insert(e, side).is_some_and(|old| old != side) {
                return Err(BRANCH);
            }
            if mesh.table[&e].len() > 2 {
                return Err(BRANCH);
            }
            if let Some(n) = mesh.other(e, f) {
                if contains(n) {
                    stack.push((n, e, side));
                    continue;
                }
                if nodes.contains(&n) && terminal.replace(side).is_some_and(|old| old != side) {
                    return Err(BRANCH);
                }
            }
            let len = length(sub(mesh.coords[e.0], mesh.coords[e.1]));
            if len == 0.0 {
                return Err(UNKNOWN);
            }
            perimeter[side] += len;
            boundary.insert(e, f);
        }
    }
    if seen.len() != chain.len() {
        return Err(BRANCH);
    }
    // Junction contacts identify the cross section. Without them use
    // total extent, never the first loop of a possibly rotated face.
    let along = if let Some(t) = terminal {
        1 - t
    } else if (perimeter[0] - perimeter[1]).abs() <= 1e-6 * perimeter[0].max(perimeter[1]) {
        return Err(UNKNOWN);
    } else {
        usize::from(perimeter[1] > perimeter[0])
    };
    let mut next = BTreeMap::<usize, BTreeSet<usize>>::new();
    let mut ends = BTreeSet::new();
    for &(a, b) in boundary.keys() {
        if family[&(a, b)] == along {
            next.entry(a).or_default().insert(b);
            next.entry(b).or_default().insert(a);
        } else {
            ends.insert(mesh.ids[&(a, b)]);
        }
    }
    if next.values().any(|s| s.len() > 2) {
        return Err(BRANCH);
    }
    let ring = ends.is_empty();
    let tips = next
        .iter()
        .filter_map(|(&v, s)| (s.len() == 1).then_some(v))
        .collect::<Vec<_>>();
    if tips.len() != if ring { 0 } else { 4 } {
        return Err(BRANCH);
    }
    let &start = tips.first().or_else(|| next.keys().next()).ok_or(UNKNOWN)?;
    let mut u = start;
    let mut prev = None;
    let mut left = Vec::new();
    let mut right = Vec::new();
    let mut first = Vec::new();
    let mut last = Vec::new();
    seen.clear();
    while let Some(&v) = next[&u].iter().find(|&&w| Some(w) != prev) {
        let key = edge(u, v);
        left.push(mesh.ids[&key]);
        let mut f = boundary[&key];
        let (mut a, mut b) = (u, v);
        let mut front = Vec::new();
        let mut back = Vec::new();
        // Carry directed endpoints across each profile. Both rails then
        // refer to the same station at each index, including on a ring.
        loop {
            if !seen.insert(f) {
                return Err(BRANCH);
            }
            let c = &mesh.faces[f];
            let across = |x, y| {
                let i = c.iter().position(|&p| p == x).ok_or(UNKNOWN)?;
                Ok::<_, &'static str>(if c[(i + 1) % 4] == y {
                    c[(i + 3) % 4]
                } else {
                    c[(i + 1) % 4]
                })
            };
            let (p, q) = (across(a, b)?, across(b, a)?);
            front.push(mesh.ids[&edge(a, p)]);
            back.push(mesh.ids[&edge(b, q)]);
            let exit = edge(p, q);
            if boundary.contains_key(&exit) {
                right.push(mesh.ids[&exit]);
                break;
            }
            f = mesh.other(exit, f).ok_or(BRANCH)?;
            (a, b) = (p, q);
        }
        if first.is_empty() {
            first = front;
        } else if front != last {
            return Err(BRANCH);
        }
        last = back;
        prev = Some(u);
        u = v;
        if u == start {
            break;
        }
    }
    if seen.len() != chain.len() || boundary.len() != 2 * left.len() + ends.len() {
        return Err(BRANCH);
    }
    if ring {
        if u != start || first != last {
            return Err(BRANCH);
        }
        first.clear();
        last.clear();
    } else if first.len() + last.len() != ends.len()
        || !first.iter().chain(&last).all(|id| ends.remove(id))
    {
        return Err(BRANCH);
    }
    Ok((
        (if ring { "RING" } else { "OPEN" }).into(),
        left,
        right,
        first,
        last,
    ))
}
#[cfg(test)]
mod tests {
    use super::*;

    fn fixture(coords: Vec<Point>, faces: Vec<Vec<usize>>) -> Mesh {
        let mut table = BTreeMap::<Edge, Vec<usize>>::new();
        for (f, c) in faces.iter().enumerate() {
            for e in edges(c) {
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

    #[test]
    fn chamfered_cube_with_end_caps_is_independent_of_the_first_loop() {
        let points = [[-1., 0.], [-0.04, 0.], [0., 0.04], [0., 1.], [-1., 1.]];
        let coords = points
            .iter()
            .flat_map(|&[x, y]| [[x, y, 0.], [x, y, 2.]])
            .collect();
        let faces = vec![
            vec![2, 4, 5, 3],
            vec![0, 2, 3, 1],
            vec![4, 6, 7, 5],
            vec![6, 8, 9, 7],
            vec![8, 0, 1, 9],
            vec![8, 6, 4, 2, 0],
            vec![1, 3, 5, 7, 9],
        ];
        let mut m = fixture(coords, faces);
        let expected = (
            "OPEN".into(),
            vec![m.ids[&(2, 3)]],
            vec![m.ids[&(4, 5)]],
            vec![m.ids[&(2, 4)]],
            vec![m.ids[&(3, 5)]],
        );
        for _ in 0..4 {
            assert_eq!(rails(&m, &[0], &Faces::new()), expected);
            assert_eq!(rails(&m, &[0], &Faces::from([5, 6])), expected);
            m.faces[0].rotate_left(1);
        }
    }

    fn bent(ring: bool) -> Mesh {
        let coords = (0..4)
            .flat_map(|i| {
                let a = i as f64 * std::f64::consts::FRAC_PI_2;
                [(2.0, 0.0), (2.04, 0.01), (2.05, 0.05)].map(|(r, z)| [r * a.cos(), r * a.sin(), z])
            })
            .collect();
        let faces = (0..if ring { 4 } else { 3 })
            .flat_map(|i| {
                let (a, b) = (3 * i, 3 * ((i + 1) % 4));
                [vec![a, b, b + 1, a + 1], vec![a + 2, a + 1, b + 1, b + 2]]
            })
            .collect();
        fixture(coords, faces)
    }

    #[test]
    fn two_profile_segments_have_corresponding_rail_stations() {
        let m = bent(false);
        let (status, left, right, first, last) = rails(&m, &[0, 1, 2, 3, 4, 5], &Faces::new());
        assert_eq!(status, "OPEN");
        assert_eq!(left, [m.ids[&(0, 3)], m.ids[&(3, 6)], m.ids[&(6, 9)]]);
        assert_eq!(right, [m.ids[&(2, 5)], m.ids[&(5, 8)], m.ids[&(8, 11)]]);
        assert_eq!(first, [m.ids[&(0, 1)], m.ids[&(1, 2)]]);
        assert_eq!(last, [m.ids[&(9, 10)], m.ids[&(10, 11)]]);
    }

    #[test]
    fn ring_is_paired_without_an_artificial_terminal() {
        let m = bent(true);
        let (status, left, right, first, last) =
            rails(&m, &[0, 1, 2, 3, 4, 5, 6, 7], &Faces::new());
        assert_eq!(status, "RING");
        assert_eq!(
            left,
            [
                m.ids[&(0, 3)],
                m.ids[&(3, 6)],
                m.ids[&(6, 9)],
                m.ids[&(0, 9)]
            ]
        );
        assert_eq!(
            right,
            [
                m.ids[&(2, 5)],
                m.ids[&(5, 8)],
                m.ids[&(8, 11)],
                m.ids[&(2, 11)]
            ]
        );
        assert!(first.is_empty() && last.is_empty());
    }

    #[test]
    fn incomplete_grid_and_triangle_are_explicit_outcomes() {
        let m = bent(false);
        assert_eq!(rails(&m, &[0, 1, 2, 3, 4], &Faces::new()).0, BRANCH);
        let t = fixture(
            vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]],
            vec![vec![0, 1, 2]],
        );
        assert_eq!(rails(&t, &[0], &Faces::new()).0, UNKNOWN);
    }
}
