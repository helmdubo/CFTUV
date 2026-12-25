//! Split a complete three-way turn into three charts without separating
//! either rail from its continuation through the corner.
use super::*;

#[derive(Default)]
struct Plan {
    seams: BTreeSet<usize>,
    sections: BTreeSet<(usize, usize, usize)>,
}

impl Plan {
    fn section(&mut self, f: usize, a: usize, b: usize) {
        self.sections.insert((f, a.min(b), a.max(b)));
    }
}

fn inside(group: &[usize], f: usize) -> bool {
    group.binary_search(&f).is_ok()
}

// Walk across the profile at every station. On an even profile the middle
// is an existing rail, on an odd one it bisects the middle row of quads.
fn strip(mesh: &Mesh, keys: &[Edge], topology: &Topology, s: usize, plan: &mut Plan) -> Option<()> {
    let (_, a, _, front, _) = &topology.rails[s];
    for &id in a {
        let mut e = keys[id];
        let mut f = *mesh.table[&e]
            .iter()
            .find(|&&f| inside(&topology.chains[s], f))?;
        for _ in 0..front.len() / 2 {
            e = opposite(&mesh.faces[f], e)?;
            f = mesh.other(e, f)?;
        }
        if front.len() % 2 == 0 {
            plan.seams.insert(mesh.ids[&e]);
        } else {
            let c = &mesh.faces[f];
            let across = edges(c).find(|&p| p != e && (p.0 == e.0 || p.1 == e.0))?;
            plan.section(f, mesh.ids[&across], mesh.ids[&opposite(c, across)?]);
        }
    }
    Some(())
}

// An even contact ends on a vertex. Continue straight across a regular
// quad fan, stopping only at a shared valence-three pole.
fn spoke(
    mesh: &Mesh,
    links: &BTreeMap<usize, Vec<Edge>>,
    mut v: usize,
    plan: &mut Plan,
) -> Option<usize> {
    let [mut e] = links.get(&v)?.as_slice() else {
        return None;
    };
    loop {
        if !plan.seams.insert(mesh.ids[&e]) {
            return None;
        }
        v = if v == e.0 { e.1 } else { e.0 };
        let next = links.get(&v)?;
        match next.len() {
            3 => return Some(v),
            4 => {
                let faces = &mesh.table[&e];
                e = *next
                    .iter()
                    .find(|k| mesh.table[k].iter().all(|f| !faces.contains(f)))?;
            }
            _ => return None,
        }
    }
}

// An odd contact ends on an edge. Its midpoint passes across opposite
// edges until it reaches the central polygon, which has no source.
fn spoke_row(mesh: &Mesh, node: &[usize], mut e: Edge, plan: &mut Plan) -> Option<usize> {
    let mut f = *mesh.table[&e].iter().find(|&&f| inside(node, f))?;
    for _ in 0..node.len() {
        let c = &mesh.faces[f];
        if c.len() == 3 {
            plan.seams.extend(edges(c).map(|k| mesh.ids[&k]));
            return Some(f);
        }
        let exit = opposite(c, e)?;
        plan.section(f, mesh.ids[&e], mesh.ids[&exit]);
        f = mesh.other(exit, f)?;
        if !inside(node, f) {
            return None;
        }
        e = exit;
    }
    None
}

fn turn(
    mesh: &Mesh,
    keys: &[Edge],
    t: &Topology,
    j: usize,
    contacts: &[(usize, &[usize])],
) -> Option<Plan> {
    let node = &t.junctions[j];
    let n = contacts[0].1.len();
    if contacts.len() != 3 || n < 2 {
        return None;
    }
    let mut perimeter = BTreeSet::new();
    let mut links: BTreeMap<usize, Vec<Edge>> = BTreeMap::new();
    for &f in node {
        for e in edges(&mesh.faces[f]) {
            match mesh.other(e, f) {
                Some(g) if inside(node, g) => {
                    if f < g {
                        links.entry(e.0).or_default().push(e);
                        links.entry(e.1).or_default().push(e);
                    }
                }
                _ => {
                    perimeter.insert(mesh.ids[&e]);
                }
            }
        }
    }
    let mut plan = Plan::default();
    let mut center = None;
    for &(s, edges) in contacts {
        if edges.len() != n || edges.iter().any(|e| !perimeter.remove(e)) {
            return None;
        }
        let rails = &t.rails[s];
        let end = [&rails.3, &rails.4]
            .into_iter()
            .find(|end| end.len() == n && end.iter().all(|e| edges.binary_search(e).is_ok()))?;
        let e = keys[end[n / 2]];
        let pole = if n % 2 == 0 {
            let prev = keys[end[n / 2 - 1]];
            let v = [e.0, e.1]
                .into_iter()
                .find(|&v| v == prev.0 || v == prev.1)?;
            spoke(mesh, &links, v, &mut plan)?
        } else {
            spoke_row(mesh, node, e, &mut plan)?
        };
        if center.replace(pole).is_some_and(|other| other != pole) {
            return None;
        }
        strip(mesh, keys, t, s, &mut plan)?;
    }
    if !perimeter.is_empty()
        || contacts
            .iter()
            .any(|(_, ids)| ids.iter().any(|e| plan.seams.contains(e)))
    {
        return None;
    }
    Some(plan)
}

pub(super) fn apply(mesh: &Mesh, out: &mut Report, cuts: &mut Faces) {
    let t = &out.topology;
    let mut grouped = vec![vec![]; t.junctions.len()];
    for (s, j, ids) in &t.contacts {
        grouped[*j].push((*s, ids.as_slice()));
    }
    let mut keys = vec![];
    let mut sections = BTreeSet::new();
    let (mut turns, mut fallback) = (0, 0);
    for (j, contacts) in grouped.iter().enumerate() {
        if contacts.len() < 2 {
            continue;
        }
        if keys.is_empty() {
            keys.resize(mesh.ids.len(), (0, 0));
            for (&e, &id) in &mesh.ids {
                keys[id] = e;
            }
        }
        if let Some(plan) = turn(mesh, &keys, t, j, contacts) {
            turns += 1;
            cuts.extend(plan.seams);
            sections.extend(plan.sections);
        } else {
            fallback += 1;
        }
    }
    count(&mut out.events, "BEVEL_TURN_SECTORS", turns);
    count(&mut out.events, "BEVEL_TURN_SIMPLE_STAR", fallback);
    count(
        &mut out.events,
        "BEVEL_TURN_CENTER_SECTIONS",
        sections.len(),
    );
    out.bisected.extend(sections);
}

#[cfg(test)]
mod tests {
    use super::*;

    // A valence-three pole (n=2) or one central triangle (n=3).
    fn star(n: usize) -> Report {
        let m = 3 * n;
        let mut faces = Vec::new();
        let mut nodes = Faces::new();
        let mut strips = Faces::new();
        for i in 0..3 {
            let a = i * n;
            let p = if n == 2 { m } else { m + i };
            nodes.insert(faces.len());
            faces.push(vec![a, a + 1, p, (a + m - 1) % m]);
            if n == 3 {
                nodes.insert(faces.len());
                faces.push(vec![a + 1, a + 2, m + (i + 1) % 3, p]);
            }
            let b = m + 3 + i * (n + 1);
            for k in 0..n {
                strips.insert(faces.len());
                faces.push(vec![a + k, b + k, b + k + 1, (a + k + 1) % m]);
            }
        }
        if n == 3 {
            nodes.insert(faces.len());
            faces.push(vec![m, m + 1, m + 2]);
        }
        let mut table = BTreeMap::<Edge, Vec<usize>>::new();
        for (f, c) in faces.iter().enumerate() {
            for e in edges(c) {
                table.entry(e).or_default().push(f);
            }
        }
        let ids = table.keys().enumerate().map(|(i, &k)| (k, i)).collect();
        let mesh = Mesh {
            coords: (0..2 * m + 6).map(|v| [v as f64, 0., 0.]).collect(),
            hidden: vec![false; faces.len()],
            seams: vec![],
            faces,
            table,
            ids,
        };
        let mut out = Report {
            strips: strips.iter().copied().collect(),
            junctions: nodes.iter().copied().collect(),
            ..Report::default()
        };
        topology::build(
            &mesh,
            &mut out,
            &strips.union(&nodes).copied().collect(),
            &mut Detection::default(),
            false,
        );
        plan(&mesh, &mut out, &strips, &nodes).unwrap();
        assert_eq!(out.events["BEVEL_TURN_SECTORS"], 1);
        assert_eq!(out.opened.len(), 3 * n);
        assert_eq!(out.boundary.len(), 3 * (n + 2));
        assert!(out
            .opened
            .iter()
            .all(|e| !out.cuts.contains(e) && !out.boundary.contains(e)));
        assert!(out.cuts.iter().all(|e| !out.boundary.contains(e)));
        out
    }

    #[test]
    fn even_spokes_meet_at_one_pole() {
        let out = star(2);
        assert_eq!(out.cuts.len(), 6);
        assert!(out.bisected.is_empty());
    }

    #[test]
    fn odd_spokes_stop_at_the_passive_central_triangle() {
        let out = star(3);
        assert_eq!(out.cuts.len(), 3);
        assert_eq!(out.bisected.len(), 6);
    }
}
