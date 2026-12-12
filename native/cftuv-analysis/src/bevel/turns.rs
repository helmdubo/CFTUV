//! Strip Borders. A turn is one chart with its incident strips. Contact
//! edges are never sources, even when they were seams on the input mesh.
use super::*;
mod sectors;

const UNRESOLVED: &str = "BEVEL_CHAIN_RAILS_UNRESOLVED";

fn count(events: &mut Events, name: &'static str, n: usize) {
    if n > 0 {
        events.insert(name, n);
    }
}

// Follow the middle profile across all rows. With just one station interval
// the two ends have no existing separator, so request a shared midpoint on
// each longitudinal edge, including those between rows.
fn divide(
    mesh: &Mesh,
    chain: &[usize],
    rails: &RailPair,
    cuts: &mut Faces,
    bisected: &mut Vec<(usize, usize, usize)>,
) -> Result<(), &'static str> {
    let (_, a, b, front, _) = rails;
    let mid = a.len() / 2;
    let find = |id: usize| {
        chain
            .iter()
            .find_map(|&f| {
                edges(&mesh.faces[f])
                    .find(|e| mesh.ids[e] == id)
                    .map(|e| (f, e))
            })
            .ok_or(UNRESOLVED)
    };
    let (mut f, mut entry) = find(a[mid])?;
    let mut tip = if mid == 0 {
        None
    } else {
        let (_, previous) = find(a[mid - 1])?;
        Some(
            [entry.0, entry.1]
                .into_iter()
                .find(|&v| previous.0 == v || previous.1 == v)
                .ok_or(UNRESOLVED)?,
        )
    };
    for row in 0..front.len() {
        let exit = opposite(&mesh.faces[f], entry).ok_or(UNRESOLVED)?;
        if let Some(v) = tip {
            let section = edges(&mesh.faces[f])
                .find(|&e| e != entry && (e.0 == v || e.1 == v))
                .ok_or(UNRESOLVED)?;
            cuts.insert(mesh.ids[&section]);
            tip = Some(if section.0 == v { section.1 } else { section.0 });
        } else {
            bisected.push((f, mesh.ids[&entry], mesh.ids[&exit]));
        }
        if row + 1 == front.len() {
            return (mesh.ids[&exit] == b[mid]).then_some(()).ok_or(UNRESOLVED);
        }
        f = mesh.other(exit, f).ok_or(UNRESOLVED)?;
        entry = exit;
    }
    Err(UNRESOLVED)
}

// A partial selection on a closed object can otherwise leave all the panels
// in one chart with several holes. Only walk the incident bevel network.
fn passive_neighbors(
    mesh: &Mesh,
    selected: &Faces,
    strips: &Faces,
    nodes: &Faces,
    cuts: &mut Faces,
) {
    let mut seen = selected.clone();
    let mut stack: Vec<_> = selected.iter().copied().collect();
    while let Some(f) = stack.pop() {
        for e in edges(&mesh.faces[f]) {
            let Some(g) = mesh.other(e, f) else { continue };
            if strips.contains(&f) && !selected.contains(&f) && !strips.contains(&g) {
                cuts.insert(mesh.ids[&e]);
            }
            if (strips.contains(&g) || nodes.contains(&g)) && seen.insert(g) {
                stack.push(g);
            }
        }
    }
}

pub(super) fn plan(
    mesh: &Mesh,
    out: &mut Report,
    strips: &Faces,
    nodes: &Faces,
) -> Result<(), &'static str> {
    let selected: Faces = out.strips.iter().copied().collect();
    let topology = &out.topology;
    // One contact record per distinct (strip component, junction component).
    let mut degree = vec![0; topology.junctions.len()];
    for &(_, j, _) in &topology.contacts {
        degree[j] += 1;
    }
    let mut opened = BTreeSet::new();
    for (_, j, ids) in &topology.contacts {
        if degree[*j] >= 2 {
            opened.extend(ids.iter().copied());
        }
    }
    let mut cuts = BTreeSet::new();
    out.boundary.clear();
    for &f in &selected {
        for e in edges(&mesh.faces[f]) {
            let id = mesh.ids[&e];
            match mesh.other(e, f) {
                Some(g) if selected.contains(&g) => {}
                Some(g) if nodes.contains(&g) => {
                    if !opened.contains(&id) {
                        cuts.insert(id);
                    }
                }
                _ => out.boundary.push(id),
            }
        }
    }
    let before = cuts.len();
    if selected.len() < strips.len() {
        passive_neighbors(mesh, &selected, strips, nodes, &mut cuts);
    }
    count(
        &mut out.events,
        "BEVEL_PASSIVE_NEIGHBOR_CUTS",
        cuts.len() - before,
    );
    let before = cuts.len();
    for (s, j, _) in &topology.contacts {
        if degree[*j] >= 2 && topology.rails[*s].0 != "OPEN" {
            return Err(UNRESOLVED);
        }
    }
    for (chain, rails) in topology.chains.iter().zip(&topology.rails) {
        let turns = |end: &[usize]| end.iter().any(|e| opened.contains(e));
        if turns(&rails.3) && turns(&rails.4) {
            divide(mesh, chain, rails, &mut cuts, &mut out.bisected)?;
        }
    }
    count(
        &mut out.events,
        "BEVEL_TURN_SECTION_CUTS",
        cuts.len() - before,
    );
    count(&mut out.events, "BEVEL_TURN_BISECTED", out.bisected.len());
    count(&mut out.events, "BEVEL_TURN_OPENED", opened.len());
    sectors::apply(mesh, out, &mut cuts);
    out.opened = opened.into_iter().collect();
    out.cuts = cuts.into_iter().collect();
    out.boundary.sort_unstable();
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    // Two profile rows between two triangle fans. Each fan also has a
    // one-quad arm with a genuinely free end. An unrelated strip at the
    // far right must not contribute passive cuts to the selected network.
    fn bridge(
        n: usize,
        selected_arms: [bool; 2],
        select_nodes: bool,
    ) -> (Report, BTreeMap<Edge, usize>) {
        let mut xyz = Vec::new();
        for y in 0..=n {
            for x in 0..3 {
                xyz.extend([x as f64, y as f64, 0.]);
            }
        }
        let mut faces = vec![];
        for i in 0..n {
            let a = i * 3;
            faces.extend([
                vec![a, a + 1, a + 4, a + 3],
                vec![a + 1, a + 2, a + 5, a + 4],
            ]);
        }
        let mut flags = vec![1; faces.len()];
        let mut roles = vec![1; faces.len()];
        for (i, a) in [0, 3 * n].into_iter().enumerate() {
            let y = (a / 3) as f64;
            let z = y + if i == 0 { -1. } else { 1. };
            let b = xyz.len() / 3;
            xyz.extend([1., z, 0., -1., z, 0., -1., y, 0.]);
            faces.extend([
                vec![a, a + 1, b],
                vec![a + 1, a + 2, b],
                vec![a, b, b + 1, b + 2],
            ]);
            flags.extend([
                select_nodes as u8,
                select_nodes as u8,
                selected_arms[i] as u8,
            ]);
            roles.extend([2, 2, 1]);
        }
        let last = xyz.len() / 3;
        xyz.extend([
            10., 0., 0., 11., 0., 0., 11., 1., 0., 10., 1., 0., 12., 1., 0.,
        ]);
        faces.extend([
            vec![last, last + 1, last + 2, last + 3],
            vec![last + 1, last + 4, last + 2],
        ]);
        flags.extend([0, 0]);
        roles.extend([1, -1]);
        let unique: BTreeSet<_> = faces.iter().flat_map(|c| edges(c)).collect();
        let ids: BTreeMap<_, _> = unique
            .into_iter()
            .enumerate()
            .map(|(i, e)| (e, i))
            .collect();
        let report = analyze(
            Input {
                xyz: &xyz,
                edge_vertices: &ids
                    .keys()
                    .flat_map(|&(a, b)| [a as i32, b as i32])
                    .collect::<Vec<_>>(),
                loops: &faces
                    .iter()
                    .flatten()
                    .map(|&v| v as i32)
                    .collect::<Vec<_>>(),
                sizes: &faces.iter().map(|v| v.len() as i32).collect::<Vec<_>>(),
                flags: &flags,
                seams: &vec![1; ids.len()],
                strength: &[],
                overrides: &roles,
            },
            "STRIP_BOUNDARIES",
            0.25,
        )
        .unwrap();
        (report, ids)
    }

    #[test]
    fn split_all_rows_once_between_two_turns_but_leave_their_outer_arms_whole() {
        let (r, id) = bridge(1, [true, true], true);
        assert_eq!(
            r.bisected,
            [(0, id[&(0, 3)], id[&(1, 4)]), (1, id[&(1, 4)], id[&(2, 5)])]
        );
        assert_eq!(r.opened.len(), 6);
        assert!(r.cuts.is_empty());
        assert_eq!(r.boundary.len(), 8);
        assert!(r.opened.iter().all(|e| !r.boundary.contains(e)));
    }

    #[test]
    fn cut_an_existing_middle_profile_when_possible() {
        let (r, id) = bridge(4, [true, true], true);
        assert!(r.bisected.is_empty());
        assert_eq!(r.cuts, [id[&(6, 7)], id[&(7, 8)]]);
        assert_eq!(r.opened.len(), 6);
        assert_eq!(r.boundary.len(), 14);
    }

    #[test]
    fn unselected_or_lonely_contacts_are_passive_and_never_request_midpoints() {
        let (r, _) = bridge(1, [true, false], true);
        assert_eq!(r.opened.len(), 3);
        assert_eq!(r.boundary.len(), 5);
        assert_eq!(r.cuts.len(), 3);
        assert_eq!(r.events["BEVEL_PASSIVE_NEIGHBOR_CUTS"], 1);
        assert!(r.bisected.is_empty());
        let (r, _) = bridge(1, [true, true], false);
        assert!(r.opened.is_empty() && r.bisected.is_empty());
        assert_eq!(r.cuts.len(), 6);
        assert_eq!(r.boundary.len(), 8);
    }
}
