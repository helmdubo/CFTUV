//! Strip components are the chains. A junction component is one shared
//! incidence, even when a multi-segment miter contains many small faces.
use super::*;

#[derive(Default, Debug)]
pub struct Topology {
    pub chains: Vec<Vec<usize>>,
    pub rails: Vec<RailPair>,
    pub junctions: Vec<Vec<usize>>,
    pub contacts: Vec<(usize, usize, Vec<usize>)>,
    pub interrupted: Vec<usize>,
}

fn components(
    mesh: &Mesh,
    faces: &[usize],
    cut: bool,
) -> (Vec<Vec<usize>>, BTreeMap<usize, usize>) {
    let mut left = faces.iter().copied().collect::<Faces>();
    let mut ids = BTreeMap::new();
    let mut groups = Vec::new();
    while let Some(start) = left.pop_first() {
        let mut group = vec![start];
        let mut n = 0;
        while n < group.len() {
            let f = group[n];
            ids.insert(f, groups.len());
            for e in edges(&mesh.faces[f]) {
                if let Some(g) = mesh.other(e, f) {
                    let seam = cut && mesh.seams.get(mesh.ids[&e]) == Some(&1);
                    if !seam && left.remove(&g) {
                        group.push(g);
                    }
                }
            }
            n += 1;
        }
        group.sort_unstable();
        groups.push(group);
    }
    (groups, ids)
}

pub(super) fn build(
    mesh: &Mesh,
    out: &mut Report,
    selected: &Faces,
    d: &mut Detection,
    by_seams: bool,
) {
    let (chains, s) = components(mesh, &out.strips, by_seams);
    let (junctions, j) = components(mesh, &out.junctions, false);
    let mut contacts = BTreeMap::<(usize, usize), Vec<usize>>::new();
    let nodes = out.junctions.iter().copied().collect::<Faces>();
    let rails = chains
        .iter()
        .map(|c| rails::rails(mesh, c, &nodes))
        .collect::<Vec<_>>();
    let mut interrupted = Vec::new();
    for (&e, faces) in &mesh.table {
        let &[a, b] = faces.as_slice() else { continue };
        // Only a seam of the artist parts two pieces of a strip. It is a border of both: where
        // one is not read, the other is still taken, with a free end there.
        if s.get(&a).zip(s.get(&b)).is_some_and(|(p, q)| p != q) {
            out.boundary.push(mesh.ids[&e]);
        }
        for (f, g) in [(a, b), (b, a)] {
            let Some(&strip) = s.get(&f) else { continue };
            if let Some(&node) = j.get(&g) {
                contacts
                    .entry((strip, node))
                    .or_default()
                    .push(mesh.ids[&e]);
            } else if !selected.contains(&g) && d.strip.contains(&g) {
                // A cross section through the middle of a detected strip
                // cannot seed a new front across the remaining bevel.
                interrupted.push(mesh.ids[&e]);
            }
        }
    }
    interrupted.sort_unstable();
    let contacts = contacts
        .into_iter()
        .map(|((a, b), mut edges)| {
            edges.sort_unstable();
            out.cuts.extend_from_slice(&edges);
            (a, b, edges)
        })
        .collect();
    out.cuts.sort_unstable();
    for (status, _, _, _, _) in &rails {
        let key = match status.as_str() {
            "RING" => "BEVEL_CHAIN_RING",
            "OPEN" => "BEVEL_CHAIN_OPEN",
            "BRANCHED" => "BEVEL_CHAIN_BRANCH",
            _ => "BEVEL_CHAIN_RAILS_UNRESOLVED",
        };
        *d.events.entry(key).or_default() += 1;
    }
    out.topology = Topology {
        rails,
        chains,
        junctions,
        contacts,
        interrupted,
    };
}
