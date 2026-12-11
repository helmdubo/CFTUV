//! The certified strip boundary is one directed cycle in chart vertex names.
use super::*;

fn side_info(
    request: &Request,
    cut_edges: &BTreeSet<Pair>,
    start: &str,
    end: &str,
    edge: Option<&str>,
) -> Result<(BandRole, String, Option<String>)> {
    let a = source(start);
    let b = source(end);
    if cut_edges.contains(&unordered(a, b)) {
        if (start == a) != (end == b) {
            return Err(unresolved(format!(
                "the cut side {start}->{end} joins a left copy of a vertex to a right one"
            )));
        }
        let edge = edge.ok_or_else(|| {
            unresolved(format!(
                "the cut side {start}->{end} has no physical edge: the cut runs along edges \
                 of the source between faces"
            ))
        })?;
        let role = if start == a {
            BandRole::CutLeft
        } else {
            BandRole::CutRight
        };
        return Ok((role, edge.to_owned(), None));
    }
    let failure = |why: &str| unresolved(format!("the support boundary side {start}->{end} {why}"));
    match request.uses.get(&(a, b)) {
        Some(None) => Err(failure("belongs to more than one ChainUse")),
        Some(Some((usage, chain_edge))) => {
            if let Some(found) = edge.filter(|e| e != chain_edge) {
                return Err(failure(&format!(
                    "lies on {found}, its ChainUse on {chain_edge}"
                )));
            }
            let role = if request.selected.contains(usage) {
                BandRole::Rim
            } else {
                BandRole::OriginalBoundary
            };
            Ok((role, (*chain_edge).to_owned(), Some((*usage).to_owned())))
        }
        None if request.uses.contains_key(&(b, a)) => Err(failure(
            "runs against its ChainUse: the owner interior is not on its left",
        )),
        None => {
            let edge = edge.ok_or_else(|| {
                failure("has no physical edge and no ChainUse: it cannot be a reach wall")
            })?;
            Ok((BandRole::ReachWall, edge.to_owned(), None))
        }
    }
}

pub(super) fn cycle(
    snapshot: &SnapshotFacts,
    mesh: &Mesh,
    topology: &Topology,
    request: &Request,
    path: &[String],
) -> Result<Vec<BandSide>> {
    let cut_edges = path.windows(2).map(|p| unordered(&p[0], &p[1])).collect();
    // A source polygon supplies its physical sides. A triangulation diagonal has none.
    let mut physical = BTreeMap::new();
    for (face, _) in &snapshot.faces {
        let v = &face.vertex_cycle;
        for (i, edge) in face.edge_cycle.iter().enumerate().take(v.len()) {
            physical.insert(
                (&face.face_id, unordered(&v[i], &v[(i + 1) % v.len()])),
                edge.as_str(),
            );
        }
    }
    let mut next = BTreeMap::new();
    for &(t, i) in &topology.boundary {
        let (_, face, v) = &mesh.triangles[t];
        let (start, end) = (&v[i], &v[(i + 1) % 3]);
        let physical = physical
            .get(&(face, unordered(source(start), source(end))))
            .copied();
        let (role, edge, use_id) = side_info(request, &cut_edges, start, end, physical)?;
        next.insert(
            start.as_str(),
            BandSide {
                role,
                edge,
                start: start.clone(),
                end: end.clone(),
                use_id,
            },
        );
    }
    let invalid = || {
        refused(
            "DEVELOPABLE_SUPPORT_NOT_A_DISK",
            "the support boundary does not close into one loop of sides",
        )
    };
    let mut cursor = next
        .values()
        .min_by_key(|s| (&s.edge, &s.start))
        .ok_or_else(invalid)?
        .start
        .clone();
    let mut ordered = Vec::with_capacity(next.len());
    while let Some(side) = next.remove(cursor.as_str()) {
        cursor = side.end.clone();
        ordered.push(side);
    }
    if cursor != ordered[0].start || ordered.len() != topology.boundary.len() {
        return Err(invalid());
    }
    Ok(ordered)
}

pub(super) fn margin(chart: &Chart, sides: &[BandSide]) -> Result<Option<Rat>> {
    let ends = |side: &BandSide| [&chart.nodes[&side.start], &chart.nodes[&side.end]];
    let rim = sides
        .iter()
        .filter(|s| matches!(s.role, BandRole::Rim))
        .map(ends);
    let walls: Vec<_> = sides
        .iter()
        .filter(|s| matches!(s.role, BandRole::ReachWall))
        .map(ends)
        .collect();
    // The chart already certified a simple boundary. On disjoint segments
    // one of the four endpoint-to-segment distances attains the minimum.
    let mut least = None;
    for [a, b] in rim {
        for &[c, d] in &walls {
            // An exact separating axis avoids four projections for distant pairs.
            if let Some(best) = &least {
                if (0..2).any(|i| {
                    let lo = (&a[i]).min(&b[i]).max((&c[i]).min(&d[i]));
                    let hi = (&a[i]).max(&b[i]).min((&c[i]).max(&d[i]));
                    if lo <= hi {
                        return false;
                    }
                    let gap = lo.sub(hi);
                    gap.mul(&gap) >= *best
                }) {
                    continue;
                }
            }
            for (p, x, y) in [(a, c, d), (b, c, d), (c, a, b), (d, a, b)] {
                let gap = support::distance_squared(p, x, y)?;
                if least.as_ref().is_none_or(|old| gap < *old) {
                    least = Some(gap);
                }
            }
        }
    }
    let unit = Rat::from_i64(chart.chart_scale);
    least.map(|x| divide(&x, &unit.mul(&unit))).transpose()
}

pub(super) fn ends(snapshot: &SnapshotFacts, sides: &[BandSide]) -> Vec<[String; 4]> {
    let mut changes = BTreeMap::new();
    for s in sides.iter().filter(|s| s.use_id.is_some()) {
        let (a, b) = (source(&s.start), source(&s.end));
        if a != s.start || b != s.end {
            changes.insert((a, b), (&s.start, &s.end));
            changes.insert((b, a), (&s.end, &s.start));
        }
    }
    if changes.is_empty() {
        return Vec::new();
    }
    let mut ends = Vec::new();
    let mut edges: Vec<_> = snapshot.edges.iter().collect();
    edges.sort_by_key(|e| &e.0);
    for (_, a, b) in edges {
        for (x, y) in [(a, b), (b, a)] {
            if let Some(&(u, v)) = changes.get(&(x.as_str(), y.as_str())) {
                ends.push([x.clone(), y.clone(), u.clone(), v.clone()]);
            }
        }
    }
    ends
}

pub(super) fn cycles(snapshot: &SnapshotFacts, mesh: &Mesh) -> BTreeMap<String, Vec<String>> {
    let mut renamed = BTreeMap::<_, BTreeMap<_, _>>::new();
    for (_, face, v) in &mesh.triangles {
        for name in v {
            if let Some(id) = name.strip_suffix(COPY) {
                renamed.entry(face).or_default().insert(id, name);
            }
        }
    }
    let mut cycles = BTreeMap::new();
    for (face, _) in &snapshot.faces {
        if let Some(copies) = renamed.get(&face.face_id) {
            let cycle = face
                .vertex_cycle
                .iter()
                .map(|id| copies.get(id.as_str()).copied().unwrap_or(id).clone())
                .collect();
            cycles.insert(face.face_id.clone(), cycle);
        }
    }
    cycles
}
