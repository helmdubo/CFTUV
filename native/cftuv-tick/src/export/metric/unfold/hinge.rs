//! Triangle dual graph and canonical BFS hinge placement in binary64 metres.
use super::*;
use std::collections::VecDeque;

type Side = (usize, usize);
pub(in crate::export::metric) struct Topology {
    pub opposite: Vec<[Option<Side>; 3]>,
    pub boundary: Vec<Side>,
    pub fans: BTreeMap<String, (Vec<usize>, bool)>,
    pub loops: usize,
    pub euler: i64,
}

fn adjacency(detail: impl Into<String>) -> MetricFailure {
    refused("DEVELOPABLE_ADJACENCY_UNAVAILABLE", detail)
}

pub(in crate::export::metric) fn fan_order(
    links: BTreeMap<usize, BTreeSet<usize>>,
) -> Option<(Vec<usize>, bool)> {
    if links.values().any(|l| l.len() > 2) {
        return None;
    }
    let start = links.iter().find(|(_, l)| l.len() < 2).map(|(&k, _)| k);
    let closed = start.is_none();
    let first = start.or_else(|| links.keys().next().copied())?;
    let mut order = vec![first];
    let mut previous = None;
    let mut current = first;
    while let Some(&next) = links[&current].iter().find(|&&k| Some(k) != previous) {
        if next == first {
            break;
        }
        if order.len() >= links.len() {
            return None;
        }
        order.push(next);
        previous = Some(current);
        current = next;
    }
    (order.len() == links.len() && (!closed || order.len() >= 3)).then_some((order, closed))
}

fn check_vertices(mesh: &Mesh) -> Result<()> {
    let covered: BTreeSet<_> = mesh.triangles.iter().flat_map(|t| &t.2).collect();
    let missing: Vec<_> = covered
        .iter()
        .filter(|v| !mesh.positions.contains_key(**v))
        .map(|v| format!("'{v}'"))
        .collect();
    if !missing.is_empty() {
        return Err(refused(
            "NEAR_PLANAR_OWNER_SURFACE_TRIANGLES_UNAVAILABLE",
            format!(
                "owner surface triangles name vertices outside the owner Patch: [{}]",
                missing.join(", ")
            ),
        ));
    }
    let uncovered: Vec<_> = mesh
        .positions
        .keys()
        .filter(|v| !covered.contains(*v))
        .take(3)
        .map(|v| format!("'{v}'"))
        .collect();
    if !uncovered.is_empty() {
        return Err(adjacency(format!(
            "owner face vertices carry no surface triangle: [{}]",
            uncovered.join(", ")
        )));
    }
    Ok(())
}

pub(in crate::export::metric) fn topology(mesh: &Mesh) -> Result<Topology> {
    check_vertices(mesh)?;
    if mesh.triangles.is_empty() {
        return Err(refused(
            "NEAR_PLANAR_OWNER_SURFACE_TRIANGLES_UNAVAILABLE",
            "the owner Patch has no surface triangle to unfold",
        ));
    }
    let mut degenerate = Vec::new();
    let mut groups = BTreeMap::<_, Vec<Side>>::new();
    let mut incident = BTreeMap::<_, Vec<usize>>::new();
    for (t, (id, _, v)) in mesh.triangles.iter().enumerate() {
        let g = gram(v.each_ref().map(|k| &mesh.positions[k]));
        if g[0].mul(&g[2]) == g[1].mul(&g[1]) {
            degenerate.push(id.as_str());
        }
        for i in 0..3 {
            let (a, b) = (&v[i], &v[(i + 1) % 3]);
            groups.entry((a.min(b), a.max(b))).or_default().push((t, i));
            incident.entry(a).or_default().push(t);
        }
    }
    if !degenerate.is_empty() {
        return Err(refused("DEVELOPABLE_SOURCE_TRIANGLE_DEGENERATE",format!("{} owner triangles are degenerate after the source snap, so no hinge passes through them (first: {})",degenerate.len(),degenerate[..degenerate.len().min(3)].join(", "))));
    }
    let mut opposite = vec![[None; 3]; mesh.triangles.len()];
    let mut boundary = Vec::new();
    let mut order: Vec<_> = groups.values().collect();
    order.sort_unstable_by_key(|g| g[0]);
    for sides in order {
        let (a, i) = sides[0];
        let (id, _, p) = &mesh.triangles[a];
        if sides.len() > 2 {
            return Err(adjacency(format!("a side pair is carried by {} owner triangles (first: {id}:{i}), so the dual graph is not a surface",sides.len())));
        }
        if sides.len() == 1 {
            boundary.push((a, i));
            continue;
        }
        let (b, j) = sides[1];
        if p[i] != mesh.triangles[b].2[(j + 1) % 3] {
            return Err(adjacency(format!("sides {id}:{i} and {}:{j} traverse their shared ends in the same direction, so the owner triangles are not consistently oriented",mesh.triangles[b].0)));
        }
        opposite[a][i] = Some((b, j));
        opposite[b][j] = Some((a, i));
    }
    let mut fans = BTreeMap::new();
    for (v, indices) in incident {
        let mut links = BTreeMap::new();
        for t in indices {
            let p = &mesh.triangles[t].2;
            let other = (0..3)
                .filter(|&i| &p[i] == v || &p[(i + 1) % 3] == v)
                .filter_map(|i| opposite[t][i].map(|s| s.0))
                .collect();
            links.insert(t, other);
        }
        let order=fan_order(links).ok_or_else(||adjacency(format!("the triangles around vertex {v} do not form one chain or one cycle (a pinched or non-manifold vertex)")))?;
        fans.insert(v.clone(), order);
    }
    let mut seen = BTreeSet::from([0usize]);
    let mut queue = VecDeque::from([0usize]);
    while let Some(t) = queue.pop_front() {
        for &(other, _) in opposite[t].iter().flatten() {
            if seen.insert(other) {
                queue.push_back(other);
            }
        }
    }
    if seen.len() != mesh.triangles.len() {
        return Err(refused("DEVELOPABLE_SUPPORT_NOT_A_DISK",format!("the owner triangles are not connected: {} of {} are reachable from the first by shared sides",seen.len(),mesh.triangles.len())));
    }
    let mut following = BTreeMap::new();
    for &(t, i) in &boundary {
        let p = &mesh.triangles[t].2;
        if following.insert(&p[i], &p[(i + 1) % 3]).is_some() {
            return Err(adjacency(format!("vertex {} starts two boundary sides: the boundary of the owner triangles is not a set of simple loops",p[i])));
        }
    }
    let mut visited = BTreeSet::new();
    let mut loops = 0;
    for &start in following.keys() {
        if visited.contains(start) {
            continue;
        }
        loops += 1;
        let mut v = start;
        while visited.insert(v) {
            v=following.get(v).ok_or_else(||adjacency("a boundary side leads to a vertex with no outgoing boundary side: the boundary is not closed"))?;
        }
    }
    let euler = fans.len() as i64 - groups.len() as i64 + mesh.triangles.len() as i64;
    Ok(Topology {
        opposite,
        boundary,
        fans,
        loops,
        euler,
    })
}

impl Topology {
    pub(super) fn check_disk(&self) -> Result<()> {
        let (v, f, chi, loops) = (self.fans.len(), self.opposite.len(), self.euler, self.loops);
        let e = v as i64 + f as i64 - chi;
        let numbers = format!("V={v} E={e} F={f} chi={chi} boundary_loops={loops}");
        if chi == 0 && loops == 2 {
            return Err(refused("PERIODIC_CUT_REQUIRED",format!("the owner triangles form a ring ({numbers}): a chart needs a cut and a holonomy, which this stage does not carry")));
        }
        if chi != 1 || loops != 1 {
            return Err(refused(
                "DEVELOPABLE_SUPPORT_NOT_A_DISK",
                format!("the owner triangles are not a disk ({numbers})"),
            ));
        }
        Ok(())
    }
}

fn third_vertex(
    a: [f64; 2],
    b: [f64; 2],
    u: &Rat,
    v: &Rat,
    base: &Rat,
    right: bool,
) -> Result<[f64; 2]> {
    let along = u.sub(v).add(base).mul(&half());
    let height_squared = u.sub(&divide(&along.mul(&along), base)?);
    let shift = binary64(&along)? / binary64(base)?.sqrt();
    let height = binary64(&height_squared)?.sqrt();
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let length = (dx * dx + dy * dy).sqrt();
    let (ex, ey) = (dx / length, dy / length);
    let (nx, ny) = if right { (ey, -ex) } else { (-ey, ex) };
    let p = [
        a[0] + ex * shift + nx * height,
        a[1] + ey * shift + ny * height,
    ];
    if p.iter().any(|x| !x.is_finite()) {
        return Err(Decline::Unsupported("UNFOLD_HINGE_NONFINITE".into()).into());
    }
    Ok(p)
}

pub(super) fn propose(mesh: &Mesh, topology: &Topology) -> Result<Proposal> {
    let [a, b, c] = &mesh.triangles[0].2;
    let sq = |u: &String, v: &String| squared(&mesh.positions[u], &mesh.positions[v]);
    let base = sq(a, b);
    let x = [0., 0.];
    let y = [binary64(&base)?.sqrt(), 0.];
    let z = third_vertex(x, y, &sq(a, c), &sq(b, c), &base, false)?;
    let mut coordinates = BTreeMap::from([(a.clone(), x), (b.clone(), y), (c.clone(), z)]);
    let mut order = vec![mesh.triangles[0].0.clone()];
    let mut seen = BTreeSet::from([0usize]);
    let mut queue = VecDeque::from([0usize]);
    while let Some(parent) = queue.pop_front() {
        let points = &mesh.triangles[parent].2;
        for i in 0..3 {
            let Some((child, j)) = topology.opposite[parent][i] else {
                continue;
            };
            if !seen.insert(child) {
                continue;
            }
            order.push(mesh.triangles[child].0.clone());
            queue.push_back(child);
            let v = &mesh.triangles[child].2[(j + 2) % 3];
            if coordinates.contains_key(v) {
                continue;
            }
            let (p, q) = (&points[i], &points[(i + 1) % 3]);
            let r = third_vertex(
                coordinates[p],
                coordinates[q],
                &sq(p, v),
                &sq(q, v),
                &sq(p, q),
                true,
            )?;
            coordinates.insert(v.clone(), r);
        }
    }
    Ok(Proposal { order, coordinates })
}
