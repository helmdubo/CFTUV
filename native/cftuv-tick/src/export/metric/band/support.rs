//! Whole source faces within Euclidean reach, connected to all rim edges.
use super::*;

pub(super) fn distance_squared<const N: usize>(
    p: &[Rat; N],
    a: &[Rat; N],
    b: &[Rat; N],
) -> Result<Rat> {
    let delta = minus(p, a);
    let axis = minus(b, a);
    let along = inner(&delta, &axis);
    if along.signum() <= 0 {
        return Ok(inner(&delta, &delta));
    }
    let length = inner(&axis, &axis);
    if along >= length {
        let delta = minus(p, b);
        return Ok(inner(&delta, &delta));
    }
    Ok(inner(&delta, &delta).sub(&divide(&along.mul(&along), &length)?))
}

fn near_vertices<'a>(mesh: &'a Mesh, rim: &[Pair], reach: &Rat) -> Result<BTreeSet<&'a str>> {
    let threshold = reach.mul(reach);
    let mut segments = Vec::with_capacity(rim.len());
    for &(start, end) in rim {
        let (a, b) = (&mesh.positions[start], &mesh.positions[end]);
        let bounds: [_; 3] = std::array::from_fn(|i| {
            let (x, y) = (&a[i], &b[i]);
            (x.min(y).sub(reach), x.max(y).add(reach))
        });
        segments.push((bounds, a, b));
    }
    let mut near = BTreeSet::new();
    for (vertex, p) in &mesh.positions {
        for (bounds, a, b) in &segments {
            if p.iter().zip(bounds).any(|(v, (lo, hi))| v < lo || v > hi) {
                continue;
            }
            if distance_squared(p, a, b)? <= threshold {
                near.insert(vertex.as_str());
                break;
            }
        }
    }
    Ok(near)
}

type Carriers<'a> = BTreeMap<Pair<'a>, Vec<usize>>;

fn sides(vertices: &[String; 3]) -> [Pair<'_>; 3] {
    std::array::from_fn(|i| unordered(&vertices[i], &vertices[(i + 1) % 3]))
}

fn components(
    mesh: &Mesh,
    carriers: &Carriers,
    rim: &BTreeSet<usize>,
    included: &BTreeSet<usize>,
    reach: &Rat,
) -> Result<BTreeSet<usize>> {
    if !rim.is_subset(included) {
        return Err(unresolved("a triangle on the rim is farther from the rim than the reach: the rim is not on the owner Patch"));
    }
    let mut visited = BTreeSet::new();
    let mut count = 0;
    for &seed in rim {
        if !visited.insert(seed) {
            continue;
        }
        count += 1;
        let mut queue = VecDeque::from([seed]);
        while let Some(t) = queue.pop_front() {
            for edge in sides(&mesh.triangles[t].2) {
                for &other in &carriers[&edge] {
                    if included.contains(&other) && visited.insert(other) {
                        queue.push_back(other);
                    }
                }
            }
        }
    }
    if count != 1 {
        return Err(refused(
            "DEVELOPABLE_BAND_SUPPORT_DISCONNECTED",
            format!(
                "the selected chains of the domain lie in {count} separate components of the \
                 support within reach {} m: one chart cannot cover them",
                shown(reach)?
            ),
        ));
    }
    Ok(visited)
}

fn pinched<'a>(
    mesh: &'a Mesh,
    carriers: &Carriers,
    included: &BTreeSet<usize>,
) -> BTreeSet<&'a str> {
    let mut incident = BTreeMap::<&str, Vec<usize>>::new();
    for &t in included {
        for v in &mesh.triangles[t].2 {
            incident.entry(v).or_default().push(t);
        }
    }
    let mut result = BTreeSet::new();
    for (v, fan) in incident {
        let mut links = BTreeMap::new();
        for t in fan {
            let mut others = BTreeSet::new();
            for edge in sides(&mesh.triangles[t].2) {
                if edge.0 == v || edge.1 == v {
                    others.extend(
                        carriers[&edge]
                            .iter()
                            .copied()
                            .filter(|&s| s != t && included.contains(&s)),
                    );
                }
            }
            links.insert(t, others);
        }
        if unfold::fan_order(links).is_none() {
            result.insert(v);
        }
    }
    result
}

fn close_fans(mesh: &Mesh, carriers: &Carriers, included: &mut BTreeSet<usize>) {
    // Each round adds complete faces. A malformed fan is left for the topology verdict.
    for _ in 0..64 {
        let missing = pinched(mesh, carriers, included);
        if missing.is_empty() {
            break;
        }
        let grow: BTreeSet<_> = mesh
            .triangles
            .iter()
            .filter(|t| t.2.iter().any(|v| missing.contains(v.as_str())))
            .map(|t| &t.1)
            .collect();
        let old = included.len();
        included.extend(
            mesh.triangles
                .iter()
                .enumerate()
                .filter_map(|(i, t)| grow.contains(&t.1).then_some(i)),
        );
        if old == included.len() {
            break;
        }
    }
}

pub(super) fn select<'a>(
    whole: &'a Mesh,
    rim: &[Pair],
    reach: &Rat,
) -> Result<(Mesh, Option<&'a str>)> {
    let mut carriers = Carriers::new();
    for (i, triangle) in whole.triangles.iter().enumerate() {
        for edge in sides(&triangle.2) {
            carriers.entry(edge).or_default().push(i);
        }
    }
    let mut seeds = BTreeSet::new();
    for &(a, b) in rim {
        let owners = carriers.get(&unordered(a, b)).ok_or_else(|| {
            unresolved(format!(
                "the rim edge {a}->{b} is carried by no owner triangle"
            ))
        })?;
        seeds.extend(owners);
    }
    let near = near_vertices(whole, rim, reach)?;
    let faces: BTreeSet<_> = whole
        .triangles
        .iter()
        .filter(|t| t.2.iter().any(|v| near.contains(v.as_str())))
        .map(|t| &t.1)
        .collect();
    let included = whole
        .triangles
        .iter()
        .enumerate()
        .filter_map(|(i, t)| faces.contains(&t.1).then_some(i))
        .collect();
    let mut support = components(whole, &carriers, &seeds, &included, reach)?;
    close_fans(whole, &carriers, &mut support);
    let first = whole
        .triangles
        .iter()
        .enumerate()
        .find(|(i, _)| !support.contains(i))
        .map(|(_, t)| t.0.as_str());
    let triangles: Vec<_> = support
        .into_iter()
        .map(|i| whole.triangles[i].clone())
        .collect();
    let vertices: BTreeSet<_> = triangles.iter().flat_map(|t| &t.2).collect();
    let positions = vertices
        .into_iter()
        .map(|id| (id.clone(), whole.positions[id].clone()))
        .collect();
    Ok((
        Mesh {
            positions,
            triangles,
            straight: whole.straight.clone(),
            budget: whole.budget.clone(),
            source_scale: whole.source_scale,
            previous_refusals: whole.previous_refusals.clone(),
        },
        first,
    ))
}
