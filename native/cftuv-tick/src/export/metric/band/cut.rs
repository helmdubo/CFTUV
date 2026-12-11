//! Open an annulus along physical edges. The BFS fixes the fewest hops,
//! the direction cost then orders alternatives at the same depth.
use super::*;

fn loops<'a>(mesh: &'a Mesh, topology: &Topology) -> Vec<Vec<&'a str>> {
    let mut next = BTreeMap::new();
    for &(t, i) in &topology.boundary {
        let v = &mesh.triangles[t].2;
        next.insert(v[i].as_str(), v[(i + 1) % 3].as_str());
    }
    let mut loops = Vec::new();
    while let Some((start, mut current)) = next.pop_first() {
        let mut vertices = vec![start];
        while let Some(follow) = next.remove(current) {
            vertices.push(current);
            current = follow;
        }
        loops.push(vertices);
    }
    loops
}

fn adjacency<'a>(mesh: &'a Mesh, topology: &Topology) -> BTreeMap<&'a str, BTreeSet<&'a str>> {
    let mut graph = BTreeMap::<&str, BTreeSet<&str>>::new();
    for (t, (_, face, p)) in mesh.triangles.iter().enumerate() {
        for (i, other) in topology.opposite[t].iter().enumerate() {
            if other.is_some_and(|(s, _)| mesh.triangles[s].1 != *face) {
                graph.entry(&p[i]).or_default().insert(&p[(i + 1) % 3]);
            }
        }
    }
    graph
}

fn direction(mesh: &Mesh, a: &str, b: &str) -> Result<Option<[f64; 3]>> {
    let mut delta = [0.; 3];
    for (i, axis) in delta.iter_mut().enumerate() {
        *axis = binary64(&mesh.positions[b][i])? - binary64(&mesh.positions[a][i])?;
    }
    let length = delta.iter().fold(0., |s, d| s + d * d).sqrt();
    Ok((length > 0.).then(|| delta.map(|x| x / length)))
}

fn cost(
    mesh: &Mesh,
    current: &str,
    candidate: &str,
    previous: Option<&str>,
    out: &str,
    back: &str,
) -> Result<f64> {
    let Some(step) = direction(mesh, current, candidate)? else {
        return Ok(f64::INFINITY);
    };
    if let Some(previous) = previous {
        let Some(before) = direction(mesh, previous, current)? else {
            return Ok(f64::INFINITY);
        };
        Ok(1. - (0..3).fold(0., |s, i| s + before[i] * step[i]))
    } else {
        let (Some(a), Some(b)) = (
            direction(mesh, current, out)?,
            direction(mesh, current, back)?,
        ) else {
            return Ok(f64::INFINITY);
        };
        Ok((0..3).fold(0., |s, i| s + step[i] * (a[i] - b[i])).abs())
    }
}

pub(super) fn path(mesh: &Mesh, topology: &Topology, rim: &[Pair]) -> Result<Vec<String>> {
    let loops = loops(mesh, topology);
    let edges: BTreeSet<_> = rim.iter().copied().collect();
    let carries: Vec<_> = loops
        .iter()
        .filter(|l| (0..l.len()).any(|i| edges.contains(&(l[i], l[(i + 1) % l.len()]))))
        .collect();
    if carries.len() != 1 || loops.len() != 2 {
        return Err(no_path(format!(
            "the rim of the ring lies on {} of its {} boundary loops: the cut runs from \
             the one loop that carries the rim to the other",
            carries.len(),
            loops.len()
        )));
    }
    let base = carries[0];
    let far = if &loops[0] == base {
        &loops[1]
    } else {
        &loops[0]
    };
    let start = rim[0].0;
    let Some(index) = base.iter().position(|&v| v == start) else {
        return Err(no_path(format!(
            "the cut vertex {start} is not on the boundary loop that carries the rim"
        )));
    };
    let out = base[(index + 1) % base.len()];
    let back = base[(index + base.len() - 1) % base.len()];
    let excluded: BTreeSet<_> = base.iter().copied().collect();
    let graph = adjacency(mesh, topology);
    let mut hops: BTreeMap<_, _> = far.iter().map(|&v| (v, 0usize)).collect();
    let mut queue: VecDeque<_> = hops.keys().copied().collect();
    while let Some(v) = queue.pop_front() {
        for &next in graph.get(v).into_iter().flatten() {
            if !excluded.contains(next) && !hops.contains_key(next) {
                hops.insert(next, hops[v] + 1);
                queue.push_back(next);
            }
        }
    }
    let Some(first) = graph
        .get(start)
        .into_iter()
        .flatten()
        .filter_map(|&v| hops.get(v))
        .min()
    else {
        return Err(no_path(format!(
            "no chain of edges between faces leads from the cut vertex {start} to the far boundary loop \
             around the other boundary vertices"
        )));
    };
    let mut result = vec![start.to_owned()];
    let mut previous = None;
    let mut current = start;
    for depth in (0..=*first).rev() {
        let mut best = None;
        // Lexicographic iteration retains the first id only for an exact cost tie.
        for &next in graph.get(current).into_iter().flatten() {
            if hops.get(next) != Some(&depth) {
                continue;
            }
            let score = cost(mesh, current, next, previous, out, back)?;
            if best.is_none_or(|(old, _)| score < old) {
                best = Some((score, next));
            }
        }
        let Some((_, next)) = best else {
            return Err(no_path(format!(
                "the cut path stops at {current} before it reaches the far boundary loop"
            )));
        };
        result.push(next.to_owned());
        previous = Some(current);
        current = next;
    }
    Ok(result)
}

fn fan_parts(
    mesh: &Mesh,
    topology: &Topology,
    vertex: &str,
    edges: &BTreeSet<Pair>,
) -> Vec<BTreeSet<usize>> {
    let mut unvisited: BTreeSet<_> = topology.fans[vertex].0.iter().copied().collect();
    let mut parts = Vec::new();
    while let Some(first) = unvisited.pop_first() {
        let mut part = BTreeSet::from([first]);
        let mut queue = VecDeque::from([first]);
        while let Some(t) = queue.pop_front() {
            let p = &mesh.triangles[t].2;
            for i in 0..3 {
                let Some((s, _)) = topology.opposite[t][i] else {
                    continue;
                };
                let (a, b) = (&p[i], &p[(i + 1) % 3]);
                if (a == vertex || b == vertex)
                    && !edges.contains(&unordered(a, b))
                    && unvisited.remove(&s)
                {
                    part.insert(s);
                    queue.push_back(s);
                }
            }
        }
        parts.push(part);
    }
    parts
}

pub(super) fn open(mesh: &mut Mesh, topology: &Topology, path: &[String]) -> Result<()> {
    let mut owners = BTreeMap::new();
    for (t, (_, _, v)) in mesh.triangles.iter().enumerate() {
        for i in 0..3 {
            owners.insert((&v[i], &v[(i + 1) % 3]), t);
        }
    }
    let edges = path.windows(2).map(|p| unordered(&p[0], &p[1])).collect();
    let mut right_corners = Vec::new();
    for (i, v) in path.iter().enumerate() {
        // The reversed oriented edge has the face on the right of the directed path.
        let mut seeds = BTreeSet::new();
        for j in i.saturating_sub(1)..(i + 1).min(path.len() - 1) {
            let Some(&t) = owners.get(&(&path[j + 1], &path[j])) else {
                return Err(no_path(format!(
                    "the cut edge at {v} has no triangle on its right: it lies on the boundary"
                )));
            };
            seeds.insert(t);
        }
        let parts = fan_parts(mesh, topology, v, &edges);
        let right_part = parts.iter()
            .find(|part| seeds.is_subset(part))
            .filter(|_| parts.len()==2)
            .ok_or_else(|| no_path(format!(
                "the cut path does not split the fan of {v} into a left and a right part ({} parts)",
                parts.len()
            )))?;
        right_corners.extend(right_part.iter().map(|&t| (t, v)));
    }
    for (t, v) in right_corners {
        for corner in &mut mesh.triangles[t].2 {
            if corner == v {
                *corner = right(v);
            }
        }
    }
    let split: BTreeSet<_> = path.iter().collect();
    mesh.straight
        .retain(|chain| !chain.iter().any(|v| split.contains(v)));
    for v in path {
        mesh.positions.insert(right(v), mesh.positions[v].clone());
    }
    Ok(())
}
