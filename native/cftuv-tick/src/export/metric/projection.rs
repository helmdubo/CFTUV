//! Predicate order of the projection embedding certificate used by the curvature ladder.
use super::{exact::*, *};

fn loops(ids: &[String], boundary: &[Edge]) -> Result<Vec<Vec<usize>>> {
    let mut incoming = vec![0usize; ids.len()];
    let mut outgoing = vec![Vec::new(); ids.len()];
    for &[a, b] in boundary {
        incoming[b] += 1;
        outgoing[a].push(b);
    }
    let invalid: Vec<_> = (0..ids.len())
        .filter(|&i| {
            (incoming[i] != 0 || !outgoing[i].is_empty())
                && (incoming[i] != 1 || outgoing[i].len() != 1)
        })
        .map(|i| ids[i].as_str())
        .collect();
    if !invalid.is_empty() {
        return Err(unavailable(format!(
            "boundary incidence is not a disjoint union of directed cycles: {}",
            invalid.join(", ")
        )));
    }
    let mut used = vec![false; ids.len()];
    let mut result = Vec::new();
    for &[start, _] in boundary {
        if used[start] {
            continue;
        }
        let mut line = Vec::new();
        let mut v = start;
        while !used[v] {
            line.push(v);
            used[v] = true;
            v = outgoing[v][0];
        }
        if v != start {
            return Err(unavailable("boundary walk re-entered a different cycle"));
        }
        result.push(line);
    }
    Ok(result)
}

fn inside(points: &[P], v: usize, line: &[usize]) -> bool {
    let p = &points[v];
    let mut odd = false;
    for (i, &a) in line.iter().enumerate() {
        let b = line[(i + 1) % line.len()];
        let (x, y) = (&points[a], &points[b]);
        let dir = orientation(points, [a, b, v]);
        if dir == 0
            && (0..2).all(|j| (x[j] <= p[j] && p[j] <= y[j]) || (x[j] >= p[j] && p[j] >= y[j]))
        {
            return false;
        }
        if (x[1] <= p[1] && p[1] < y[1] && dir > 0) || (y[1] <= p[1] && p[1] < x[1] && dir < 0) {
            odd = !odd;
        }
    }
    odd
}

fn source_chart(faces: &[FaceIn], points: &[V3], normal: &V3, expected: i8) -> Vec<P> {
    let mut drop = 0;
    for i in 1..3 {
        if magnitude(&normal[i]) > magnitude(&normal[drop]) {
            drop = i;
        }
    }
    let [a, b] = [[1, 2], [0, 2], [0, 1]][drop];
    let mut coordinates: Vec<_> = points
        .iter()
        .map(|p| [p[a].clone(), p[b].clone()])
        .collect();
    let first = faces
        .iter()
        .map(|face| area_sign(&coordinates, &cycle(face)))
        .find(|s| *s != 0);
    if first.is_some_and(|s| s != expected) {
        for p in &mut coordinates {
            p[0] = -&p[0];
        }
    }
    coordinates
}

fn rotation(points: &[P], vertex: usize, others: &[(u32, usize)]) -> Option<Vec<u32>> {
    let mut rays: Vec<_> = others
        .iter()
        .map(|&(edge, v)| (edge, sub(&points[v], &points[vertex])))
        .collect();
    for (i, (_, r)) in rays.iter().enumerate() {
        if r.iter().all(|x| sign(x) == 0)
            || rays[i + 1..]
                .iter()
                .any(|(_, s)| sign(&det(r, s)) == 0 && sign(&dot(r, s)) > 0)
        {
            return None;
        }
    }
    let lower = |p: &P| sign(&p[1]) < 0 || (sign(&p[1]) == 0 && sign(&p[0]) < 0);
    rays.sort_unstable_by(|(a, p), (b, q)| {
        lower(p)
            .cmp(&lower(q))
            .then_with(|| IBig::ZERO.cmp(&det(p, q)))
            .then(a.cmp(b))
    });
    let mut order: Vec<_> = rays.into_iter().map(|(edge, _)| edge).collect();
    if let Some((k, _)) = order.iter().enumerate().min_by_key(|(_, v)| *v) {
        order.rotate_left(k);
    }
    Some(order)
}

fn same_fans(faces: &[FaceIn], before: &[P], after: &[P]) -> bool {
    let mut incident = vec![Vec::new(); before.len()];
    let mut seen = BTreeSet::new();
    for face in faces {
        for (i, &e) in face.edges.iter().enumerate() {
            if !seen.insert(e) {
                continue;
            }
            let a = face.vertices[i] as usize;
            let b = face.vertices[(i + 1) % face.vertices.len()] as usize;
            incident[a].push((e, b));
            incident[b].push((e, a));
        }
    }
    incident.iter().enumerate().all(|(i,row)|matches!((rotation(before,i,row),rotation(after,i,row)),(Some(a),Some(b)) if a==b))
}

fn directed_edges([a, b, c]: Tri) -> [Edge; 3] {
    [[a, b], [b, c], [c, a]]
}

fn ear_clip(points: &[P], mut line: Vec<usize>, output: &mut Vec<Tri>) -> Option<()> {
    match area_sign(points, &line) {
        0 => return None,
        -1 => line.reverse(),
        _ => {}
    }
    while line.len() > 3 {
        let n = line.len();
        let ear = (0..n).find_map(|i| {
            let indices = [(i + n - 1) % n, i, (i + 1) % n];
            let tri = indices.map(|k| line[k]);
            if orientation(points, tri) <= 0 {
                return None;
            }
            let blocked = line.iter().enumerate().any(|(k, &v)| {
                !indices.contains(&k)
                    && directed_edges(tri)
                        .iter()
                        .all(|&[a, b]| orientation(points, [a, b, v]) >= 0)
            });
            (!blocked).then_some((i, tri))
        })?;
        output.push(ear.1);
        line.remove(ear.0);
    }
    let last = [line[0], line[1], line[2]];
    if orientation(points, last) <= 0 {
        return None;
    }
    output.push(last);
    Some(())
}

fn overlaps(points: &[P], a: Tri, b: Tri) -> bool {
    if (0..2).any(|i| {
        a.iter()
            .all(|&v| b.iter().all(|&w| points[v][i] < points[w][i]))
            || b.iter()
                .all(|&v| a.iter().all(|&w| points[v][i] < points[w][i]))
    }) {
        return false;
    }
    let separates = |t: Tri, u: Tri| {
        directed_edges(t)
            .into_iter()
            .any(|[a, b]| u.iter().all(|&v| orientation(points, [a, b, v]) <= 0))
    };
    !separates(a, b) && !separates(b, a)
}

/// Failures of this certificate advance to the unfold rung. Its trace carries the first outcome.
pub(super) fn violation(
    scope: &Scope,
    before: &[V3],
    normal: &V3,
    projected: &[P],
    expected: i8,
    boundary: &[Edge],
) -> Result<Option<&'static str>> {
    let lines = loops(&scope.ids, boundary)?;
    let mut corners = BTreeSet::new();
    if boundary
        .iter()
        .any(|&[v, _]| !corners.insert(&projected[v]))
    {
        return Ok(Some("NEAR_PLANAR_PROJECTION_BOUNDARY_INJECTIVITY_VIOLATED"));
    }
    if boundary.iter().any(|&[a, b]| projected[a] == projected[b]) {
        return Ok(Some(
            "NEAR_PLANAR_PROJECTION_NONZERO_BOUNDARY_EDGE_COLLAPSED",
        ));
    }
    let mut overlap = false;
    let mut touched = false;
    for (a, b) in pairs(boundary) {
        let after = relation(projected, a, b);
        if after == Relation::Apart {
            continue;
        }
        touched = true;
        let prior = relation_3d(before, a, b);
        if after == Relation::Point && prior == Relation::Apart {
            return Ok(Some(
                "NEAR_PLANAR_PROJECTION_NEW_NONADJACENT_EDGE_INTERSECTION",
            ));
        }
        overlap |= after == Relation::Overlap && prior != Relation::Overlap;
    }
    if overlap {
        return Ok(Some("NEAR_PLANAR_PROJECTION_NEW_COLLINEAR_EDGE_OVERLAP"));
    }
    let faces = &scope.input.faces;
    let source = source_chart(faces, before, normal, expected);
    let mismatch = Some("NEAR_PLANAR_PROJECTION_LOOP_ORIENTATION_CHANGED");
    for face in faces {
        let line = cycle(face);
        if area_sign(&source, &line) != expected || area_sign(projected, &line) != expected {
            return Ok(mismatch);
        }
    }
    let mut nesting = false;
    for (i, line) in lines.iter().enumerate() {
        let depth = |p: &[P]| {
            lines
                .iter()
                .enumerate()
                .filter(|(j, l)| *j != i && inside(p, line[0], l))
                .count()
        };
        let (x, y) = (depth(&source), depth(projected));
        let sign = |n| if n % 2 == 0 { expected } else { -expected };
        if area_sign(&source, line) != sign(x)
            || area_sign(projected, line) != sign(y)
            || sign(x) != sign(y)
        {
            return Ok(mismatch);
        }
        nesting |= x != y;
    }
    if touched && lines.len() > 1 {
        let mut parts = vec![0usize; projected.len()];
        for (i, line) in lines.iter().enumerate() {
            for &v in line {
                parts[v] = i;
            }
        }
        if pairs(boundary).any(|(a, b)| {
            parts[a[0]] != parts[b[0]] && relation(projected, a, b) != Relation::Apart
        }) {
            return Ok(Some(
                "NEAR_PLANAR_PROJECTION_BOUNDARY_COMPONENT_COUNT_CHANGED",
            ));
        }
    }
    if nesting {
        return Ok(Some("NEAR_PLANAR_PROJECTION_OUTER_HOLE_NESTING_CHANGED"));
    }
    let src = before.iter().position(|v| v != &before[0]);
    let dst = projected.iter().position(|v| v != &projected[0]);
    if src.zip(dst).is_some_and(|(s, d)| s != d) {
        return Ok(Some(
            "NEAR_PLANAR_PROJECTION_SOURCE_ANCHOR_IDENTITY_CHANGED",
        ));
    }
    if !same_fans(faces, &source, projected) {
        return Ok(Some("NEAR_PLANAR_PROJECTION_FAN_IDENTITY_CHANGED"));
    }
    if projected.iter().collect::<BTreeSet<_>>().len() != projected.len() {
        return Ok(Some("NEAR_PLANAR_PROJECTION_VERTEX_INJECTIVITY_VIOLATED"));
    }
    let mut triangles = Vec::new();
    for face in faces {
        if ear_clip(projected, cycle(face), &mut triangles).is_none() {
            return Ok(Some("NEAR_PLANAR_PROJECTION_FACE_POLYGON_NOT_SIMPLE"));
        }
    }
    for (i, &tri) in triangles.iter().enumerate() {
        if triangles[i + 1..]
            .iter()
            .any(|&t| overlaps(projected, tri, t))
        {
            return Ok(Some("NEAR_PLANAR_PROJECTION_INTERIOR_OVERLAP"));
        }
    }
    Ok(None)
}
