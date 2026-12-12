//! Predicate order of the projection embedding certificate used by the curvature ladder.
use super::{exact::*, *};

pub(super) fn loops(ids: &[String], boundary: &[Edge]) -> Result<Vec<Vec<usize>>> {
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

pub(super) fn inside(points: &[P], v: usize, line: &[usize]) -> bool {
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

fn repeated<'a>(points: impl Iterator<Item = &'a P>) -> usize {
    let mut frequencies = BTreeMap::new();
    let mut matches = 0;
    for p in points {
        let n = frequencies.entry(p).or_insert(0usize);
        matches += *n;
        *n += 1;
    }
    matches
}

/// A rejected projection always starts the unfolding rung. Only the first 240 characters of the
/// predecessor are carried by a failed unfolding, including the original certificate prefix.
pub(super) fn check(
    scope: &Scope,
    before: &[V3],
    normal: &V3,
    projected: &[P],
    expected: i8,
    boundary: &[Edge],
) -> Result<()> {
    let lines = loops(&scope.ids, boundary)?;
    let fail = |code: &str, reason: String| -> Result<()> {
        let outcome = format!("NEAR_PLANAR_PROJECTION_{code}");
        let ids = scope
            .ids
            .iter()
            .take(12)
            .map(|id| format!("SourceVertexId(value={})", source::repr(id)))
            .collect::<Vec<_>>()
            .join(", ");
        let message=format!("{outcome}: {reason} after projection onto the patch plane\nrecord: NearPlanarProjectionEmbeddingCertificateV1(source_vertex_ids=({ids}), source_chart_dropped_axis=");
        Err(refused(&outcome, format!("{message:.240}")))
    };
    let count = |n: usize, noun: &str| format!("{n} {noun}{}", if n == 1 { "" } else { "s" });
    let coincident = repeated(boundary.iter().map(|&[i, _]| &projected[i]));
    if coincident != 0 {
        return fail(
            "BOUNDARY_INJECTIVITY_VIOLATED",
            format!("{} coincided", count(coincident, "boundary vertex pair")),
        );
    }
    let collapsed = boundary
        .iter()
        .filter(|&&[a, b]| projected[a] == projected[b])
        .count();
    if collapsed != 0 {
        return fail(
            "NONZERO_BOUNDARY_EDGE_COLLAPSED",
            format!("{} collapsed", count(collapsed, "boundary edge")),
        );
    }
    let mut overlap = 0;
    let mut crossings = 0;
    let mut touched = false;
    for (a, b) in pairs(boundary) {
        let after = relation(projected, a, b);
        if after == Relation::Apart {
            continue;
        }
        touched = true;
        let prior = relation_3d(before, a, b);
        if after == Relation::Point && prior == Relation::Apart {
            crossings += 1;
        }
        if after == Relation::Overlap && prior != Relation::Overlap {
            overlap += 1;
        }
    }
    if crossings > 0 {
        return fail(
            "NEW_NONADJACENT_EDGE_INTERSECTION",
            count(crossings, "new edge contact"),
        );
    }
    if overlap > 0 {
        return fail(
            "NEW_COLLINEAR_EDGE_OVERLAP",
            count(overlap, "new collinear edge overlap"),
        );
    }
    let faces = &scope.input.faces;
    let source = source_chart(faces, before, normal, expected);
    let mut changed = 0;
    for face in faces {
        let line = cycle(face);
        if area_sign(&source, &line) != expected || area_sign(projected, &line) != expected {
            changed += 1;
        }
    }
    let mut nesting = 0;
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
            changed += 1;
        }
        if x != y {
            nesting += 1;
        }
    }
    if changed > 0 {
        return fail(
            "LOOP_ORIENTATION_CHANGED",
            format!("{} changed orientation", count(changed, "loop")),
        );
    }
    if touched && lines.len() > 1 {
        let mut parts = vec![0usize; projected.len()];
        for (i, line) in lines.iter().enumerate() {
            for &v in line {
                parts[v] = i;
            }
        }
        let mut remaining = lines.len();
        for (a, b) in pairs(boundary) {
            let (first, second) = (parts[a[0]], parts[b[0]]);
            if first != second && relation(projected, a, b) != Relation::Apart {
                for v in &mut parts {
                    if *v == second {
                        *v = first;
                    }
                }
                remaining -= 1;
            }
        }
        if remaining != lines.len() {
            return fail(
                "BOUNDARY_COMPONENT_COUNT_CHANGED",
                format!("boundary components {} -> {remaining}", lines.len()),
            );
        }
    }
    if nesting > 0 {
        return fail(
            "OUTER_HOLE_NESTING_CHANGED",
            format!("{} changed outer/hole nesting", count(nesting, "loop")),
        );
    }
    let src = before.iter().position(|v| v != &before[0]);
    let dst = projected.iter().position(|v| v != &projected[0]);
    if src.zip(dst).is_some_and(|(s, d)| s != d) {
        return fail(
            "SOURCE_ANCHOR_IDENTITY_CHANGED",
            "the anchor vertices of the chart changed".into(),
        );
    }
    if !same_fans(faces, &source, projected) {
        return fail(
            "FAN_IDENTITY_CHANGED",
            "the order of faces around a vertex changed".into(),
        );
    }
    let duplicate = repeated(projected.iter());
    if duplicate > 0 {
        return fail(
            "VERTEX_INJECTIVITY_VIOLATED",
            format!("{} coincided", count(duplicate, "vertex pair")),
        );
    }
    let mut triangles = Vec::new();
    let mut nonsimple = 0;
    for face in faces {
        if ear_clip(projected, cycle(face), &mut triangles).is_none() {
            nonsimple += 1;
        }
    }
    if nonsimple > 0 {
        return fail(
            "FACE_POLYGON_NOT_SIMPLE",
            format!("{} crossed themselves", count(nonsimple, "face")),
        );
    }
    let mut overlap = 0;
    for (i, &tri) in triangles.iter().enumerate() {
        overlap += triangles[i + 1..]
            .iter()
            .filter(|&&t| overlaps(projected, tri, t))
            .count();
    }
    if overlap > 0 {
        return fail(
            "INTERIOR_OVERLAP",
            format!("{} overlapped", count(overlap, "triangle pair")),
        );
    }
    Ok(())
}
