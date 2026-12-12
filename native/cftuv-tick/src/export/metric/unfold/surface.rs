//! SOURCE_VERTEX_ANGLE_WEIGHTED_NORMAL_V1 uses the entire source fan, including both sides of a cut.
use super::*;
use cftuv_prepared::{OpposedTriangle, OppositionLine, SurfaceLift};
type V = [f64; 3];

fn difference(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    std::array::from_fn(|i| a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3])
}
fn unit(v: V) -> Option<V> {
    let length = dot(v, v).sqrt();
    (length > 0.).then(|| v.map(|x| x / length))
}

fn refusal(detail: String) -> SurfaceLift {
    SurfaceLift::Refused {
        outcome: "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE".into(),
        detail,
    }
}

fn position(p: &[Rat; 3]) -> Result<V> {
    Ok([binary64(&p[0])?, binary64(&p[1])?, binary64(&p[2])?])
}

pub(super) fn attach(
    metric: &mut Metric,
    mesh: &Mesh,
    chart: Chart,
    source_of: &BTreeMap<String, String>,
    scope: &Scope,
) -> Result<()> {
    let source = |id: &String| source_of.get(id).cloned().unwrap_or_else(|| id.clone());
    let mut normals = BTreeMap::new();
    let mut sums = BTreeMap::<String, V>::new();
    for (id, _, vertices) in &mesh.triangles {
        let [a, b, c] = vertices.each_ref().map(|v| position(&mesh.positions[v]));
        let points = [a?, b?, c?];
        let Some(n) = unit(cross(
            difference(points[1], points[0]),
            difference(points[2], points[0]),
        )) else {
            metric.lift_refusal = Some(refusal(format!("triangle {id} has no normal")));
            return Ok(());
        };
        normals.insert(id, n);
        for i in 0..3 {
            let a = difference(points[(i + 1) % 3], points[i]);
            let b = difference(points[(i + 2) % 3], points[i]);
            let area = cross(a, b);
            let angle = dot(area, area).sqrt().atan2(dot(a, b));
            let sum = sums.entry(source(&vertices[i])).or_default();
            for k in 0..3 {
                sum[k] += angle * n[k];
            }
        }
    }
    for (vertex, v) in &mut sums {
        // A virtual cut through one strip face must not introduce two
        // independent offset planes at the same rail station.
        let contribution = scope.section_normals.get(vertex).copied().unwrap_or(*v);
        let Some(n) = unit(contribution) else {
            metric.lift_refusal = Some(refusal(format!(
                "the angle-weighted normal of vertex {vertex} is zero"
            )));
            return Ok(());
        };
        *v = n;
    }
    let ids: Vec<_> = chart.nodes.keys().cloned().collect();
    let ranks: BTreeMap<_, _> = ids.iter().enumerate().map(|(i, id)| (id, i)).collect();
    let mut triangles = Vec::new();
    let mut least = None::<(f64, &str, usize)>;
    let mut owned = BTreeSet::new();
    for (id, face, v) in &mesh.triangles {
        let n = v.each_ref().map(|k| sums[&source(k)]);
        let cosines = n.map(|axis| dot(axis, normals[id]));
        for (k, value) in cosines.into_iter().enumerate() {
            if least.is_none_or(|x| value < x.0) {
                least = Some((value, id, k));
            }
        }
        if let Some(i) = cosines.iter().position(|&x| x <= 0.) {
            let worst = cosines.into_iter().fold(f64::INFINITY, f64::min);
            let total = std::array::from_fn(|j| n[0][j] + n[1][j] + n[2][j]);
            let floor = unit(total)
                .map(|mean| {
                    n.into_iter()
                        .map(|axis| dot(axis, mean))
                        .fold(f64::INFINITY, f64::min)
                })
                .filter(|x| *x > 0.);
            let vertex = source(&v[i]);
            metric.opposed.push(OpposedTriangle {
                triangle: id.as_str().into(),
                vertex: vertex.as_str().into(),
                worst,
                floor,
            });
            if floor.is_none() {
                metric.lift_refusal = Some(refusal(format!(
                    "the offset normal of vertex {vertex} opposes the normal of its triangle {id}"
                )));
                return Ok(());
            }
        }
        triangles.push(lift::OwnerTriangle {
            name: id.clone(),
            face: face.clone(),
            corners: v.each_ref().map(|k| ranks[k]),
        });
        owned.insert(face);
    }
    let mut faces = Vec::new();
    let cut_right: BTreeSet<_> = metric
        .band
        .iter()
        .flat_map(|b| &b.sides)
        .filter(|s| matches!(s.role, cftuv_domain_topology::BandRole::CutRight))
        .map(|s| (s.start.as_str(), s.end.as_str()))
        .collect();
    let mut next_edge = u32::try_from(scope.input.edge_names.len())
        .map_err(|_| Decline::Input("CHART_EDGE_RANGE".into()))?;
    for face in &scope.input.faces {
        if !owned.contains(&face.key) {
            continue;
        }
        let mut face = face.clone();
        let mut vertices = Vec::new();
        for (i, &rank) in face.vertices.iter().enumerate() {
            let id = metric
                .chart_cycles
                .get(&face.key)
                .and_then(|v| v.get(i))
                .unwrap_or(&scope.ids[rank as usize]);
            let index = ranks
                .get(id)
                .copied()
                .ok_or_else(|| Decline::Input(format!("DEVELOPABLE_SUPPORT_VERTEX: {id}")))?;
            vertices.push(index as u32);
        }
        for (i, edge) in face.edges.iter_mut().enumerate() {
            let a = &ids[vertices[i] as usize];
            let b = &ids[vertices[(i + 1) % vertices.len()] as usize];
            if cut_right.contains(&(a.as_str(), b.as_str())) {
                *edge = next_edge;
                next_edge = next_edge
                    .checked_add(1)
                    .ok_or_else(|| Decline::Input("CHART_EDGE_RANGE".into()))?;
            }
        }
        face.vertices = vertices;
        faces.push(face);
    }
    let boundary = exact::edges(&faces, true);
    let mut notes = chart.notes;
    if let Some((value, id, i)) = least {
        notes.after.insert(0,["DEVELOPABLE_OFFSET_MIN_GAP_COSINE".into(),"domain".into(),format!("offset_min_gap_cosine={} (source triangle {id}, corner {i}): the offset lifts the decal above a source triangle by offset * cosine; recorded, not thresholded",format_g(value,9))]);
    }
    if !metric.opposed.is_empty() {
        notes.opposition = Some(OppositionLine {
            at: u64::from(least.is_some()),
            outcome: "SURFACE_OFFSET_OPPOSITION_TOLERATED".into(),
            token: "domain".into(),
        });
    }
    let (points, divisor) = integers(&chart.nodes);
    let positions = ids.iter().map(|id| mesh.positions[id].clone()).collect();
    let normals = ids.iter().map(|id| sums[&source(id)]).collect();
    metric.recipe = Some(Recipe {
        ids,
        chart: points,
        divisor,
        positions,
        normals: Some(normals),
        boundary,
        triangles,
        notes,
    });
    Ok(())
}
