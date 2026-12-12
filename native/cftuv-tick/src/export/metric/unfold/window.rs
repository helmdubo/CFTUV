//! A wall with a window and a tube both have two boundary cycles. A cut is
//! unnecessary if the original hinge placement closes and embeds the hole.
use super::*;

fn nested(mesh: &Mesh, topology: &Topology, chart: &Coordinates) -> Result<bool> {
    let (points, _) = integers(chart);
    let ids: Vec<_> = chart.keys().cloned().collect();
    let ranks: BTreeMap<_, _> = ids.iter().enumerate().map(|(i, v)| (v, i)).collect();
    let boundary: Vec<_> = topology
        .boundary
        .iter()
        .map(|&(t, i)| {
            let p = &mesh.triangles[t].2;
            [ranks[&p[i]], ranks[&p[(i + 1) % 3]]]
        })
        .collect();
    let cycles = projection::loops(&ids, &boundary)?;
    let [a, b] = cycles.as_slice() else {
        return Ok(false);
    };
    let (outer, hole) = if exact::area_sign(&points, a) > 0 {
        (a, b)
    } else {
        (b, a)
    };
    Ok(exact::area_sign(&points, outer) > 0
        && exact::area_sign(&points, hole) < 0
        && projection::inside(&points, hole[0], outer))
}

// BFS places each vertex only once. Check *all* edges, including those closing
// a cycle, before binding any chain. |sqrt(a)-sqrt(b)| <= one source grid step.
fn closes(mesh: &Mesh, chart: &Coordinates) -> bool {
    let cell2 = Rat::reduced(IBig::ONE, UBig::from(mesh.source_scale as u64).pow(2));
    for (_, _, v) in &mesh.triangles {
        for i in 0..3 {
            let (p, q) = (&v[i], &v[(i + 1) % 3]);
            let diff = minus(&chart[p], &chart[q]);
            let a = inner(&diff, &diff);
            let b = squared(&mesh.positions[p], &mesh.positions[q]);
            let delta = a.add(&b).sub(&cell2);
            if delta.signum() > 0 && delta.mul(&delta) > Rat::from_i64(4).mul(&a).mul(&b) {
                return false;
            }
        }
    }
    true
}

pub(super) fn try_whole(mesh: &Mesh) -> Result<Option<Chart>> {
    let topo = topology(mesh)?;
    let hinge = hinge::propose(mesh, &topo)?;
    let exact = hinge.exact()?;
    if !closes(mesh, &exact) {
        return Ok(None);
    }
    let candidate = Candidate::from_coordinates(mesh, &topo, exact)?;
    if candidate.raw.outside != 0
        || candidate.raw.flipped != 0
        || candidate.raw.degenerate != 0
        || candidate.overlap.0 != 0
        || !nested(mesh, &topo, &candidate.exact)?
    {
        return Ok(None);
    }
    let classes = fans::classify(mesh, &topo)?;
    let Ok(accepted) = search(mesh, &topo, &classes, &candidate, &mesh.straight)? else {
        return Ok(None);
    };
    if accepted.stretch.degenerate != 0 || !nested(mesh, &topo, &accepted.nodes)? {
        return Ok(None);
    }
    let selected = Selection {
        hinge_band: Some(accepted.stretch.worst_band_squared_upper.clone()),
        accepted,
        arap: false,
        law: "HINGE_CLOSED_WINDOW_V1",
        arap_band: None,
        arap_refusal: None,
        previous: mesh.previous_refusals.clone(),
    };
    describe(&classes, selected).map(Some)
}
