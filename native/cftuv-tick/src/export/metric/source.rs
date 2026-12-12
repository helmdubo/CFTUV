use super::*;

pub(super) fn snap_notes(grid: &cftuv_frame::GridFacts) -> Vec<String> {
    let skipped: Vec<_> = grid
        .trials
        .iter()
        .filter(|t| t.passed && t.exponent != grid.exponent)
        .map(|t| (UBig::ONE << t.exponent as usize).to_string())
        .collect();
    if skipped.is_empty() {
        return Vec::new();
    }
    let scale = UBig::ONE << grid.exponent as usize;
    vec![format!("SOURCE_SNAP_PLANE_PRESERVED_SCALE_V1: source scale {scale} (step 1/{scale}) chosen over {} finer scale(s) that restore the intended right angles but tear the patch plane (skipped_scales=[{}], reason=RELATIONS_RESTORED_PLANE_TORN, trials={})",skipped.len(),skipped.join(","),grid.trials.len())]
}

// The exact plane has two snaps. Even if each is within budget, their sum
// can keep a source vertex off its host and split a shared seam at offset.
// Try one finer chart only when it brings every vertex within the original
// source step. Internal straight-chain stations have their own binder.
pub(super) fn preserve_hosts(
    metric: &mut Metric,
    positions: &[[f64; 3]],
    snapshot: &SnapshotFacts,
) -> Result<()> {
    if snapshot
        .chains
        .iter()
        .any(|c| !c.closed && c.vertices.len() > 2)
    {
        return Ok(());
    }
    let Some(finer) = metric.base_scale.checked_mul(2) else {
        return Ok(());
    };
    let frame = &metric.frame;
    let Some(step) = &metric.grid.window_step else {
        return Ok(());
    };
    let limit = step.mul(step);
    let fits = |scale: i64| -> Result<bool> {
        let s = Rat::from_i64(scale);
        for ((_, u, v), host) in frame.coordinates.iter().zip(positions) {
            let (x, y) = (u.mul(&s), v.mul(&s));
            if x.is_integer() && y.is_integer() {
                continue;
            }
            let a = unfold::divide(&unfold::snap(&x), &s)?;
            let b = unfold::divide(&unfold::snap(&y), &s)?;
            let mut distance = Rat::zero();
            for (k, h) in host.iter().enumerate() {
                let q = frame.origin[k]
                    .add(&frame.basis_a[k].mul(&a))
                    .add(&frame.basis_b[k].mul(&b));
                let d = q.sub(&unfold::fraction(*h)?);
                distance = distance.add(&d.mul(&d));
            }
            if distance > limit {
                return Ok(false);
            }
        }
        Ok(true)
    };
    if !fits(metric.base_scale)? && fits(finer)? {
        metric.grid.snap_notes.push(format!(
            "PLANAR_HOST_LIFT_REFINED_V1: chart scale {} -> {finer} to keep every source vertex within one source cell",
            metric.base_scale
        ));
        metric.base_scale = finer;
    }
    Ok(())
}

pub(super) fn grid_failure(error: cftuv_frame::Decline, search: grid::Search) -> MetricFailure {
    if error.reason == Reason::Frame && error.detail.contains("non-zero basis A") {
        return unavailable("source vertices do not define a non-zero basis A");
    }
    if let Some((extent, lower, upper)) = search.window {
        let shown = |x| binary64(x).map(crate::covered::format_g6);
        return match (shown(&extent),shown(&lower),shown(&upper)){
            (Ok(e),Ok(l),Ok(u))=>refused(&error.detail,format!("шага решётки для этого патча не существует: габарит={e}, нижняя={l}, верхняя={u}")),
            (Err(e),_,_)|(_,Err(e),_)|(_,_,Err(e))=>e,
        };
    }
    if let Some((intended, trials)) = search.attempted {
        let tried = trials
            .iter()
            .map(|t| format!("{}→{}", UBig::ONE << t.exponent as usize, t.restored))
            .collect::<Vec<_>>()
            .join(", ");
        return refused(&error.detail,format!("ни один масштаб окна не восстановил задуманные отношения: задумано прямых={intended}, пробы (масштаб→восстановлено): {tried}"));
    }
    frame_failure(error)
}

use exact::{cross, dot, edges, pairs, relation_3d, sub, Edge, Relation, V3};

/// Closest points of two closed segments, measured before the snap on the common dyadic grid.
fn gap(points: &[V3], [a, b]: Edge, [c, d]: Edge) -> Rat {
    let u = sub(&points[b], &points[a]);
    let v = sub(&points[d], &points[c]);
    let w = sub(&points[a], &points[c]);
    let (uu, vv, uv, uw, vw) = (
        dot(&u, &u),
        dot(&v, &v),
        dot(&u, &v),
        dot(&u, &w),
        dot(&v, &w),
    );
    let clamp = |x: Rat| x.max(Rat::zero()).min(Rat::one());
    let ratio = |n: IBig, d: &IBig| Rat::reduced(n, magnitude(d));
    let (s, t) = if uu == IBig::ZERO {
        (
            Rat::zero(),
            if vv == IBig::ZERO {
                Rat::zero()
            } else {
                clamp(ratio(vw, &vv))
            },
        )
    } else if vv == IBig::ZERO {
        (clamp(ratio(-uw, &uu)), Rat::zero())
    } else {
        let determinant = &uu * &vv - &uv * &uv;
        let s = if determinant == IBig::ZERO {
            Rat::zero()
        } else {
            clamp(ratio(&uv * &vw - &vv * &uw, &determinant))
        };
        let t = Rat::from_int(uv.clone())
            .mul(&s)
            .add(&Rat::from_int(vw))
            .mul(&ratio(IBig::ONE, &vv));
        if t.signum() < 0 {
            (clamp(ratio(-uw, &uu)), Rat::zero())
        } else if t > Rat::one() {
            (clamp(ratio(uv - uw, &uu)), Rat::one())
        } else {
            (s, t)
        }
    };
    (0..3).fold(Rat::zero(), |sum, i| {
        let offset = Rat::from_int(w[i].clone())
            .add(&s.mul(&Rat::from_int(u[i].clone())))
            .sub(&t.mul(&Rat::from_int(v[i].clone())));
        sum.add(&offset.mul(&offset))
    })
}

pub(super) fn repr(text: &str) -> String {
    let quote = if text.contains('\'') && !text.contains('"') {
        '"'
    } else {
        '\''
    };
    let mut result = String::from(quote);
    for ch in text.chars() {
        match ch {
            '\n' => result.push_str("\\n"),
            '\t' => result.push_str("\\t"),
            '\r' => result.push_str("\\r"),
            c if c == quote || c == '\\' => {
                result.push('\\');
                result.push(c);
            }
            c if c.is_control() => result.push_str(&format!("\\x{:02x}", c as u32)),
            c => result.push(c),
        }
    }
    result.push(quote);
    result
}

fn record(scope: &Scope, source: &grid::Resolved, counts: embed::Counts) -> String {
    let names = scope
        .ids
        .iter()
        .map(|s| format!("SourceVertexId(value={})", repr(s)))
        .collect::<Vec<_>>()
        .join(", ");
    format!(concat!(
        "SourceSnapEmbeddingCertificateV1(snapping_law=<GridSnappingLawV1.SOURCE_ONLY_GRID_SNAP_V1: 'SOURCE_ONLY_GRID_SNAP_V1'>, ",
        "source_vertex_ids=({}), source_vertex_count={}, source_edge_count={}, intended_right_corner_count={}, ",
        "newly_coincident_vertex_pair_count={}, collapsed_nonzero_source_edge_count={}, new_nonadjacent_edge_intersection_count={}, ",
        "unclassifiable_source_corner_count={}, unchanged_unclassifiable_source_corner_count={}, degenerated_intended_right_corner_count={}, exact_pair_test_count={})"),
        names,scope.ids.len(),counts.source_edge_count,source.corners.intended.len(),counts.newly_coincident_vertex_pair_count,
        counts.collapsed_nonzero_source_edge_count,counts.new_nonadjacent_edge_intersection_count,source.corners.unclassifiable.len(),
        counts.unchanged_unclassifiable_source_corner_count,counts.degenerated_intended_right_corner_count,counts.exact_pair_test_count)
}

pub(super) fn check(scope: &Scope, source: &grid::Resolved) -> Result<()> {
    let input = &scope.input;
    let counts = embed::counts(source, &input.faces, &input.edge_names).map_err(frame_failure)?;
    let merged = counts.newly_coincident_vertex_pair_count;
    let collapsed = counts.collapsed_nonzero_source_edge_count;
    let contacts = counts.new_nonadjacent_edge_intersection_count;
    let degenerate = counts.degenerated_intended_right_corner_count;
    if merged | collapsed | contacts | degenerate == 0 {
        return Ok(());
    }
    let short = |i: usize| scope.ids[i].rsplit(':').next().unwrap_or("");
    let name = |[a, b]: Edge| format!("{}-{}", short(a), short(b));
    let shown = |d: Rat| -> Result<String> {
        let square = d.mul(&grid::scaled_rational(IBig::ONE, 2 * source.e_min));
        Ok(crate::covered::format_g(binary64(&square)?.sqrt(), 2))
    };
    let before = &source.lifted;
    let after = &source.snapped;
    let distance = |a: usize, b: usize| {
        let delta = sub(&before[a], &before[b]);
        shown(Rat::from_int(dot(&delta, &delta)))
    };
    let count = |n: u64, noun: &str| format!("{n} {noun}{}", if n == 1 { "" } else { "s" });
    let scale = format!("after snap to 2^-{}", source.facts.exponent);
    let mut first = "first: not located".to_owned();
    let (outcome, summary) = if merged > 0 {
        let found = (0..before.len()).find_map(|a| {
            (a + 1..before.len())
                .find(|&b| before[a] != before[b] && after[a] == after[b])
                .map(|b| (a, b))
        });
        if let Some((a, b)) = found {
            first = format!(
                "first {} and {}, {} m apart",
                short(a),
                short(b),
                distance(a, b)?
            );
        }
        (
            "SOURCE_SNAP_VERTEX_INJECTIVITY_VIOLATED",
            format!("{} merged {scale}; {first}", count(merged, "vertex pair")),
        )
    } else if collapsed > 0 {
        if let Some([a, b]) = edges(&input.faces, false)
            .into_iter()
            .find(|&[a, b]| before[a] != before[b] && after[a] == after[b])
        {
            first = format!("first edge {}, {} m long", name([a, b]), distance(a, b)?);
        }
        (
            "SOURCE_SNAP_NONZERO_EDGE_COLLAPSED",
            format!("{} collapsed {scale}; {first}", count(collapsed, "edge")),
        )
    } else if contacts > 0 {
        for (a, b) in pairs(&edges(&input.faces, false)) {
            if relation_3d(before, a, b) == Relation::Apart
                && relation_3d(after, a, b) != Relation::Apart
            {
                first = format!(
                    "first edge {} × {}, {} m apart",
                    name(a),
                    name(b),
                    shown(gap(before, a, b))?
                );
                break;
            }
        }
        (
            "SOURCE_SNAP_NEW_NONADJACENT_EDGE_INTERSECTION",
            format!("{} {scale}; {first}", count(contacts, "contact")),
        )
    } else {
        for corner in &source.corners.intended {
            let [a, b, c] = corner.map(|v| v as usize);
            if cross(&sub(&after[a], &after[b]), &sub(&after[c], &after[b]))
                .iter()
                .all(|x| x == &IBig::ZERO)
            {
                first = format!(
                    "first at vertex {} ({}-{}-{})",
                    short(b),
                    short(a),
                    short(b),
                    short(c)
                );
                break;
            }
        }
        (
            "SOURCE_SNAP_INTENDED_RIGHT_CORNER_DEGENERATED",
            format!(
                "{} degenerated {scale}; {first}",
                count(degenerate, "intended right corner")
            ),
        )
    };
    let mut line = format!("{outcome}: {summary}");
    if line.chars().count() > 240 {
        line = format!("{line:.239}…");
    }
    Err(refused(
        outcome,
        format!("{line}\nrecord: {}", record(scope, source, counts)),
    ))
}
