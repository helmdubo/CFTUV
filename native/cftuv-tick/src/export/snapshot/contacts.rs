//! SOURCE_CONTACT_GAP_V1. A binary64 box only prunes pairs. Every contact is decided on exact dyadics.
use super::{invalid, refused, PatchFacts, Result};
use crate::covered::{format_g, format_g6};
use cftuv_core::{num::UBig, pyfloat::rat_to_f64, rat::Rat};
use cftuv_frame::dyadic::Dyadic;
use std::collections::{BTreeMap, BTreeSet};

type Point = [Rat; 3];
type Edge = [i64; 2];
type Candidate = (Rat, i64, Edge, Rat);
type Crossing = (Rat, i64, Edge, Edge);

fn exact(x: f64) -> Rat {
    let d = Dyadic::of(x).expect("finite source coordinate");
    Rat::reduced(d.lifted(d.e.min(0)), UBig::ONE << (-d.e).max(0) as usize)
}
fn sub(a: &Point, b: &Point) -> Point {
    std::array::from_fn(|k| a[k].sub(&b[k]))
}
fn dot(a: &Point, b: &Point) -> Rat {
    a.iter()
        .zip(b)
        .fold(Rat::zero(), |s, (x, y)| s.add(&x.mul(y)))
}
fn squared_point(p: &Point, a: &Point, b: &Point) -> Option<(Rat, Rat)> {
    let u = sub(b, a);
    let w = sub(p, a);
    let length = dot(&u, &u);
    let along = dot(&w, &u);
    if along.signum() <= 0 || along >= length {
        return None;
    }
    let t = along.div(&length).ok()?;
    Some((dot(&w, &w).sub(&along.mul(&t)), t))
}

fn squared_crossing(a: &Point, b: &Point, c: &Point, d: &Point) -> Option<Rat> {
    let (u, v, w) = (sub(b, a), sub(d, c), sub(a, c));
    let (uu, vv, uv, uw, vw) = (
        dot(&u, &u),
        dot(&v, &v),
        dot(&u, &v),
        dot(&u, &w),
        dot(&v, &w),
    );
    let det = uu.mul(&vv).sub(&uv.mul(&uv));
    let s = uv.mul(&vw).sub(&vv.mul(&uw));
    let t = uu.mul(&vw).sub(&uv.mul(&uw));
    if s.signum() <= 0 || t.signum() <= 0 || s >= det || t >= det {
        return None;
    }
    Some(dot(&w, &w).add(&s.mul(&uw).sub(&t.mul(&vw)).div(&det).ok()?))
}

fn distance(q: &Rat) -> f64 {
    rat_to_f64(q).unwrap_or(f64::INFINITY).sqrt()
}
fn length(q: &Rat) -> String {
    let d = distance(q);
    if d < 1e-3 {
        format!("{} µm", format_g(d * 1e6, 2))
    } else {
        format!("{} mm", format_g(d * 1e3, 2))
    }
}

fn report(
    patch: i64,
    extent: f64,
    gap: f64,
    mut points: Vec<Candidate>,
    mut crossings: Vec<Crossing>,
) -> Result<()> {
    if points.is_empty() && crossings.is_empty() {
        return Ok(());
    }
    points.sort_unstable();
    crossings.sort_unstable();
    let (name, mut first, ids, noun) = if let Some((d, id, [a, b], [c, e])) = crossings.first() {
        ("SOURCE_FACE_SELF_INTERSECTION",format!("face {id} crosses itself, its edges {a}-{b} and {c}-{e} pass {} apart — rebuild the face",length(d)),
        crossings.iter().map(|c|c.1).collect::<BTreeSet<_>>(),"faces")
    } else {
        let (d, id, [a, b], _) = &points[0];
        (
            "SOURCE_T_VERTEX",
            format!(
                "vertex {id} lies {} from edge {a}-{b} — merge or dissolve it",
                length(d)
            ),
            points.iter().map(|p| p.1).collect(),
            "vertices",
        )
    };
    if ids.len() > 1 {
        let mut shown = ids
            .iter()
            .take(4)
            .map(i64::to_string)
            .collect::<Vec<_>>()
            .join(", ");
        if ids.len() > 4 {
            shown.push_str(", ...");
        }
        first.push_str(&format!(
            " (patch {patch}: {} such {noun}: {shown})",
            ids.len()
        ));
    }
    let mut lines=vec![format!("{name}: {first}"),
        format!("record: patch {patch}, extent {} m, contact gap {} m; {} T-vertices, {} face self-intersections",
        format_g6(extent),format_g(gap,3),points.len(),crossings.len())];
    if crossings.is_empty() {
        for (q, id, [a, b], t) in points {
            lines.push(format!(
                "  vertex {id} lies {} m from edge {a}-{b}, at {:.4} of its length",
                format_g(distance(&q), 3),
                rat_to_f64(&t).unwrap()
            ));
        }
    } else {
        for (q, id, [a, b], [c, d]) in crossings {
            lines.push(format!(
                "  face {id}: edges {a}-{b} and {c}-{d} pass {} m apart",
                format_g(distance(&q), 3)
            ));
        }
    }
    Err(refused(name, lines.join("\n")))
}

pub(super) fn preflight(patch: &PatchFacts, positions: &BTreeMap<i64, [f64; 3]>) -> Result<()> {
    let mut edges = BTreeSet::new();
    let mut vertices = BTreeSet::new();
    for face in &patch.faces {
        for (i, &a) in face.vertices.iter().enumerate() {
            vertices.insert(a);
            let b = face.vertices[(i + 1) % face.vertices.len()];
            if a != b {
                edges.insert([a.min(b), a.max(b)]);
            }
        }
    }
    if vertices.is_empty() {
        return Ok(());
    }
    let mut ordered: Vec<_> = vertices.into_iter().collect();
    let span: [f64; 3] = std::array::from_fn(|axis| {
        let (lo, hi) = ordered
            .iter()
            .map(|id| positions[id][axis])
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                (lo.min(x), hi.max(x))
            });
        hi - lo
    });
    let axis = (0..3).max_by(|&a, &b| span[a].total_cmp(&span[b])).unwrap();
    let extent = span[axis];
    if !extent.is_finite() {
        return Err(invalid("source extent exceeds binary64"));
    }
    let gap = exact(extent).mul(&Rat::reduced(7.into(), 1_000_000u32.into()));
    let limit = gap.mul(&gap);
    let gap = rat_to_f64(&gap).unwrap();
    let margin = gap * 2.;
    ordered.sort_unstable_by(|a, b| positions[a][axis].total_cmp(&positions[b][axis]));
    let bounds = |a, b| -> [(f64, f64); 3] {
        let p = positions[&a];
        let q = positions[&b];
        std::array::from_fn(|i| (p[i].min(q[i]) - margin, p[i].max(q[i]) + margin))
    };
    let point = |id: i64| positions[&id].map(exact);
    let mut points = Vec::new();
    for [a, b] in edges {
        let bbox = bounds(a, b);
        let start = ordered.partition_point(|v| positions[v][axis] < bbox[axis].0);
        for &v in &ordered[start..] {
            let p = positions[&v];
            if p[axis] > bbox[axis].1 {
                break;
            }
            if v == a || v == b || (0..3).any(|i| p[i] < bbox[i].0 || p[i] > bbox[i].1) {
                continue;
            }
            if let Some((d, t)) = squared_point(&point(v), &point(a), &point(b)) {
                if !d.is_zero() && d <= limit {
                    points.push((d, v, [a, b], t));
                }
            }
        }
    }
    let mut crossings = Vec::new();
    for face in &patch.faces {
        let cycle = &face.vertices;
        if cycle.len() < 4 {
            continue;
        }
        let sides: Vec<_> = cycle
            .iter()
            .enumerate()
            .map(|(i, &a)| {
                let b = cycle[(i + 1) % cycle.len()];
                (a, b, bounds(a, b))
            })
            .collect();
        for (i, &(a, b, u)) in sides.iter().enumerate() {
            for &(c, d, v) in sides.iter().skip(i + 2) {
                if a == b
                    || c == d
                    || [a, b].iter().any(|&x| x == c || x == d)
                    || (0..3).any(|k| u[k].0 > v[k].1 || v[k].0 > u[k].1)
                {
                    continue;
                }
                if let Some(q) = squared_crossing(&point(a), &point(b), &point(c), &point(d)) {
                    if q <= limit {
                        crossings.push((q, face.id, [a, b], [c, d]));
                    }
                }
            }
        }
    }
    report(patch.id, extent, gap, points, crossings)
}
