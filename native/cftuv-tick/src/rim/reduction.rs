//! Evaluate a subset against the final chord, including both nodes when a quad has two wedges.
use super::{Mesh, Proposal};
use serde::Serialize;
use std::collections::{BTreeMap, HashSet};

type Vec3 = [f64; 3];
type Uv = [f64; 2];
type Check<T> = Result<T, &'static str>;
const PASS: &str = "RIM_NODE_REMOVED";

#[derive(Serialize, Default)]
pub struct Report {
    pub(super) accepted: Vec<Row>,
    pub(super) kept: Vec<Row>,
    groups: Vec<Group>,
}
#[derive(Serialize)]
struct Group {
    global_quad: usize,
    accepted_count: u32,
    rim_fraction: f64,
    uv_fraction: f64,
}
#[derive(Serialize)]
pub(super) struct Row {
    #[serde(flatten)]
    pub(super) proposal: Proposal,
    #[serde(flatten)]
    pub(super) ids: Option<Indices>,
    pub(super) reason: &'static str,
    #[serde(flatten)]
    sample: Option<Sample>,
}
#[derive(Serialize)]
struct Sample {
    projection: f64,
    rim_fraction: f64,
    uv_fraction: f64,
}
#[derive(Serialize, Clone, Copy)]
pub(super) struct Indices {
    pub(super) global_triangle: usize,
    pub(super) global_quad: usize,
    global_fold_neighbor: usize,
    global_tip: usize,
    pub(super) global_node: usize,
    pub(super) global_clip: usize,
}
struct Wedge {
    row: Row,
    triangle: usize,
    node: usize,
    clip: usize,
    clip_uv: Uv,
}

fn edge(a: usize, b: usize) -> [usize; 2] {
    [a.min(b), a.max(b)]
}
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}
fn normal(a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let [x, y, z] = sub(b, a);
    let [u, v, w] = sub(c, a);
    [y * w - z * v, z * u - x * w, x * v - y * u]
}
fn signed(a: Uv, b: Uv, c: Uv) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

#[derive(Default)]
struct Topology {
    domains: BTreeMap<i64, Vec<usize>>,
    corners: BTreeMap<usize, Vec<usize>>,
    edges: BTreeMap<[usize; 2], Vec<(usize, bool)>>,
    seams: HashSet<[usize; 2]>,
    loose: HashSet<usize>,
}

impl Topology {
    fn new(m: &Mesh, edges: &[[usize; 2]]) -> Self {
        let mut topo = Self::default();
        for (i, f) in m.f.iter().enumerate() {
            topo.domains.entry(m.domains[i]).or_default().push(i);
            for (&a, &b) in f.iter().zip(f.iter().cycle().skip(1)) {
                topo.corners.entry(a).or_default().push(i);
                topo.edges.entry(edge(a, b)).or_default().push((i, a < b));
            }
        }
        for &[a, b] in &m.seams {
            topo.seams.insert(edge(a, b));
        }
        for &[a, b] in edges {
            if topo.edges.entry(edge(a, b)).or_default().is_empty() {
                topo.loose.extend([a, b]);
            }
        }
        topo
    }

    fn bind(&self, m: &Mesh, row: &mut Row) -> Check<(usize, Uv)> {
        let p = &row.proposal;
        let faces = self.domains.get(&p.domain).ok_or("DOMAIN_MISSING")?;
        let global = |index: usize| faces.get(index).copied().ok_or("FACE_MISSING");
        let (t, q, h) = (
            global(p.triangle)?,
            global(p.quad)?,
            global(p.fold_neighbor)?,
        );
        let (i, j, k) = (p.tip, p.node, p.clip);
        if m.f[t].len() != 3 || m.f[q].len() != 4 || [i, j, k].iter().any(|&x| x >= 3) {
            return Err("RING_SIZE");
        }
        let (a, b, c) = (m.f[t][i], m.f[t][j], m.f[t][k]);
        row.ids = Some(Indices {
            global_triangle: t,
            global_quad: q,
            global_fold_neighbor: h,
            global_tip: a,
            global_node: b,
            global_clip: c,
        });
        if p.fan_transition {
            return Err("RIM_FAN_TRANSITION");
        }
        if [t, q, h]
            .iter()
            .any(|&f| m.owners[f].try_into().ok() != Some(p.owner))
        {
            return Err("OWNER_MISMATCH");
        }
        for (f, expected) in [(t, &p.ring_uv), (q, &p.quad_uv)] {
            let floats = |uv: &Uv| uv.map(|u| u as f32);
            if !m.uv[f].iter().map(floats).eq(expected.iter().map(floats)) {
                return Err("LOOP_UV_MISMATCH");
            }
        }
        if self.loose.contains(&b)
            || self.corners[&b].len() != 2
            || !self.corners[&b].contains(&q)
            || m.f[q].contains(&c)
        {
            return Err("NODE_IN_USE");
        }
        if self
            .seams
            .iter()
            .any(|e| e.contains(&b) || *e == edge(a, c))
        {
            return Err("SEAM");
        }
        for (x, f) in [(b, q), (c, h)] {
            let pair = &self.edges[&edge(a, x)];
            if pair.len() != 2 || pair[0].1 == pair[1].1 || !pair.iter().any(|r| r.0 == f) {
                return Err("SPOKE_OR_FOLD_INCIDENCE");
            }
            for y in [x, a] {
                let uv = |g: usize| {
                    m.f[g]
                        .iter()
                        .position(|p| *p == y)
                        .map(|i| m.uv[g][i])
                        .ok_or("FOLD_OR_SPOKE_UV")
                };
                if uv(t)? != uv(f)? {
                    return Err("FOLD_OR_SPOKE_UV");
                }
            }
        }
        let uv = &m.uv[t];
        if self.edges[&edge(b, c)].len() != 1 || [uv[i][1], uv[j][1], uv[k][1]] != [0., 1., 1.] {
            return Err("NOT_EXPOSED_STRIP");
        }
        Ok((q, uv[k]))
    }
}
#[derive(Default)]
struct Trial {
    rim: f64,
    uv: f64,
    samples: BTreeMap<usize, [f64; 3]>,
    reason: &'static str,
    chord: [usize; 2],
}

fn measure(
    m: &Mesh,
    topo: &Topology,
    q: usize,
    selected: &[&Wedge],
    limit: [f64; 2],
    out: &mut Trial,
) -> Check<()> {
    let mut ring: [usize; 4] = m.f[q].as_slice().try_into().map_err(|_| "RING_SIZE")?;
    let mut uv: [Uv; 4] = m.uv[q].as_slice().try_into().map_err(|_| "RING_SIZE")?;
    let start = (0..4)
        .find(|&i| uv[i][1] == 1. && uv[(i + 1) % 4][1] == 1.)
        .ok_or("NOT_STRIP")?;
    ring.rotate_left(start);
    uv.rotate_left(start);
    if uv.map(|p| p[1]) != [1., 1., 0., 0.] || topo.edges[&edge(ring[0], ring[1])].len() != 1 {
        return Err("NOT_EXPOSED_STRIP");
    }
    let old = ring.map(|v| m.v[v]);
    let before = uv;
    for side in 0..2 {
        if let Some(w) = selected.iter().find(|w| w.node == ring[side]) {
            ring[side] = w.clip;
            uv[side] = w.clip_uv;
        }
    }
    let xyz = ring.map(|v| m.v[v]);
    out.chord = edge(ring[0], ring[1]);
    if topo.edges.contains_key(&out.chord) || (0..4).any(|i| xyz[..i].contains(&xyz[i])) {
        return Err("CHORD_CONFLICT");
    }
    // Every consecutive triple covers both choices of diagonal. Check the old
    // triangles as well so reducing the rim cannot hide a pre-existing flip.
    let axis = normal(old[0], old[1], old[2]);
    let sign = signed(before[0], before[1], before[2]);
    for i in 0..4 {
        let (j, k) = ((i + 1) % 4, (i + 2) % 4);
        for rail in [uv, before] {
            if signed(rail[i], rail[j], rail[k]) * sign <= 0. {
                return Err("UV_INVERSION");
            }
        }
        let original = normal(old[i], old[j], old[k]);
        let replacement = normal(xyz[i], xyz[j], xyz[k]);
        if dot(original, axis) <= 0.
            || dot(replacement, axis) <= 0.
            || dot(original, replacement) <= 0.
        {
            return Err("NORMAL_INVERSION");
        }
    }
    for w in selected {
        let f = &m.f[w.triangle];
        let uv = &m.uv[w.triangle];
        if signed(uv[0], uv[1], uv[2]) * sign <= 0.
            || dot(normal(m.v[f[0]], m.v[f[1]], m.v[f[2]]), axis) <= 0.
        {
            return Err("WEDGE_INVERSION");
        }
    }
    let chord = sub(xyz[1], xyz[0]);
    let mut prev = 0.;
    for side in 0..2 {
        if old[side] == xyz[side] {
            if selected.iter().any(|w| w.clip == ring[side]) {
                return Err("COINCIDENT_NODE");
            }
            continue;
        }
        let delta = sub(old[side], xyz[0]);
        let t = dot(delta, chord) / dot(chord, chord);
        if !(prev < t && t < 1.) {
            return Err("PROJECTION_ORDER");
        }
        prev = t;
        let error = sub(delta, chord.map(|x| t * x));
        let rim = dot(error, error).sqrt() / m.w;
        let residual = (before[side][0] - (uv[0][0] + t * (uv[1][0] - uv[0][0]))).abs();
        out.rim = out.rim.max(rim);
        out.uv = out.uv.max(residual);
        out.samples.insert(ring[side], [t, rim, residual]);
    }
    if out.rim > limit[0] {
        return Err("RIM_BUDGET");
    }
    if out.uv > limit[1] {
        return Err("UV_BUDGET");
    }
    Ok(())
}

pub fn inspect(
    m: &Mesh,
    edges: &[[usize; 2]],
    proposals: Vec<Proposal>,
    alpha: f64,
    limit: [f64; 2],
) -> Result<Report, String> {
    super::validate(m, limit)?;
    inspect_validated(m, edges, proposals, alpha, limit)
}

pub(super) fn inspect_validated(
    m: &Mesh,
    edges: &[[usize; 2]],
    proposals: Vec<Proposal>,
    alpha: f64,
    limit: [f64; 2],
) -> Result<Report, String> {
    let mut result = Report::default();
    if proposals.is_empty() {
        return Ok(result);
    }
    let topo = Topology::new(m, edges);
    let mut by_quad = BTreeMap::<_, Vec<_>>::new();
    for p in proposals {
        let mut row = Row {
            proposal: p,
            ids: None,
            reason: "",
            sample: None,
        };
        let bound = if m.w as f32 == alpha as f32 {
            topo.bind(m, &mut row)
        } else {
            Err("WIDTH_MISMATCH")
        };
        match bound {
            Ok((q, clip_uv)) => {
                let ids = row.ids.ok_or("RIM_BIND_FAILED")?;
                by_quad.entry(q).or_default().push(Wedge {
                    row,
                    triangle: ids.global_triangle,
                    node: ids.global_node,
                    clip: ids.global_clip,
                    clip_uv,
                });
            }
            Err(reason) => {
                row.reason = reason;
                result.kept.push(row);
            }
        }
    }
    let mut proposed = HashSet::new();
    let mut conflicts = HashSet::new();
    let mut evaluated = Vec::new();
    for (q, mut wedges) in by_quad {
        if wedges.len() > 2 {
            return Err("RIM_GROUP_AMBIGUOUS".into());
        }
        wedges.sort_by(|a, b| a.clip_uv[0].total_cmp(&b.clip_uv[0]));
        let mut trials = vec![Trial::default()];
        for mask in 1usize..(1 << wedges.len()) {
            let chosen: Vec<_> = wedges
                .iter()
                .enumerate()
                .filter_map(|(i, w)| (mask & (1 << i) != 0).then_some(w))
                .collect();
            let mut trial = Trial::default();
            trial.reason = measure(m, &topo, q, &chosen, limit, &mut trial)
                .err()
                .unwrap_or(PASS);
            if trial.reason == PASS && !proposed.insert(trial.chord) {
                conflicts.insert(trial.chord);
            }
            trials.push(trial);
        }
        evaluated.push((q, wedges, trials));
    }
    // A new exposed edge cannot be contributed by two groups. Decline
    // ambiguous chords on both sides independent of enumeration order.
    for (q, wedges, mut trials) in evaluated {
        let mut best = 0usize;
        for mask in 1..trials.len() {
            if conflicts.contains(&trials[mask].chord) {
                trials[mask].reason = "CHORD_CONFLICT";
            }
            let trial = &trials[mask];
            let prev = &trials[best];
            // Ties prefer smaller rim error, then UV error, then lower clip U.
            if trial.reason == PASS
                && (mask.count_ones() > best.count_ones()
                    || (mask.count_ones() == best.count_ones()
                        && (trial.rim, trial.uv) < (prev.rim, prev.uv)))
            {
                best = mask;
            }
        }
        let selected = &trials[best];
        result.groups.push(Group {
            global_quad: q,
            accepted_count: best.count_ones(),
            rim_fraction: selected.rim,
            uv_fraction: selected.uv,
        });
        for (i, w) in wedges.into_iter().enumerate() {
            let mut row = w.row;
            let bit = 1 << i;
            // For a keep, report the failed attempt to include it in the winning subset.
            let trial = &trials[best | bit];
            row.reason = trial.reason;
            if let Some(&[t, r, u]) = trial.samples.get(&w.clip) {
                row.sample = Some(Sample {
                    projection: t,
                    rim_fraction: r,
                    uv_fraction: u,
                });
            }
            if best & bit != 0 {
                result.accepted.push(row);
            } else {
                result.kept.push(row);
            }
        }
    }
    Ok(result)
}
