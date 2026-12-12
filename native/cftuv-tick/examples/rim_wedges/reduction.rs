//! Evaluate a subset against the final chord, including both nodes when a quad has two wedges.
use serde::Deserialize;
use serde_json::{json, Value};
use std::collections::{BTreeMap, HashSet};

type Vec3 = [f64; 3];
type Uv = [f64; 2];
type Check<T> = Result<T, &'static str>;
const PASS: &str = "RIM_NODE_REMOVED";

#[derive(Deserialize)]
struct Attributes {
    cftuv_domain: Vec<i64>,
    cftuv_owner: Vec<u32>,
}

#[derive(Deserialize)]
struct Mesh {
    w: f64,
    v: Vec<Vec3>,
    f: Vec<Vec<usize>>,
    uv: Vec<Vec<Uv>>,
    e: Vec<[usize; 2]>,
    seam: Vec<usize>,
    attrs: Attributes,
}

struct Wedge {
    row: Value,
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
    fn new(m: &Mesh) -> Self {
        let mut topo = Self::default();
        for (i, f) in m.f.iter().enumerate() {
            assert_eq!(f.len(), m.uv[i].len());
            topo.domains
                .entry(m.attrs.cftuv_domain[i])
                .or_default()
                .push(i);
            for (&a, &b) in f.iter().zip(f.iter().cycle().skip(1)) {
                topo.corners.entry(a).or_default().push(i);
                topo.edges.entry(edge(a, b)).or_default().push((i, a < b));
            }
        }
        for &i in &m.seam {
            let [a, b] = m.e[i];
            topo.seams.insert(edge(a, b));
        }
        for &[a, b] in &m.e {
            if topo.edges.entry(edge(a, b)).or_default().is_empty() {
                topo.loose.extend([a, b]);
            }
        }
        topo
    }

    fn bind(&self, m: &Mesh, row: &mut Value) -> Check<(usize, Wedge)> {
        let local = |key: &str| row[key].as_u64().unwrap() as usize;
        let faces = self
            .domains
            .get(&row["domain"].as_i64().unwrap())
            .ok_or("DOMAIN_MISSING")?;
        let global = |key: &str| faces.get(local(key)).copied().ok_or("FACE_MISSING");
        let (t, q, h) = (
            global("triangle")?,
            global("quad")?,
            global("fold_neighbor")?,
        );
        let (i, j, k) = (local("tip"), local("node"), local("clip"));
        if m.f[t].len() != 3 || m.f[q].len() != 4 {
            return Err("RING_SIZE");
        }
        let (a, b, c) = (m.f[t][i], m.f[t][j], m.f[t][k]);
        for (key, index) in [
            ("global_triangle", t),
            ("global_quad", q),
            ("global_fold_neighbor", h),
            ("global_tip", a),
            ("global_node", b),
            ("global_clip", c),
        ] {
            row[key] = index.into();
        }
        if [t, q, h]
            .iter()
            .any(|&f| row["owner"] != m.attrs.cftuv_owner[f])
        {
            return Err("OWNER_MISMATCH");
        }
        for (f, key) in [(t, "ring_uv"), (q, "quad_uv")] {
            let expected: Vec<[f32; 2]> = serde_json::from_value(row[key].clone()).unwrap();
            if !m.uv[f].iter().map(|uv| uv.map(|u| u as f32)).eq(expected) {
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
                let uv = |g: usize| m.uv[g][m.f[g].iter().position(|p| *p == y).unwrap()];
                if uv(t) != uv(f) {
                    return Err("FOLD_OR_SPOKE_UV");
                }
            }
        }
        let uv = &m.uv[t];
        if self.edges[&edge(b, c)].len() != 1 || [uv[i][1], uv[j][1], uv[k][1]] != [0., 1., 1.] {
            return Err("NOT_EXPOSED_STRIP");
        }
        Ok((
            q,
            Wedge {
                row: row.take(),
                triangle: t,
                node: b,
                clip: c,
                clip_uv: uv[k],
            },
        ))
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
    let mut ring: [usize; 4] = m.f[q].as_slice().try_into().unwrap();
    let mut uv: [Uv; 4] = m.uv[q].as_slice().try_into().unwrap();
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

pub fn select(bytes: &[u8], proposals: Vec<Value>, alpha: f64, limit: [f64; 2]) -> Value {
    assert!(limit.iter().all(|x| x.is_finite() && *x >= 0.));
    let m: Mesh = serde_json::from_slice(bytes).unwrap();
    let topo = Topology::new(&m);
    let mut accepted = Vec::new();
    let mut kept = Vec::new();
    let mut groups = Vec::new();
    let mut by_quad = BTreeMap::<_, Vec<_>>::new();
    for mut row in proposals {
        let result = if m.w > 0. && m.w as f32 == alpha as f32 {
            topo.bind(&m, &mut row)
        } else {
            Err("WIDTH_MISMATCH")
        };
        match result {
            Ok((q, w)) => by_quad.entry(q).or_default().push(w),
            Err(reason) => {
                row["reason"] = reason.into();
                kept.push(row);
            }
        }
    }
    let mut proposed = HashSet::new();
    let mut conflicts = HashSet::new();
    let mut evaluated = Vec::new();
    for (q, mut wedges) in by_quad {
        assert!(wedges.len() <= 2);
        wedges.sort_by(|a, b| a.clip_uv[0].total_cmp(&b.clip_uv[0]));
        let mut trials = vec![Trial::default()];
        for mask in 1usize..(1 << wedges.len()) {
            let chosen: Vec<_> = wedges
                .iter()
                .enumerate()
                .filter_map(|(i, w)| (mask & (1 << i) != 0).then_some(w))
                .collect();
            let mut trial = Trial::default();
            trial.reason = measure(&m, &topo, q, &chosen, limit, &mut trial)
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
        groups.push(json!({"global_quad":q,"accepted_count":best.count_ones(),
            "rim_fraction":selected.rim,"uv_fraction":selected.uv}));
        for (i, w) in wedges.into_iter().enumerate() {
            let mut row = w.row;
            let bit = 1 << i;
            // For a keep, report the failed attempt to include it in the winning subset.
            let trial = &trials[best | bit];
            row["reason"] = trial.reason.into();
            if let Some(&[t, r, u]) = trial.samples.get(&w.clip) {
                row["projection"] = t.into();
                row["rim_fraction"] = r.into();
                row["uv_fraction"] = u.into();
            }
            if best & bit != 0 {
                accepted.push(row);
            } else {
                kept.push(row);
            }
        }
    }
    json!({"accepted":accepted,"kept":kept,"groups":groups})
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pair() -> (Value, Vec<Value>) {
        // Two station nodes at x=1 and x=3, with the fold clips at x=0 and x=4.
        let m = json!({
            "w":1, "attrs":{"cftuv_domain":[7,7,7,7,7],"cftuv_owner":[2,2,2,2,2]},
            "v":[[0,0,0],[4,0,0],[3,1,0],[1,1,0],[0,1,0],[4,1,0],[-1,1,0],[5,0,0]],
            "f":[[0,1,2,3],[0,3,4],[1,5,2],[0,4,6],[1,7,5]],
            "e":[[0,3],[0,4],[1,5],[1,2],[2,3],[0,1],[2,5],[3,4],[4,6],[0,6],[1,7],[5,7]],"seam":[],
            "uv":[[[0,0],[4,0],[3,1],[1,1]],[[0,0],[1,1],[0,1]],[[4,0],[4,1],[3,1]],
                  [[0,0],[0,1],[-1,1]],[[4,0],[5,0],[4,1]]]
        });
        let row = |t: usize| {
            json!({"domain":7,"owner":2,"triangle":t,"quad":0,"fold_neighbor":t+2,
            "tip":0,"node":t,"clip":3-t,"ring_uv":m["uv"][t],"quad_uv":m["uv"][0]})
        };
        let rows = vec![row(1), row(2)];
        (m, rows)
    }

    fn run(mesh: &Value, rows: Vec<Value>, budget: [f64; 2]) -> Value {
        select(&serde_json::to_vec(mesh).unwrap(), rows, 1., budget)
    }

    #[test]
    fn simultaneous_chord_has_ordered_projections() {
        let (m, p) = pair();
        let out = run(&m, p, [0., 0.]);
        assert_eq!(out["groups"][0]["accepted_count"], 2);
        assert_eq!(out["accepted"][0]["projection"], 0.75);
        assert_eq!(out["accepted"][1]["projection"], 0.25);
        assert_eq!(out["accepted"][0]["global_clip"], 4);
    }

    #[test]
    fn two_valid_single_removals_can_exceed_joint_budget() {
        let (mut m, mut p) = pair();
        m["v"][2][2] = 0.03.into();
        m["v"][3][2] = 0.03.into();
        let out = run(&m, p.clone(), [0.025, 0.01]);
        assert_eq!(out["groups"][0]["accepted_count"], 1);
        assert_eq!(out["kept"][0]["reason"], "RIM_BUDGET");
        p.reverse();
        assert_eq!(out, run(&m, p, [0.025, 0.01]));
    }

    #[test]
    fn uv_budget_is_independent_of_rim_distance() {
        let (mut m, mut p) = pair();
        p.truncate(1);
        m["v"][3][0] = 1.5.into();
        let out = run(&m, p, [0.1, 0.1]);
        assert_eq!(out["kept"][0]["reason"], "UV_BUDGET");
        assert_eq!(out["kept"][0]["rim_fraction"], 0.);
    }

    #[test]
    fn check_actual_mesh_before_removing_any_node() {
        let reject = |reason: &str, change: fn(&mut Value)| {
            let (mut m, mut p) = pair();
            p.truncate(1);
            change(&mut m);
            assert_eq!(run(&m, p, [1., 1.])["kept"][0]["reason"], reason);
        };
        reject("OWNER_MISMATCH", |m| {
            m["attrs"]["cftuv_owner"][0] = 3.into()
        });
        reject("LOOP_UV_MISMATCH", |m| m["uv"][1][1][0] = 1.1.into());
        reject("SEAM", |m| m["seam"] = json!([1]));
        reject("NODE_IN_USE", |m| {
            m["e"].as_array_mut().unwrap().push(json!([3, 7]))
        });
        reject("NORMAL_INVERSION", |m| m["v"][4][1] = (-1).into());
        reject("CHORD_CONFLICT", |m| m["v"][4] = m["v"][2].clone());
    }
}
