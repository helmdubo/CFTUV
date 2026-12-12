//! Final-mesh strip simplification. COMMIT rows authorize ordinary rim removal.
//! Explicit triangular junction anchors also permit local turns on lean frames.
mod provenance;
mod reduction;
mod turn;
pub use crate::commit::CommitData;
pub use provenance::proposals;
pub use reduction::{inspect, Report};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, HashSet};
pub use turn::reduce_turns;

#[derive(Debug)]
pub struct Mesh {
    pub w: f64,
    pub v: Vec<[f64; 3]>,
    pub f: Vec<Vec<usize>>,
    pub uv: Vec<Vec<[f64; 2]>>,
    pub seams: Vec<[usize; 2]>,
    pub domains: Vec<i64>,
    pub owners: Vec<i32>,
}

#[derive(Debug)]
pub struct Reduction {
    pub mesh: Mesh,
    pub removed: usize,
    pub turns: usize,
    pub kept: BTreeMap<String, usize>,
    /// For a changed layout, new vertex/loop index -> original index.
    pub vertex_map: Vec<usize>,
    pub loop_map: Vec<usize>,
}

#[derive(Serialize, Deserialize)]
pub struct Proposal {
    domain: i64,
    triangle: usize,
    quad: usize,
    tip: usize,
    node: usize,
    clip: usize,
    fold_neighbor: usize,
    owner: u32,
    #[serde(default)]
    region: String,
    ring_uv: Vec<[f64; 2]>,
    quad_uv: Vec<[f64; 2]>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    fan_transition: bool,
}

fn validate(m: &Mesh, limit: [f64; 2]) -> Result<(), String> {
    if !m.w.is_finite() || m.w <= 0. || limit.iter().any(|x| !x.is_finite() || *x < 0.) {
        return Err("RIM_INVALID_LIMIT_OR_WIDTH".into());
    }
    let n = m.f.len();
    if n != m.uv.len()
        || n != m.domains.len()
        || n != m.owners.len()
        || m.v.iter().flatten().any(|n| !n.is_finite())
        || m.uv.iter().flatten().flatten().any(|n| !n.is_finite())
        || m.seams.iter().flatten().any(|&i| i >= m.v.len())
        || m.f.iter().zip(&m.uv).any(|(f, uv)| {
            f.len() != uv.len()
                || f.len() < 3
                || f.iter().any(|&i| i >= m.v.len())
                || if f.len() <= 8 {
                    f.iter().enumerate().any(|(i, v)| f[..i].contains(v))
                } else {
                    f.iter().collect::<HashSet<_>>().len() != f.len()
                }
        })
    {
        return Err("RIM_INVALID_MESH".into());
    }
    Ok(())
}

pub fn reduce(
    mesh: Mesh,
    records: &[(i64, &CommitData)],
    limit: [f64; 2],
) -> Result<Reduction, String> {
    reduce_turns(mesh, records, Some(limit), &HashSet::new())
}

fn ordinary(
    mesh: &Mesh,
    records: &[(i64, &CommitData)],
    limit: [f64; 2],
) -> Result<(Report, BTreeMap<String, usize>), String> {
    let mut wanted: HashSet<_> = mesh
        .uv
        .iter()
        .zip(&mesh.domains)
        .filter_map(|(uv, &d)| {
            (uv.len() == 3
                && uv.iter().filter(|p| p[1] == 1.).count() == 2
                && uv.iter().any(|p| p[1] == 0.))
            .then_some(d)
        })
        .collect();
    let mut proposals_all = Vec::new();
    let mut seen = HashSet::new();
    let mut kept = BTreeMap::new();
    for &(domain, record) in records {
        if !seen.insert(domain) {
            return Err("RIM_DUPLICATE_DOMAIN".into());
        }
        if !wanted.remove(&domain) {
            continue;
        }
        let id = record.identity();
        if id[3].parse::<f32>().ok() != Some(mesh.w as f32)
            || id[2] != crate::export::snapshot::domain_id(id[0], domain)
        {
            *kept.entry("RIM_RECORD_MISMATCH".into()).or_default() += 1;
            continue;
        }
        proposals_all.extend(proposals(domain, record)?);
    }
    if !wanted.is_empty() {
        kept.insert("RIM_MISSING_COMMIT".into(), wanted.len());
    }
    let report = reduction::inspect_validated(mesh, &[], proposals_all, mesh.w, limit)?;
    Ok((report, kept))
}

fn compact(
    mut mesh: Mesh,
    report: Report,
    pairs: Vec<turn::Pair>,
    mut kept: BTreeMap<String, usize>,
) -> Result<Reduction, String> {
    for row in report.kept {
        *kept.entry(row.reason.to_owned()).or_default() += 1;
    }
    let turns = pairs.len();
    let removed = report.accepted.len() + turns;
    let mut vertex_map = Vec::new();
    let mut loop_map = Vec::new();
    if removed == 0 {
        return Ok(Reduction {
            mesh,
            removed,
            turns,
            kept,
            vertex_map,
            loop_map,
        });
    }
    let mut replace = HashMap::new();
    let mut drop = HashSet::new();
    let starts: Vec<_> = mesh
        .f
        .iter()
        .scan(0usize, |i, f| {
            let start = *i;
            *i += f.len();
            Some(start)
        })
        .collect();
    let ordinary = report.accepted.into_iter().map(|row| {
        let id = row.ids.ok_or("RIM_BIND_FAILED")?;
        Ok::<_, &str>(turn::Pair {
            discard: id.global_triangle,
            node: id.global_node,
            clip: id.global_clip,
            corner: row.proposal.clip,
        })
    });
    for pair in ordinary.chain(pairs.into_iter().map(Ok)) {
        let turn::Pair {
            discard: t,
            node,
            clip,
            corner: k,
        } = pair?;
        if !drop.insert(t)
            || replace
                .insert(node, (clip, mesh.uv[t][k], starts[t] + k))
                .is_some()
        {
            return Err("RIM_REPLACEMENT_CONFLICT".into());
        }
    }
    if replace.values().any(|(v, _, _)| replace.contains_key(v))
        || mesh.seams.iter().flatten().any(|v| replace.contains_key(v))
    {
        return Err("RIM_REPLACEMENT_CONFLICT".into());
    }
    let mut to_new = vec![0; mesh.v.len()];
    let mut i = 0;
    mesh.v.retain(|_| {
        let keep = !replace.contains_key(&i);
        if keep {
            to_new[i] = vertex_map.len();
            vertex_map.push(i);
        }
        i += 1;
        keep
    });
    for v in mesh.seams.iter_mut().flatten() {
        *v = to_new[*v];
    }
    let mut dst = 0;
    for (face, &start) in starts.iter().enumerate() {
        if drop.contains(&face) {
            continue;
        }
        for (k, v) in mesh.f[face].iter_mut().enumerate() {
            if let Some(&(clip, uv, source)) = replace.get(v) {
                mesh.uv[face][k] = uv;
                *v = clip;
                loop_map.push(source);
            } else {
                loop_map.push(start + k);
            }
            *v = to_new[*v];
        }
        mesh.f.swap(dst, face);
        mesh.uv.swap(dst, face);
        mesh.domains.swap(dst, face);
        mesh.owners.swap(dst, face);
        dst += 1;
    }
    mesh.f.truncate(dst);
    mesh.uv.truncate(dst);
    mesh.domains.truncate(dst);
    mesh.owners.truncate(dst);
    Ok(Reduction {
        mesh,
        removed,
        turns,
        kept,
        vertex_map,
        loop_map,
    })
}
