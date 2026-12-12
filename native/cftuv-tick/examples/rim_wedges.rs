//! Optional mesh and error budgets select a bounded, non-equivalent rim simplification.
//! Neither mode modifies the original COMMIT or the Blender mesh.
#[path = "rim_wedges/reduction.rs"]
mod reduction;
use cftuv_tick::{
    admit::PRODUCT_LIFT_LAW,
    domain::{CertificateOrder, SILHOUETTE_TOPOLOGY, UV_DIRECT_STRIP},
    export::{
        snapshot::{
            self,
            analyzer::{analyze_with_classifier, select, SourceBuffers},
            Request,
        },
        RetryReport,
    },
    frames::STATION_MODEL_STRIP,
    full_audit, TickPolicy,
};
use serde::{de::IgnoredAny, Deserialize};
use serde_json::{json, Value};
use std::{
    collections::{HashMap, HashSet},
    fs,
};

#[derive(Deserialize)]
struct Source {
    name: Option<String>,
    v: Vec<[f32; 3]>,
    e: Vec<[i32; 2]>,
    f: Vec<Vec<i32>>,
    seam: Vec<i64>,
}

// CFCB v1 encodes structs as positional rows.
#[derive(Deserialize)]
struct Face {
    _id: IgnoredAny,
    keys: Vec<String>,
    uv: Vec<[f64; 2]>,
    region: String,
    claim: String,
    provenance: [Vec<String>; 4],
}

#[derive(Deserialize)]
struct Station {
    _id: IgnoredAny,
    key: String,
    region: String,
    claim: String,
    s: String,
    r: String,
    model: String,
    lineage: Vec<String>,
}

#[derive(Deserialize)]
struct Batch {
    _vertices: IgnoredAny,
    faces: Vec<Face>,
    stations: Vec<Station>,
    _regions: IgnoredAny,
    boundary: Vec<(String, Vec<String>)>,
    interfaces: Vec<(String, Vec<String>)>,
    _diagnostics: IgnoredAny,
    _normals: IgnoredAny,
}

fn decode(bytes: &[u8]) -> Batch {
    let mut input = bytes.strip_prefix(b"CFCB\x01").expect("expected CFCB v1");
    let mut field = || {
        let size = u32::from_le_bytes(input[..4].try_into().unwrap()) as usize;
        let (value, rest) = input[4..].split_at(size);
        input = rest;
        value
    };
    for _ in 0..8 {
        field();
    }
    let batch = serde_json::from_slice(field()).unwrap();
    assert!(input.is_empty());
    batch
}

fn edge<'a>(a: &'a str, b: &'a str) -> [&'a str; 2] {
    [a.min(b), a.max(b)]
}

fn candidates(domain: i64, batch: &Batch) -> Vec<Value> {
    let mut incident = HashMap::<_, Vec<usize>>::new();
    for (index, face) in batch.faces.iter().enumerate() {
        for (a, b) in face.keys.iter().zip(face.keys.iter().cycle().skip(1)) {
            incident.entry(edge(a, b)).or_default().push(index);
        }
    }
    let mut rim = HashMap::new();
    let mut source = HashMap::new();
    let mut protected = HashSet::new();
    for (id, path) in batch.boundary.iter().chain(&batch.interfaces) {
        let mut parts = id.split(':');
        let (edges, region) = match (parts.next(), parts.next(), parts.next()) {
            (Some("boundary"), Some("RIM"), Some(region)) => (&mut rim, region),
            (Some("boundary"), Some("SOURCE"), Some(region)) => (&mut source, region),
            _ => {
                protected.extend(path.iter().map(String::as_str));
                continue;
            }
        };
        for pair in path.windows(2) {
            let e = edge(&pair[0], &pair[1]);
            if edges.insert(e, region).is_some() {
                protected.extend(e);
            }
        }
    }
    let stations: HashMap<_, _> = batch
        .stations
        .iter()
        .map(|s| ((&s.region, &s.key), s))
        .collect();
    assert_eq!(stations.len(), batch.stations.len());
    batch
        .faces
        .iter()
        .enumerate()
        .filter_map(|(triangle, t)| {
            let keys = &t.keys;
            if keys.len() != 3 {
                return None;
            }
            let locate = |prefix: &str| keys.iter().position(|key| key.starts_with(prefix));
            let (tip, node, clip) = (locate("src:")?, locate("node:")?, locate("clip:")?);
            let outer = edge(&keys[node], &keys[clip]);
            let region = t.region.strip_prefix("region:")?;
            if rim.get(&outer)? != &region
                || incident[&outer] != [triangle]
                || keys.iter().any(|k| protected.contains(k.as_str()))
            {
                return None;
            }

            let station = |i: usize| {
                stations
                    .get(&(&t.region, &keys[i]))
                    .copied()
                    .filter(|s| s.claim == t.claim && s.model == STATION_MODEL_STRIP)
            };
            let (a, b, c) = (station(tip)?, station(node)?, station(clip)?);
            // Compare the canonical Decimal texts from the same assembly, never projected UVs.
            if a.r != "0E0" || a.s != b.s || b.r == "0E0" || b.r != c.r || a.lineage != b.lineage || b.lineage != c.lineage {
                return None;
            }

            // Exactly one opposite half-edge, with the same owner and both loop UVs.
            let neighbor = |i: usize| {
                let [j, k] = *incident.get(&edge(&keys[tip], &keys[i]))?.as_slice() else {
                    return None;
                };
                let index = if j == triangle { k } else { j };
                let face = &batch.faces[index];
                let (u, v) = if (tip + 1) % 3 == i { (i, tip) } else { (tip, i) };
                let start = face.keys.iter().position(|x| x == &keys[u])?;
                let end = (start + 1) % face.keys.len();
                (face.keys[end] == keys[v]
                    && face.region == t.region
                    && face.claim == t.claim
                    && face.uv[start] == t.uv[u]
                    && face.uv[end] == t.uv[v])
                    .then_some((index, if u == tip { start } else { end }))
            };
            let (quad, corner) = neighbor(node)?;
            let (fold, _) = neighbor(clip)?;
            let q = &batch.faces[quad];
            if q.keys.len() != 4
                || q.keys.contains(&keys[clip])
                || q.keys.iter().collect::<HashSet<_>>().len() != 4
                || batch.faces[fold].provenance != t.provenance
            {
                return None;
            }
            // A clipped fragment can also have four corners. Require a true strip
            // quad reaching the exposed SOURCE chain at the end of the spoke.
            let next = &q.keys[(corner + 1) % 4];
            let other = if next == &keys[node] {
                &q.keys[(corner + 3) % 4]
            } else {
                next
            };
            let base = edge(&keys[tip], other);
            if !other.starts_with("src:") || source.get(&base)? != &region || incident[&base] != [quad] {
                return None;
            }
            let owner: u32 = t.claim.strip_prefix("claim:")?.parse().ok()?;
            Some(json!({
                "domain":domain, "triangle":triangle, "quad":quad, "tip":tip, "node":node, "clip":clip,
                "fold_neighbor":fold, "owner":owner, "region":region, "ring_uv":t.uv, "quad_uv":q.uv
            }))
        })
        .collect()
}

fn main() {
    let args: Vec<_> = std::env::args().collect();
    assert!(
        matches!(args.len(), 5 | 8),
        "rim_wedges <wall-src.json> <alpha> <density> <output.json> [<mesh.json> <max_rim_fraction> <max_uv_fraction>]"
    );
    let [_, path, alpha, density, output, extra @ ..] = args.as_slice() else {
        unreachable!()
    };
    let src: Source = serde_json::from_slice(&fs::read(path).unwrap()).unwrap();
    let mut flags = vec![0; src.e.len()];
    for &i in &src.seam {
        flags[i as usize] = 1;
    }
    let mut loops = Vec::new();
    let mut starts = Vec::new();
    let mut sizes = Vec::new();
    for face in &src.f {
        starts.push(loops.len() as i32);
        sizes.push(face.len() as i32);
        loops.extend_from_slice(face);
    }
    let buffers = SourceBuffers {
        positions: src.v.as_flattened(),
        edge_vertices: src.e.as_flattened(),
        edge_seams: &flags,
        loop_vertices: &loops,
        face_starts: &starts,
        face_sizes: &sizes,
    };
    let analysis = analyze_with_classifier(
        buffers,
        src.name.as_deref().unwrap_or("rounded_wall_noise_top"),
        None,
        |p| panic!("missing loop classification {p:?}"),
    )
    .unwrap();
    let facts = select(&analysis, &src.seam).unwrap();
    let request = Request {
        revision: facts.revision,
        request_id: Some(facts.request_id),
        alpha: alpha.clone(),
        density: Some(density.parse().unwrap()),
        reach: Some([1, 2]),
        stretch: Some([21, 50]),
        orders: vec!["NATIVE".into(); 4],
        code_identity: "rim_wedges".into(),
        ..Default::default()
    };
    let policy = TickPolicy {
        uv_policy_id: UV_DIRECT_STRIP.into(),
        topology_law: SILHOUETTE_TOPOLOGY.into(),
        lift_law: PRODUCT_LIFT_LAW.into(),
        decal_offset: "0.005".into(),
        certificate: CertificateOrder::DEFAULT,
        full_checks: true,
    };
    let mut proposals = Vec::new();
    for patch in &facts.patches {
        let domain = snapshot::prepare(patch, &request, &mut RetryReport::default()).unwrap();
        let audit = full_audit(&domain, &request.alpha, &policy).unwrap();
        let records = audit
            .commit_records
            .unwrap_or_else(|| panic!("domain {} {} {}", patch.id, audit.outcome, audit.detail));
        let batch = decode(&records.into_bytes().unwrap());
        proposals.extend(candidates(patch.id, &batch));
    }
    let result = if let [mesh, rim, uv] = extra {
        reduction::select(
            &fs::read(mesh).unwrap(),
            proposals,
            alpha.parse().unwrap(),
            [rim.parse().unwrap(), uv.parse().unwrap()],
        )
    } else {
        Value::Array(proposals)
    };
    fs::write(output, serde_json::to_vec(&result).unwrap()).unwrap();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn strip() -> Batch {
        let header = json!([["carrier"], ["edge"], ["use"], ["lineage"]]);
        serde_json::from_value(json!([
            null,
            [
                [
                    "t",
                    ["src:a", "node:x", "clip:c"],
                    [[0, 0], [1, 1], [0, 1]],
                    "region:3",
                    "claim:7",
                    header
                ],
                [
                    "q",
                    ["src:a", "src:b", "node:y", "node:x"],
                    [[0, 0], [2, 0], [2, 1], [1, 1]],
                    "region:3",
                    "claim:7",
                    [["other"], [], [], []]
                ],
                [
                    "f",
                    ["src:l", "src:a", "clip:c", "node:d"],
                    [[-1, 0], [0, 0], [0, 1], [-1, 1]],
                    "region:3",
                    "claim:7",
                    header
                ]
            ],
            [
                [
                    "s",
                    "src:a",
                    "region:3",
                    "claim:7",
                    "1E0",
                    "0E0",
                    STATION_MODEL_STRIP,
                    ["run"]
                ],
                [
                    "n",
                    "node:x",
                    "region:3",
                    "claim:7",
                    "1E0",
                    "1E0",
                    STATION_MODEL_STRIP,
                    ["run"]
                ],
                [
                    "c",
                    "clip:c",
                    "region:3",
                    "claim:7",
                    "9E-1",
                    "1E0",
                    STATION_MODEL_STRIP,
                    ["run"]
                ]
            ],
            null,
            [
                ["boundary:RIM:3:0", ["node:y", "node:x", "clip:c", "node:d"]],
                ["boundary:SOURCE:3:0", ["src:l", "src:a", "src:b"]]
            ],
            [],
            null,
            null
        ]))
        .unwrap()
    }

    #[test]
    fn rotated_triangle_uses_local_loop_offsets_and_claim_ordinal() {
        let mut batch = strip();
        batch.faces[0].keys.rotate_left(1);
        batch.faces[0].uv.rotate_left(1);
        let proposals = candidates(5, &batch);
        assert_eq!(
            proposals,
            vec![json!({
                "domain":5, "triangle":0,"quad":1,"fold_neighbor":2,"tip":2,"node":0,"clip":1,
                "owner":7,"region":"3","ring_uv":batch.faces[0].uv,"quad_uv":batch.faces[1].uv
            })]
        );
    }

    fn exclude(change: impl FnOnce(&mut Batch)) {
        let mut batch = strip();
        change(&mut batch);
        assert!(candidates(5, &batch).is_empty());
    }

    #[test]
    fn require_exposed_uninterrupted_rim_without_contact_or_interface() {
        exclude(|b| b.boundary[0].0 = "boundary:WALL:3:0".into());
        exclude(|b| b.boundary[0].1.insert(2, "clip:other".into()));
        exclude(|b| {
            b.boundary.push((
                "boundary:CONTACT:3:0".into(),
                vec!["clip:c".into(), "node:z".into()],
            ))
        });
        exclude(|b| {
            b.interfaces.push((
                "interface:3:7:0".into(),
                vec!["src:a".into(), "node:x".into()],
            ))
        });
        exclude(|b| b.faces[2].keys[3] = "node:x".into());
    }

    #[test]
    fn exclude_station_break_fan_and_foreign_ownership() {
        exclude(|b| b.stations[0].r = "1E-9".into());
        exclude(|b| b.stations[1].s = "100000000000000000001E-20".into());
        exclude(|b| b.stations[1].model = "FAN".into());
        exclude(|b| b.stations[2].lineage.clear());
        exclude(|b| b.faces[1].region = "region:7".into());
        exclude(|b| b.faces[1].claim = "claim:3".into());
    }

    #[test]
    fn require_opposite_manifold_quad_and_preserve_uv_and_fold() {
        exclude(|b| b.boundary[1].1.truncate(2));
        exclude(|b| b.boundary[1].0 = "boundary:SOURCE:5:0".into());
        exclude(|b| b.faces[1].keys[1] = "clip:other".into());
        exclude(|b| {
            b.faces[1].keys.remove(1);
            b.faces[1].uv.remove(1);
        });
        exclude(|b| {
            b.faces[1].keys.reverse();
            b.faces[1].uv.reverse();
        });
        exclude(|b| b.faces[2].keys[0] = "node:x".into());
        exclude(|b| b.faces[1].uv[3][0] += f64::EPSILON);
        exclude(|b| b.faces[2].uv[1][0] += f64::EPSILON);
        exclude(|b| b.faces[2].provenance[0].clear());
    }
}
