use super::Proposal;
use crate::frames::{STATION_MODEL_FAN, STATION_MODEL_STRIP};
use serde::{de::IgnoredAny, Deserialize};
use std::collections::{HashMap, HashSet};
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

pub fn proposals(domain: i64, data: &crate::commit::CommitData) -> Result<Vec<Proposal>, String> {
    let bytes = data.encode().map_err(|e| e.reason())?;
    let mut input = bytes
        .strip_prefix(b"CFCB\x01")
        .ok_or("RIM_RECORD_VERSION")?;
    let mut field = || -> Option<&[u8]> {
        let size = u32::from_le_bytes(input.get(..4)?.try_into().ok()?) as usize;
        let payload = input.get(4..4 + size)?;
        input = &input[4 + size..];
        Some(payload)
    };
    for _ in 0..8 {
        field().ok_or("RIM_RECORD_TRUNCATED")?;
    }
    let batch: Batch = serde_json::from_slice(field().ok_or("RIM_RECORD_TRUNCATED")?)
        .map_err(|_| "RIM_RECORD_INVALID")?;
    if !input.is_empty() || batch.faces.iter().any(|f| f.keys.len() != f.uv.len()) {
        return Err("RIM_RECORD_SHAPE".into());
    }
    candidates(domain, &batch)
}
fn edge<'a>(a: &'a str, b: &'a str) -> [&'a str; 2] {
    [a.min(b), a.max(b)]
}

fn candidates(domain: i64, batch: &Batch) -> Result<Vec<Proposal>, String> {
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
    if stations.len() != batch.stations.len() {
        return Err("RIM_STATION_AMBIGUOUS".into());
    }
    // A fan and the adjacent strip carry different station records at the same
    // vertex. Check the complete edited footprint, including the far end of q.
    let fan_keys: HashSet<_> = batch
        .stations
        .iter()
        .filter(|s| s.model == STATION_MODEL_FAN)
        .map(|s| &s.key)
        .collect();
    Ok(batch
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
            if a.r != "0E0"
                || a.s != b.s
                || b.r == "0E0"
                || b.r != c.r
                || a.lineage != b.lineage
                || b.lineage != c.lineage
            {
                return None;
            }

            // Exactly one opposite half-edge, with the same owner and both loop UVs.
            let neighbor = |i: usize| {
                let [j, k] = *incident.get(&edge(&keys[tip], &keys[i]))?.as_slice() else {
                    return None;
                };
                let index = if j == triangle { k } else { j };
                let face = &batch.faces[index];
                let (u, v) = if (tip + 1) % 3 == i {
                    (i, tip)
                } else {
                    (tip, i)
                };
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
            if !other.starts_with("src:")
                || source.get(&base)? != &region
                || incident[&base] != [quad]
            {
                return None;
            }
            let owner: u32 = t.claim.strip_prefix("claim:")?.parse().ok()?;
            Some(Proposal {
                domain,
                triangle,
                quad,
                tip,
                node,
                clip,
                fold_neighbor: fold,
                owner,
                region: region.to_owned(),
                ring_uv: t.uv.clone(),
                quad_uv: q.uv.clone(),
                fan_transition: keys.iter().chain(&q.keys).any(|k| fan_keys.contains(k)),
            })
        })
        .collect())
}
#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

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
        let proposals = serde_json::to_value(candidates(5, &batch).unwrap()).unwrap();
        assert_eq!(
            proposals,
            json!([{
                "domain":5, "triangle":0,"quad":1,"fold_neighbor":2,"tip":2,"node":0,"clip":1,
                "owner":7,"region":"3","ring_uv":batch.faces[0].uv,"quad_uv":batch.faces[1].uv
            }])
        );
    }

    fn exclude(change: impl FnOnce(&mut Batch)) {
        let mut batch = strip();
        change(&mut batch);
        assert!(candidates(5, &batch).unwrap().is_empty());
    }

    fn mesh() -> crate::rim::Mesh {
        crate::rim::Mesh {
            w: 1.,
            v: vec![
                [0., 0., 0.],
                [1., 1., 0.],
                [0., 1., 0.],
                [2., 0., 0.],
                [2., 1., 0.],
                [-1., 0., 0.],
                [-1., 1., 0.],
            ],
            f: vec![vec![0, 1, 2], vec![0, 3, 4, 1], vec![5, 0, 2, 6]],
            uv: strip().faces.into_iter().map(|f| f.uv).collect(),
            seams: vec![[0, 3], [5, 0]],
            domains: vec![5; 3],
            owners: vec![7; 3],
        }
    }

    #[test]
    fn fan_at_far_corner_of_quad_protects_the_transition() {
        let mut batch = strip();
        batch.stations.push(
            serde_json::from_value(json!([
                "fan",
                "node:y",
                "region:4",
                "claim:8",
                "2E0",
                "1E0",
                STATION_MODEL_FAN,
                ["corner"]
            ]))
            .unwrap(),
        );
        let m = mesh();
        let report =
            crate::rim::inspect(&m, &[], candidates(5, &batch).unwrap(), 1., [0.2, 0.1]).unwrap();
        let result = crate::rim::compact(m, report, vec![], Default::default()).unwrap();
        assert_eq!(result.removed, 0);
        assert_eq!(result.kept["RIM_FAN_TRANSITION"], 1);
        assert_eq!(result.mesh.uv, mesh().uv);
    }

    #[test]
    fn compact_references_clip_loop_even_when_triangle_precedes_quad() {
        let m = mesh();
        let report =
            crate::rim::inspect(&m, &[], candidates(5, &strip()).unwrap(), 1., [0., 0.]).unwrap();
        let result = crate::rim::compact(m, report, vec![], Default::default()).unwrap();
        assert_eq!(result.removed, 1);
        assert_eq!(result.mesh.f, [vec![0, 2, 3, 1], vec![4, 0, 1, 5]]);
        assert_eq!(result.mesh.seams, [[0, 2], [4, 0]]);
        assert_eq!(result.mesh.domains, [5, 5]);
        assert_eq!(result.mesh.owners, [7, 7]);
        assert_eq!(result.vertex_map, [0, 2, 3, 4, 5, 6]);
        assert_eq!(result.loop_map, [3, 4, 5, 2, 7, 8, 9, 10]);
        assert_eq!(result.mesh.uv[0][3], [0., 1.]);
    }

    #[test]
    fn no_full_record_is_named_and_keeps_original_geometry() {
        let result = crate::rim::reduce(mesh(), &[], [0.2, 0.1]).unwrap();
        assert_eq!(result.removed, 0);
        assert_eq!(result.kept["RIM_MISSING_COMMIT"], 1);
        assert_eq!(result.mesh.f, mesh().f);
        assert_eq!(result.mesh.uv, mesh().uv);
        assert!(result.loop_map.is_empty() && result.vertex_map.is_empty());
    }

    #[test]
    fn invalid_input_declines_before_indexing() {
        let mut malformed = mesh();
        malformed.f[0][0] = usize::MAX;
        assert_eq!(
            crate::rim::reduce(malformed, &[], [0., 0.]).unwrap_err(),
            "RIM_INVALID_MESH"
        );
        assert_eq!(
            crate::rim::reduce(mesh(), &[], [0., f64::NAN]).unwrap_err(),
            "RIM_INVALID_LIMIT_OR_WIDTH"
        );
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
