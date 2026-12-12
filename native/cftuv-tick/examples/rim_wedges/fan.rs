use super::*;
use cftuv_tick::frames::STATION_MODEL_FAN;
use std::collections::{HashMap, HashSet};

fn body(data: &rim::CommitData) -> Value {
    let bytes = data.encode().unwrap();
    let mut rest = &bytes[5..];
    for _ in 0..8 {
        let len = u32::from_le_bytes(rest[..4].try_into().unwrap()) as usize;
        rest = &rest[4 + len..];
    }
    serde_json::from_slice(&rest[4..]).unwrap()
}

// The two upper segments next to the notch bend at the opposite end of
// the strip quad from each fan. Other bends are removable away from fans.
fn create() -> Source {
    let h = [
        0., 0.15, -0.05, 0.10, 0., 0., 0., 0., 0., -0.1, 0.05, 0., 0.2,
    ];
    let mut v = vec![];
    let mut f = vec![];
    let mut edges = std::collections::BTreeMap::<[i32; 2], usize>::new();
    for (i, &z) in h.iter().enumerate() {
        let y = [
            7., 7.5, 7.875, 8., 8., 8., 8.125, 8., 8., 8., 7.875, 7.5, 7.,
        ][i];
        let base = if i == 6 {
            1.9
        } else if i == 5 || i == 7 {
            2.05
        } else {
            2.
        };
        for z in [0., base, 4. + z] {
            v.push([i as f32, y, z]);
        }
        if i == 0 {
            continue;
        }
        let a = 3 * (i - 1) as i32;
        for j in 0..2 {
            if j == 1 && (5..9).contains(&i) {
                continue;
            }
            let b = a + j;
            let face = vec![b, b + 3, b + 4, b + 1];
            for (&u, &w) in face.iter().zip(face.iter().cycle().skip(1)) {
                *edges.entry([u.min(w), u.max(w)]).or_default() += 1;
            }
            f.push(face);
        }
    }
    let e = edges.keys().copied().collect::<Vec<_>>();
    let seam = edges
        .values()
        .enumerate()
        .filter_map(|(i, &n)| (n == 1).then_some(i as i64))
        .collect();
    Source {
        name: Some("folds_and_recess".into()),
        v,
        f,
        e,
        seam,
    }
}

// Collect full COMMIT patch rings in order, with domain-local keys. No host weld.
fn mesh(records: &[(i64, rim::CommitData)], w: f64) -> (rim::Mesh, HashSet<usize>) {
    let mut m = rim::Mesh {
        w,
        v: vec![],
        f: vec![],
        uv: vec![],
        domains: vec![],
        owners: vec![],
        seams: vec![],
    };
    let mut fans = HashSet::new();
    for (id, data) in records {
        let batch = body(data);
        let regions: HashSet<_> = batch[2]
            .as_array()
            .unwrap()
            .iter()
            .filter(|s| s[6] == STATION_MODEL_FAN)
            .map(|s| &s[2])
            .collect();
        let mut ids = HashMap::new();
        let normals: HashMap<_, [f64; 3]> = batch[7]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| (&v[0], serde_json::from_value(v[1].clone()).unwrap()))
            .collect();
        for v in batch[0].as_array().unwrap() {
            ids.insert(&v[0], m.v.len());
            let p: [f64; 3] = serde_json::from_value(v[1].clone()).unwrap();
            let n = normals.get(&v[0]).copied().unwrap_or_default();
            m.v.push(std::array::from_fn(|i| (p[i] + n[i] * 0.005) as f32 as f64));
        }
        for f in batch[1].as_array().unwrap() {
            if regions.contains(&f[3]) {
                fans.insert(m.f.len());
            }
            m.f.push(f[1].as_array().unwrap().iter().map(|k| ids[k]).collect());
            m.domains.push(*id);
            m.owners.push(
                f[4].as_str()
                    .unwrap()
                    .split(':')
                    .last()
                    .unwrap()
                    .parse()
                    .unwrap(),
            );
            m.uv.push(
                serde_json::from_value::<Vec<[f32; 2]>>(f[2].clone())
                    .unwrap()
                    .into_iter()
                    .map(|uv| uv.map(f64::from))
                    .collect(),
            );
        }
        for c in batch[5].as_array().unwrap() {
            for e in c[1].as_array().unwrap().windows(2) {
                m.seams.push([ids[&e[0]], ids[&e[1]]]);
            }
        }
    }
    (m, fans)
}

fn uv_area(ring: &[[f64; 2]]) -> f64 {
    ring.iter()
        .zip(ring.iter().cycle().skip(1))
        .map(|(a, b)| a[0] * b[1] - b[0] * a[1])
        .sum::<f64>()
        / 2.
}

fn verify(
    records: &[(i64, rim::CommitData)],
    width: f64,
    limit: [f64; 2],
) -> (usize, usize, usize) {
    let (m, fans) = mesh(records, width);
    let fan_vertices: HashSet<_> = fans.iter().flat_map(|&i| m.f[i].iter().copied()).collect();
    let protected: Vec<_> =
        m.f.iter()
            .enumerate()
            .filter_map(|(i, ring)| ring.iter().any(|k| fan_vertices.contains(k)).then_some(i))
            .collect();
    assert!(fans.is_empty() || protected.len() > fans.len());
    let refs = records
        .iter()
        .map(|(id, data)| (*id, data))
        .collect::<Vec<_>>();
    let mut out = rim::reduce(mesh(records, width).0, &refs, limit).unwrap();
    if out.removed == 0 {
        assert_eq!(out.mesh.f, m.f);
        assert_eq!(out.mesh.uv, m.uv);
        assert_eq!(out.mesh.v, m.v);
        assert_eq!(out.mesh.domains, m.domains);
        assert_eq!(out.mesh.owners, m.owners);
        assert_eq!(out.mesh.seams, m.seams);
        out.vertex_map = (0..m.v.len()).collect();
        out.loop_map = (0..m.f.iter().map(Vec::len).sum()).collect();
    }
    let mut starts = HashMap::new();
    let mut offset = 0;
    for (i, f) in out.mesh.f.iter().enumerate() {
        starts.insert(out.loop_map[offset], (i, offset));
        offset += f.len();
    }
    for &before in &protected {
        let first = m.f[..before].iter().map(Vec::len).sum::<usize>();
        let &(after, at) = starts.get(&first).expect("fan or transition removed");
        let face = &out.mesh.f[after];
        assert_eq!(face.len(), m.f[before].len());
        assert_eq!(out.mesh.domains[after], m.domains[before]);
        assert_eq!(out.mesh.owners[after], m.owners[before]);
        for (j, &v) in face.iter().enumerate() {
            assert_eq!(out.loop_map[at + j], first + j);
            assert_eq!(out.vertex_map[v], m.f[before][j]);
            assert_eq!(out.mesh.v[v], m.v[m.f[before][j]]);
            assert_eq!(
                out.mesh.uv[after][j].map(f64::to_bits),
                m.uv[before][j].map(f64::to_bits)
            );
        }
        let area = uv_area(&m.uv[before]);
        assert_ne!(area, 0.);
        assert_eq!(area, uv_area(&out.mesh.uv[after]));
    }
    eprintln!(
        "limits {limit:?} fans {} transitions {} removed {} kept {:?}",
        fans.len(),
        protected.len() - fans.len(),
        out.removed,
        out.kept
    );
    (
        fans.len(),
        out.removed,
        out.kept.get("RIM_FAN_TRANSITION").copied().unwrap_or(0),
    )
}

#[test]
fn preserve_fan_and_first_strip_ring_when_other_spokes_are_removed() {
    let width = "0.30138522386550903";
    for (density, count) in [2, 2, 4, 4, 6].into_iter().enumerate() {
        let records = audit_source(create(), width, &density.to_string());
        assert_eq!(records.len(), 1);
        for limit in [[0.05, 0.01], [0.2, 0.1]] {
            let (fans, removed, guarded) = verify(&records, width.parse().unwrap(), limit);
            assert_eq!((fans, guarded), (count, 2));
            assert!(removed > 0);
        }
    }
}

#[test]
#[ignore = "requires CFTUV_RIM_FIXTURES containing window-002/rounded_wall.002.json"]
fn window_fan_density() {
    let root = std::path::PathBuf::from(std::env::var_os("CFTUV_RIM_FIXTURES").unwrap());
    let path = root.join("window-002/rounded_wall.002.json");
    let mut counts = Vec::new();
    for density in 0..=4 {
        let records = materialize(path.to_str().unwrap(), "0.25", &density.to_string());
        assert_eq!(records.len(), 10);
        for limit in [[0.05, 0.01], [0.2, 0.1]] {
            let (fans, removed, _) = verify(&records, 0.25, limit);
            assert_eq!(fans == 0, density == 0);
            assert!(removed > 0);
            counts.push(fans);
        }
    }
    assert!(counts.last().unwrap() > &counts[2]);
    let saved = "0.30138522386550903";
    let records = materialize(path.to_str().unwrap(), saved, "1");
    assert_eq!(records.len(), 10);
    for limit in [[0.05, 0.01], [0.2, 0.1]] {
        let (fans, _, _) = verify(&records, saved.parse().unwrap(), limit);
        assert!(fans > 0);
    }
}
