//! Optional mesh and error budgets select a bounded, non-equivalent rim simplification.
//! Neither mode modifies the original COMMIT or the Blender mesh.
use cftuv_tick::{
    admit::PRODUCT_LIFT_LAW,
    domain::{CertificateOrder, SILHOUETTE_TOPOLOGY, UV_DIRECT_STRIP},
    export::{
        snapshot::{
            self,
            analyzer::{analyze_with_classifier, select as select_source, SourceBuffers},
            Request,
        },
        RetryReport,
    },
    full_audit, rim, TickPolicy,
};
use serde::Deserialize;
use serde_json::Value;
use std::fs;

#[derive(Deserialize)]
struct Source {
    name: Option<String>,
    v: Vec<[f32; 3]>,
    e: Vec<[i32; 2]>,
    f: Vec<Vec<i32>>,
    seam: Vec<i64>,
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
    let records = materialize(path, alpha, density);
    let proposals = records
        .iter()
        .flat_map(|(id, data)| rim::proposals(*id, data).unwrap())
        .collect();
    let result = if let [mesh, rim, uv] = extra {
        select(
            &fs::read(mesh).unwrap(),
            proposals,
            alpha.parse().unwrap(),
            [rim.parse().unwrap(), uv.parse().unwrap()],
        )
    } else {
        serde_json::to_value(proposals).unwrap()
    };
    fs::write(output, serde_json::to_vec(&result).unwrap()).unwrap();
}

fn materialize(path: &str, alpha: &str, density: &str) -> Vec<(i64, rim::CommitData)> {
    let src: Source = serde_json::from_slice(&fs::read(path).unwrap()).unwrap();
    audit_source(src, alpha, density)
}

fn audit_source(src: Source, alpha: &str, density: &str) -> Vec<(i64, rim::CommitData)> {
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
    let facts = select_source(&analysis, &src.seam).unwrap();
    let request = Request {
        revision: facts.revision,
        request_id: Some(facts.request_id),
        alpha: alpha.to_owned(),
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
    let mut out = Vec::new();
    for patch in &facts.patches {
        let domain = snapshot::prepare(patch, &request, &mut RetryReport::default()).unwrap();
        let audit = full_audit(&domain, &request.alpha, &policy).unwrap();
        let records = audit
            .commit_records
            .unwrap_or_else(|| panic!("domain {} {} {}", patch.id, audit.outcome, audit.detail));
        out.push((patch.id, records));
    }
    out
}

#[derive(Deserialize)]
struct Attributes {
    cftuv_domain: Vec<i64>,
    cftuv_owner: Vec<i32>,
}

#[derive(Deserialize)]
struct Mesh {
    w: f64,
    v: Vec<[f64; 3]>,
    f: Vec<Vec<usize>>,
    uv: Vec<Vec<[f64; 2]>>,
    e: Vec<[usize; 2]>,
    seam: Vec<usize>,
    attrs: Attributes,
}

fn select(bytes: &[u8], proposals: Vec<rim::Proposal>, alpha: f64, limit: [f64; 2]) -> Value {
    let (mesh, edges) = read_mesh(bytes);
    serde_json::to_value(rim::inspect(&mesh, &edges, proposals, alpha, limit).unwrap()).unwrap()
}

fn read_mesh(bytes: &[u8]) -> (rim::Mesh, Vec<[usize; 2]>) {
    let input: Mesh = serde_json::from_slice(bytes).unwrap();
    let mesh = rim::Mesh {
        w: input.w,
        v: input.v,
        f: input.f,
        uv: input.uv,
        seams: input.seam.iter().map(|&i| input.e[i]).collect(),
        domains: input.attrs.cftuv_domain,
        owners: input.attrs.cftuv_owner,
    };
    (mesh, input.e)
}
#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    #[ignore = "requires CFTUV_RIM_FIXTURES containing wall-src.json and wall-d1.json"]
    fn field_reduction_preserves_loop_and_vertex_maps() {
        let root = std::path::PathBuf::from(std::env::var_os("CFTUV_RIM_FIXTURES").unwrap());
        let records = materialize(root.join("wall-src.json").to_str().unwrap(), "0.25", "1");
        let refs: Vec<_> = records.iter().map(|(id, c)| (*id, c)).collect();
        let bytes = fs::read(root.join("wall-d1.json")).unwrap();
        let (original, _) = read_mesh(&bytes);
        let original_uv: Vec<_> = original.uv.iter().flatten().copied().collect();
        let original_loops: Vec<_> = original.f.iter().flatten().copied().collect();
        for (limit, count) in [
            ([0.005, 0.00390625], 3),
            ([0.02, 0.01], 8),
            ([0.05, 0.01], 14),
            ([0.20, 0.10], 23),
        ] {
            let out = rim::reduce(read_mesh(&bytes).0, &refs, limit).unwrap();
            assert_eq!(out.removed, count, "{:?}", out.kept);
            assert_eq!(out.mesh.v.len() + count, original.v.len());
            assert_eq!(out.mesh.f.len() + count, original.f.len());
            assert_eq!(out.loop_map.len() + 3 * count, original_uv.len());
            assert!(out
                .mesh
                .v
                .iter()
                .copied()
                .eq(out.vertex_map.iter().map(|&i| original.v[i])));
            assert!(out
                .mesh
                .uv
                .iter()
                .flatten()
                .copied()
                .eq(out.loop_map.iter().map(|&i| original_uv[i])));
            assert!(out
                .mesh
                .f
                .iter()
                .flatten()
                .map(|&v| out.vertex_map[v])
                .eq(out.loop_map.iter().map(|&i| original_loops[i])));
            assert!(out
                .mesh
                .seams
                .iter()
                .map(|e| e.map(|i| out.vertex_map[i]))
                .eq(original.seams.iter().copied()));
        }
    }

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
        select(
            &serde_json::to_vec(mesh).unwrap(),
            serde_json::from_value(Value::Array(rows)).unwrap(),
            1.,
            budget,
        )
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

#[cfg(test)]
#[path = "rim_wedges/fan.rs"]
mod fan;
