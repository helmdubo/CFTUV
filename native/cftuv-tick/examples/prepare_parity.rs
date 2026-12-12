//! Offline oracle adapter. Only this executable decodes the operands from an older preparation.
//! The station table, bound chains, region, plan and prices are expected results only.
#[path = "prepare_parity/refusal.rs"]
mod refusal;
use cftuv_domain_topology::{SourceFacts, SupportFacts, TopologyRemainder};
use cftuv_prepared::{decode_wire, PreparedDomainV1, Wire};
use cftuv_tick::{
    admit::PRODUCT_LIFT_LAW,
    domain::{CertificateOrder, SILHOUETTE_TOPOLOGY, UV_DIRECT_STRIP},
    export::{prepare_domain, RetryReport},
    full_audit,
    prepare::{DomainFacts, TopologyFacts},
    tick_opened, Decline, DomainMemo, DomainTickBuffers, OpenedWire, PreparedDomain, TickPolicy,
};
use serde::Deserialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};

#[derive(Deserialize)]
struct Extra {
    #[serde(default)]
    section_vertices: BTreeSet<String>,
    record_lineage: BTreeMap<String, BTreeSet<String>>,
    turns: BTreeMap<String, i8>,
    triangles: BTreeMap<String, [String; 3]>,
    alpha: String,
}

#[derive(Deserialize)]
struct Geometry {
    scale: String,
}

fn split(expected: &PreparedDomainV1, extra: Extra) -> (DomainFacts, TopologyFacts) {
    let g = &expected.program;
    let s: SourceFacts = serde_json::from_slice(&g.sources).unwrap();
    let b: Geometry = serde_json::from_slice(g.geometry.as_ref().unwrap()).unwrap();
    let p: SupportFacts = serde_json::from_slice(g.supports.as_ref().unwrap()).unwrap();
    let t: TopologyRemainder = serde_json::from_slice(&g.topology).unwrap();
    let mut identity = expected.identity.clone();
    identity.budget = None;
    let mut frame = expected.frame.clone();
    frame.lattice_scale = None;
    let m = expected.materialize.as_ref().unwrap();
    let facts = DomainFacts {
        identity,
        snapshot: expected.snapshot.clone(),
        frame,
        admission: m.admission.clone(),
        grid: m.grid.clone(),
        station_law: m.station_law.clone(),
        surface: m.surface.clone(),
        opposed: m.opposed.clone(),
        laws: expected.plan.laws.clone(),
    };
    (facts, topology(s, p, t, b.scale, extra))
}

fn topology(mut s: SourceFacts, p: SupportFacts, t: TopologyRemainder, scale: String, extra: Extra) -> TopologyFacts {
    let domain = s.domains.remove(&p.domain).unwrap();
    TopologyFacts {
        section_vertices: extra.section_vertices,
        base_scale: scale.parse().unwrap(),
        metric_id: p.metric_id,
        selected: s.selected,
        sectors: domain.sectors,
        launches: s.uses.into_iter().map(|(id, u)| (id, u.launch)).collect(),
        profile_policy: s.profile_policy.unwrap(),
        max_subturn: s.max_subturn.unwrap(),
        source_lineage: s.chains.iter().map(|(id, c)| (id.clone(), c.lineage.clone())).collect(),
        record_lineage: extra.record_lineage,
        corners: s.corners,
        angular_sectors: s.angular_sectors,
        turns: extra.turns,
        junctions: s.junctions,
        terminals: s.terminals,
        constraints: t.constraints,
        triangles: t
            .triangles
            .into_iter()
            .map(|[id, face]| {
                let points = extra.triangles[&id].clone();
                (id, face, points)
            })
            .collect(),
        band: t.band,
        chart_ends: p.chart_ends,
        chart_cycles: p.faces.into_iter().map(|f| (f.id, f.vertices)).collect(),
        declarations: p.declarations,
    }
}

enum Checked {
    Prepared,
    Refused,
    Deferred(BTreeSet<String>),
}

fn answer(
    actual: Result<DomainTickBuffers, Decline>,
    expected: Result<DomainTickBuffers, Decline>,
    deferred: &mut BTreeSet<String>,
) -> Result<bool, String> {
    match (actual, expected) {
        (Ok(a), Ok(b)) => Ok(a.to_bytes()? == b.to_bytes()? && a.commit_records == b.commit_records),
        (Err(a), Err(b)) if a == b => {
            deferred.insert(a.reason());
            Ok(true)
        }
        (Err(a), _) => Err(format!("new decline {}", a.reason())),
        (_, Err(b)) => Err(format!("missing reference decline {}", b.reason())),
    }
}

fn compare(path: &Path, audit: bool) -> Result<Checked, String> {
    if path.extension().is_some_and(|s| s == "refused") {
        return refusal::compare(path).map(|_| Checked::Refused);
    }
    let Wire::Prepared(reference) = decode_wire(&fs::read(path).unwrap()).unwrap() else {
        return Err("refusal needs a raw input".into());
    };
    let extra: Extra = serde_json::from_slice(&fs::read(path.with_extension("json")).unwrap()).unwrap();
    let alpha = extra.alpha.clone();
    let (facts, topology) = split(&reference, extra);
    let mut report = RetryReport::default();
    let candidate = prepare_domain(facts, topology, &mut report).map_err(|e| e.reason())?;
    let actual = match &candidate {
        OpenedWire::Prepared(prepared) => prepared.wire(),
        OpenedWire::Refused(error) => return Err(format!("{} {}", error.outcome, error.detail)),
    };
    let mut differences = Vec::new();
    let mut deferred = BTreeSet::new();
    macro_rules! compare {
        ($a:expr,$b:expr,$($field:ident),+) => {{
            $(if $a.$field != $b.$field {
                differences.push(stringify!($field));
                if std::env::var_os("CFTUV_PARITY_DETAIL").is_some() {
                    let a=format!("{:?}",$a.$field);
                    let b=format!("{:?}",$b.$field);
                    let at=a.chars().zip(b.chars()).take_while(|(x,y)|x==y).count().saturating_sub(25);
                    eprintln!("{} at {} actual={} expected={}",stringify!($field),at,
                        a.chars().skip(at).take(200).collect::<String>(), b.chars().skip(at).take(200).collect::<String>());
                }
            })+
        }};
    }
    compare!(actual, reference, identity, regions, frame);
    compare!(
        actual.plan,
        reference.plan,
        strips,
        free_vertices,
        inert_face_pairs,
        shell_counters,
        shell_lines
    );
    let m = actual.materialize.as_ref().unwrap();
    let r = reference.materialize.as_ref().unwrap();
    compare!(m, r, chords);
    compare!(m.stations, r.stations, price, nested, spans, memory);
    compare!(
        m.stations.table,
        r.stations.table,
        scale,
        gram,
        runs,
        edges,
        corners,
        node_vertex_ids,
        unnamed_chain_ids,
        restart_chain_ids,
        counters,
        skips,
        flow_of_run,
        joins,
        frame_of_run,
        cuts,
        same_chain_joins,
        plan_joins,
        fold_miters,
        density_zero_miters
    );
    if audit {
        let mut policy = TickPolicy {
            uv_policy_id: UV_DIRECT_STRIP.into(),
            topology_law: SILHOUETTE_TOPOLOGY.into(),
            lift_law: PRODUCT_LIFT_LAW.into(),
            decal_offset: "0.005".into(),
            certificate: CertificateOrder::DEFAULT,
            full_checks: false,
        };
        let original = OpenedWire::Prepared(PreparedDomain::checked(*reference).map_err(|e| e.reason())?);
        for offset in ["0.005", "0.02"] {
            policy.decal_offset = offset.into();
            let got = full_audit(&candidate, &alpha, &policy);
            let want = full_audit(&original, &alpha, &policy);
            if !answer(got, want, &mut deferred)? {
                differences.push("audit");
            }
        }
        let (mut live, mut replayed) = (DomainMemo::new(), DomainMemo::new());
        for width in [&*alpha, "0.05", &*alpha] {
            let got = tick_opened(&candidate, &mut live, width, &policy);
            let want = tick_opened(&original, &mut replayed, width, &policy);
            if !answer(got, want, &mut deferred)? || live.replays() != 0 {
                differences.push("drag");
            }
        }
    }
    if !differences.is_empty() {
        return Err(differences.join(" "));
    }
    Ok(if deferred.is_empty() {
        Checked::Prepared
    } else {
        Checked::Deferred(deferred)
    })
}

fn main() {
    let mut files = Vec::new();
    let mut audit = false;
    for arg in std::env::args().skip(1) {
        if arg == "--audit" {
            audit = true;
            continue;
        }
        let p = PathBuf::from(arg);
        if p.is_dir() {
            files.extend(
                fs::read_dir(p)
                    .unwrap()
                    .map(|item| item.unwrap().path())
                    .filter(|p| p.extension().is_some_and(|s| s == "wire" || s == "refused")),
            );
        } else {
            files.push(p);
        }
    }
    files.sort();
    assert!(!files.is_empty());
    let (mut prepared, mut refused, mut deferred) = (0, 0, 0);
    for file in &files {
        match compare(file, audit) {
            Ok(Checked::Prepared) => prepared += 1,
            Ok(Checked::Refused) => refused += 1,
            Ok(Checked::Deferred(names)) => {
                deferred += 1;
                println!("{} same native decline {names:?}", file.display());
            }
            Err(error) => println!("{} {error}", file.display()),
        }
    }
    let count = prepared + refused + deferred;
    println!(
        "matched {count}/{} prepared={prepared} refusals={refused} native_declines={deferred} audit={audit}",
        files.len()
    );
    if count != files.len() {
        std::process::exit(1);
    }
}
