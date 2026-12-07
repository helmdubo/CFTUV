//! Round trip and named refusals of the wire on a synthetic prepared domain (no owner data).

use cftuv_core::codec::Value;
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::{SqrtSum, Term};
use cftuv_core::rat::Coef;
use cftuv_core::num::UBig;

use crate::*;

fn rat(numerator: i64, denominator: i64) -> Rat {
    Rat::new(IBig::from(numerator), IBig::from(denominator)).unwrap()
}

fn sum(terms: &[(u64, i64, i64)]) -> SqrtSum {
    SqrtSum::from_terms(
        terms
            .iter()
            .map(|(radicand, numerator, denominator)| Term {
                radicand: UBig::from(*radicand),
                coef: if *denominator == 1 { Coef::int(IBig::from(*numerator)) } else { Coef::fraction(rat(*numerator, *denominator)) },
            })
            .collect(),
    )
    .unwrap()
}

fn face(index: i64) -> Face {
    Face {
        owner: vec![index, 0, index + 1, 7],
        source_start: (index, -3),
        source_end: (index + 1, 1 << 40),
        points: vec![
            (sum(&[(1, index + 1, 1)]), sum(&[])),
            (sum(&[(1, 3, 2), (2, -1, 5)]), sum(&[(3, 7, 9)])),
            (sum(&[]), sum(&[(1, -4, 1), (6, 1, 3)])),
        ],
        doubled_area: sum(&[(1, 11, 2), (2, 3, 1)]),
        line: (index % 2 == 0).then(|| Line { a: rat(1, 1), b: rat(-2, 1), c: rat(5, 1), q: rat(5, 4) }),
    }
}

pub(crate) fn sample(recovery: bool) -> PreparedDomainV1 {
    let id = |text: &str| format!("host-v0:{text}:0123456789abcdef0123");
    PreparedDomainV1 {
        identity: Identity {
            patch_domain_id: id("patch-domain"),
            owner_patch_id: id("patch"),
            source_revision: "rev-1".into(),
            decal_request_id: id("request"),
            code_identity: "('kernel', 'NATIVE')".into(),
            orders: vec!["NATIVE".into(), "NATIVE".into(), "NATIVE".into(), "NATIVE".into()],
            budget: Some(WorkBudget {
                mode: "BOUNDED".into(),
                cap: Some(5_000_000),
                stage: "PREPARE".into(),
                domain_id: id("patch-domain"),
                superlevel: String::new(),
                spent: [1, 0, 7, 0, 1 << 40, 3],
            }),
        },
        program: CoverageProgram {
            sources: br#"{"domain":"d","chains":{}}"#.repeat(80),
            geometry: Some(b"{\"g\":1}".to_vec()),
            supports: None,
            topology: b"{\"t\":[1,2,3]}".to_vec(),
            operand: TopologyOperand::Geometry,
        },
        regions: vec![
            Region {
                region_id: id("region"),
                bridge_outcome: "EXACT".into(),
                skeleton_outcome: Some("EXACT".into()),
                face_outcome: Some("EXACT".into()),
                owner_by_edge: vec![(vec![0, 0, 1, 0], id("spec")), (vec![1, 0, 1, 1], id("spec"))],
                wall_spans: vec![vec![2, 2, 3, 3]],
                wall_edge_count: 1,
                ambiguous_owner_spans: vec![],
                degraded_miter_corners: vec![MiterCorner {
                    envelope_spec_id: id("spec"),
                    corner_relation_id: id("corner"),
                    anchor: Some((rat(1, 3), rat(-7, 2))),
                    reason: "anchor".into(),
                }],
                crowded_chains: Some([1, 2, 3, 4]),
                face_spec_ids: Some(vec![id("spec"), id("spec")]),
                partition: Some(Partition {
                    outcome: "EXACT".into(),
                    faces: (0..12).map(face).collect(),
                    doubled_area: sum(&[(1, 9, 1)]),
                    polygon_doubled_area: IBig::from(-123456789012345678i64) * IBig::from(1000),
                    detail: String::new(),
                }),
            },
            Region {
                region_id: id("refused"),
                bridge_outcome: "NOT_SIMPLE".into(),
                skeleton_outcome: None,
                face_outcome: None,
                owner_by_edge: vec![],
                wall_spans: vec![],
                wall_edge_count: 0,
                ambiguous_owner_spans: vec![vec![-1, 4]],
                degraded_miter_corners: vec![],
                crowded_chains: None,
                face_spec_ids: None,
                partition: None,
            },
        ],
        frame: Frame {
            kind: "RationalAffinePlanarMetricV2".into(),
            chart_orientation: "COORDINATE_CW_MATCHES_OWNER_PATCH".into(),
            origin: [rat(1, 2), rat(0, 1), rat(-3, 7)],
            basis_a: [rat(1, 1), rat(0, 1), rat(0, 1)],
            basis_b: [rat(0, 1), rat(1, 1), rat(0, 1)],
            gram: [rat(1, 1), rat(0, 1), rat(0, 1), rat(1, 1)],
            inverse_gram: [rat(1, 1), rat(0, 1), rat(0, 1), rat(1, 1)],
            plane_normal: Some([0.0, -0.0, 1.0]),
            source_normal: Some([0.1, f64::MIN_POSITIVE, -0.9]),
            lattice_scale: Some(rat(32768, 1)),
            coordinates: vec![(id("v0"), rat(0, 1), rat(1, 3)), (id("v1"), rat(5, 1), rat(-2, 9))],
        },
        plan: PlanFacts {
            laws: vec![
                ("developable_stretch_budget".into(), Law::Value(Value::Frac(rat(1, 100)))),
                ("silhouette_uv_slide".into(), Law::Value(Value::None)),
                ("uv_policy_id".into(), Law::Str("UV_DIRECT_STRIP_V1".into())),
            ],
            strips: vec![(id("spec"), id("use"), "component-0".into())],
            free_vertices: vec![id("v1")],
            inert_face_pairs: vec![(id("f0"), id("f1"))],
            shell_counters: vec![("DENSITY_SHELL_EVENTS".into(), -2)],
            shell_lines: vec!["line".into()],
        },
        snapshot: SnapshotFacts {
            vertices: vec![(id("v0"), Some([0.0, 1.5, -2.25])), (id("v1"), Some([1e-300, f64::MAX, 3.0])), (id("v2"), None)],
            edges: vec![(id("e0"), id("v0"), id("v1"))],
            faces: vec![(
                SourceFace { face_id: id("f0"), patch_id: id("patch"), vertex_cycle: vec![id("v0"), id("v1")], edge_cycle: vec![id("e0")] },
                [0.0, 0.0, 1.0],
            )],
            chains: vec![Chain { chain_id: id("chain"), closed: false, vertices: vec![id("v0"), id("v1")], edges: vec![id("e0")] }],
            uses: vec![ChainUse {
                use_id: id("use"),
                chain_id: id("chain"),
                owner_patch_id: id("patch"),
                patch_domain_id: id("patch-domain"),
                loop_id: None,
                orientation: "A_START_TO_END".into(),
            }],
            loops: vec![BoundaryLoop { loop_id: id("loop"), patch_domain_id: id("patch-domain"), kind: "OUTER".into(), uses: vec![id("use")] }],
        },
        recovery: recovery.then(|| Recovery { snapshot: br#"{"snapshot":true}"#.repeat(200), request: b"{}".to_vec() }),
    }
}

#[test]
fn round_trip_is_exact_and_deterministic() {
    for recovery in [false, true] {
        let value = sample(recovery);
        let wire = encode(&value).unwrap();
        assert_eq!(decode(&wire).unwrap(), value);
        assert_eq!(encode(&value).unwrap(), wire);
        assert_eq!(&wire[..8], &MAGIC);
    }
}

/// THREAD-1 reads the decoded domains on rayon threads: the value and its replayed program cross threads (a compile-time check).
#[test]
fn the_decoded_domain_and_its_replay_cross_threads() {
    fn crosses<T: Send + Sync>() {}
    crosses::<PreparedDomainV1>();
    crosses::<ReplayedProgram>();
    crosses::<Refusal>();
    crosses::<ProgramRefusal>();
}

#[test]
fn a_partition_becomes_the_native_coverage_operand() {
    let partition = sample(false).regions[0].partition.clone().unwrap();
    let core = partition.to_core();
    assert!(core.is_exact());
    assert_eq!(core.faces().len(), partition.faces.len());
    assert_eq!(core.faces()[3].points(), partition.faces[3].points.as_slice());
    assert_eq!(core.faces()[0].line().map(|line| line.q.clone()), Some(rat(5, 4)));
    assert!(core.faces()[1].line().is_none());
}

#[test]
fn coefficient_types_survive_the_round_trip() {
    let value = sample(false);
    let back = decode(&encode(&value).unwrap()).unwrap();
    let point = &back.regions[0].partition.as_ref().unwrap().faces[0].points[0].0;
    assert!(point.terms()[0].coef.is_py_int());
    let fraction = &back.regions[0].partition.as_ref().unwrap().faces[0].points[1].0;
    assert!(!fraction.terms()[0].coef.is_py_int());
}

#[test]
fn every_prefix_is_a_named_refusal() {
    let wire = encode(&sample(true)).unwrap();
    for length in 0..wire.len() {
        let refusal = decode(&wire[..length]).unwrap_err();
        assert!(refusal.name().starts_with("PREPARED_WIRE_"), "{length}: {refusal}");
    }
}

/// The byte ranges of the LZ4 blocks of a wire: an LZ4 block is not a canonical encoding, so a flip there may still decode to the very
/// same payload (the checksum covers the raw payload, not the block).
fn lz4_ranges(wire: &[u8]) -> Vec<std::ops::Range<usize>> {
    let mut at = 24;
    split(wire)
        .into_iter()
        .filter_map(|(_, flags, payload, _, _)| {
            let range = at + 20..at + 20 + payload.len();
            at = range.end;
            (flags & 2 != 0).then_some(range)
        })
        .collect()
}

#[test]
fn every_flipped_byte_is_a_named_refusal_or_the_same_value() {
    let value = sample(true);
    let wire = encode(&value).unwrap();
    let blocks = lz4_ranges(&wire);
    assert!(!blocks.is_empty(), "the sample has compressed sections");
    for index in 0..wire.len() {
        for mask in [0x01u8, 0x80, 0xff] {
            let mut spoiled = wire.clone();
            spoiled[index] ^= mask;
            match decode(&spoiled) {
                Err(refusal) => assert!(refusal.name().starts_with("PREPARED_WIRE_"), "{index}: {refusal}"),
                Ok(back) => assert!(back == value && blocks.iter().any(|block| block.contains(&index)), "byte {index} ^ {mask:#x} decoded"),
            }
        }
    }
}

#[test]
fn header_refusals_are_named() {
    let wire = encode(&sample(false)).unwrap();
    let mut other = wire.clone();
    other[8] = 2;
    assert_eq!(decode(&other).unwrap_err(), Refusal::VersionUnsupported(2));
    let mut magic = wire.clone();
    magic[0] = b'X';
    assert_eq!(decode(&magic).unwrap_err(), Refusal::BadMagic);
    let mut trailing = wire.clone();
    trailing.push(0);
    assert_eq!(decode(&trailing).unwrap_err(), Refusal::TrailingBytes(1));
    let mut table = wire.clone();
    table[16] ^= 1;
    assert_eq!(decode(&table).unwrap_err(), Refusal::TableCorrupt);
    // a known optional section whose tag is flipped to an unknown one is not silently skipped
    let mut sections = split(&encode(&sample(true)).unwrap());
    let recovery = encode(&sample(true)).unwrap();
    sections.last_mut().unwrap().0 = 135;
    let mut renamed = join(&sections);
    renamed[16..24].copy_from_slice(&recovery[16..24]);
    assert_eq!(decode(&renamed).unwrap_err(), Refusal::TableCorrupt);
    assert_eq!(decode(&[]).unwrap_err().name(), "PREPARED_WIRE_TRUNCATED");
}

/// The sections of a wire as `(tag, flags, stored, raw length, checksum)`.
fn split(wire: &[u8]) -> Vec<(u16, u16, Vec<u8>, u32, u64)> {
    let count = u32::from_le_bytes(wire[12..16].try_into().unwrap());
    let mut at = 24;
    (0..count)
        .map(|_| {
            let field = |from: usize, to: usize| wire[at + from..at + to].to_vec();
            let tag = u16::from_le_bytes(field(0, 2).try_into().unwrap());
            let flags = u16::from_le_bytes(field(2, 4).try_into().unwrap());
            let stored = u32::from_le_bytes(field(4, 8).try_into().unwrap()) as usize;
            let raw = u32::from_le_bytes(field(8, 12).try_into().unwrap());
            let checksum = u64::from_le_bytes(field(12, 20).try_into().unwrap());
            let payload = wire[at + 20..at + 20 + stored].to_vec();
            at += 20 + stored;
            (tag, flags, payload, raw, checksum)
        })
        .collect()
}

fn join(sections: &[(u16, u16, Vec<u8>, u32, u64)]) -> Vec<u8> {
    let mut out = MAGIC.to_vec();
    out.extend_from_slice(&VERSION.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&(sections.len() as u32).to_le_bytes());
    out.extend_from_slice(&[0; 8]);
    let mut table = twox_hash::XxHash64::with_seed(0);
    for (tag, flags, payload, raw, checksum) in sections {
        let start = out.len();
        out.extend_from_slice(&tag.to_le_bytes());
        out.extend_from_slice(&flags.to_le_bytes());
        out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        out.extend_from_slice(&raw.to_le_bytes());
        out.extend_from_slice(&checksum.to_le_bytes());
        std::hash::Hasher::write(&mut table, &out[start..]);
        out.extend_from_slice(payload);
    }
    out[16..24].copy_from_slice(&std::hash::Hasher::finish(&table).to_le_bytes());
    out
}

#[test]
fn split_and_join_are_inverse() {
    let wire = encode(&sample(true)).unwrap();
    assert_eq!(join(&split(&wire)), wire);
}

#[test]
fn a_missing_required_section_is_named_and_a_missing_recovery_is_not_needed() {
    let sections = split(&encode(&sample(true)).unwrap());
    for tag in SectionTag::ALL {
        let kept: Vec<_> = sections.iter().filter(|item| item.0 != tag as u16).cloned().collect();
        match decode(&join(&kept)) {
            Err(refusal) => assert!(tag.required() && refusal == Refusal::SectionMissing(tag), "{tag:?}: {refusal}"),
            Ok(value) => assert!(!tag.required() && value == sample(false), "{tag:?}"),
        }
    }
}

#[test]
fn duplicate_unknown_and_reordered_sections() {
    let sections = split(&encode(&sample(false)).unwrap());
    let mut doubled = sections.clone();
    doubled.push(sections[2].clone());
    assert_eq!(decode(&join(&doubled)).unwrap_err(), Refusal::SectionDuplicate(3));
    let mut optional = sections.clone();
    optional.insert(1, (99, 0, vec![1, 2, 3], 3, twox_hash::XxHash64::oneshot(0, &[1, 2, 3])));
    assert_eq!(decode(&join(&optional)).unwrap(), sample(false));
    let mut required = sections.clone();
    required.push((99, 1, vec![], 0, twox_hash::XxHash64::oneshot(0, &[])));
    assert_eq!(decode(&join(&required)).unwrap_err(), Refusal::SectionUnknown(99));
    let mut reversed = sections.clone();
    reversed.reverse();
    assert_eq!(decode(&join(&reversed)).unwrap(), sample(false));
    let mut demoted = sections.clone();
    demoted[0].1 &= !1;
    assert_eq!(decode(&join(&demoted)).unwrap_err().name(), "PREPARED_WIRE_FLAGS_UNSUPPORTED");
}

#[test]
fn a_bad_payload_under_a_good_checksum_is_malformed() {
    let mut sections = split(&encode(&sample(false)).unwrap());
    for index in 0..sections.len() {
        let mut spoiled = sections.clone();
        let payload = vec![0x05, 0xff, 0xff];
        spoiled[index] = (spoiled[index].0, spoiled[index].1 & 1, payload.clone(), payload.len() as u32, twox_hash::XxHash64::oneshot(0, &payload));
        let refusal = decode(&join(&spoiled)).unwrap_err();
        assert!(matches!(refusal, Refusal::SectionMalformed(..)), "{index}: {refusal}");
    }
    // a rational that is not in lowest terms is not a canonical value: the strict reader refuses it
    let frame = sections.iter_mut().find(|item| item.0 == SectionTag::Frame as u16).unwrap();
    assert_eq!(frame.1 & 2, 0, "the frame of the sample is not compressed");
    let mut rows = crate::rows::RowWriter::default();
    rows.str("kind");
    rows.str("orientation");
    rows.int(&IBig::from(2));
    rows.uint(1 << 1);
    rows.uint(4);
    let payload = rows.finish();
    *frame = (frame.0, frame.1, payload.clone(), payload.len() as u32, twox_hash::XxHash64::oneshot(0, &payload));
    let refusal = decode(&join(&sections)).unwrap_err();
    assert!(matches!(&refusal, Refusal::SectionMalformed(SectionTag::Frame, why) if why.contains("NotInLowestTerms")), "{refusal}");
}

#[test]
fn a_program_whose_sources_were_refused_is_a_named_replay_refusal() {
    let mut program = sample(false).program;
    program.sources = b"not json".to_vec();
    let refusal = program.replay().err().expect("the geometry of refused sources does not bind");
    assert_eq!(refusal.stage, "bind_geometry");
    program.geometry = None;
    program.supports = Some(b"{}".to_vec());
    assert_eq!(program.replay().err().unwrap().stage, "prepare_supports");
    program.supports = None;
    program.operand = TopologyOperand::Sources;
    let replayed = program.replay().expect("sources-bound topology always binds");
    assert_ne!(replayed.domain.topology_status().0, "EXACT");
}
