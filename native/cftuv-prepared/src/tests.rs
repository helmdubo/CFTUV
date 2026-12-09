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
        materialize: Some(materialize_sample()),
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
    crosses::<Wire>();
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

/// A synthetic refused preparation (PREPARED_WIRE_REFUSAL_V1): a non-ASCII detail, as the kernel writes some.
fn refused() -> PreparationRefusalV1 {
    PreparationRefusalV1 { outcome: "DOMAIN_GEOMETRY_REFUSED".into(), detail: "SOME_NAME: a reason, \u{43f}\u{440}\u{438}\u{447}\u{438}\u{43d}\u{430}".into() }
}

#[test]
fn a_refusal_wire_round_trips_and_is_not_a_prepared_domain() {
    for value in [refused(), PreparationRefusalV1 { outcome: "PLAN_IS_NOT_COMPILED".into(), detail: String::new() }] {
        let wire = encode_refusal(&value).unwrap();
        assert_eq!(encode_refusal(&value).unwrap(), wire, "deterministic");
        assert_eq!(decode_wire(&wire).unwrap(), Wire::Refused(value.clone()));
        let refusal = decode(&wire).unwrap_err();
        assert_eq!(refusal, Refusal::PreparationRefused(value.outcome.clone()));
        assert_eq!(refusal.name(), "PREPARED_WIRE_PREPARATION_REFUSED");
        // one REQUIRED section: a reader that does not know it refuses the wire by name (SECTION_UNKNOWN), never reads it as a domain
        let sections = split(&wire);
        assert_eq!((sections.len(), sections[0].0, sections[0].1 & 1), (1, SectionTag::PreparationRefused as u16, 1));
    }
    assert_eq!(decode_wire(&encode(&sample(false)).unwrap()).unwrap(), Wire::Prepared(Box::new(sample(false))));
}

#[test]
fn a_refusal_that_its_reader_would_refuse_is_not_written() {
    for outcome in ["", "EXACT"] {
        let value = PreparationRefusalV1 { outcome: outcome.into(), detail: "detail".into() };
        assert!(matches!(encode_refusal(&value), Err(Refusal::SectionMalformed(SectionTag::PreparationRefused, _))), "{outcome:?}");
        // the same refusal written by hand under good checksums is refused by the reader, by the same name
        let wire = join(&[section(SectionTag::PreparationRefused, &crate::sections::refusal(&value), false)]);
        assert!(matches!(decode_wire(&wire), Err(Refusal::SectionMalformed(SectionTag::PreparationRefused, _))), "{outcome:?}");
    }
}

#[test]
fn a_refusal_wire_with_another_section_is_malformed() {
    let refusal = section(SectionTag::PreparationRefused, &crate::sections::refusal(&refused()), false);
    let prepared = split(&encode(&sample(true)).unwrap());
    for other in &prepared {
        let mixed = join(&[other.clone(), refusal.clone()]);
        let found = decode_wire(&mixed).unwrap_err();
        assert!(matches!(&found, Refusal::SectionMalformed(SectionTag::PreparationRefused, why) if why.contains("carries the section")), "{found}");
    }
    let mut whole = prepared.clone();
    whole.push(refusal);
    assert!(matches!(decode(&join(&whole)), Err(Refusal::SectionMalformed(SectionTag::PreparationRefused, _))));
}

#[test]
fn every_prefix_and_flipped_byte_of_a_refusal_wire_is_named_or_the_same_value() {
    let wire = encode_refusal(&refused()).unwrap();
    for length in 0..wire.len() {
        assert!(decode_wire(&wire[..length]).unwrap_err().name().starts_with("PREPARED_WIRE_"), "{length}");
    }
    for index in 0..wire.len() {
        for mask in [0x01u8, 0x80, 0xff] {
            let mut spoiled = wire.clone();
            spoiled[index] ^= mask;
            match decode_wire(&spoiled) {
                Err(refusal) => assert!(refusal.name().starts_with("PREPARED_WIRE_"), "{index}: {refusal}"),
                Ok(back) => panic!("byte {index} ^ {mask:#x} decoded as {back:?}"),
            }
        }
    }
}

#[test]
fn a_missing_required_section_is_named_and_a_missing_recovery_is_not_needed() {
    let sections = split(&encode(&sample(true)).unwrap());
    // PREPARATION_REFUSED is the section of the other kind of wire (a prepared domain never carries it)
    for tag in SectionTag::ALL.into_iter().filter(|tag| *tag != SectionTag::PreparationRefused) {
        let kept: Vec<_> = sections.iter().filter(|item| item.0 != tag as u16).cloned().collect();
        let mut expected = sample(true);
        match tag {
            SectionTag::Recovery => expected.recovery = None,
            SectionTag::Materialize => expected.materialize = None,
            _ => {}
        }
        match decode(&join(&kept)) {
            Err(refusal) => assert!(tag.required() && refusal == Refusal::SectionMissing(tag), "{tag:?}: {refusal}"),
            Ok(value) => assert!(!tag.required() && value == expected, "{tag:?}"),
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

/// A section of `tag` whose raw payload is `raw` (stored as an LZ4 block when `lz4`) under a good checksum.
fn section(tag: SectionTag, raw: &[u8], lz4: bool) -> (u16, u16, Vec<u8>, u32, u64) {
    let flags = u16::from(tag.required()) | if lz4 { 2 } else { 0 };
    let stored = if lz4 { lz4_flex::block::compress(raw) } else { raw.to_vec() };
    (tag as u16, flags, stored, raw.len() as u32, twox_hash::XxHash64::oneshot(0, raw))
}

/// The sample wire with the section of `tag` replaced, under good section and table checksums.
fn with_section(tag: SectionTag, raw: &[u8], lz4: bool) -> Vec<u8> {
    let mut sections = split(&encode(&sample(false)).unwrap());
    *sections.iter_mut().find(|item| item.0 == tag as u16).unwrap() = section(tag, raw, lz4);
    join(&sections)
}

/// Rows built by hand: the LEB128 `uint`s of `head`, then `padding` copies of `fill`.
fn rows_of(head: &[u64], fill: u8, padding: usize) -> Vec<u8> {
    let mut out = cftuv_core::codec::Writer::new();
    head.iter().for_each(|value| out.put_uint(*value));
    let mut bytes = out.into_bytes();
    bytes.resize(bytes.len() + padding, fill);
    bytes
}

fn malformed_in(wire: &[u8], tag: SectionTag) -> String {
    match decode(wire) {
        Err(Refusal::SectionMalformed(at, why)) if at == tag => why,
        other => panic!("{tag:?}: {other:?}"),
    }
}

/// Counts and lengths that are valid LEB128 and lie, under good checksums, near the 16 MiB raw cap of a section: every one is a named
/// refusal and none reserves what it claims (a REGIONS count of 8 Mi used to ask for 8 Mi * size_of::<Region>() bytes up front).
#[test]
fn counts_that_lie_under_good_checksums_are_malformed_not_an_abort() {
    let padding = 12 * 1024 * 1024;
    let count = 8 * 1024 * 1024;
    // an empty string table, then 8 Mi regions of zero bytes: the first region names a string the table does not have
    let why = malformed_in(&with_section(SectionTag::Regions, &rows_of(&[0, count], 0, padding), true), SectionTag::Regions);
    assert!(why.contains("outside the table"), "{why}");
    // a string table claiming 8 Mi strings of 127 bytes in 12 MiB: it runs out after 96 Ki of them
    let why = malformed_in(&with_section(SectionTag::Frame, &rows_of(&[count], 0x7f, padding), true), SectionTag::Frame);
    assert!(why.contains("string table"), "{why}");
    // a string table count past the bytes left
    let why = malformed_in(&with_section(SectionTag::PlanFacts, &rows_of(&[1 << 40], 0, 16), false), SectionTag::PlanFacts);
    assert!(why.contains("string table"), "{why}");
    // program sources one byte longer than the bytes left
    let raw = rows_of(&[0, 1, padding as u64 + 1], 0, padding);
    let why = malformed_in(&with_section(SectionTag::CoverageProgram, &raw, true), SectionTag::CoverageProgram);
    assert!(why.contains("exceeds"), "{why}");
    // 8 Mi chains (the fourth list of SNAPSHOT_FACTS) in 16 bytes
    let why = malformed_in(&with_section(SectionTag::SnapshotFacts, &rows_of(&[0, 0, 0, 0, count], 0, 16), false), SectionTag::SnapshotFacts);
    assert!(why.contains("exceeds"), "{why}");
    // one region whose partition has one face of 8 Mi points, the first point a square-root sum of 8 Mi terms: both counts fit in what
    // remains, so only the terms read can refuse them (the first radicand is negative)
    let mut rows = cftuv_core::codec::Writer::new();
    // regions 1 | region_id .. face_spec_ids (11 rows) | partition yes | outcome | faces 1 | owner key 0 | source start, end | points | terms
    for value in [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, count, count] {
        rows.put_uint(value);
    }
    let mut raw = rows_of(&[1, 1], b'x', 1);
    raw.extend_from_slice(&rows.into_bytes());
    raw.resize(raw.len() + padding, 0x09);
    let why = malformed_in(&with_section(SectionTag::Regions, &raw, true), SectionTag::Regions);
    assert!(why.contains("sqrt sum") && why.contains("NegativeRadicand"), "{why}");
}

/// One long string named again and again: the strings of one section expand to at most `MAX_TEXT_OUT` bytes.
#[test]
fn a_long_string_named_again_and_again_is_malformed_not_an_abort() {
    let long = 1024 * 1024;
    let mut raw = rows_of(&[1, long as u64], b'x', long);
    let times = crate::rows::MAX_TEXT_OUT / long + 1;
    raw.extend_from_slice(&rows_of(&[0, 0], 0, 0));
    raw.extend_from_slice(&rows_of(&[times as u64], 0, times));
    raw.extend_from_slice(&rows_of(&[0, 0, 0], 0, 0));
    let why = malformed_in(&with_section(SectionTag::PlanFacts, &raw, true), SectionTag::PlanFacts);
    assert!(why.contains("expand past"), "{why}");
    // the same rows naming it fewer times decode
    let mut fewer = rows_of(&[1, long as u64], b'x', long);
    fewer.extend_from_slice(&rows_of(&[0, 0, 3, 0, 0, 0, 0, 0, 0], 0, 0));
    let back = decode(&with_section(SectionTag::PlanFacts, &fewer, true)).unwrap();
    assert_eq!(back.plan.free_vertices, vec!["x".repeat(long); 3]);
}

/// The raw caps hold before anything is allocated: one section past 16 MiB, or the sections together past 32 MiB, are TOO_LARGE.
#[test]
fn raw_lengths_past_the_caps_are_too_large_before_anything_is_allocated() {
    let mut sections = split(&encode(&sample(false)).unwrap());
    let frame = sections.iter_mut().find(|item| item.0 == SectionTag::Frame as u16).unwrap();
    frame.3 = 16 * 1024 * 1024 + 1;
    assert_eq!(decode(&join(&sections)).unwrap_err(), Refusal::TooLarge("FRAME"));
    // three sections of 15 MiB each claim 45 MiB together: refused before the first LZ4 block is even looked at
    let mut sections = split(&encode(&sample(false)).unwrap());
    for item in sections.iter_mut().take(3) {
        item.1 |= 2;
        item.3 = 15 * 1024 * 1024;
    }
    assert_eq!(decode(&join(&sections)).unwrap_err(), Refusal::TooLarge("the raw sections together"));
}

/// An LZ4 block under a raw length it does not decompress to is SECTION_CORRUPT (and a raw length no block of that length can hold is
/// refused before the buffer is allocated).
#[test]
fn an_lz4_block_under_a_wrong_raw_length_is_corrupt() {
    let sections = split(&encode(&sample(true)).unwrap());
    let index = sections.iter().position(|item| item.1 & 2 != 0).expect("the sample has a compressed section");
    let tag = SectionTag::from_u16(sections[index].0).unwrap();
    let stored = sections[index].2.len() as u32;
    for raw_length in [sections[index].3 - 1, sections[index].3 + 1, 0, stored * 255 + 65, 16 * 1024 * 1024] {
        let mut spoiled = sections.clone();
        spoiled[index].3 = raw_length;
        let refusal = decode(&join(&spoiled)).unwrap_err();
        assert!(matches!(refusal, Refusal::SectionCorrupt(at, _) if at == tag), "{raw_length}: {refusal}");
    }
}

/// A flipped section header byte is TABLE_CORRUPT: the table is proven before a raw length is believed.
#[test]
fn a_flipped_raw_length_is_table_corrupt_before_it_is_believed() {
    let wire = encode(&sample(true)).unwrap();
    let mut at = 24;
    for (_, _, payload, _, _) in split(&wire) {
        // the raw length (low and high byte), the LZ4 flag and the checksum; a flipped STORED length moves the walk itself and ends in
        // TRUNCATED or TABLE_CORRUPT (every_flipped_byte_is_a_named_refusal_or_the_same_value)
        for (byte, mask) in [(8, 0x01u8), (11, 0x7f), (2, 0x02), (12, 0x80)] {
            let mut spoiled = wire.clone();
            spoiled[at + byte] ^= mask;
            assert_eq!(decode(&spoiled).unwrap_err(), Refusal::TableCorrupt, "header at {at}, byte {byte}");
        }
        at += 20 + payload.len();
    }
}

#[test]
fn the_other_variants_round_trip() {
    let mut variants = Vec::new();
    for operand in [TopologyOperand::Sources, TopologyOperand::Geometry, TopologyOperand::Supports] {
        let mut value = sample(false);
        value.program.operand = operand;
        value.program.geometry = None;
        value.program.supports = Some(b"{\"supports\":[]}".to_vec());
        variants.push(value);
    }
    let mut value = sample(false);
    value.identity.budget = None;
    value.frame.plane_normal = None;
    value.frame.source_normal = None;
    value.frame.lattice_scale = None;
    value.plan.laws.extend([
        ("int".to_string(), Law::Value(Value::Int(IBig::from(-7)))),
        ("bool".to_string(), Law::Value(Value::Bool(true))),
        ("float".to_string(), Law::Value(Value::Float(0.25))),
    ]);
    variants.push(value);
    let mut value = sample(true);
    value.identity.budget.as_mut().unwrap().cap = None;
    variants.push(value);
    for value in variants {
        assert_eq!(decode(&encode(&value).unwrap()).unwrap(), value);
    }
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

// ---- MATERIALIZE (PREPARED_DOMAIN_WIRE_MATERIALIZE_V1) ---------------------------------------------------------------------------------

fn materialize_sample() -> MaterializeFacts {
    let text = |value: &str| value.to_owned();
    let name = |value: &str| Name::from(value);
    // the gram (1, 0, 4): the covector of (1, 0) is (1, 0), of (0, 1) it is (0, 4)
    let run = |id: &str, index: i64, direction: Node| StationRun {
        run_id: name(id),
        chain_id: name("chain"),
        chain_use_id: name("use"),
        run_index: index,
        origin: (index, -2),
        direction,
        s_origin: if index == 0 { sum(&[]) } else { sum(&[(1, index, 1)]) },
        inverse_length: sum(&[(2, 1, 2)]),
        covector: (rat(direction.0, 1), rat(4 * direction.1, 1)),
        physical_edge_ids: vec![name("e0"), name("e1")],
        lineage_ids: vec![],
    };
    let edge = |key: [i64; 4], run: &str| StationEdge {
        region_id: name("region"),
        key,
        run_id: name(run),
        chain_id: name("chain"),
        chain_use_id: name("use"),
        physical_edge_id: name("e0"),
        start: (key[0], key[1]),
        end: (key[2], key[3]),
        start_vertex_id: Some(name("v0")),
        end_vertex_id: None,
        along_chain_use: key[0] < key[2],
    };
    let corner = StationCorner { region_id: name("region"), node: (1, 0), vertex_id: Some(name("v1")), incoming: [0, 0, 1, 0], outgoing: [1, 0, 1, 1] };
    MaterializeFacts {
        admission: Admission {
            planar_metric: true,
            certificate: text("DevelopableUnfoldCertificateV1"),
            planarity: Some(text("DEVELOPABLE_UNFOLDED")),
            stretch: Some(Stretch {
                law: text("EXACT_GRAM_SINGULAR_VALUE_BAND_V1"),
                budget: rat(1, 10),
                measured: 40,
                outside: 0,
                first_outside: None,
                worst: Some(text("tri:3")),
                worst_band_squared_upper: rat(121, 100),
                degenerate: 1,
                flipped: 0,
                first_flipped: None,
            }),
            boundary_overlaps: 0,
            width: None,
        },
        stations: Stations {
            price: [11, 0, 3, 0, 1 << 33, 2],
            nested: vec![],
            table: StationTable {
                scale: 32768,
                gram: [rat(1, 1), rat(0, 1), rat(4, 1)],
                runs: vec![run("run:0", 0, (1, 0)), run("run:1", 1, (0, 1))],
                edges: vec![edge([0, 0, 1, 0], "run:0"), edge([1, 0, 1, 1], "run:1")],
                corners: vec![((name("region"), (1, 0)), vec![corner.clone(), corner])],
                node_vertex_ids: vec![((name("region"), (0, 0)), Some(name("v0"))), ((name("region"), (1, 1)), None)],
                unnamed_chain_ids: vec![name("chain:x")],
                restart_chain_ids: vec![],
                counters: vec![(name("STATION_RUNS"), 2), (name("STATION_SKIPS"), -1)],
                skips: vec![(name("loop"), name("EDGE_OUTSIDE_LOOP"))],
                flow_of_run: vec![(name("run:0"), name("flow:use")), (name("run:1"), name("flow:use"))],
                joins: vec![((name("run:0"), name("run:1")), sum(&[(1, 1, 1), (2, 1, 2)]))],
                frame_of_run: vec![(name("run:1"), name("flow:use@opening"))],
                cuts: vec![[name("flow:use"), name("use:2"), name("use"), name("chain")]],
                same_chain_joins: vec![[name("v1"), name("use"), name("use:2"), name("CONVEX")]],
                plan_joins: vec![[name("v2"), name("use"), name("use:2")]],
                fold_miters: vec![name("v3")],
                density_zero_miters: vec![],
            },
            spans: vec![(name("region"), vec![([0, 0, 1, 0], name("chain")), ([1, 0, 1, 1], name("chain"))])],
            memory: memory_sample(),
        },
        grid: Grid { window_step: Some(rat(1, 1024)), snap_notes: vec![text("CFTUV_SNAP_SCALE: source scale 1024")] },
        chords: Some(ChordBinding {
            refinement_power: 2,
            chains: vec![
                ChordChain {
                    chain_id: name("chain"),
                    refined_span: 8,
                    base_start: (0, -2),
                    direction: (1, 0),
                    assignments: vec![
                        ChordAssignment { ordinal: 0, vertex_id: name("v0"), projection: rat(5, 2), selected: 3, node: (3, -8) },
                        ChordAssignment { ordinal: 1, vertex_id: name("v1"), projection: rat(6, 1), selected: 6, node: (6, -8) },
                    ],
                },
                ChordChain { chain_id: name("chain:x"), refined_span: 4, base_start: (1, 1), direction: (0, 1), assignments: vec![] },
            ],
        }),
        station_law: StationLaw {
            full: true,
            bend: rat(1, 1000),
            kinds: vec![name("PHYSICAL_SEAM"), name("PHYSICAL_DECAL_SOURCE")],
            corners: vec![name("v0"), name("v3")],
            neighbours: vec![
                NeighbourFace {
                    face_id: name("f:7"),
                    patch_id: name("patch:2"),
                    vertices: vec![name("v0"), name("v9"), name("v1")],
                    positions: vec![Some([0.0, 0.0, 0.0]), Some([-0.0, 1.5, 2.25e-7]), None],
                },
                NeighbourFace { face_id: name("f:7"), patch_id: name("patch:3"), vertices: vec![], positions: vec![] },
            ],
        },
        surface: Some(surface_sample()),
        opposed: vec![
            OpposedTriangle { triangle: Name::from("tri:0"), vertex: Name::from("v7"), worst: -0.25, floor: Some(0.5) },
            OpposedTriangle { triangle: Name::from("tri:4"), vertex: Name::from("v2"), worst: -0.0, floor: Some(1e-300) },
        ],
    }
}

/// A developable lift of two triangles (one with offset normals and an empty face) and the place of its tolerated opposition's line.
fn surface_sample() -> SurfaceLift {
    let name = |value: &str| Name::from(value);
    let corner =|x: i64, y: i64, z: (i64, i64)| [rat(x, 1), rat(y, 1), rat(z.0, z.1)];
    SurfaceLift::Lift(SurfaceFacts {
        scale: 64,
        triangles: vec![
            SurfaceTriangle {
                name: name("tri:0"),
                chart: [(rat(0, 1), rat(0, 1)), (rat(64, 1), rat(0, 1)), (rat(0, 1), rat(-129, 2))],
                corners: [corner(0, 0, (0, 1)), corner(1, 0, (1, 1000)), corner(0, 1, (-3, 7))],
                normals: Some([[0.0, 0.0, 1.0], [-0.0, 0.1, 0.99498743710662], [1e-300, -0.5, 0.8660254037844386]]),
                face: name("face:0"),
            },
            SurfaceTriangle {
                name: name("tri:1"),
                chart: [(rat(64, 1), rat(0, 1)), (rat(64, 1), rat(64, 1)), (rat(0, 1), rat(0, 1))],
                corners: [corner(1, 0, (1, 1000)), corner(1, 1, (0, 1)), corner(0, 0, (0, 1))],
                normals: None,
                face: name(""),
            },
        ],
        degenerate: 1,
        snapped: 2,
        residual: rat(1, 3),
        collapsed: 1,
        notes: SurfaceNotes {
            head: ["DEVELOPABLE_LIFT_ONTO_UNFOLDED_SOURCE_TRIANGLES".to_owned(), "worst_band_squared<=0.5 ".to_owned()],
            after: vec![["DEVELOPABLE_OFFSET_MIN_GAP_COSINE".to_owned(), "domain".to_owned(), "offset_min_gap_cosine=0.25".to_owned()]],
            opposition: Some(OppositionLine { at: 1, outcome: "SURFACE_OFFSET_OPPOSITION_TOLERATED".to_owned(), token: "domain".to_owned() }),
        },
    })
}

/// STATIONS_MEMORY_ON_WIRE_V1: a memory delta with every table, integers past 64 bits (the first prime past 2^45 and 2^61 - 1, whose product
/// is a 107-bit radicand), a power above 1 and a factorization the LRU touched out of key order.
fn memory_sample() -> StationsMemory {
    let (p, q) = (UBig::from(35_184_372_088_891u64), (UBig::ONE << 61usize) - UBig::ONE);
    let pq = &p * &q;
    StationsMemory {
        factorizations: vec![(&pq * 12u8, vec![(UBig::from(2u8), 2), (UBig::from(3u8), 1), (p.clone(), 1), (q.clone(), 1)]), (UBig::from(10u8), vec![(UBig::from(2u8), 1), (UBig::from(5u8), 1)])],
        squarefree: vec![(&pq * 12u8, (UBig::from(2u8), &pq * 3u8)), (UBig::from(10u8), (UBig::ONE, UBig::from(10u8)))],
        supports: vec![(&pq * 3u8, vec![UBig::from(3u8), p.clone(), q.clone()])],
        primes: vec![UBig::from(2u8), UBig::from(3u8), UBig::from(5u8), p, q],
    }
}

/// The sample wire with the MATERIALIZE section of `facts`, written past the encoder's own check (which refuses the same facts).
fn with_materialize(facts: &MaterializeFacts) -> Vec<u8> {
    let mut value = sample(false);
    value.materialize = Some(facts.clone());
    let refused = encode(&value).unwrap_err();
    assert!(matches!(refused, Refusal::SectionMalformed(SectionTag::Materialize, _)), "{refused}");
    with_section(SectionTag::Materialize, &crate::materialize::materialize(facts), false)
}

#[test]
fn materialize_facts_round_trip_and_an_older_wire_has_none() {
    let mut value = sample(false);
    assert_eq!(decode(&encode(&value).unwrap()).unwrap(), value);
    // the near-planar record
    let facts = value.materialize.as_mut().unwrap();
    facts.admission = Admission {
        planar_metric: true,
        certificate: "NearPlanarProjectionCertificateV1".into(),
        planarity: Some("NEAR_PLANAR".into()),
        stretch: None,
        boundary_overlaps: 0,
        width: Some(Width {
            law: "INTRINSIC_WIDTH_RELATIVE_V1".into(),
            budget: rat(1, 20),
            min_cos_squared: rat(99, 100),
            measured: 3,
            worst: Some(("tri".into(), "face".into())),
            degenerate: 0,
            first_degenerate: None,
            folded: 1,
            first_folded: Some(("tri:2".into(), "face:2".into())),
        }),
    };
    assert_eq!(decode(&encode(&value).unwrap()).unwrap(), value);
    // a wire of an older writer: no MATERIALIZE section, nothing else differs
    let older = split(&encode(&sample(false)).unwrap()).into_iter().filter(|item| item.0 != SectionTag::Materialize as u16).collect::<Vec<_>>();
    let back = decode(&join(&older)).unwrap();
    assert_eq!(back.materialize, None);
    assert_eq!(PreparedDomainV1 { materialize: Some(materialize_sample()), ..back }, sample(false));
}

#[test]
fn materialize_facts_are_validated_when_read() {
    let refused = |facts: MaterializeFacts, expected: &str| {
        let why = malformed_in(&with_materialize(&facts), SectionTag::Materialize);
        assert!(why.contains(expected), "{expected}: {why}");
    };
    let mut facts = materialize_sample();
    facts.admission.planarity = Some("CURVED".into());
    refused(facts, "is not a PlanarityKind");
    let mut facts = materialize_sample();
    facts.admission.stretch = None;
    refused(facts, "without its stretch record");
    let mut facts = materialize_sample();
    facts.admission.planarity = Some("PLANAR_EXACT".into());
    refused(facts, "a stretch record on a PLANAR_EXACT frame");
    let mut facts = materialize_sample();
    facts.admission.planarity = None;
    refused(facts, "judge records without a planarity kind");
    let mut facts = materialize_sample();
    facts.admission.stretch.as_mut().unwrap().budget = rat(-1, 1);
    refused(facts, "negative judge budget");
    let stations = |change: &dyn Fn(&mut Stations), expected: &str| {
        let mut facts = materialize_sample();
        change(&mut facts.stations);
        refused(facts, expected);
    };
    stations(&|item| item.table.edges[1].run_id = "run:9".into(), "an edge names the run run:9");
    stations(&|item| item.table.runs[1].run_id = "run:0".into(), "the run run:0 twice");
    stations(&|item| item.table.joins[0].0 .1 = "run:9".into(), "a join names the run run:9");
    stations(&|item| item.table.flow_of_run[0].0 = "run:9".into(), "a flow names the run run:9");
    stations(&|item| item.table.frame_of_run[0].0 = "run:9".into(), "a frame names the run run:9");
    stations(&|item| item.table.edges[1].key = [0, 0, 1, 0], "twice");
    stations(&|item| item.table.node_vertex_ids[1].0 = item.table.node_vertex_ids[0].0.clone(), "the node key");
    stations(&|item| item.table.scale = 0, "the scale 0 is not positive");
    stations(&|item| item.price = [u64::MAX, 1, 0, 0, 0, 0], "the price does not fit a u64");
    stations(&|item| item.spans.push(item.spans[0].clone()), "the span map of region twice");
    // M3: duplicate dict keys, the redundant fields, the gram, the nested names
    stations(
        &|item| {
            let first = item.spans[0].1[0].clone();
            item.spans[0].1.push(first);
        },
        "the span key",
    );
    stations(&|item| item.table.counters.push(item.table.counters[0].clone()), "the counter key");
    stations(&|item| item.table.flow_of_run.push(item.table.flow_of_run[0].clone()), "the flow key");
    stations(&|item| item.table.joins.push(item.table.joins[0].clone()), "the join key");
    stations(&|item| item.table.frame_of_run.push(item.table.frame_of_run[0].clone()), "the frame key");
    stations(&|item| item.table.unnamed_chain_ids = vec!["b".into(), "a".into()], "the unnamed chains are not a sorted set");
    stations(&|item| item.table.restart_chain_ids = vec!["a".into(), "a".into()], "the restarted chains are not a sorted set");
    stations(&|item| item.table.edges[1].start = (5, 5), "runs from (5, 5) to (1, 1)");
    stations(&|item| item.table.corners[0].1[0].node = (0, 0), "under the key");
    stations(&|item| item.table.corners[0].1[1].region_id = "other".into(), "under the key");
    stations(&|item| item.table.corners[0].1[0].outgoing = [0, 0, 1, 0], "is not between");
    stations(&|item| item.table.corners[0].1[0].incoming = [1, 0, 1, 1], "is not between");
    stations(&|item| item.table.runs[0].covector = (rat(2, 1), rat(0, 1)), "is not the gram times its direction");
    stations(
        &|item| {
            item.table.runs[0].direction = (0, 0);
            item.table.runs[0].covector = (rat(0, 1), rat(0, 1));
        },
        "does not match its direction (0, 0)",
    );
    stations(&|item| item.table.runs[1].inverse_length = sum(&[]), "does not match its direction (0, 1)");
    stations(&|item| item.table.gram = [rat(1, 1), rat(2, 1), rat(1, 1)], "the gram is not positive definite");
    stations(&|item| item.table.gram = [rat(0, 1), rat(0, 1), rat(1, 1)], "the gram is not positive definite");
    stations(&|item| item.table.cuts[0][2] = "use:3".into(), "is not opened by use:3");
    stations(&|item| item.table.same_chain_joins[0][3] = "BENT".into(), "a same-chain join of the kind BENT");
    stations(&|item| item.nested = vec!["inner".into(), "inner".into()], "the nested priced value key");
    stations(&|item| item.nested = vec![String::new()], "without a name");
    // schema 7: what the count left in the canonicalization memory (STATIONS_MEMORY_ON_WIRE_V1)
    let memory = |change: &dyn Fn(&mut StationsMemory), expected: &str| stations(&|item| change(&mut item.memory), expected);
    memory(&|item| item.factorizations[1].0 = UBig::from(11u8), "the memory's factorization of 11 does not multiply back to it");
    memory(&|item| item.factorizations[1].1.swap(0, 1), "the memory's factorization primes are not primes ascending");
    memory(&|item| item.factorizations[1].1[0].1 = 0, "the memory's factorization of 10 has the power 0");
    memory(&|item| item.factorizations.push(item.factorizations[1].clone()), "the memory factorization key");
    memory(&|item| item.factorizations.push((UBig::ONE, vec![])), "the memory's factorization key 1 is below 2");
    memory(&|item| item.squarefree[1].1 .0 = UBig::from(2u8), "the memory's squarefree split of 10 does not multiply back to it");
    memory(&|item| item.squarefree.push(item.squarefree[0].clone()), "the memory squarefree split key");
    memory(&|item| drop(item.supports[0].1.remove(0)), "is not the set of its prime divisors");
    memory(&|item| item.supports[0].1 = vec![], "is not the set of its prime divisors");
    memory(&|item| item.supports[0].1.push(UBig::from(10u8).pow(20)), "the memory's support primes name 100000000000000000000, which is not a prime");
    memory(&|item| item.supports[0].1.swap(1, 2), "the memory's support primes are not primes ascending");
    memory(&|item| item.primes.swap(0, 1), "the memory's proven primes are not primes ascending");
    memory(&|item| item.primes.insert(0, UBig::ONE), "the memory's proven primes are not primes ascending");
    // PREPARED_WIRE_MEMORY_PRIME_PROVEN_V1: every prime the memory names is a prime (a composite that keeps the products and the order is refused)
    memory(&|item| item.primes[2] = UBig::from(9u8), "the memory's proven primes name 9, which is not a prime");
    memory(&|item| item.primes.push(UBig::ONE << 62usize), "the memory's proven primes name 4611686018427387904, which is not a prime");
    // a 79-bit strong pseudoprime to the twelve fixed bases (psi_12) is composite for the Lucas step the canon adds
    memory(&|item| item.primes.push(UBig::from(318_665_857_834_031_151_167_461u128)), "the memory's proven primes name 318665857834031151167461, which is not a prime");
    memory(&|item| item.factorizations.push((UBig::from(36u8), vec![(UBig::from(6u8), 2)])), "the memory's factorization primes name 6, which is not a prime");
    memory(&|item| item.factorizations.push((UBig::from(15u8), vec![(UBig::from(15u8), 1)])), "the memory's factorization primes name 15, which is not a prime");
    memory(&|item| item.supports.push((UBig::from(15u8), vec![UBig::from(15u8)])), "the memory's support primes name 15, which is not a prime");
    // schema 3: the grid and the chord binding
    let grid = |change: &dyn Fn(&mut Grid), expected: &str| {
        let mut facts = materialize_sample();
        change(&mut facts.grid);
        refused(facts, expected);
    };
    grid(&|item| item.window_step = Some(rat(0, 1)), "the window step is not positive");
    grid(&|item| item.window_step = Some(rat(-1, 2)), "the window step is not positive");
    grid(&|item| item.snap_notes.push(String::new()), "an empty snap note");
    let chords = |change: &dyn Fn(&mut ChordBinding), expected: &str| {
        let mut facts = materialize_sample();
        change(facts.chords.as_mut().unwrap());
        refused(facts, expected);
    };
    chords(&|item| item.refinement_power = MAX_REFINEMENT_POWER + 1, "the refinement power 63 is beyond 62");
    chords(&|item| item.chains.swap(0, 1), "the chain chain is not after chain:x");
    chords(&|item| item.chains[1].chain_id = "chain".into(), "the chain chain is not after chain");
    chords(&|item| item.chains[0].assignments.swap(0, 1), "the assignments of the chain chain are not by ordinal");
    chords(&|item| item.chains[0].assignments[1].ordinal = 0, "the assignments of the chain chain are not by ordinal");
    chords(&|item| item.chains[1].base_start = (1 << 61, 1), "the anchor of the chain chain:x overflows an i64");
    // schema 4: the station law's inputs (structure only: a value the law refuses is the tick's decline at a request chord)
    let law = |change: &dyn Fn(&mut StationLaw), expected: &str| {
        let mut facts = materialize_sample();
        change(&mut facts.station_law);
        refused(facts, expected);
    };
    law(&|item| item.bend = rat(0, 1), "the bend limit is not positive");
    law(&|item| item.kinds.push("".into()), "an empty chain kind");
    law(&|item| item.corners = vec!["v3".into(), "v0".into()], "the corner vertices are not a sorted set at v0");
    law(&|item| item.corners = vec!["v0".into(), "v0".into()], "the corner vertices are not a sorted set at v0");
    law(&|item| item.neighbours[1].face_id = "f:6".into(), "the neighbour faces are not by face id at f:6");
    // schema 5: the surface lift (SURFACE_LIFT_ON_WIRE_V1)
    let lift = |change: &dyn Fn(&mut SurfaceFacts), expected: &str| {
        let mut facts = materialize_sample();
        let Some(SurfaceLift::Lift(found)) = facts.surface.as_mut() else { unreachable!("the sample is a lift") };
        change(found);
        refused(facts, expected);
    };
    lift(&|item| item.scale = 0, "surface: the scale 0 is not positive");
    lift(&|item| item.triangles.swap(0, 1), "surface: the triangle tri:0 is not after tri:1");
    lift(&|item| item.triangles[1].name = "tri:0".into(), "surface: the triangle tri:0 is not after tri:0");
    lift(&|item| item.triangles[1].chart[2] = (rat(64, 1), rat(128, 1)), "surface: the projection of the triangle tri:1 has no area");
    lift(&|item| item.triangles[0].normals.as_mut().unwrap()[2][1] = f64::NAN, "surface: a normal of the triangle tri:0 is not finite");
    lift(&|item| item.triangles[0].normals.as_mut().unwrap()[0][0] = f64::INFINITY, "surface: a normal of the triangle tri:0 is not finite");
    lift(&|item| item.residual = rat(-1, 2), "surface: the snap residual is negative");
    lift(&|item| item.notes.opposition.as_mut().unwrap().at = 2, "surface: the opposition line at 2 of 1 lines");
    lift(&|item| item.notes.opposition.as_mut().unwrap().outcome.clear(), "surface: the opposition line at 1 of 1 lines, or without its outcome");
    // schema 8: the facts of the opposition judge (OPPOSITION_FACTS_ON_WIRE_V1)
    let opposed = |change: &dyn Fn(&mut MaterializeFacts), expected: &str| {
        let mut facts = materialize_sample();
        change(&mut facts);
        refused(facts, expected);
    };
    opposed(&|facts| facts.opposed.swap(0, 1), "surface: the opposed triangle tri:0 is not after tri:4");
    opposed(&|facts| facts.opposed[1].triangle = "tri:0".into(), "surface: the opposed triangle tri:0 is not after tri:0");
    opposed(&|facts| facts.opposed[0].worst = 1e-9, "surface: the opposed triangle tri:0 has the worst cosine");
    opposed(&|facts| facts.opposed[0].worst = f64::NAN, "surface: the opposed triangle tri:0 has the worst cosine");
    opposed(&|facts| facts.opposed[1].floor = Some(0.0), "surface: the opposed triangle tri:4 has the floor 0");
    opposed(&|facts| facts.opposed[1].floor = Some(f64::INFINITY), "surface: the opposed triangle tri:4 has the floor inf");
    opposed(&|facts| facts.opposed[0].floor = None, "surface: the unbounded triangle tri:0 is not the last the judge reaches");
    opposed(&|facts| facts.opposed[1].floor = None, "surface: the unbounded triangle tri:4 under a lift, not its refusal");
    opposed(&|facts| facts.surface = Some(SurfaceLift::Unavailable("X".into())), "surface: opposition facts without a lift the judge reaches");
    // without a surface row the section has no place for the facts: the encoder refuses them rather than drop them
    let mut value = sample(false);
    value.materialize.as_mut().unwrap().surface = None;
    let refusal = encode(&value).unwrap_err();
    assert!(matches!(&refusal, Refusal::SectionMalformed(SectionTag::Materialize, why) if why.contains("opposition facts without a lift")), "{refusal}");
    // an unbounded last triangle under the lift's refusal is what the judge reads (it refuses there at every offset)
    let mut facts = materialize_sample();
    facts.surface = Some(SurfaceLift::Refused { outcome: "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE".into(), detail: "why".into() });
    facts.opposed[1].floor = None;
    let mut value = sample(false);
    value.materialize = Some(facts);
    assert_eq!(decode(&encode(&value).unwrap()).unwrap(), value);
    let named = |surface: SurfaceLift, expected: &str| {
        let mut facts = materialize_sample();
        facts.surface = Some(surface);
        refused(facts, expected);
    };
    named(SurfaceLift::Refused { outcome: String::new(), detail: "why".into() }, "surface: a refusal without its outcome");
    named(SurfaceLift::Unavailable(String::new()), "surface: a failure without its name");
    // an unknown kind of the row
    let mut facts = materialize_sample();
    facts.surface = Some(SurfaceLift::Unavailable("X".into()));
    let mut raw = crate::materialize::materialize(&facts);
    let at = raw.windows(11).rposition(|window| window == b"UNAVAILABLE").expect("the kind is written");
    raw[at..at + 11].copy_from_slice(b"UNAVAILABLX");
    let why = malformed_in(&with_section(SectionTag::Materialize, &raw, false), SectionTag::Materialize);
    assert!(why.contains("surface: the kind UNAVAILABLX is not one of"), "{why}");
    // older schemas (2 without the grid and the chords, 3 without the station law, 4 without the surface lift, 5 without its notes, 6 without
    // the station table's memory, 7 with the oppositions tolerated at the reference offset instead of the judge's facts) are refused whole
    for older in [2, 3, 4, 5, 6, 7] {
        let mut rows = crate::rows::RowWriter::default();
        rows.uint(older);
        let why = malformed_in(&with_section(SectionTag::Materialize, &rows.finish(), false), SectionTag::Materialize);
        assert!(why.contains(&format!("schema {older}, this reader knows 8")), "{why}");
    }
    // another schema of the section
    let mut rows = crate::rows::RowWriter::default();
    rows.uint(MATERIALIZE_SCHEMA + 1);
    let why = malformed_in(&with_section(SectionTag::Materialize, &rows.finish(), false), SectionTag::Materialize);
    assert!(why.contains("schema 9, this reader knows 8"), "{why}");
    // schema 1 marked the station table optional: its wires are refused whole, not read without a table
    let mut rows = crate::rows::RowWriter::default();
    rows.uint(1);
    let why = malformed_in(&with_section(SectionTag::Materialize, &rows.finish(), false), SectionTag::Materialize);
    assert!(why.contains("schema 1, this reader knows 8"), "{why}");
}

/// SURFACE_LIFT_ON_WIRE_V1: every kind of the surface row round-trips bit for bit (a negative zero and a subnormal normal included), and a
/// frame without a lift writes none.
#[test]
fn the_surface_lift_round_trips_in_every_kind() {
    for surface in [
        Some(surface_sample()),
        Some(SurfaceLift::Refused { outcome: "SURFACE_LIFT_CHART_SNAP_FLIPPED_TRIANGLE".into(), detail: "2 triangles".into() }),
        Some(SurfaceLift::Unavailable("ValueError".into())),
        None,
    ] {
        let mut value = sample(false);
        let facts = value.materialize.as_mut().unwrap();
        if !matches!(surface, Some(SurfaceLift::Lift(_) | SurfaceLift::Refused { .. })) {
            facts.opposed.clear(); // the judge is reached under a lift or its refusal only
        }
        facts.surface = surface.clone();
        let back = decode(&encode(&value).unwrap()).unwrap();
        assert_eq!(back, value);
        if let Some(SurfaceLift::Lift(facts)) = back.materialize.unwrap().surface {
            let normals = facts.triangles[0].normals.unwrap();
            assert!(normals[1][0].is_sign_negative() && normals[2][0] == 1e-300);
            assert_eq!(chart_twice_area(&facts.triangles[0].chart), rat(-64 * 129, 2));
        }
    }
}

/// A span of the map is a key of exactly four integers (`(x0, y0, x1, y1)`): the reader refuses any other length by name.
#[test]
fn a_span_key_reads_four_integers_only() {
    for (key, refused) in [(vec![0, 0, 1], true), (vec![0, 0, 1, 0], false), (vec![0, 0, 1, 0, 2], true)] {
        let mut rows = crate::rows::RowWriter::default();
        rows.key(&key);
        let bytes = rows.finish();
        let read = crate::rows::RowReader::new(&bytes).unwrap().quad_key();
        match read {
            Ok(found) => assert!(!refused && found.to_vec() == key),
            Err(why) => assert!(refused && why == format!("a key of {} integers, not 4", key.len()), "{why}"),
        }
    }
}

/// STATION_NAMES_SHARED_V1: an id the rows repeat is one allocation, shared by every row that names it.
#[test]
fn the_ids_of_the_station_table_are_shared() {
    let back = decode(&encode(&sample(false)).unwrap()).unwrap();
    let table = &back.materialize.unwrap().stations.table;
    let region = &table.edges[0].region_id;
    assert!(std::sync::Arc::ptr_eq(region, &table.edges[1].region_id));
    assert!(std::sync::Arc::ptr_eq(region, &table.corners[0].0 .0));
    assert!(std::sync::Arc::ptr_eq(&table.runs[0].chain_use_id, &table.edges[1].chain_use_id));
}
