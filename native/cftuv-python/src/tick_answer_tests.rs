//! The reader of TICK_BUFFERS_V1 against the tick crate's writer (`DomainTickBuffers::to_bytes`): every field read back as written, the view
//! the very slice of the bytes, every truncation and every refusal of `decode_tick_buffers` named; `frame_mesh::view_of` takes the view out of a
//! tick answer and passes a view through.

use cftuv_tick::{AlphaInterval, Certificate, DomainTickBuffers};

use super::{read_tick_buffers, Reals};
use crate::frame_mesh::view_of;

fn reals(values: &Reals<'_>) -> Vec<f64> {
    values.values().collect()
}

fn materialized() -> DomainTickBuffers {
    DomainTickBuffers {
        outcome: "MATERIALIZED".into(),
        detail: "the detail".into(),
        step_path: "step".into(),
        clip_memo: "memo".into(),
        chart_orientation: "CCW".into(),
        offset_normal_law: "LAW_N".into(),
        offset_normals_digest: "abc".into(),
        decal_topology_law: "SILHOUETTE_TOPOLOGY_V1".into(),
        structure_digest: "s".into(),
        uv_policy_id: "UV_DIRECT_STRIP_V1".into(),
        normal: Some([0.0, -0.0, 1.0]),
        source_normal: Some([0.5, 0.25, -1e-300]),
        counters: vec![("A".into(), -3), ("B_ö".into(), i64::MAX)],
        diagnostics: vec!["one".into(), "".into()],
        alpha_interval: Some(AlphaInterval { status: "OK".into(), reason: "".into(), alpha: 0.25, low: 0.125, high: Some(0.5), events: 4, clip_events: -1 }),
        certificate: Some(Certificate {
            law: "AFFINE".into(),
            alpha_numerator: "-1".into(),
            alpha_denominator: "4".into(),
            scale: "123456789012345678901234567890".into(),
            markers: vec![],
            detail: "d".into(),
            vertex_count: 2,
            loop_count: 3,
            position_slopes: vec![1.0, -2.5, f64::MIN_POSITIVE, 0.0, -0.0, 3.0],
            loop_slopes: vec![0.5; 6],
            counters: vec![("C".into(), 7)],
            approximate: vec!["x".into()],
            approximate_rate: 0.75,
            memo: "m".into(),
            vertex_limit_widths: vec![f64::INFINITY, 1.0],
            vertex_floor_widths: vec![],
        }),
        view: Some(b"CFVB-the-view-bytes".to_vec()),
        commit_records: None,
    }
}

#[test]
fn every_field_reads_back_as_the_writer_wrote_it() {
    let written = materialized();
    let bytes = written.to_bytes().expect("written");
    let answer = read_tick_buffers(&bytes).expect("read");
    assert_eq!(answer.texts, ["MATERIALIZED", "the detail", "step", "memo", "CCW", "LAW_N", "abc", "SILHOUETTE_TOPOLOGY_V1", "s", "UV_DIRECT_STRIP_V1"]);
    assert_eq!(answer.normal.map(|n| n.map(f64::to_bits)), written.normal.map(|n| n.map(f64::to_bits)));
    assert_eq!(answer.source_normal, written.source_normal);
    assert_eq!(answer.counters, vec![("A", -3), ("B_ö", i64::MAX)]);
    assert_eq!(answer.diagnostics, vec!["one", ""]);
    let interval = answer.interval.as_ref().expect("interval");
    let wrote = written.alpha_interval.as_ref().expect("interval");
    assert_eq!((interval.status, interval.reason, interval.alpha, interval.low, interval.high, interval.events, interval.clip_events), (wrote.status.as_str(), wrote.reason.as_str(), wrote.alpha, wrote.low, wrote.high, wrote.events, wrote.clip_events));
    let certificate = answer.certificate.as_ref().expect("certificate");
    let wrote = written.certificate.as_ref().expect("certificate");
    assert_eq!((certificate.law, certificate.alpha_numerator, certificate.alpha_denominator, certificate.scale, certificate.detail, certificate.memo), ("AFFINE", "-1", "4", wrote.scale.as_str(), "d", "m"));
    assert!(certificate.markers.is_empty() && certificate.approximate == vec!["x"] && certificate.counters == vec![("C", 7)]);
    assert_eq!((certificate.vertex_count, certificate.loop_count, certificate.approximate_rate), (2, 3, 0.75));
    let bits = |values: Vec<f64>| values.into_iter().map(f64::to_bits).collect::<Vec<_>>();
    assert_eq!(bits(reals(&certificate.position_slopes)), bits(wrote.position_slopes.clone()));
    assert_eq!(reals(&certificate.loop_slopes), wrote.loop_slopes);
    assert_eq!(reals(&certificate.vertex_limit_widths), wrote.vertex_limit_widths);
    assert_eq!(certificate.vertex_floor_widths.len(), 0);
    // the view is the very slice of the bytes, at their end
    let view = answer.view.expect("view");
    assert_eq!(view, b"CFVB-the-view-bytes");
    assert_eq!(view.as_ptr() as usize + view.len(), bytes.as_ptr() as usize + bytes.len());
}

#[test]
fn a_refusal_reads_without_a_view_and_a_bare_answer_reads() {
    let refusal = DomainTickBuffers { outcome: "UNSUPPORTED".into(), detail: "NOT_PORTED".into(), ..Default::default() };
    let bytes = refusal.to_bytes().expect("written");
    let answer = read_tick_buffers(&bytes).expect("read");
    assert!(answer.view.is_none() && answer.certificate.is_none() && answer.interval.is_none() && answer.normal.is_none());
    assert_eq!((answer.texts[0], answer.texts[1]), ("UNSUPPORTED", "NOT_PORTED"));
    assert_eq!(view_of(&bytes).unwrap_err(), "a tick answer without a view (outcome \"UNSUPPORTED\")");
}

#[test]
fn every_truncation_and_a_tail_are_named_never_a_panic() {
    let bytes = materialized().to_bytes().expect("written");
    for end in 0..bytes.len() {
        let reason = read_tick_buffers(&bytes[..end]).unwrap_err();
        assert!(reason == "the tick bytes end early" || reason.contains("shorter than the TICK_BUFFERS_V1 header") || reason.contains("disagrees"), "{end}: {reason}");
    }
    let mut tail = bytes.clone();
    tail.push(0);
    assert_eq!(read_tick_buffers(&tail).unwrap_err(), "the tick bytes carry a tail");
}

#[test]
fn the_refusals_of_the_python_decoder_are_named() {
    let bytes = materialized().to_bytes().expect("written");
    let edited = |at: usize, value: &[u8]| {
        let mut copy = bytes.clone();
        copy[at..at + value.len()].copy_from_slice(value);
        copy
    };
    assert_eq!(read_tick_buffers(&edited(0, b"CFTX")).unwrap_err(), "not TICK_BUFFERS_V1 bytes");
    assert_eq!(read_tick_buffers(&edited(4, &2u16.to_le_bytes())).unwrap_err(), "not TICK_BUFFERS_V1 bytes");
    assert_eq!(read_tick_buffers(&edited(6, &(31u16 | 64).to_le_bytes())).unwrap_err(), "unknown flags 0x5f");
    // the view flag off on a MATERIALIZED outcome
    assert!(read_tick_buffers(&edited(6, &30u16.to_le_bytes())).unwrap_err().starts_with("the view flag disagrees with the outcome"));
    // a text that is not UTF-8: the first byte of the outcome
    assert_eq!(read_tick_buffers(&edited(12, &[0xff])).unwrap_err(), "a text of the tick bytes is not UTF-8");

    // the presence byte of the interval's high end: an answer with the interval only, the byte before high, events and clip events
    let only = DomainTickBuffers { outcome: "REFUSED".into(), alpha_interval: materialized().alpha_interval, ..Default::default() };
    let mut written = only.to_bytes().expect("written");
    let at = written.len() - 25;
    assert_eq!(written[at], 1);
    written[at] = 2;
    assert_eq!(read_tick_buffers(&written).unwrap_err(), "a presence byte is 2, not 0 or 1");

    // the width of the certificate: decimal, with a positive denominator
    for (numerator, denominator, reason) in [
        ("1", "0", "the certificate width has the denominator 0"),
        ("1", "-4", "the certificate width has the denominator -4"),
        ("1", "000", "the certificate width has the denominator 000"),
        ("1.5", "4", "\"1.5\" is not a decimal integer"),
        ("1", "", "\"\" is not a decimal integer"),
        ("-", "4", "\"-\" is not a decimal integer"),
    ] {
        let mut answer = materialized();
        let certificate = answer.certificate.as_mut().expect("certificate");
        certificate.alpha_numerator = numerator.into();
        certificate.alpha_denominator = denominator.into();
        assert_eq!(read_tick_buffers(&answer.to_bytes().expect("written")).unwrap_err(), reason);
    }
}

#[test]
fn the_frame_entry_takes_the_view_out_of_a_tick_answer_and_passes_a_view_through() {
    let bytes = materialized().to_bytes().expect("written");
    let view = view_of(&bytes).expect("view");
    assert_eq!(view, b"CFVB-the-view-bytes");
    let plain = b"CFVB-a-view".to_vec();
    assert_eq!(view_of(&plain).expect("view").as_ptr(), plain.as_ptr());
    let mut broken = bytes.clone();
    broken.push(1);
    assert_eq!(view_of(&broken).unwrap_err(), "a tick answer does not read: the tick bytes carry a tail");
}
