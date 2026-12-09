//! The kept answers (TICK_ANSWERS_KEPT_V1, TICK_ANSWER_STALE_NAMED_V1): an answer is read once where it is kept - the view located and split from
//! the head, bytes that do not read keep their reason; tags of one frame pass, a stale width, other laws or another frame are a named decline.

use std::sync::Arc;

use cftuv_tick::buffers::Certificate;
use cftuv_tick::DomainTickBuffers;

use super::{check_group, check_tags, FrameLaws, FrameTag, TickAnswerV1};
use crate::counting::live;
use crate::mesh_assembly::VIEW_HEADER_BYTES;
use crate::tick_answer::{read_tick_buffers, read_tick_head};

fn laws(alpha: &str, policy: &str) -> FrameLaws {
    FrameLaws {
        alpha_text: alpha.into(),
        uv_policy_id: policy.into(),
        topology_law: "SILHOUETTE_TOPOLOGY_V1".into(),
        lift_law: "SOURCE_FACES_CLIPPED_V1".into(),
        decal_offset: "".into(),
    }
}

fn tag(id: u64, alpha: &str, policy: &str) -> Arc<FrameTag> {
    Arc::new(FrameTag { id, laws: laws(alpha, policy) })
}

/// VIEW_BYTES_V1 header bytes (magic, version 1, no flags) and a tail: what `kept` checks of a view.
fn view_bytes() -> Vec<u8> {
    let mut view = vec![0u8; VIEW_HEADER_BYTES + 5];
    view[0..4].copy_from_slice(b"CFVB");
    view[4] = 1;
    view
}

fn answer(view: Option<&[u8]>, outcome: &str) -> Vec<u8> {
    DomainTickBuffers { outcome: outcome.into(), view: view.map(<[u8]>::to_vec), ..policy() }.to_bytes().expect("written")
}

/// The texts the tag of `tag` states of a materialized answer (`agrees`).
fn policy() -> DomainTickBuffers {
    DomainTickBuffers { uv_policy_id: "UV_DIRECT_STRIP_V1".into(), decal_topology_law: "SILHOUETTE_TOPOLOGY_V1".into(), ..DomainTickBuffers::default() }
}

#[test]
fn an_answer_is_split_where_it_is_kept_and_names_what_does_not_read() {
    let view = view_bytes();
    let data = answer(Some(&view), "MATERIALIZED");
    let whole = read_tick_buffers(&data).expect("reads");
    let kept = TickAnswerV1::kept(data.clone(), tag(1, "0.25", "UV_DIRECT_STRIP_V1"));
    assert_eq!(kept.view().expect("view"), view.as_slice());
    let head = kept.head.lock().unwrap().clone().expect("head");
    assert_eq!(head.len() + 4 + view.len(), data.len(), "the head ends at the view's length prefix");
    let read = read_tick_head(&head).expect("the head reads without the view");
    assert_eq!((read.texts, read.view), (whole.texts, None));
    let refusal = TickAnswerV1::kept(answer(None, "UNSUPPORTED"), tag(1, "0.25", "UV_DIRECT_STRIP_V1"));
    assert!(refusal.view().unwrap_err().contains("a tick answer without a view"));
    let broken = TickAnswerV1::kept([data.as_slice(), b"\0"].concat(), tag(1, "0.25", "UV_DIRECT_STRIP_V1"));
    assert!(broken.view().unwrap_err().contains("the tick bytes carry a tail") && broken.head.lock().unwrap().is_none());
    let short = TickAnswerV1::kept(answer(Some(b"CFVB-view"), "MATERIALIZED"), tag(1, "0.25", "UV_DIRECT_STRIP_V1"));
    assert!(short.view().unwrap_err().contains("not VIEW_BYTES_V1"), "the view header is checked where the answer is kept");
    let mistagged = TickAnswerV1::kept(data.clone(), tag(1, "0.25", "UV_OTHER_V1"));
    assert!(mistagged.view().unwrap_err().contains("TICK_ANSWER_TAG_MISMATCH"), "a tag the bytes contradict does not read");
}

/// A materialized answer of `vertices` vertices with a certificate (slopes, limit and floor widths) and a view of the same order.
fn certified(vertices: usize) -> Vec<u8> {
    let loops = 2 * vertices;
    let mut view = view_bytes();
    view.resize(VIEW_HEADER_BYTES + 8 * (6 * vertices + 2 * loops), 0);
    let certificate = Certificate {
        law: "AFFINE_WIDTH_V1".into(),
        alpha_numerator: "1131".into(),
        alpha_denominator: "5000".into(),
        scale: "1".into(),
        markers: vec![],
        detail: String::new(),
        vertex_count: vertices as i64,
        loop_count: loops as i64,
        position_slopes: vec![0.5; 3 * vertices],
        loop_slopes: vec![0.25; 2 * loops],
        counters: vec![("PARAM_SLOPES".into(), 1)],
        approximate: vec![],
        approximate_rate: 0.0,
        memo: "MISS".into(),
        vertex_limit_widths: vec![1.0; vertices],
        vertex_floor_widths: vec![0.0; vertices],
    };
    let counters = (0..40).map(|at| (format!("MATERIALIZE_COUNTER_{at}"), at as i64)).collect();
    DomainTickBuffers { outcome: "MATERIALIZED".into(), counters, certificate: Some(certificate), view: Some(view), ..policy() }
        .to_bytes()
        .expect("written")
}

/// M6 measured by the counting allocator of the tests (`crate::counting`): a kept answer holds its head and its view - no spare capacity of the
/// tick's buffer - and once the host took the fields, the view alone (the slopes live once, in the host's certificate).
#[test]
fn a_kept_answer_holds_the_view_alone_once_the_fields_are_taken() {
    for vertices in [4, 64, 1024] {
        let data = certified(vertices);
        let (whole, capacity, frame) = (data.len(), data.capacity(), tag(1, "0.2262", "UV_DIRECT_STRIP_V1"));
        let before = live();
        let kept = TickAnswerV1::kept(data, frame);
        let view = kept.view().expect("view").len();
        let head = kept.head.lock().unwrap().as_ref().expect("head").len();
        assert_eq!(live() - before + capacity as isize, (head + view) as isize, "kept: the head and the view exactly ({vertices} vertices)");
        drop(kept.head.lock().unwrap().take()); // what `take_fields` releases
        assert_eq!(live() - before + capacity as isize, view as isize, "after the take: the view alone ({vertices} vertices)");
        eprintln!("M6 {vertices} vertices: the tick's buffer {whole} bytes (capacity {capacity}), kept {head} + {view}, held after the take {view}");
    }
}

#[test]
fn tags_of_one_frame_pass_and_a_stale_width_other_laws_or_another_frame_are_named() {
    let (first, again) = (tag(1, "0.25", "UV_DIRECT_STRIP_V1"), tag(1, "0.25", "UV_DIRECT_STRIP_V1"));
    let frame = laws("0.25", "UV_DIRECT_STRIP_V1");
    assert!(check_tags([first.as_ref(), again.as_ref()], Some(&frame)).is_ok() && check_tags([], None).is_ok());
    assert!(check_tags([first.as_ref()], None).unwrap_err().starts_with("TICK_ANSWER_STALE: kept tick answers in an assembly that does not state"));
    let other_frame = tag(2, "0.25", "UV_DIRECT_STRIP_V1");
    assert!(check_tags([first.as_ref(), other_frame.as_ref()], Some(&frame)).unwrap_err().starts_with("TICK_ANSWER_STALE: tick answers of two frames"));
    let stale = tag(1, "0.2", "UV_DIRECT_STRIP_V1");
    assert!(check_tags([stale.as_ref()], Some(&frame)).unwrap_err().starts_with("TICK_ANSWER_STALE: a tick answer of the width \"0.2\""));
    let other = tag(1, "0.25", "DEBUG_NO_UV");
    assert!(check_tags([other.as_ref()], Some(&frame)).unwrap_err().starts_with("TICK_ANSWER_STALE: a tick answer of the laws"));
    let mut offset = laws("0.25", "UV_DIRECT_STRIP_V1");
    offset.decal_offset = "1/100".into();
    assert!(check_tags([first.as_ref()], Some(&offset)).is_err(), "the decal offset is a law of the frame");
    assert_eq!(frame.alpha(), Ok(0.25));
    assert!(laws("x", "").alpha().unwrap_err().contains("not a number"));
}

#[test]
fn a_splice_checks_each_answer_at_the_width_its_view_is_taken_at() {
    let frame = laws("0.3", "UV_DIRECT_STRIP_V1");
    let (fresh, origin) = (tag(5, "0.3", "UV_DIRECT_STRIP_V1"), tag(2, "0.25", "UV_DIRECT_STRIP_V1"));
    assert!(check_group([(fresh.as_ref(), 0.3, true), (origin.as_ref(), 0.25, false)], Some(&frame), 0.3).is_ok(), "an origin is of an older frame");
    assert!(check_group([(origin.as_ref(), 0.3, true)], Some(&frame), 0.3).unwrap_err().starts_with("TICK_ANSWER_STALE: a tick answer of the width"));
    let other = tag(6, "0.3", "UV_DIRECT_STRIP_V1");
    assert!(check_group([(fresh.as_ref(), 0.3, true), (other.as_ref(), 0.3, true)], Some(&frame), 0.3).unwrap_err().contains("two frames"));
    assert!(check_group([(fresh.as_ref(), 0.3, true)], None, 0.3).unwrap_err().contains("does not state its frame's laws"));
    assert!(check_group([(fresh.as_ref(), 0.3, true)], Some(&frame), 0.31).unwrap_err().contains("is not the tick's"));
    let policy = tag(2, "0.25", "DEBUG_NO_UV");
    assert!(check_group([(policy.as_ref(), 0.25, false)], Some(&frame), 0.3).unwrap_err().contains("of the laws"));
}
