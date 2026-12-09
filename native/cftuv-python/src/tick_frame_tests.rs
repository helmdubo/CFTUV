//! The kept answers (TICK_ANSWERS_KEPT_V1): an answer reads its view in place; tags of one run pass, a stale width or other laws are a named decline.

use std::sync::Arc;

use cftuv_tick::DomainTickBuffers;

use super::{check_tags, FrameTag, TickAnswerV1};
use crate::frame_mesh::view_of;

fn tag(id: u64, alpha: &str, policy: &str) -> Arc<FrameTag> {
    Arc::new(FrameTag {
        id,
        alpha_text: alpha.into(),
        uv_policy_id: policy.into(),
        topology_law: "SILHOUETTE_TOPOLOGY_V1".into(),
        lift_law: "SOURCE_FACES_CLIPPED_V1".into(),
        decal_offset: "".into(),
    })
}

fn answer(view: Option<&[u8]>, outcome: &str) -> Vec<u8> {
    DomainTickBuffers { outcome: outcome.into(), view: view.map(<[u8]>::to_vec), ..DomainTickBuffers::default() }.to_bytes().expect("written")
}

#[test]
fn an_answer_reads_its_view_in_place_and_names_an_answer_without_one() {
    let kept = TickAnswerV1 { data: answer(Some(b"CFVB-view"), "MATERIALIZED"), tag: tag(1, "0.25", "UV_DIRECT_STRIP_V1") };
    let view = view_of(&kept.data).expect("view");
    assert_eq!(view, b"CFVB-view");
    assert_eq!(view.as_ptr() as usize + view.len(), kept.data.as_ptr() as usize + kept.data.len());
    let refusal = TickAnswerV1 { data: answer(None, "UNSUPPORTED"), tag: tag(1, "0.25", "UV_DIRECT_STRIP_V1") };
    assert!(view_of(&refusal.data).unwrap_err().contains("a tick answer without a view"));
    let broken = TickAnswerV1 { data: [kept.data.as_slice(), b"\0"].concat(), tag: tag(1, "0.25", "UV_DIRECT_STRIP_V1") };
    assert!(view_of(&broken.data).unwrap_err().contains("the tick bytes carry a tail"));
}

#[test]
fn tags_of_one_run_pass_and_a_stale_width_or_other_laws_are_named() {
    let (first, retry) = (tag(1, "0.25", "UV_DIRECT_STRIP_V1"), tag(2, "0.25", "UV_DIRECT_STRIP_V1"));
    assert!(check_tags([first.as_ref(), retry.as_ref()], Some("0.25")).is_ok(), "a second dispatch of the frame (the retry) is the same run");
    assert!(check_tags([], Some("0.25")).is_ok() && check_tags([first.as_ref()], None).is_ok());
    let stale = tag(0, "0.2", "UV_DIRECT_STRIP_V1");
    assert!(check_tags([first.as_ref(), stale.as_ref()], None).unwrap_err().starts_with("TICK_ANSWER_STALE: tick answers of two runs"));
    assert!(check_tags([stale.as_ref()], Some("0.25")).unwrap_err().starts_with("TICK_ANSWER_STALE: a tick answer of the width \"0.2\""));
    let other = tag(1, "0.25", "DEBUG_NO_UV");
    assert!(check_tags([first.as_ref(), other.as_ref()], Some("0.25")).is_err());
    assert_eq!(first.alpha(), Ok(0.25));
    assert!(tag(1, "x", "").alpha().unwrap_err().contains("not a number"));
}
