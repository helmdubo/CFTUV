//! Only an independent exact sample can refute a prediction or readmit a quarantined domain.
//! The calling session owns one ledger per compatible source and request.

use std::collections::HashMap;

use super::columns::{np_max, py_max, Trust};
use super::{valid, FrameSample, PreviewModel, ABANDONED, INVALID_ALPHA, LAW, QUARANTINED};
use crate::frame_mesh::FrameDomain;

const LIMIT_RATIO: f64 = 0.005;
const ABANDON_AFTER: usize = 3;
const READMITTED: &str = "PREVIEW_DOMAIN_READMITTED_WITH_REDUCED_REACH";

#[derive(Clone, Debug)]
struct Entry {
    trust: Trust,
    refutations: usize,
}

#[derive(Clone, Debug, Default)]
pub struct TrustLedger {
    entries: HashMap<i64, HashMap<String, Entry>>,
}

#[derive(Clone, Debug, Default)]
pub struct Deviation {
    pub alpha: f64,
    pub worst_position: f64,
    pub worst_uv: f64,
    pub checked: usize,
    pub skipped: usize,
    pub worst_patch: i64,
    pub refuted: Vec<usize>,
    pub refusal: String,
    pub shadow_clean: Vec<usize>,
    pub shadow_refuted: Vec<usize>,
    pub relative_distance: f64,
    pub worst_ratio: f64,
}

impl TrustLedger {
    pub(super) fn get(&self, domain: &FrameDomain) -> Option<Trust> {
        Some(self.entries.get(&domain.patch_id)?.get(&domain.domain_id)?.trust)
    }

    pub fn advance(&mut self, model: &PreviewModel, check: &Deviation) -> Vec<(i64, String, String)> {
        let mut events = Vec::new();
        if !check.refusal.is_empty() {
            return events;
        }
        for &index in check.refuted.iter().chain(&check.shadow_refuted) {
            let domain = &model.base.domains[index];
            let prior = self.entries.entry(domain.patch_id).or_default().entry(domain.domain_id.clone()).or_insert_with(|| Entry {
                refutations: 0,
                trust: Trust { reach_cap: f64::INFINITY, scale: 1.0, quarantined: false, abandoned: false },
            });
            prior.refutations += 1;
            prior.trust.reach_cap = prior.trust.reach_cap.min(0.5 * check.relative_distance);
            prior.trust.scale *= 0.5;
            prior.trust.abandoned = prior.refutations >= ABANDON_AFTER;
            prior.trust.quarantined = !prior.trust.abandoned;
            let outcome = if prior.trust.abandoned { ABANDONED } else { QUARANTINED };
            events.push((domain.patch_id, domain.domain_id.clone(), outcome.into()));
        }
        // The product requires one clean shadow check.
        for &index in &check.shadow_clean {
            let domain = &model.base.domains[index];
            if let Some(entry) = self.entries.get_mut(&domain.patch_id).and_then(|entries| entries.get_mut(&domain.domain_id)) {
                if entry.trust.quarantined {
                    entry.trust.quarantined = false;
                    events.push((domain.patch_id, domain.domain_id.clone(), READMITTED.into()));
                }
            }
        }
        events
    }
}

fn error<const N: usize>(predicted: [f64; N], actual: [f64; N], mut worst: f64) -> f64 {
    for axis in 0..N {
        worst = np_max(worst, (predicted[axis] - actual[axis]).abs());
    }
    worst
}

impl PreviewModel {
    pub fn deviation(&self, sample: &FrameSample) -> Deviation {
        let alpha = sample.alpha;
        let mut check = Deviation { alpha, worst_patch: -1, ..Deviation::default() };
        if !valid(alpha) || alpha == self.base.alpha {
            check.refusal = if valid(alpha) { "PREVIEW_CHECK_SAMPLE_NOT_INDEPENDENT" } else { INVALID_ALPHA }.into();
            return check;
        }
        check.relative_distance = (alpha - self.base.alpha).abs() / self.base.alpha;
        let live = self.served_mask(alpha);
        let twins: HashMap<_, _> = sample.domains.iter().map(|d| ((d.patch_id, &d.domain_id), d)).collect();
        for (number, domain) in self.base.domains.iter().enumerate() {
            let row = &self.rows[number];
            let shadow = !live[number] && row.reason == QUARANTINED && row.shadow_low < alpha && alpha < row.shadow_high;
            if !live[number] && !shadow {
                continue;
            }
            let twin = twins
                .get(&(domain.patch_id, &domain.domain_id))
                .filter(|twin| twin.token == domain.token && twin.vertices.len() == domain.vertices.len() && twin.loop_count == domain.loop_count);
            let Some(&twin) = twin else {
                check.skipped += 1;
                continue;
            };
            if twin.loop_start.checked_add(twin.loop_count).is_none_or(|end| end > sample.uvs.len())
                || twin.vertices.iter().any(|&v| v >= sample.positions.len())
            {
                check.refusal = "PREVIEW_CHECK_SAMPLE_RANGE_INVALID".into();
                return check;
            }
            let mut position = 0.0;
            let mut uv = 0.0;
            for (&vertex, &other) in domain.vertices.iter().zip(&twin.vertices) {
                position = error(self.position(vertex, alpha, shadow), sample.positions[other], position);
            }
            for local in 0..domain.loop_count {
                uv = error(self.uv(domain.loop_start + local, alpha, true), sample.uvs[twin.loop_start + local], uv);
            }
            let limit = LIMIT_RATIO * alpha;
            let limit = if row.approximate { limit.min(LAW.error_limit) } else { limit };
            let refuted = position > limit || uv > LIMIT_RATIO;
            if shadow {
                if refuted {
                    check.shadow_refuted.push(number);
                } else if position <= 0.5 * limit
                    && uv <= 0.5 * LIMIT_RATIO
                    && check.relative_distance >= 0.5 * row.reach.unwrap_or(LAW.readmit_reach)
                {
                    check.shadow_clean.push(number);
                }
                continue;
            }
            check.checked += 1;
            if position > check.worst_position {
                check.worst_position = position;
                check.worst_patch = domain.patch_id;
            }
            check.worst_uv = py_max(check.worst_uv, uv);
            check.worst_ratio = py_max(py_max(check.worst_ratio, position / limit), uv / LIMIT_RATIO);
            if refuted {
                check.refuted.push(number);
            }
        }
        check
    }
}
