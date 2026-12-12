use std::collections::{BTreeMap, HashMap, HashSet};

use super::Frame;
use crate::frame_mesh::FrameSample;

#[derive(Clone, Copy, Default)]
pub struct Refresh {
    pub stream: bool,
    pub batch: usize,
    pub full: bool,
    pub commit: bool,
}

#[derive(Debug, Default)]
pub struct Plan {
    pub reason: &'static str,
    pub deferred: &'static str,
    pub fallback: &'static str,
    pub spliced: &'static str,
    pub edge: bool,
    pub group_size: usize,
    pub adopted: usize,
    pub served: usize,
    pub recomputed: usize,
    pub unverified: usize,
    pub held: BTreeMap<String, usize>,
    pub checks: BTreeMap<&'static str, usize>,
    pub trust_events: Vec<(i64, String, String)>,
    verifying: Vec<usize>,
}

impl Plan {
    pub(super) fn checked(trust_events: Vec<(i64, String, String)>) -> Self {
        Self { trust_events, ..Self::default() }
    }

    pub fn incremental(&self) -> bool {
        self.reason.is_empty()
    }

    fn full(reason: &'static str) -> (Self, HashSet<i64>) {
        (Plan { reason, ..Default::default() }, HashSet::new())
    }

    pub(super) fn compare(&mut self, old: &FrameSample, new: &FrameSample) {
        for &index in &self.verifying {
            let d = &old.domains[index];
            let name = match new.domains.binary_search_by_key(&d.patch_id, |d| d.patch_id) {
                Err(_) => "INCOMPARABLE",
                Ok(i) if new.domains[i].token != d.token => "STRUCTURE_CHANGED",
                Ok(_) if self.spliced.contains("WELD_CHANGED") || self.fallback.contains("WELD_CHANGED") => "WELD_CHANGED",
                Ok(_) => "STRUCTURE_SAME",
            };
            *self.checks.entry(name).or_default() += 1;
        }
    }
}

impl Frame {
    pub(super) fn plan(&self, alpha: f64, order: Refresh) -> (Plan, HashSet<i64>) {
        if order.commit {
            return Plan::full("COMMIT");
        }
        if order.full {
            return Plan::full("INCREMENTAL_SWITCHED_OFF");
        }
        let mut plan = Plan::default();
        let due = if self.ticks >= 8 {
            "INCREMENTAL_VERIFY_PERIOD_TICKS"
        } else if (alpha - self.verified_alpha).abs() >= 0.05 * self.verified_alpha {
            "INCREMENTAL_VERIFY_PERIOD_DISTANCE"
        } else {
            ""
        };
        if !due.is_empty() {
            if !order.stream {
                return Plan::full(due);
            }
            plan.deferred = due;
        }
        let domains = &self.model.base.domains;
        if domains.len() < 16 {
            return Plan::full("INCREMENTAL_SMALL_SELECTION");
        }
        let live = self.model.served_mask(alpha);
        let mut served = HashSet::with_capacity(domains.len());
        for (i, d) in domains.iter().enumerate() {
            if live[i] {
                served.insert(d.patch_id);
            } else {
                *plan.held.entry(self.model.held_name(i, alpha).to_owned()).or_default() += 1;
            }
        }
        for slot in self.playback.slots.iter() {
            if slot.requires_export() && served.remove(&slot.patch) {
                *plan.held.entry("CHART_REACH_RECHECK".into()).or_default() += 1;
            }
        }
        if served.len() * 2 < domains.len() {
            return Plan::full("INCREMENTAL_FEW_DOMAINS_SERVED");
        }
        if order.stream && order.batch > 0 {
            let widths: HashMap<_, _> = self.playback.slots.iter().zip(&self.verified).map(|(s, a)| (s.patch, *a)).collect();
            let mut candidates = Vec::new();
            for (i, d) in domains.iter().enumerate() {
                if !served.contains(&d.patch_id) {
                    continue;
                }
                let last = widths[&d.patch_id];
                if last != alpha {
                    // Widths are finite, so the bits of the absolute drift are ordered.
                    candidates.push((
                        !self.model.rows[i].approximate,
                        std::cmp::Reverse((last - alpha).abs().to_bits()),
                        d.vertices.len(),
                        d.patch_id,
                        i,
                    ));
                }
            }
            candidates.sort_unstable();
            for (_, _, _, patch, i) in candidates.into_iter().take(order.batch) {
                plan.verifying.push(i);
                served.remove(&patch);
            }
            if !plan.verifying.is_empty() {
                plan.held.insert("DRAG_VERIFY_BACKGROUND_V1".into(), plan.verifying.len());
            }
        }
        plan.served = served.len();
        (plan, served)
    }
}
