//! One complete request per patch, with typed resident preparation and full materialization.
//! Nothing reaches the controller until the complete scene succeeds.
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use super::{Frame, Seed, StartPlayback};
use crate::frame_mesh::Law;
use cftuv_tick::engine::panic_name;
use cftuv_tick::export::metric::{MetricFailure, ScaleLaw};
use cftuv_tick::export::snapshot::{self, PatchFacts, Request};
use cftuv_tick::export::{prepare_resolved, RetryReport};
use cftuv_tick::{tick_opened, DomainMemo, OpenedWire};
use cftuv_tick::{DomainTickBuffers, EngineSession, TickPolicy};
use rayon::prelude::*;
use rayon::ThreadPool;

pub struct ColdScene {
    pub frame: Arc<Frame>,
}

pub struct ColdRequest {
    pub request: Request,
    pub patches: Vec<PatchFacts>,
    pub policy: TickPolicy,
    pub offset: f64,
    pub weld: Law,
}

/// Repeating a reach-limited chart or a new plane-preserving retry requires host facts,
/// never a call back into the host. The request and patch order are immutable.
pub struct Source {
    request: Arc<Request>,
    patch: PatchFacts,
    pub(super) rebuild: bool,
    pub(super) main_counters: Counters,
    pub(super) retry_counters: Counters,
}

type Counters = Vec<(String, i64)>;

/// Only the preparation that supplied this outcome contributes to its diagnostics.
/// A resident domain will need the same counters on later full commits.
fn with_report(mut row: DomainTickBuffers, mut report: RetryReport, resident: Option<&mut Counters>) -> Result<DomainTickBuffers, String> {
    let mut counters = std::mem::take(&mut report.plan_counters);
    for (name, value) in report.counters() {
        let value = i64::try_from(value).map_err(|_| format!("RUN:PREPARATION_COUNTER_RANGE:{name}"))?;
        counters.push((name.into(), value));
    }
    if let Some(saved) = resident {
        row.counters.extend_from_slice(&counters);
        *saved = counters;
    } else {
        row.counters.extend(counters);
    }
    Ok(row)
}

fn calculate(
    patch: &PatchFacts,
    request: &Request,
    law: ScaleLaw,
    rebuild: &mut bool,
    use_domain: impl FnOnce(OpenedWire) -> Result<DomainTickBuffers, String>,
) -> Result<(DomainTickBuffers, RetryReport), String> {
    let mut report = RetryReport::default();
    let prepared = snapshot::resolve(patch, request, law, true).and_then(|(input, metric)| {
        *rebuild |= metric.band.is_some();
        prepare_resolved(input, metric, &mut report)
    });
    let result = match prepared {
        Ok(value) => use_domain(value)?,
        Err(MetricFailure::Refused { outcome, detail }) => {
            let result = DomainTickBuffers { outcome, detail, ..Default::default() };
            *rebuild |= !super::retry::fixed(&result);
            result
        }
        Err(MetricFailure::Declined(reason)) => return Err(format!("{}: {}", patch.id, reason.reason())),
    };
    Ok((result, report))
}

impl Source {
    fn evaluate(&self, text: &str, policy: &TickPolicy, law: ScaleLaw) -> Result<DomainTickBuffers, String> {
        let request = Request { alpha: text.into(), ..self.request.as_ref().clone() };
        let (row, report) = calculate(&self.patch, &request, law, &mut false, |domain| {
            tick_opened(&domain, &mut DomainMemo::new(), text, policy).map_err(|err| format!("{}: {}", self.patch.id, err.reason()))
        })?;
        if policy.full_checks {
            with_report(row, report, None)
        } else {
            Ok(row)
        }
    }

    pub(super) fn plane_preserving(&self, text: &str, policy: &TickPolicy) -> Result<DomainTickBuffers, String> {
        self.evaluate(text, policy, ScaleLaw::PlanePreserving)
    }

    pub(super) fn fresh(&self, text: &str, policy: &TickPolicy) -> Result<DomainTickBuffers, String> {
        let original = self.evaluate(text, policy, ScaleLaw::FirstAngleRestoring)?;
        super::retry::resolve(original, |_| self.plane_preserving(text, policy))
    }
}

impl ColdRequest {
    pub fn build(self, generation: u64, pool: Arc<ThreadPool>, cancelled: &AtomicBool) -> Result<ColdScene, String> {
        let engine = Arc::new(EngineSession::new(self.request.revision.clone(), generation, 0));
        let result =
            catch_unwind(AssertUnwindSafe(|| self.evaluate(&engine, pool, cancelled))).unwrap_or_else(|panic| Err(panic_name(panic.as_ref())));
        if result.is_err() {
            engine.release();
        }
        result
    }

    fn evaluate(self, engine: &Arc<EngineSession>, pool: Arc<ThreadPool>, cancelled: &AtomicBool) -> Result<ColdScene, String> {
        let check = || {
            if cancelled.load(Ordering::Acquire) {
                return Err("RUN:COLD_CANCELLED".to_owned());
            }
            engine.check()
        };
        check()?;
        if self.request.revision != engine.source_revision() || self.patches.is_empty() || !self.offset.is_finite() {
            return Err("INPUT:COLD_REQUEST_INVALID".into());
        }
        let mut seen = std::collections::HashSet::new();
        if self.patches.iter().any(|p| !seen.insert(p.id)) {
            return Err("INPUT:COLD_DUPLICATE_PATCH".into());
        }
        let alpha: f64 = self.request.alpha.parse().map_err(|_| "INPUT:WIDTH_NOT_POSITIVE")?;
        if !alpha.is_finite() || alpha <= 0.0 {
            return Err("INPUT:WIDTH_NOT_POSITIVE".into());
        }
        let mut policy = self.policy.clone();
        policy.full_checks = true;
        let request = Arc::new(self.request);
        let evaluated = pool.install(|| {
            self.patches
                .into_par_iter()
                // Leave even the last cluster of expensive patches available to idle workers.
                .with_max_len(1)
                .map(|patch| {
                    check()?;
                    let key = snapshot::domain_id(&request.revision, patch.id);
                    let mut source = Source { request: request.clone(), patch, rebuild: false, main_counters: vec![], retry_counters: vec![] };
                    let mut retry = None;
                    let mut main = None;
                    let mut calculate = |law: ScaleLaw, dest: &mut Option<String>, slot: &str| -> Result<DomainTickBuffers, String> {
                        check()?;
                        let (row, report) = calculate(&source.patch, &request, law, &mut source.rebuild, |domain| {
                            check()?;
                            let handle = engine.insert_prepared(slot, domain)?;
                            *dest = Some(slot.to_owned());
                            handle.tick(&request.alpha, &policy).map_err(|e| format!("{}: {e}", source.patch.id))
                        })?;
                        let counters = match law {
                            ScaleLaw::FirstAngleRestoring => &mut source.main_counters,
                            ScaleLaw::PlanePreserving => &mut source.retry_counters,
                        };
                        with_report(row, report, (!source.rebuild).then_some(counters))
                    };
                    let original = calculate(ScaleLaw::FirstAngleRestoring, &mut main, &key)?;
                    let result =
                        super::retry::resolve(original, |_| calculate(ScaleLaw::PlanePreserving, &mut retry, &format!("retry/{key}")))?;
                    Ok::<_, String>(Seed { patch: source.patch.id, id: key, main, retry, origin: Arc::new(result), source: Some(source) })
                })
                .collect::<Vec<_>>()
        });
        check()?;
        let seeds = evaluated.into_iter().collect::<Result<Vec<_>, _>>()?;
        let frame = engine.playback(seeds, alpha, self.offset, self.weld, self.policy, pool)?;
        check()?;
        Ok(ColdScene { frame })
    }
}

#[cfg(test)]
mod tests;
