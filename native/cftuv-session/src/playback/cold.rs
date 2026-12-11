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
    pub reports: Vec<RetryReport>,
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
}

fn calculate(
    patch: &PatchFacts,
    request: &Request,
    law: ScaleLaw,
    report: &mut RetryReport,
    rebuild: &mut bool,
    use_domain: impl FnOnce(OpenedWire) -> Result<DomainTickBuffers, String>,
) -> Result<DomainTickBuffers, String> {
    *report = RetryReport::default();
    let prepared = snapshot::resolve(patch, request, law, true).and_then(|(input, metric)| {
        *rebuild |= metric.band.is_some();
        prepare_resolved(input, metric, report)
    });
    match prepared {
        Ok(value) => use_domain(value),
        Err(MetricFailure::Refused { outcome, detail }) => {
            let result = DomainTickBuffers { outcome, detail, ..Default::default() };
            *rebuild |= !super::retry::fixed(&result);
            Ok(result)
        }
        Err(MetricFailure::Declined(reason)) => Err(format!("{}: {}", patch.id, reason.reason())),
    }
}

impl Source {
    fn evaluate(&self, text: &str, policy: &TickPolicy, law: ScaleLaw) -> Result<DomainTickBuffers, String> {
        let request = Request { alpha: text.into(), ..self.request.as_ref().clone() };
        calculate(&self.patch, &request, law, &mut RetryReport::default(), &mut false, |domain| {
            tick_opened(&domain, &mut DomainMemo::new(), text, policy).map_err(|err| format!("{}: {}", self.patch.id, err.reason()))
        })
    }

    pub(super) fn plane_preserving(&self, text: &str, policy: &TickPolicy) -> Result<DomainTickBuffers, String> {
        self.evaluate(text, policy, ScaleLaw::PlanePreserving)
    }

    pub(super) fn fresh(&self, text: &str, policy: &TickPolicy) -> Result<DomainTickBuffers, String> {
        let original = self.evaluate(text, policy, ScaleLaw::FirstAngleRestoring)?;
        super::retry::resolve(original, |_| self.plane_preserving(text, policy))
    }
}

struct Ready {
    seed: Seed,
    report: RetryReport,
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
                .map(|patch| {
                    check()?;
                    let mut report = RetryReport::default();
                    let key = snapshot::domain_id(&request.revision, patch.id);
                    let mut rebuild = false;
                    let mut retry = None;
                    let mut main = None;
                    let mut calculate = |law: ScaleLaw, dest: &mut Option<String>, slot: &str| -> Result<DomainTickBuffers, String> {
                        check()?;
                        calculate(&patch, &request, law, &mut report, &mut rebuild, |domain| {
                            check()?;
                            let handle = engine.insert_prepared(slot, domain)?;
                            *dest = Some(slot.to_owned());
                            handle.tick(&request.alpha, &policy).map_err(|e| format!("{}: {e}", patch.id))
                        })
                    };
                    let original = calculate(ScaleLaw::FirstAngleRestoring, &mut main, &key)?;
                    let result = super::retry::resolve(original, |_| calculate(ScaleLaw::PlanePreserving, &mut retry, &format!("retry/{key}")))?;
                    let seed = Seed {
                        patch: patch.id,
                        id: key,
                        main,
                        retry,
                        origin: Arc::new(result),
                        source: Some(Source { request: request.clone(), patch, rebuild }),
                    };
                    Ok::<_, String>(Ready { seed, report })
                })
                .collect::<Vec<_>>()
        });
        check()?;
        let (mut seeds, mut reports) = (Vec::with_capacity(evaluated.len()), Vec::with_capacity(evaluated.len()));
        for row in evaluated {
            let Ready { seed, report } = row?;
            seeds.push(seed);
            reports.push(report);
        }
        let frame = engine.playback(seeds, alpha, self.offset, self.weld, self.policy, pool)?;
        check()?;
        Ok(ColdScene { frame, reports })
    }
}
