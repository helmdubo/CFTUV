//! One immutable accepted frame per request. A worker derives another frame from it,
//! but never changes the published frame or its ledger. Publishing is a pointer swap.
use std::collections::{BTreeMap, HashMap};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use rayon::prelude::*;
use rayon::ThreadPool;

use crate::frame_mesh::{assemble_product, assemble_sample, compose_sample, parse_view, FrameInput, FrameSample, Law};
use crate::frame_model::{Deviation, PreviewFrame, PreviewModel, TrustLedger};
use cftuv_tick::{DomainHandle, DomainTickBuffers, EngineSession, TickPolicy};

pub mod cold;
pub mod corner_plan;
pub mod rim;
pub mod strip_groups;
mod plan;
mod retry;
pub use plan::{Plan, Refresh};

pub struct Seed {
    pub patch: i64,
    pub id: String,
    pub main: Option<String>,
    pub retry: Option<String>,
    pub origin: Arc<DomainTickBuffers>,
    pub source: Option<cold::Source>,
}

struct Slot {
    patch: i64,
    id: String,
    main: Option<DomainHandle>,
    retry: Option<DomainHandle>,
    source: Option<cold::Source>,
}

struct BevelCopy {
    input: FrameInput,
    boundary: Vec<usize>,
}

#[derive(Clone)]
pub struct Playback {
    engine: Arc<EngineSession>,
    slots: Arc<[Slot]>,
    offset: f64,
    law: Law,
    policy: TickPolicy,
    pool: Arc<ThreadPool>,
    bevel: Option<Arc<BevelCopy>>,
    turns: Arc<rim::Turns>,
}

pub struct Frame {
    playback: Arc<Playback>,
    pub model: PreviewModel,
    ledger: Arc<TrustLedger>,
    pub outcomes: Vec<Arc<DomainTickBuffers>>,
    verified: Vec<f64>,
    pub event: u64,
    pub ticks: u64,
    pub verified_alpha: f64,
    pub layout_digest: String,
    pub plan: Plan,
}

pub trait StartPlayback {
    fn playback(
        self: &Arc<Self>,
        inputs: Vec<Seed>,
        alpha: f64,
        offset: f64,
        law: Law,
        policy: TickPolicy,
        pool: Arc<ThreadPool>,
    ) -> Result<Arc<Frame>, String>;
}

impl StartPlayback for EngineSession {
    fn playback(
        self: &Arc<Self>,
        inputs: Vec<Seed>,
        alpha: f64,
        offset: f64,
        law: Law,
        policy: TickPolicy,
        pool: Arc<ThreadPool>,
    ) -> Result<Arc<Frame>, String> {
        self.check()?;
        if inputs.is_empty() || !offset.is_finite() || policy.full_checks {
            return Err("INPUT:PLAYBACK_POLICY".into());
        }
        if let Some(reason) = policy.unsupported() {
            return Err(reason.reason());
        }
        let mut slots = Vec::with_capacity(inputs.len());
        let mut origins = Vec::with_capacity(inputs.len());
        let mut seen = std::collections::HashSet::new();
        for seed in inputs {
            if !seen.insert(seed.patch) || (seed.main.is_none() && seed.source.is_none() && !retry::fixed(&seed.origin)) {
                return Err(format!("INPUT:PLAYBACK_UNPREPARED:{}", seed.patch));
            }
            let open = |key: String| self.domain(&key);
            slots.push(Slot {
                patch: seed.patch,
                id: seed.id.clone(),
                main: seed.main.map(open).transpose()?,
                retry: seed.retry.map(open).transpose()?,
                source: seed.source,
            });
            origins.push((seed.patch, seed.id, seed.origin));
        }
        // Replay the coverage program before the first pointer event, never on the drawing path.
        let warm: Vec<_> = pool.install(|| {
            slots
                .par_iter()
                .map(|slot| {
                    for handle in slot.main.iter().chain(slot.retry.iter()) {
                        handle.warm().map_err(|e| format!("{}: {e}", slot.patch))?;
                    }
                    Ok::<_, String>(())
                })
                .collect()
        });
        warm.into_iter().collect::<Result<(), _>>()?;
        let assemble = if slots[0].source.is_some() { assemble_product } else { assemble_sample };
        let sample = assemble(&origins, alpha, offset, &law)?;
        let layout_digest = sample.layout.digest(sample.positions.len());
        let ledger = Arc::new(TrustLedger::default());
        let model = PreviewModel::for_frame(Arc::new(sample), offset, &ledger, None)?;
        self.check()?;
        Ok(Arc::new(Frame {
            playback: Arc::new(Playback { engine: self.clone(), slots: slots.into(), offset, law, policy, pool, bevel: None, turns: Arc::default() }),
            model,
            ledger,
            verified: vec![alpha; origins.len()],
            outcomes: origins.into_iter().map(|(_, _, o)| o).collect(),
            event: 0,
            ticks: 0,
            verified_alpha: alpha,
            layout_digest,
            plan: Plan::default(),
        }))
    }
}

impl Frame {
    /// Only a complete cold run may acquire a fixed bevel. It is a weld input, never a second propagation field.
    pub fn with_bevel(&self, patch: i64, id: String, bytes: Vec<u8>, boundary: Vec<usize>, normal: [f64; 3]) -> Result<Arc<Self>, String> {
        self.session().check()?;
        if self.event != 0 || self.model.base.receipt.is_none() || self.playback.bevel.is_some() {
            return Err("INPUT:BEVEL_COPY_REQUIRES_COLD".into());
        }
        let view = parse_view(&bytes)?;
        let prefix = format!("location:src:host-vertex:{}:", self.session().source_revision());
        if self.playback.slots.iter().any(|s| s.patch >= patch) || view.patch_id != patch || !id.starts_with("bevel-copy:")
            || view.faces.is_empty() || view.faces.iter().any(|ring| ring.len() < 3)
            || !view.walls.is_empty() || !view.chains.is_empty() || !normal.iter().all(|x| x.is_finite())
            || view.refs.iter().any(|&i| i == 0 || !view.texts[i as usize - 1].starts_with(&prefix))
        {
            return Err("INPUT:BEVEL_COPY_MISMATCH".into());
        }
        let origin = DomainTickBuffers { outcome: "MATERIALIZED".into(), view: Some(bytes), source_normal: Some(normal), ..Default::default() };
        let copy = Arc::new(BevelCopy { input: (patch, id, Arc::new(origin)), boundary });
        let mut playback = (*self.playback).clone();
        playback.bevel = Some(copy);
        let alpha = self.model.base.alpha;
        let sample = playback.assemble_all(&self.outcomes, alpha, true)?;
        let layout_digest = sample.layout.digest(sample.positions.len());
        let model = PreviewModel::for_frame(Arc::new(sample), playback.offset, &self.ledger, None)?;
        self.session().check()?;
        Ok(Arc::new(Self {
            playback: Arc::new(playback), model, ledger: self.ledger.clone(), outcomes: self.outcomes.clone(), verified: self.verified.clone(),
            event: 0, ticks: 0, verified_alpha: alpha, layout_digest, plan: Plan::default(),
        }))
    }

    pub fn has_bevel(&self) -> bool {
        self.playback.bevel.is_some()
    }

    /// A staged COMMIT may be discarded. Only the candidate inherits and advances trust.
    pub fn checked_against(&self, prior: &Self) -> Result<(Arc<Self>, Deviation), String> {
        self.session().check()?;
        if !Arc::ptr_eq(self.session(), prior.session())
            || self.offset() != prior.offset()
            || self.playback.policy != prior.playback.policy
            || self.playback.bevel.as_ref().map(Arc::as_ptr) != prior.playback.bevel.as_ref().map(Arc::as_ptr)
            || self.event != 0
        {
            return Err("PLAYBACK_FOREIGN_COMMIT".into());
        }
        let check = prior.model.deviation(&self.model.base);
        let mut ledger = prior.ledger.clone();
        let trust_events = Arc::make_mut(&mut ledger).advance(&prior.model, &check);
        let model = PreviewModel::for_frame(self.model.base.clone(), self.offset(), &ledger, Some(&prior.model))?;
        let plan = Plan::checked(trust_events);
        let accepted = Self {
            playback: self.playback.clone(),
            model,
            ledger,
            outcomes: self.outcomes.clone(),
            verified: self.verified.clone(),
            event: 0,
            ticks: 0,
            verified_alpha: self.verified_alpha,
            layout_digest: self.layout_digest.clone(),
            plan,
        };
        self.session().check()?;
        Ok((Arc::new(accepted), check))
    }

    pub fn session(&self) -> &Arc<EngineSession> {
        &self.playback.engine
    }

    pub fn pool(&self) -> &Arc<ThreadPool> {
        &self.playback.pool
    }

    pub fn offset(&self) -> f64 {
        self.playback.offset
    }

    pub fn preview(&self, alpha: f64, coherent: bool) -> Result<PreviewFrame, String> {
        self.session().check()?;
        let answer = self.model.evaluate(alpha, coherent);
        self.session().check()?;
        Ok(answer)
    }

    pub fn patch_outcomes(&self) -> impl Iterator<Item = (i64, &DomainTickBuffers)> {
        self.playback.slots.iter().zip(&self.outcomes).map(|(slot, row)| (slot.patch, row.as_ref()))
    }

    pub fn named_failures(&self) -> BTreeMap<i64, (&str, &str)> {
        self.playback
            .slots
            .iter()
            .zip(&self.outcomes)
            .filter(|(_, o)| o.outcome != "MATERIALIZED")
            .map(|(s, o)| (s.patch, (o.outcome.as_str(), o.detail.as_str())))
            .collect()
    }

    pub fn structure_as_of(&self, alpha: f64) -> (usize, Option<f64>) {
        let mut count = 0;
        let mut other = None;
        for (&width, result) in self.verified.iter().zip(&self.outcomes) {
            if width != alpha && result.outcome == "MATERIALIZED" {
                count += 1;
                if other.is_none_or(|a: f64| (a - alpha).abs() < (width - alpha).abs()) {
                    other = Some(width);
                }
            }
        }
        (count, other)
    }

    pub fn refresh(&self, event: u64, alpha: f64, order: Refresh, cancelled: &AtomicBool) -> Result<Arc<Self>, String> {
        self.refresh_at(event, alpha, order, cancelled, None)
    }

    pub fn refresh_at(
        &self,
        event: u64,
        alpha: f64,
        order: Refresh,
        cancelled: &AtomicBool,
        offset: Option<(f64, String)>,
    ) -> Result<Arc<Self>, String> {
        use std::panic::{catch_unwind, AssertUnwindSafe};
        let result = catch_unwind(AssertUnwindSafe(|| self.evaluate(event, alpha, order, cancelled, offset)))
            .unwrap_or_else(|panic| Err(cftuv_tick::engine::panic_name(panic.as_ref())));
        if matches!(&result, Err(reason) if reason.contains("INTERNAL:TICK_DOMAIN_PANIC:")) {
            self.session().release();
        }
        result
    }

    fn evaluate(&self, event: u64, alpha: f64, order: Refresh, cancelled: &AtomicBool, offset: Option<(f64, String)>) -> Result<Arc<Self>, String> {
        let current = || {
            if event <= self.event || cancelled.load(Ordering::Acquire) {
                return Err("RUN:PLAYBACK_SUPERSEDED".to_owned());
            }
            self.session().check()
        };
        current()?;
        if !alpha.is_finite() || alpha <= 0.0 {
            return Err("INPUT:WIDTH_NOT_POSITIVE".into());
        }
        let rebased = offset.is_some();
        let playback = if let Some((value, text)) = offset {
            if !order.commit || !value.is_finite() {
                return Err("INPUT:OFFSET_REQUIRES_FULL_COMMIT".into());
            }
            let mut next = (*self.playback).clone();
            next.offset = value;
            next.policy.decal_offset = text;
            if let Some(reason) = next.policy.unsupported() {
                return Err(reason.reason());
            }
            Arc::new(next)
        } else {
            self.playback.clone()
        };
        let base = &self.model.base;
        // A rail may meet a different outward edge at this width. Local splices cannot certify those shared corners.
        let (mut plan, served) = self.plan(alpha, Refresh { full: order.full || self.has_bevel(), ..order });
        if self.has_bevel() && !order.commit {
            plan.reason = "BEVEL_COPY_RAIL_REASSEMBLY";
        }
        let text = alpha.to_string();
        let mut policy = playback.policy.clone();
        policy.full_checks = order.commit;
        let mut outcomes = self.outcomes.clone();
        let mut verified = self.verified.clone();
        let work = playback
            .slots
            .iter()
            .enumerate()
            .filter(|(_, s)| (s.main.is_some() || s.requires_export()) && !served.contains(&s.patch))
            .collect::<Vec<_>>();
        let evaluated: Vec<_> = self.pool().install(|| {
            // Neighbouring patches can all be expensive. Keep each tick stealable without changing collection order.
            work.par_iter()
                .with_max_len(1)
                .map(|&(i, slot)| {
                    current()?;
                    slot.tick(&text, &policy).map(|answer| (i, (slot.patch, slot.id.clone(), Arc::new(answer))))
                })
                .collect()
        });
        if let Some(reason) = evaluated.iter().filter_map(|r| r.as_ref().err()).find(|reason| reason.contains("INTERNAL:TICK_DOMAIN_PANIC:")) {
            return Err(reason.clone());
        }
        current()?;
        let mut fresh: Vec<FrameInput> = Vec::with_capacity(evaluated.len());
        for entry in evaluated {
            let (index, row) = entry?;
            outcomes[index] = row.2.clone();
            verified[index] = alpha;
            fresh.push(row);
        }
        plan.recomputed = fresh.len();
        let mut ledger = self.ledger.clone();
        let (sample, ticks, verified_alpha) = if plan.incremental() {
            let (positions, uvs, live) = self.model.positions_and_uvs(alpha);
            let composed = compose_sample(base, &fresh, alpha, playback.offset, &playback.law, positions, uvs, &live, order.stream)?;
            plan.spliced = composed.spliced.unwrap_or_default();
            plan.fallback = composed.fallback.unwrap_or_default();
            plan.group_size = composed.group_size;
            plan.adopted = composed.adopted;
            plan.edge = composed.edge;
            (composed.sample, self.ticks + 1, self.verified_alpha)
        } else {
            let sample = if order.commit || self.has_bevel() {
                playback.assemble_all(&outcomes, alpha, order.commit)?
            } else {
                assemble_sample(&fresh, alpha, playback.offset, &playback.law)?
            };
            if rebased {
                ledger = Arc::new(TrustLedger::default());
            } else {
                let check = self.model.deviation(&sample);
                plan.trust_events = Arc::make_mut(&mut ledger).advance(&self.model, &check);
            }
            (sample, 0, alpha)
        };
        current()?;
        let layout_digest =
            if Arc::ptr_eq(&sample.layout, &base.layout) { self.layout_digest.clone() } else { sample.layout.digest(sample.positions.len()) };
        let model = PreviewModel::for_frame(Arc::new(sample), playback.offset, &ledger, (!rebased).then_some(&self.model))?;
        let widths: HashMap<_, _> = playback.slots.iter().zip(&verified).map(|(slot, a)| (slot.patch, *a)).collect();
        plan.unverified = model.base.domains.iter().filter(|d| widths.get(&d.patch_id).is_some_and(|w| *w != alpha)).count();
        plan.compare(base, &model.base);
        current()?;
        Ok(Arc::new(Self { playback, model, ledger, outcomes, verified, event, ticks, verified_alpha, layout_digest, plan }))
    }
}

impl Playback {
    fn assemble_all(&self, outcomes: &[Arc<DomainTickBuffers>], alpha: f64, full: bool) -> Result<FrameSample, String> {
        let mut rows: Vec<_> = self.slots.iter().zip(outcomes).map(|(slot, row)| (slot.patch, slot.id.clone(), row.clone())).collect();
        if let Some(copy) = &self.bevel {
            rows.push(copy.input.clone());
            FrameSample::with_bevel(&rows, &copy.boundary, alpha, self.offset, &self.law, full)
        } else {
            assemble_product(&rows, alpha, self.offset, &self.law)
        }
    }
}
#[cfg(test)]
mod tests;
