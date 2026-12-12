//! The immutable preparation is shared. Only the drag owns a mutable certificate history.
//! Full audit always starts with a clean memo, including when it overlaps another width.

use std::any::Any;
use std::panic::{catch_unwind, AssertUnwindSafe};

use super::{Arc, Counters, Declined, EngineSession, Mutex, OnceLock, Ordering, Slot, Weak, CLOSED, STALE_DOMAIN};
use crate::{tick_opened, Decline, DomainMemo, DomainTickBuffers, OpenedWire, PreparedDomain, TickPolicy};

const POISONED: &str = "INTERNAL:the tick state was poisoned by a panic";

pub fn panic_name(payload: &(dyn Any + Send)) -> String {
    let text = payload.downcast_ref::<&str>().copied().or_else(|| payload.downcast_ref::<String>().map(String::as_str));
    format!("INTERNAL:TICK_DOMAIN_PANIC: {:.200}", text.unwrap_or("a panic without a message"))
}

#[derive(Default)]
struct Drag {
    memo: DomainMemo,
    declined: Option<String>,
    native: u64,
}

pub(super) struct Domain {
    opened: Declined<OpenedWire>,
    drag: Mutex<Drag>,
    panic: OnceLock<String>,
    from_facts: bool,
}

impl Domain {
    pub(super) fn open(wire: &[u8], revision: Option<&str>) -> Self {
        let opened = catch_unwind(|| OpenedWire::from_wire(wire))
            .map_err(|panic| panic_name(panic.as_ref()))
            .and_then(|result| result.map_err(|decline| decline.reason()))
            .and_then(|opened| {
                if let (OpenedWire::Prepared(prepared), Some(revision)) = (&opened, revision) {
                    if prepared.wire().identity.source_revision != revision {
                        return Err("INPUT:ENGINE_SOURCE_REVISION_MISMATCH".into());
                    }
                }
                Ok(opened)
            });
        Self { opened, drag: Mutex::default(), panic: OnceLock::new(), from_facts: false }
    }

    pub(super) fn prepared(value: OpenedWire) -> Self {
        Self { opened: Ok(value), drag: Mutex::default(), panic: OnceLock::new(), from_facts: true }
    }

    fn guarded<T>(&self, work: impl FnOnce(&OpenedWire) -> Declined<T>) -> Declined<T> {
        if let Some(reason) = self.panic.get() {
            return Err(reason.clone());
        }
        let opened = self.opened.as_ref().map_err(Clone::clone)?;
        let result = catch_unwind(AssertUnwindSafe(|| work(opened)))
            .unwrap_or_else(|panic| Err(self.panic.get_or_init(|| panic_name(panic.as_ref())).clone()));
        match self.panic.get() {
            Some(reason) => Err(reason.clone()),
            None => result,
        }
    }

    fn drag<T>(&self, work: impl FnOnce(&OpenedWire, &mut Drag) -> Declined<T>) -> Declined<T> {
        let mut drag = self.drag.lock().map_err(|_| POISONED.to_owned())?;
        if let Some(reason) = &drag.declined {
            return Err(reason.clone());
        }
        // A panic is caught before unwinding the guard. No following tick can read a partial memo.
        self.guarded(|opened| work(opened, &mut drag))
    }
}

enum Owner {
    Local(Box<Domain>),
    Resident(Weak<EngineSession>, Weak<Slot>),
}

/// A stand-alone tick or a revocable reference into an EngineSession.
pub struct DomainHandle(Owner);

impl DomainHandle {
    pub fn standalone(wire: &[u8]) -> Self {
        Self(Owner::Local(Box::new(Domain::open(wire, None))))
    }

    pub(super) fn resident(session: Weak<EngineSession>, slot: Weak<Slot>) -> Self {
        Self(Owner::Resident(session, slot))
    }

    /// All aliases of a slot must be scheduled in input order within one width batch.
    pub fn group_id(&self) -> usize {
        match &self.0 {
            Owner::Local(domain) => domain.as_ref() as *const Domain as usize,
            Owner::Resident(_, slot) => slot.as_ptr() as usize,
        }
    }

    pub fn check_owner(&self, engine: &Arc<EngineSession>) -> Declined<()> {
        match &self.0 {
            Owner::Resident(session, _) if session.as_ptr() == Arc::as_ptr(engine) => self.check(),
            _ => Err("RUN:ENGINE_SESSION_STALE".into()),
        }
    }

    pub fn check(&self) -> Declined<()> {
        self.with(|_, _| Ok(()))
    }

    fn with<T>(&self, work: impl FnOnce(&Domain, Option<&Counters>) -> Declined<T>) -> Declined<T> {
        match &self.0 {
            Owner::Local(domain) => work(domain, None),
            Owner::Resident(session, slot) => {
                let session = session.upgrade().ok_or_else(|| CLOSED.to_owned())?;
                session.check()?;
                let slot = slot.upgrade().ok_or_else(|| STALE_DOMAIN.to_owned())?;
                slot.check()?;
                let domain = slot.domain.get().ok_or_else(|| "RUN:ENGINE_DOMAIN_OPENING".to_owned())?;
                let answer = work(domain, Some(&session.counters));
                if domain.from_facts {
                    if let Some(reason) = domain.panic.get() {
                        session.release();
                        return Err(reason.clone());
                    }
                }
                session.check()?;
                slot.check()?;
                answer
            }
        }
    }

    pub fn declined(&self) -> String {
        match self.with(|domain, _| domain.drag(|_, _| Ok(()))) {
            Err(reason) if !reason.starts_with("RUN:") => reason,
            _ => String::new(),
        }
    }

    pub fn stats(&self) -> Declined<(u64, u32, u64)> {
        self.with(|domain, _| {
            let drag = domain.drag.lock().map_err(|_| POISONED.to_owned())?;
            Ok((drag.memo.ticks(), drag.memo.replays(), drag.native))
        })
    }

    /// Replay a coverage program at load time. A replay refusal stays in the program memo,
    /// but does not take precedence over earlier policy checks on a future tick.
    pub fn warm(&self) -> Declined<()> {
        self.with(|domain, counters| {
            domain.drag(|opened, drag| {
                let OpenedWire::Prepared(prepared) = opened else { return Ok(()) };
                if drag.memo.replays() == 0 && matches!(&prepared.wire().program, crate::domain::Program::Encoded(_)) {
                    if let Some(counters) = counters {
                        counters.warm_replays.fetch_add(1, Ordering::Relaxed);
                    }
                }
                drag.memo.program(prepared).map(|_| ()).map_err(|decline| decline.reason())
            })
        })
    }

    pub fn coverage<T>(&self, alpha_text: &str, read: impl FnOnce(&PreparedDomain, &crate::coverage::DomainCoverage) -> T) -> Declined<T> {
        self.with(|domain, _| {
            domain.drag(|opened, drag| {
                let prepared = match opened {
                    OpenedWire::Prepared(prepared) => prepared,
                    OpenedWire::Refused(refused) => {
                        return Err(format!("INPUT:PREPARED_WIRE_PREPARATION_REFUSED: the preparation was refused ({:.80})", refused.outcome))
                    }
                };
                let alpha = crate::domain::alpha_of(alpha_text).map_err(|decline| decline.reason())?;
                let coverage = drag.memo.coverage_at(prepared, &alpha).map_err(|decline| decline.reason())?;
                Ok(read(prepared, &coverage))
            })
        })
    }

    pub fn tick(&self, alpha_text: &str, policy: &TickPolicy) -> Declined<DomainTickBuffers> {
        self.tick_as(alpha_text, policy, Ok)
    }

    pub fn tick_as<T>(&self, alpha_text: &str, policy: &TickPolicy, project: impl FnOnce(DomainTickBuffers) -> Result<T, Decline>) -> Declined<T> {
        self.with(|domain, counters| {
            if let Some(counters) = counters {
                let count = if policy.full_checks { &counters.commit_ticks } else { &counters.drag_ticks };
                count.fetch_add(1, Ordering::Relaxed);
            }
            let evaluate = |opened: &OpenedWire, memo: &mut DomainMemo| tick_opened(opened, memo, alpha_text, policy).and_then(project);
            if policy.full_checks {
                return domain.guarded(|opened| evaluate(opened, &mut DomainMemo::new()).map_err(|decline| decline.reason()));
            }
            domain.drag(|opened, drag| {
                if let Some(decline) = policy.unsupported() {
                    return Err(decline.reason());
                }
                match evaluate(opened, &mut drag.memo) {
                    Ok(answer) => {
                        drag.native += 1;
                        Ok(answer)
                    }
                    Err(decline) => {
                        let reason = decline.reason();
                        if domain.from_facts && matches!(decline, Decline::AtWidth(_)) {
                            // A different width may still be admissible. Never resume a partially updated memo.
                            drag.memo = DomainMemo::new();
                        } else if decline.sticky() {
                            drag.declined = Some(reason.clone());
                        }
                        Err(reason)
                    }
                }
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_poisoned_drag_is_declined_by_name() {
        let handle = DomainHandle::standalone(b"broken wire");
        let Owner::Local(domain) = &handle.0 else { unreachable!() };
        let _ = catch_unwind(AssertUnwindSafe(|| {
            let _guard = domain.drag.lock().unwrap();
            panic!("outside the guard");
        }));
        assert_eq!(handle.declined(), POISONED);
        assert_eq!(handle.stats(), Err(POISONED.into()));
        assert_eq!(handle.warm(), Err(POISONED.into()));
    }
}
