//! A source revision owns the decoded preparations. A handle borrows a slot for one operation,
//! so neither an old frame nor a late worker can keep a released session alive.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock, Weak};

use sha2::{Digest, Sha256};

use crate::commit_store::CommitStore;
use crate::Declined;

mod domain;
use domain::Domain;
pub use domain::{panic_name, DomainHandle};

const ACTIVE: u8 = 0;
const CANCELLED: u8 = 1;
const RELEASED: u8 = 2;
const STALE_DOMAIN: &str = "RUN:ENGINE_DOMAIN_STALE";
const CLOSED: &str = "RUN:ENGINE_SESSION_RELEASED";
static NEXT_SESSION: AtomicU64 = AtomicU64::new(1);

struct Slot {
    digest: Option<[u8; 32]>,
    wire_bytes: usize,
    live: AtomicBool,
    // Weak handles may keep this small slot allocation after eviction, never the domain.
    domain: OnceLock<Box<Domain>>,
}

impl Slot {
    fn check(&self) -> Declined<()> {
        self.live.load(Ordering::Acquire).then_some(()).ok_or_else(|| STALE_DOMAIN.into())
    }
}

#[derive(Default)]
struct Counters {
    opened: AtomicU64,
    decode_calls: AtomicU64,
    hits: AtomicU64,
    dropped: AtomicU64,
    wire_bytes: AtomicU64,
    drag_ticks: AtomicU64,
    commit_ticks: AtomicU64,
    warm_replays: AtomicU64,
}

/// A generation is immutable. A new revision or generation always gets a new session id.
pub struct EngineSession {
    session_id: u64,
    generation: u64,
    source_revision: String,
    state: AtomicU8,
    slots: Mutex<HashMap<String, Arc<Slot>>>,
    counters: Counters,
    pub results: CommitStore,
}

impl EngineSession {
    pub fn new(source_revision: String, generation: u64, result_limit: usize) -> Self {
        Self {
            session_id: NEXT_SESSION.fetch_add(1, Ordering::Relaxed),
            generation,
            source_revision,
            state: AtomicU8::new(ACTIVE),
            slots: Mutex::default(),
            counters: Counters::default(),
            results: CommitStore::new(result_limit),
        }
    }

    pub fn session_id(&self) -> u64 {
        self.session_id
    }

    pub fn generation(&self) -> u64 {
        self.generation
    }

    pub fn source_revision(&self) -> &str {
        &self.source_revision
    }

    pub fn check(&self) -> Declined<()> {
        match self.state.load(Ordering::Acquire) {
            ACTIVE => Ok(()),
            CANCELLED => Err("RUN:CANCELLED".into()),
            _ => Err(CLOSED.into()),
        }
    }

    fn table(&self) -> MutexGuard<'_, HashMap<String, Arc<Slot>>> {
        self.slots.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// The host key identifies one frozen preparation, including the selected sources and any retry.
    /// No wire is copied or retained. Two simultaneous opens of the same key share the initializer.
    pub fn open(self: &Arc<Self>, key: &str, wire: &[u8]) -> Declined<DomainHandle> {
        self.check()?;
        if key.is_empty() {
            return Err("INPUT:ENGINE_DOMAIN_KEY_EMPTY".into());
        }
        let digest: [u8; 32] = Sha256::digest(wire).into();
        let slot = {
            let mut slots = self.table();
            self.check()?;
            if let Some(slot) = slots.get(key) {
                if Some(digest) != slot.digest {
                    return Err("INPUT:ENGINE_DOMAIN_KEY_CONFLICT".into());
                }
                self.counters.hits.fetch_add(1, Ordering::Relaxed);
                Arc::clone(slot)
            } else {
                let slot = Arc::new(Slot { digest: Some(digest), wire_bytes: wire.len(), live: AtomicBool::new(true), domain: OnceLock::new() });
                slots.insert(key.to_owned(), Arc::clone(&slot));
                self.counters.opened.fetch_add(1, Ordering::Relaxed);
                slot
            }
        };
        // Do not hold the table while decoding or waiting for another opener.
        slot.domain.get_or_init(|| {
            self.counters.decode_calls.fetch_add(1, Ordering::Relaxed);
            self.counters.wire_bytes.fetch_add(wire.len() as u64, Ordering::Relaxed);
            Box::new(Domain::open(wire, Some(&self.source_revision)))
        });
        self.handle(&slot)
    }

    /// Transfer an already checked compiler result into a fresh generation.
    /// Keys are single-assignment: a failed or cancelled scene is discarded as a unit.
    pub fn insert_prepared(self: &Arc<Self>, key: &str, value: crate::OpenedWire) -> Declined<DomainHandle> {
        self.check()?;
        if key.is_empty() {
            return Err("INPUT:ENGINE_DOMAIN_KEY_EMPTY".into());
        }
        if let crate::OpenedWire::Prepared(prepared) = &value {
            if prepared.wire().identity.source_revision != self.source_revision {
                return Err("INPUT:ENGINE_SOURCE_REVISION_MISMATCH".into());
            }
        }
        let domain = Domain::prepared(value);
        let slot = Arc::new(Slot { digest: None, wire_bytes: 0, live: AtomicBool::new(true), domain: OnceLock::from(Box::new(domain)) });
        {
            let mut slots = self.table();
            self.check()?;
            if slots.contains_key(key) {
                return Err("INPUT:ENGINE_DOMAIN_KEY_CONFLICT".into());
            }
            slots.insert(key.to_owned(), slot.clone());
            self.counters.opened.fetch_add(1, Ordering::Relaxed);
        }
        self.handle(&slot)
    }

    fn handle(self: &Arc<Self>, slot: &Arc<Slot>) -> Declined<DomainHandle> {
        self.check()?;
        slot.check()?;
        if slot.domain.get().is_none() {
            return Err("RUN:ENGINE_DOMAIN_OPENING".into());
        }
        Ok(DomainHandle::resident(Arc::downgrade(self), Arc::downgrade(slot)))
    }

    pub fn domain(self: &Arc<Self>, key: &str) -> Declined<DomainHandle> {
        let slots = self.table();
        self.check()?;
        self.handle(slots.get(key).ok_or_else(|| STALE_DOMAIN.to_owned())?)
    }

    /// Old handles cannot refer to a later preparation, even if its key is reused.
    pub fn drop_domain(&self, key: &str) -> bool {
        let mut slots = self.table();
        if let Some(slot) = slots.remove(key) {
            slot.live.store(false, Ordering::Release);
            drop(slots);
            self.counters.dropped.fetch_add(1, Ordering::Relaxed);
            return true;
        }
        false
    }

    pub fn cancel(&self) {
        let _ = self.state.compare_exchange(ACTIVE, CANCELLED, Ordering::AcqRel, Ordering::Acquire);
    }

    pub fn release(&self) {
        self.state.store(RELEASED, Ordering::Release);
        let removed = std::mem::take(&mut *self.table());
        self.counters.dropped.fetch_add(removed.len() as u64, Ordering::Relaxed);
        self.results.clear();
    }

    /// Wire sizes describe input volume. The decoded graph and memo have different heap sizes.
    pub fn stats(&self) -> HashMap<&'static str, u64> {
        let slots = self.table();
        let counters = &self.counters;
        let read = |counter: &AtomicU64| counter.load(Ordering::Relaxed);
        let opened = read(&counters.opened);
        let calls = read(&counters.decode_calls);
        HashMap::from([
            ("opened", opened),
            ("decode_calls", calls),
            ("repeat_decodes", calls.saturating_sub(opened)),
            ("hits", read(&counters.hits)),
            ("resident", slots.len() as u64),
            ("dropped", read(&counters.dropped)),
            ("wire_bytes", read(&counters.wire_bytes)),
            ("resident_wire_bytes", slots.values().map(|slot| slot.wire_bytes as u64).sum()),
            ("retained_wire_bytes", 0),
            ("drag_ticks", read(&counters.drag_ticks)),
            ("commit_ticks", read(&counters.commit_ticks)),
            ("warm_replays", read(&counters.warm_replays)),
        ])
    }
}

#[cfg(test)]
mod tests;
