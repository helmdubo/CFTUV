//! Session-owned full COMMIT data. Publication selects the applied set of records,
//! including cache hits, regardless of the frame that computed each domain.
use std::collections::{HashMap, HashSet, VecDeque};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::sync::{Arc, Mutex, MutexGuard, Weak};

pub use crate::commit::CommitData;
use crate::Decline;

pub const DEFAULT_RESULT_LIMIT: usize = 128 << 20;

fn locked<T>(value: &Mutex<T>) -> MutexGuard<'_, T> {
    value.lock().unwrap_or_else(|error| error.into_inner())
}

#[derive(Default)]
struct Counters {
    resident: AtomicUsize,
    peak: AtomicUsize,
    archived: AtomicUsize,
    kept: AtomicUsize,
    evicted: AtomicUsize,
    encodes: AtomicUsize,
    encoded_bytes: AtomicUsize,
    exports: AtomicUsize,
    copied: AtomicUsize,
    eager: AtomicUsize,
}

impl Counters {
    fn encoded(&self, size: usize) {
        self.encodes.fetch_add(1, Relaxed);
        self.encoded_bytes.fetch_add(size, Relaxed);
    }

    fn archive(&self, bytes: &[u8]) -> Payload {
        let block = lz4_flex::block::compress(bytes);
        self.archived.fetch_add(block.capacity(), Relaxed);
        self.evicted.fetch_add(1, Relaxed);
        Payload::Archive(block, bytes.len())
    }
}

enum Payload {
    Resident(CommitData),
    Archive(Vec<u8>, usize),
}

pub struct CommitRows {
    counters: Arc<Counters>,
    payload: Mutex<Payload>,
}

impl CommitRows {
    fn archive(&self) -> Result<(), Decline> {
        let mut payload = locked(&self.payload);
        if let Payload::Resident(data) = &*payload {
            let portable = data.encode()?;
            if !data.already_encoded() {
                self.counters.encoded(portable.len());
            }
            self.counters.resident.fetch_sub(data.resident_bytes(), Relaxed);
            *payload = self.counters.archive(&portable);
        }
        Ok(())
    }

    /// All aliases share one conversion. Return the first export directly and
    /// keep a compact archive for any subsequent readers.
    pub fn read(&self) -> Result<Vec<u8>, String> {
        let mut payload = locked(&self.payload);
        let bytes = match &*payload {
            Payload::Resident(data) => {
                let bytes = data.encode().map_err(|reason| reason.reason())?;
                if !data.already_encoded() {
                    self.counters.encoded(bytes.len());
                    self.counters.resident.fetch_sub(data.resident_bytes(), Relaxed);
                    *payload = self.counters.archive(&bytes);
                }
                bytes
            }
            Payload::Archive(block, length) => {
                let mut bytes = vec![0; *length];
                if lz4_flex::block::decompress_into(block, &mut bytes).ok() != Some(*length) {
                    return Err("NATIVE_COMMIT_ARCHIVE_INVALID".to_owned());
                }
                bytes
            }
        };
        self.counters.exports.fetch_add(1, Relaxed);
        self.counters.copied.fetch_add(bytes.len(), Relaxed);
        Ok(bytes)
    }
}

impl Drop for CommitRows {
    fn drop(&mut self) {
        match &*locked(&self.payload) {
            Payload::Resident(data) => self.counters.resident.fetch_sub(data.resident_bytes(), Relaxed),
            Payload::Archive(bytes, _) => self.counters.archived.fetch_sub(bytes.capacity(), Relaxed),
        };
    }
}

#[derive(Default)]
struct Frames {
    working_id: Option<u64>,
    working: Vec<Weak<CommitRows>>,
    published_id: Option<u64>,
    published: Vec<Arc<CommitRows>>,
    retired: VecDeque<Weak<CommitRows>>,
}

pub struct CommitStore {
    limit: usize,
    counters: Arc<Counters>,
    frames: Mutex<Frames>,
}

impl Default for CommitStore {
    fn default() -> Self {
        Self::new(DEFAULT_RESULT_LIMIT)
    }
}

impl Drop for CommitStore {
    fn drop(&mut self) {
        self.clear();
    }
}

impl CommitStore {
    pub fn new(limit: usize) -> Self {
        Self {
            limit,
            counters: Arc::default(),
            frames: Mutex::default(),
        }
    }

    pub fn keep(&self, frame_id: u64, data: CommitData) -> Result<Arc<CommitRows>, Decline> {
        let mut frames = locked(&self.frames);
        if frames.working_id != Some(frame_id) {
            let old = std::mem::take(&mut frames.working);
            frames.retired.extend(old);
            frames.retired.retain(|record| record.strong_count() != 0);
            frames.working_id = Some(frame_id);
        }
        let size = data.resident_bytes();
        let available = || self.limit.saturating_sub(self.counters.resident.load(Relaxed));
        if size <= self.limit {
            while size > available() {
                let Some(old) = frames.retired.pop_front() else { break };
                if let Some(record) = old.upgrade() {
                    record.archive()?;
                }
            }
        }
        // An oversized candidate spills its own rows. The previous publication
        // remains protected until the host acknowledges the new mesh write.
        let payload = if size <= available() && !data.already_encoded() {
            let used = self.counters.resident.fetch_add(size, Relaxed) + size;
            self.counters.peak.fetch_max(used, Relaxed);
            self.counters.kept.fetch_add(1, Relaxed);
            Payload::Resident(data)
        } else {
            let bytes = data.into_bytes()?;
            self.counters.encoded(bytes.len());
            self.counters.archive(&bytes)
        };
        let record = Arc::new(CommitRows {
            counters: self.counters.clone(),
            payload: Mutex::new(payload),
        });
        frames.working.push(Arc::downgrade(&record));
        Ok(record)
    }

    pub fn publish(&self, frame_id: u64, mut selected: Vec<Arc<CommitRows>>) {
        let mut frames = locked(&self.frames);
        if frames.published_id.is_some_and(|id| id >= frame_id) {
            return;
        }
        // A released session's reader remains readable, but cannot pin this
        // session or revive its originating revision.
        let mut ids = HashSet::with_capacity(selected.len());
        selected.retain(|record| Arc::ptr_eq(&record.counters, &self.counters) && ids.insert(Arc::as_ptr(record) as usize));
        let previous = std::mem::replace(&mut frames.published, selected);
        frames.retired.extend(previous.iter().map(Arc::downgrade));
        drop(previous);
        if frames.working_id == Some(frame_id) {
            let current = std::mem::take(&mut frames.working);
            frames.retired.extend(current);
            frames.working_id = None;
        }
        let retired = |row: &Weak<CommitRows>| row.strong_count() != 0 && !ids.contains(&(row.as_ptr() as usize));
        frames.working.retain(retired);
        frames.retired.retain(retired);
        frames.published_id = Some(frame_id);
    }

    pub fn clear(&self) {
        let mut frames = locked(&self.frames);
        let previous = std::mem::take(&mut *frames);
        // A reader whose conversion fails still owns the intact checked graph.
        // Its next read will report the specific encoder failure.
        for row in previous.published {
            if Arc::strong_count(&row) > 1 {
                let _ = row.archive();
            }
        }
        for row in previous.working.into_iter().chain(previous.retired).filter_map(|row| row.upgrade()) {
            let _ = row.archive();
        }
    }

    pub fn eager(&self, data: CommitData) -> Result<Vec<u8>, Decline> {
        let bytes = data.into_bytes()?;
        self.counters.encoded(bytes.len());
        self.counters.eager.fetch_add(1, Relaxed);
        self.counters.copied.fetch_add(bytes.len(), Relaxed);
        Ok(bytes)
    }

    pub fn stats(&self) -> HashMap<&'static str, usize> {
        let frames = locked(&self.frames);
        let counters = &self.counters;
        HashMap::from([
            ("limit_bytes", self.limit),
            ("resident_bytes", counters.resident.load(Relaxed)),
            ("peak_bytes", counters.peak.load(Relaxed)),
            ("archive_bytes", counters.archived.load(Relaxed)),
            ("kept", counters.kept.load(Relaxed)),
            ("evicted", counters.evicted.load(Relaxed)),
            ("encodes", counters.encodes.load(Relaxed)),
            ("encoded_bytes", counters.encoded_bytes.load(Relaxed)),
            ("exports", counters.exports.load(Relaxed)),
            ("copied_bytes", counters.copied.load(Relaxed)),
            ("eager", counters.eager.load(Relaxed)),
            ("working", frames.working.iter().filter(|r| r.strong_count() != 0).count()),
            ("published", frames.published.len()),
            ("published_frame", frames.published_id.unwrap_or_default() as usize),
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commit::Source;
    use crate::frames::STATION_MODEL_STRIP;
    use crate::shaped::tests::shaped_triangle;

    fn data(width: &str) -> CommitData {
        let source = Source {
            identity: ["revision", "request", "domain", width, "uv", "topology", "lift", ""],
            models: vec![STATION_MODEL_STRIP],
            cuts: &[],
        };
        source.prepare(shaped_triangle().rows, Vec::new(), Vec::new()).unwrap()
    }

    #[test]
    fn only_pressure_or_reading_an_alias_encodes_an_applied_result() {
        let size = data("0.1").resident_bytes();
        let store = CommitStore::new(size * 2);
        let first = store.keep(1, data("0.1")).unwrap();
        store.publish(1, vec![first.clone()]);
        let cancelled = store.keep(2, data("0.2")).unwrap();
        drop(cancelled);
        assert_eq!(store.stats()["working"], 0);
        let next = store.keep(3, data("0.3")).unwrap();
        assert_eq!(store.stats()["encodes"], 0);
        let overflow = store.keep(3, data("0.4")).unwrap();
        assert_eq!(store.stats()["encodes"], 1);
        assert_eq!(store.stats()["resident_bytes"], 2 * size);
        assert_eq!(store.stats()["exports"], 0);
        assert!(matches!(*locked(&first.payload), Payload::Resident(_)));
        assert!(matches!(*locked(&overflow.payload), Payload::Archive(_, _)));
        store.publish(3, vec![next.clone(), overflow.clone()]);
        store.publish(2, vec![]);
        assert_eq!(store.stats()["published_frame"], 3);
        assert_eq!(store.stats()["published"], 2);
        let other = store.keep(4, data("0.5")).unwrap();
        assert!(matches!(*locked(&first.payload), Payload::Archive(_, _)));
        assert_eq!(store.stats()["peak_bytes"], 2 * size);
        assert_eq!(store.stats()["encodes"], 2);
        let alias = Arc::clone(&other);
        assert_eq!(alias.read().unwrap(), other.read().unwrap());
        assert_eq!(store.stats()["encodes"], 3);
        drop(alias);
        store.clear();
        assert_eq!(store.stats()["resident_bytes"], 0);
        assert_eq!(store.stats()["published"], 0);
        for (row, width) in [(first, "0.1"), (next, "0.3"), (overflow, "0.4"), (other, "0.5")] {
            assert_eq!(row.read().unwrap(), data(width).encode().unwrap());
        }
        assert_eq!(store.stats()["encodes"], 4);
        assert_eq!(store.stats()["archive_bytes"], 0);
    }

    #[test]
    fn cached_and_fresh_domains_pin_exactly_the_applied_set() {
        let size = data("0.1").resident_bytes();
        let store = CommitStore::new(size * 3);
        let a = store.keep(1, data("0.1")).unwrap();
        store.publish(1, vec![a.clone()]);
        let b = store.keep(2, data("0.2")).unwrap();
        store.publish(2, vec![b.clone()]);
        store.publish(3, vec![a.clone()]);
        let c = store.keep(4, data("0.3")).unwrap();
        store.publish(4, vec![a.clone(), c.clone(), a.clone()]);
        assert_eq!(store.stats()["published"], 2);
        let fresh = store.keep(5, data("0.4")).unwrap();
        assert!(matches!(*locked(&b.payload), Payload::Archive(_, _)));
        assert!(matches!(*locked(&a.payload), Payload::Resident(_)));
        assert!(matches!(*locked(&c.payload), Payload::Resident(_)));
        assert!(matches!(*locked(&fresh.payload), Payload::Resident(_)));
        let foreign = CommitStore::default();
        foreign.publish(6, vec![a.clone()]);
        assert_eq!(foreign.stats()["published"], 0);
        store.publish(6, vec![]);
        assert_eq!(store.stats()["published_frame"], 6);
        assert_eq!(store.stats()["published"], 0);
        assert_eq!(store.stats()["encodes"], 1);
    }

    #[test]
    fn charged_memory_tracks_the_last_reader_and_does_not_grow_with_publications() {
        let size = data("0.1").resident_bytes();
        let store = CommitStore::new(size * 2);
        for id in 1..=1000 {
            let row = store.keep(id, data("0.1")).unwrap();
            store.publish(id, vec![row]);
        }
        assert_eq!(store.stats()["resident_bytes"], size);
        assert!(locked(&store.frames).retired.is_empty());
        assert_eq!(store.stats()["peak_bytes"], 2 * size);
        assert_eq!(store.stats()["encodes"], 0);
    }

    #[test]
    fn a_consumer_can_read_while_the_session_is_released() {
        let store = CommitStore::default();
        let rows = store.keep(7, data("0.1")).unwrap();
        store.publish(7, vec![rows.clone()]);
        let other = rows.clone();
        let reader = std::thread::spawn(move || {
            let expected = data("0.1").encode().unwrap();
            for _ in 0..50 {
                assert_eq!(other.read().unwrap(), expected);
            }
        });
        drop(store);
        reader.join().unwrap();
        assert_eq!(rows.read().unwrap(), data("0.1").encode().unwrap());
    }
}
