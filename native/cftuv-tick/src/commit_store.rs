//! Session-owned full COMMIT rows. Only publication promotes a working frame.
//! Old readers keep a lease, even when their frame leaves the session.

use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::sync::{Arc, Mutex, MutexGuard, Weak};

pub const DEFAULT_RESULT_LIMIT: usize = 128 << 20;

/// Borrow just the dispatch labels of a complete CFCB v1 record.
pub fn labels(data: &[u8]) -> Option<[&str; 8]> {
    let mut rest = data.strip_prefix(b"CFCB\x01")?;
    let mut labels = [""; 8];
    for label in &mut labels {
        let len = u32::from_le_bytes(rest.get(..4)?.try_into().ok()?) as usize;
        let (value, tail) = rest[4..].split_at_checked(len)?;
        *label = std::str::from_utf8(value).ok()?;
        rest = tail;
    }
    let len = u32::from_le_bytes(rest.get(..4)?.try_into().ok()?) as usize;
    let body = &rest[4..];
    (len == body.len() && body.starts_with(b"[") && body.ends_with(b"]")).then_some(labels)
}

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
    exports: AtomicUsize,
    copied: AtomicUsize,
    eager: AtomicUsize,
}

enum Payload {
    Resident(Vec<u8>),
    Archive(Vec<u8>),
}

pub struct CommitRows {
    counters: Arc<Counters>,
    length: usize,
    payload: Mutex<Payload>,
}

impl CommitRows {
    fn archive(&self) {
        let mut payload = locked(&self.payload);
        if let Payload::Resident(data) = &*payload {
            let block = lz4_flex::block::compress(data);
            self.counters.resident.fetch_sub(data.capacity(), Relaxed);
            self.counters.archived.fetch_add(block.capacity(), Relaxed);
            self.counters.evicted.fetch_add(1, Relaxed);
            *payload = Payload::Archive(block);
        }
    }

    /// Copy directly to the consumer's buffer while holding a read lease.
    pub fn copy_into(&self, target: &mut [u8]) -> Result<(), &'static str> {
        if target.len() != self.length {
            return Err("NATIVE_COMMIT_ROWS_SIZE_MISMATCH");
        }
        match &*locked(&self.payload) {
            Payload::Resident(data) => target.copy_from_slice(data),
            Payload::Archive(block) => {
                if lz4_flex::block::decompress_into(block, target).ok() != Some(self.length) {
                    return Err("NATIVE_COMMIT_ARCHIVE_INVALID");
                }
            }
        }
        self.counters.exports.fetch_add(1, Relaxed);
        self.counters.copied.fetch_add(self.length, Relaxed);
        Ok(())
    }

    pub fn byte_len(&self) -> usize {
        self.length
    }
}

impl Drop for CommitRows {
    fn drop(&mut self) {
        match &*locked(&self.payload) {
            Payload::Resident(bytes) => self.counters.resident.fetch_sub(bytes.capacity(), Relaxed),
            Payload::Archive(bytes) => self.counters.archived.fetch_sub(bytes.capacity(), Relaxed),
        };
    }
}

#[derive(Default)]
struct Frames {
    working_id: Option<u64>,
    working: Vec<Weak<CommitRows>>,
    published_id: Option<u64>,
    published: Vec<Arc<CommitRows>>,
    // A reader may still hold an old frame through the content store. Charge its
    // raw capacity until that reader goes away or a new frame needs the space.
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

impl CommitStore {
    pub fn new(limit: usize) -> Self {
        Self {
            limit,
            counters: Arc::default(),
            frames: Mutex::default(),
        }
    }

    pub fn keep(&self, frame_id: u64, data: Vec<u8>) -> Arc<CommitRows> {
        let mut frames = locked(&self.frames);
        if frames.working_id != Some(frame_id) {
            let old = std::mem::take(&mut frames.working);
            frames.retired.extend(old);
            frames.retired.retain(|record| record.strong_count() != 0);
            frames.working_id = Some(frame_id);
        }
        let size = data.capacity();
        let available = || self.limit.saturating_sub(self.counters.resident.load(Relaxed));
        if size <= self.limit {
            while size > available() {
                let Some(old) = frames.retired.pop_front() else { break };
                if let Some(record) = old.upgrade() {
                    record.archive();
                }
            }
        }
        // The preceding publication is protected. An oversized candidate spills
        // its own rows, never the result that may survive cancellation.
        let length = data.len();
        let resident = size <= available();
        let payload = if resident {
            let used = self.counters.resident.fetch_add(size, Relaxed) + size;
            self.counters.peak.fetch_max(used, Relaxed);
            self.counters.kept.fetch_add(1, Relaxed);
            Payload::Resident(data)
        } else {
            let block = lz4_flex::block::compress(&data);
            self.counters.archived.fetch_add(block.capacity(), Relaxed);
            self.counters.evicted.fetch_add(1, Relaxed);
            Payload::Archive(block)
        };
        let record = Arc::new(CommitRows {
            counters: self.counters.clone(),
            length,
            payload: Mutex::new(payload),
        });
        if resident {
            frames.working.push(Arc::downgrade(&record));
        }
        record
    }

    pub fn publish(&self, frame_id: u64) {
        let mut frames = locked(&self.frames);
        if frames.working_id != Some(frame_id) {
            return;
        }
        let previous = std::mem::take(&mut frames.published);
        frames.retired.extend(previous.iter().map(Arc::downgrade));
        frames.published = frames.working.drain(..).filter_map(|row| row.upgrade()).collect();
        frames.published_id = frames.working_id.take();
    }

    pub fn clear(&self) {
        let mut frames = locked(&self.frames);
        let previous = std::mem::take(&mut *frames);
        for row in previous.published {
            if Arc::strong_count(&row) > 1 {
                row.archive();
            }
        }
        for row in previous
            .working
            .into_iter()
            .chain(previous.retired)
            .filter_map(|row| row.upgrade())
        {
            row.archive();
        }
    }

    pub fn exported_eagerly(&self, size: usize) {
        self.counters.eager.fetch_add(1, Relaxed);
        self.counters.copied.fetch_add(size, Relaxed);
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
            ("exports", counters.exports.load(Relaxed)),
            ("copied_bytes", counters.copied.load(Relaxed)),
            ("eager", counters.eager.load(Relaxed)),
            ("working", frames.working.iter().filter(|row| row.strong_count() != 0).count()),
            ("published", frames.published.len()),
            ("published_frame", frames.published_id.unwrap_or_default() as usize),
        ])
    }
}

impl Drop for CommitStore {
    fn drop(&mut self) {
        self.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(record: &CommitRows) -> Vec<u8> {
        let mut data = vec![0; record.byte_len()];
        record.copy_into(&mut data).unwrap();
        data
    }

    #[test]
    fn dispatch_requires_every_label_and_the_exact_record_extent() {
        let expected = ["revision", "request", "domain", "0.25", "uv", "topology", "lift", ""];
        let mut data = b"CFCB\x01".to_vec();
        for label in expected {
            data.extend_from_slice(&(label.len() as u32).to_le_bytes());
            data.extend_from_slice(label.as_bytes());
        }
        data.extend_from_slice(b"\x02\0\0\0[]");
        assert_eq!(labels(&data), Some(expected));
        for end in 0..data.len() {
            assert_eq!(labels(&data[..end]), None);
        }
        data.push(b']');
        assert_eq!(labels(&data), None);
    }

    #[test]
    fn publication_protects_the_previous_frame_through_cancel_and_snap_retry() {
        let store = CommitStore::new(2048);
        let first = store.keep(1, vec![1; 1024]);
        store.publish(1);
        let cancelled = store.keep(2, vec![2; 1024]);
        drop(cancelled);
        assert_eq!(store.stats()["working"], 0);
        let next = store.keep(3, vec![3; 512]);
        let retry = store.keep(3, vec![4; 512]);
        let overflow = store.keep(3, vec![5; 512]);
        store.publish(2);
        assert_eq!(store.stats()["published_frame"], 1);
        assert_eq!(store.stats()["resident_bytes"], 2048);
        assert_eq!(store.stats()["exports"], 0);
        assert!(matches!(*locked(&first.payload), Payload::Resident(_)));
        assert!(matches!(*locked(&overflow.payload), Payload::Archive(_)));
        store.publish(3);
        assert_eq!(store.stats()["published"], 2);
        let other = store.keep(4, vec![6; 1024]);
        assert!(matches!(*locked(&first.payload), Payload::Archive(_)));
        assert_eq!(store.stats()["peak_bytes"], 2048);
        assert_eq!(store.stats()["evicted"], 2);
        store.clear();
        assert_eq!(store.stats()["resident_bytes"], 0);
        assert_eq!(store.stats()["published"], 0);
        for (record, value) in [(first, 1), (next, 3), (retry, 4), (overflow, 5), (other, 6)] {
            assert_eq!(read(&record), vec![value; record.byte_len()]);
        }
        assert_eq!(store.stats()["archive_bytes"], 0);
        assert_eq!(store.stats()["copied_bytes"], 3584);
    }

    #[test]
    fn charged_capacity_and_live_archives_follow_their_last_readers() {
        let store = CommitStore::new(64);
        let mut data = Vec::with_capacity(65);
        data.push(42);
        let record = store.keep(1, data);
        assert_eq!(store.stats()["resident_bytes"], 0);
        assert!(store.stats()["archive_bytes"] > 0);
        assert_eq!(record.copy_into(&mut []), Err("NATIVE_COMMIT_ROWS_SIZE_MISMATCH"));
        let alias = Arc::clone(&record);
        drop(record);
        assert_eq!(read(&alias), vec![42]);
        drop(alias);
        assert_eq!(store.stats()["archive_bytes"], 0);
        for id in 2..1002 {
            let reader = store.keep(id, vec![1; 32]);
            store.publish(id);
            drop(reader);
        }
        assert_eq!(store.stats()["resident_bytes"], 32);
        assert!(locked(&store.frames).retired.len() <= 1);
        assert_eq!(store.stats()["peak_bytes"], 64);
    }

    #[test]
    fn a_consumer_can_read_while_the_session_is_released() {
        let store = CommitStore::default();
        let rows = store.keep(7, vec![9; 16384]);
        store.publish(7);
        let other = rows.clone();
        let reader = std::thread::spawn(move || {
            for _ in 0..50 {
                assert_eq!(read(&other), vec![9; 16384]);
            }
        });
        drop(store);
        reader.join().unwrap();
        assert!(matches!(*locked(&rows.payload), Payload::Archive(_)));
        assert_eq!(read(&rows), vec![9; 16384]);
    }
}
