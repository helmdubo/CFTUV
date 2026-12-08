//! The limit and the counters of a cache (CACHE_LIMITS_BY_SCENE_V1): no new cache carries a hardcoded ceiling, the host sizes it by the scene.
//!
//! A cache has no answer to change: the limit moves only the time of converting (or computing) again. Pyo3-free, so the tick's own caches and
//! the identity caches of the pyo3 session (`cftuv-python/src/identity_cache.rs`: the converted partitions of `coverage.rs`, the tables of
//! `materialize_w1.rs`, the planes of `clip.rs`) count and evict the same way.

/// The limit of one cache and what it did: lookups that found the entry, conversions, entries dropped (least recently used first).
#[derive(Clone, Copy, Debug)]
pub struct Tally {
    pub limit: usize,
    pub hits: u64,
    pub converted: u64,
    pub evicted: u64,
}

impl Tally {
    pub fn new(limit: usize) -> Tally {
        Tally { limit: limit.max(1), hits: 0, converted: 0, evicted: 0 }
    }

    /// `(hits, conversions, evictions, entries kept, limit)`.
    pub fn view(&self, kept: usize) -> (u64, u64, u64, usize, usize) {
        (self.hits, self.converted, self.evicted, kept, self.limit)
    }

    /// Drops the least recently used entries (by `stamp`) until `room` more fit under the limit.
    pub fn make_room<T>(&mut self, entries: &mut Vec<T>, room: usize, stamp: impl Fn(&T) -> u64) {
        while !entries.is_empty() && entries.len() + room > self.limit {
            let Some(oldest) = entries.iter().enumerate().min_by_key(|(_, entry)| stamp(entry)).map(|(index, _)| index) else { break };
            entries.swap_remove(oldest);
            self.evicted += 1;
        }
    }

    /// A new limit (at least one); entries over it go now, least recently used first.
    pub fn set_limit<T>(&mut self, entries: &mut Vec<T>, limit: usize, stamp: impl Fn(&T) -> u64) {
        self.limit = limit.max(1);
        self.make_room(entries, 0, stamp);
    }
}

#[cfg(test)]
mod tests {
    use super::Tally;

    #[test]
    fn the_least_recently_stamped_entry_goes_first_and_is_counted() {
        let mut tally = Tally::new(2);
        let mut entries = vec![(1u64, 'a'), (3, 'b')];
        tally.make_room(&mut entries, 1, |entry| entry.0);
        assert_eq!(entries, vec![(3, 'b')]);
        assert_eq!(tally.evicted, 1);
        tally.set_limit(&mut entries, 0, |entry| entry.0);
        assert_eq!((tally.limit, entries.len()), (1, 1));
    }
}
