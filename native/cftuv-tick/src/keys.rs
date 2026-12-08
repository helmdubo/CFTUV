//! The vertex keys of the materializer as a resident table (the TICK-1 value model, §1 of the continuation note): `KeyTable` replaces the
//! per-call `Keys<'a, 'py>` of `cftuv-python` (which borrowed the UTF-8 bytes of Python `str`s). A key is a `u32` numbered by first sight
//! (`cftuv_silhouette::silhouette::Key`); its name is owned, so the table lives with a prepared domain and the tick only appends to it (new
//! chord and cut keys). The rank of a key is the place of its name in Python's `str` order, which is the byte order of UTF-8.

use std::collections::HashMap;
use std::sync::Arc;

use cftuv_canon::fxhash::FxBuild;

/// A vertex key (`cftuv_silhouette::silhouette::Key`).
pub type Key = cftuv_silhouette::silhouette::Key;

/// The keys of a domain (or of one call of a stage), numbered by first sight.
#[derive(Clone, Debug, Default)]
pub struct KeyTable {
    names: Vec<Arc<str>>,
    index: HashMap<Arc<str>, Key, FxBuild>,
    /// `rank[k]`, computed on the first read after an append.
    ranks: Option<Vec<u32>>,
}

impl KeyTable {
    pub fn new() -> KeyTable {
        KeyTable::default()
    }

    /// The key of `name`, appended when first seen.
    pub fn key(&mut self, name: &str) -> Key {
        if let Some(found) = self.index.get(name) {
            return *found;
        }
        let next = Key::try_from(self.names.len()).unwrap_or_else(|_| panic!("more than {} vertex keys", Key::MAX));
        let owned: Arc<str> = Arc::from(name);
        self.index.insert(Arc::clone(&owned), next);
        self.names.push(owned);
        self.ranks = None;
        next
    }

    /// The key of `name` if the table has it.
    pub fn find(&self, name: &str) -> Option<Key> {
        self.index.get(name).copied()
    }

    pub fn name(&self, key: Key) -> &str {
        &self.names[key as usize]
    }

    pub fn len(&self) -> usize {
        self.names.len()
    }

    pub fn is_empty(&self) -> bool {
        self.names.is_empty()
    }

    /// The names in key order.
    pub fn names(&self) -> impl ExactSizeIterator<Item = &str> {
        self.names.iter().map(|name| &**name)
    }

    /// `rank[k]`: the place of the name of `k` among all names in Python's `str` order (the byte order of UTF-8), kept until the next append.
    pub fn ranked(&mut self) -> &[u32] {
        if self.ranks.is_none() {
            self.ranks = Some(self.ranks());
        }
        self.ranks.as_deref().unwrap_or(&[])
    }

    /// `rank[k]` computed afresh (no cache).
    pub fn ranks(&self) -> Vec<u32> {
        let mut order: Vec<u32> = (0..self.names.len() as u32).collect();
        order.sort_by(|a, b| self.names[*a as usize].as_bytes().cmp(self.names[*b as usize].as_bytes()));
        let mut rank = vec![0u32; order.len()];
        for (position, index) in order.into_iter().enumerate() {
            rank[index as usize] = position as u32;
        }
        rank
    }

    /// `audit.location_key` of every key, numbered by first sight of the location: the name without the trailing `mark` (when it ends with it).
    pub fn places(&self, mark: &str) -> Vec<u32> {
        let mark = mark.as_bytes();
        let mut map: HashMap<&[u8], u32, FxBuild> = HashMap::default();
        let mut found = Vec::with_capacity(self.names.len());
        for name in &self.names {
            let bytes = name.as_bytes();
            let place = if !mark.is_empty() && bytes.ends_with(mark) { &bytes[..bytes.len() - mark.len()] } else { bytes };
            let next = map.len() as u32;
            found.push(*map.entry(place).or_insert(next));
        }
        found
    }
}

#[cfg(test)]
mod tests {
    use super::KeyTable;

    #[test]
    fn keys_are_numbered_by_first_sight_and_interned() {
        let mut table = KeyTable::new();
        assert_eq!(table.key("src:b"), 0);
        assert_eq!(table.key("node:a"), 1);
        assert_eq!(table.key("src:b"), 0);
        assert_eq!(table.len(), 2);
        assert_eq!(table.name(1), "node:a");
        assert_eq!(table.find("node:a"), Some(1));
        assert_eq!(table.find("clip:x"), None);
        assert_eq!(table.names().collect::<Vec<_>>(), ["src:b", "node:a"]);
    }

    #[test]
    fn the_rank_is_the_utf8_byte_order_and_follows_appends() {
        let mut table = KeyTable::new();
        for name in ["src:b", "src:a", "Z", "\u{e9}", "src:ab"] {
            table.key(name);
        }
        // UTF-8 byte order = Python `str` order: "Z" < "src:a" < "src:ab" < "src:b" < "é"
        assert_eq!(table.ranked(), [3, 1, 0, 4, 2]);
        table.key("a");
        assert_eq!(table.ranked(), [4, 2, 0, 5, 3, 1]);
        assert_eq!(table.ranks(), table.ranked().to_vec());
    }

    #[test]
    fn places_drop_the_mark_at_the_end_only() {
        let mut table = KeyTable::new();
        for name in ["src:1", "src:1#m", "src:#m2", "node:3#m"] {
            table.key(name);
        }
        assert_eq!(table.places("#m"), [0, 0, 1, 2]);
        assert_eq!(table.places(""), [0, 1, 2, 3]);
    }
}
