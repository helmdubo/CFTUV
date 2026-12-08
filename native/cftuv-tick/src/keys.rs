//! The vertex keys of the materializer as a resident table (the TICK-1 value model, §1 of the continuation note): `KeyTable` replaces the
//! per-call `Keys<'a, 'py>` of `cftuv-python` (which borrowed the UTF-8 bytes of Python `str`s). A key is a `u32` numbered by first sight
//! (`cftuv_silhouette::silhouette::Key`); its name is owned, so the table lives with a prepared domain and the tick only appends to it (new
//! chord and cut keys). The rank of a key is the place of its name in Python's `str` order, which is the byte order of UTF-8.

use std::collections::HashMap;
use std::sync::Arc;

use cftuv_canon::fxhash::FxBuild;

use crate::Decline;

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

    /// The key of `name` and whether it was appended (first seen): one lookup when the table has it, and the one allocation of the owned
    /// name when it does not. A table past `Key::MAX` keys is a named decline, not a panic.
    pub fn intern(&mut self, name: &str) -> Result<(Key, bool), Decline> {
        if let Some(found) = self.index.get(name) {
            return Ok((*found, false));
        }
        let next = Key::try_from(self.names.len()).map_err(|_| Decline::Unsupported(format!("VERTEX_KEYS: more than {} vertex keys", Key::MAX)))?;
        let owned: Arc<str> = Arc::from(name);
        self.index.insert(Arc::clone(&owned), next);
        self.names.push(owned);
        self.ranks = None;
        Ok((next, true))
    }

    /// The key of `name`, appended when first seen.
    pub fn key(&mut self, name: &str) -> Result<Key, Decline> {
        self.intern(name).map(|(key, _)| key)
    }

    /// The key of `name` if the table has it.
    pub fn find(&self, name: &str) -> Option<Key> {
        self.index.get(name).copied()
    }

    /// The name of `key`; a key the table never gave is a defect of the port, named.
    pub fn name(&self, key: Key) -> Result<&str, Decline> {
        self.names.get(key as usize).map(|name| &**name).ok_or_else(|| Decline::Internal(format!("the vertex key {key} is not in the table of {}", self.names.len())))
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

    /// The names in key order, shared (no copy of a name: the rows of a batch keep them past the table, ASSEMBLE_ROWS_V1).
    pub fn shared_names(&self) -> impl ExactSizeIterator<Item = Arc<str>> + '_ {
        self.names.iter().cloned()
    }

    /// `rank[k]`: the place of the name of `k` among all names in Python's `str` order (the byte order of UTF-8), kept until the next append.
    pub fn ranked(&mut self) -> &[u32] {
        let ranks = match self.ranks.take() {
            Some(ranks) => ranks,
            None => self.ranks(),
        };
        self.ranks.insert(ranks)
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
        assert_eq!(table.key("src:b"), Ok(0));
        assert_eq!(table.key("node:a"), Ok(1));
        assert_eq!(table.intern("src:b"), Ok((0, false)));
        assert_eq!(table.intern("clip:y"), Ok((2, true)));
        assert_eq!(table.len(), 3);
        assert_eq!(table.name(1), Ok("node:a"));
        assert!(matches!(table.name(3), Err(crate::Decline::Internal(_))));
        assert_eq!(table.find("node:a"), Some(1));
        assert_eq!(table.find("clip:x"), None);
        assert_eq!(table.names().collect::<Vec<_>>(), ["src:b", "node:a", "clip:y"]);
    }

    #[test]
    fn the_rank_is_the_utf8_byte_order_and_follows_appends() {
        let mut table = KeyTable::new();
        for name in ["src:b", "src:a", "Z", "\u{e9}", "src:ab"] {
            table.key(name).unwrap();
        }
        // UTF-8 byte order = Python `str` order: "Z" < "src:a" < "src:ab" < "src:b" < "é"
        assert_eq!(table.ranked(), [3, 1, 0, 4, 2]);
        table.key("a").unwrap();
        assert_eq!(table.ranked(), [4, 2, 0, 5, 3, 1]);
        assert_eq!(table.ranks(), table.ranked().to_vec());
    }

    #[test]
    fn places_drop_the_mark_at_the_end_only() {
        let mut table = KeyTable::new();
        for name in ["src:1", "src:1#m", "src:#m2", "node:3#m"] {
            table.key(name).unwrap();
        }
        assert_eq!(table.places("#m"), [0, 0, 1, 2]);
        assert_eq!(table.places(""), [0, 1, 2, 3]);
    }
}
