//! Хэш таблиц арены и памяти одной транзакции (DENSITY_FX_HASH_V1): ключи — номера узлов, узлы и точные числа арены, не
//! чужой ввод, поэтому защита SipHash от подобранных коллизий здесь не нужна, а её цена была четвертью времени привязки.
//!
//! Порядок обхода таблицы ничего не решает: со стандартным `RandomState` он и прежде был свой у каждой таблицы каждого
//! процесса, а каждый обход, чей порядок виден (слагаемые суммы, степени произведения), кончается структурной сортировкой.
use std::collections::{HashMap, HashSet};
use std::hash::{BuildHasherDefault, Hasher};

/// The multiplier of the Fx hash (`rustc-hash`): one rotate, one xor and one multiply per machine word.
const SEED: u64 = 0x51_7c_c1_b7_27_22_0a_95;

#[derive(Default, Clone, Copy)]
pub struct FxHasher {
    hash: u64,
}

impl FxHasher {
    #[inline]
    fn add(&mut self, word: u64) {
        self.hash = (self.hash.rotate_left(5) ^ word).wrapping_mul(SEED);
    }
}

impl Hasher for FxHasher {
    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        let (words, rest) = bytes.as_chunks::<8>();
        for word in words {
            self.add(u64::from_le_bytes(*word));
        }
        if !rest.is_empty() {
            let mut word = [0u8; 8];
            word[..rest.len()].copy_from_slice(rest);
            self.add(u64::from_le_bytes(word));
        }
    }
    #[inline]
    fn write_u8(&mut self, value: u8) {
        self.add(u64::from(value));
    }
    #[inline]
    fn write_u16(&mut self, value: u16) {
        self.add(u64::from(value));
    }
    #[inline]
    fn write_u32(&mut self, value: u32) {
        self.add(u64::from(value));
    }
    #[inline]
    fn write_u64(&mut self, value: u64) {
        self.add(value);
    }
    #[inline]
    fn write_usize(&mut self, value: usize) {
        self.add(value as u64);
    }
    #[inline]
    fn finish(&self) -> u64 {
        self.hash
    }
}

pub type FxBuild = BuildHasherDefault<FxHasher>;
pub type FxHashMap<K, V> = HashMap<K, V, FxBuild>;
pub type FxHashSet<K> = HashSet<K, FxBuild>;

#[cfg(test)]
mod tests {
    use super::FxHasher;
    use std::hash::Hasher;

    /// The words of `write` are the little-endian eight-byte chunks and the zero-padded rest, as `chunks_exact(8)` cut them before
    /// `as_chunks` (a clippy-only rewrite): every byte length 0..=40 hashes as that reference loop.
    #[test]
    #[allow(clippy::chunks_exact_to_as_chunks)] // the reference is the replaced loop itself
    fn write_hashes_the_eight_byte_words_and_the_padded_rest() {
        let bytes: Vec<u8> = (0..40u32).map(|i| (i.wrapping_mul(2_654_435_761) >> 13) as u8).collect();
        for length in 0..=bytes.len() {
            let slice = &bytes[..length];
            let mut reference = FxHasher::default();
            let mut chunks = slice.chunks_exact(8);
            for chunk in &mut chunks {
                reference.add(u64::from_le_bytes(chunk.try_into().unwrap()));
            }
            if !chunks.remainder().is_empty() {
                let mut word = [0u8; 8];
                word[..chunks.remainder().len()].copy_from_slice(chunks.remainder());
                reference.add(u64::from_le_bytes(word));
            }
            let mut hasher = FxHasher::default();
            hasher.write(slice);
            assert_eq!(hasher.finish(), reference.finish(), "length {length}");
        }
    }
}