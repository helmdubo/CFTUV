//! Rows of a section payload: the `cftuv-core` boundary value codec (LEB128 `uint`, sign + magnitude `int`, canonical rational, `SqrtSum`
//! terms) plus a string table written once in front of the rows (ids are long hash strings, each one repeats many times).
//!
//! ```text
//! payload  uint string count, (uint byte length, UTF-8 bytes) per string, then the rows
//! str      uint index into the table          opt str  uint 0 = None, index + 1 otherwise
//! i64      uint zigzag                         f64      8 bytes, the bit pattern, little-endian
//! bytes    uint length, raw bytes              bool     u8 0 | 1
//! ```

use std::collections::HashMap;
use std::sync::Arc;

use cftuv_core::codec::{Reader, Value, Writer};
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;

pub(crate) type Read<T> = Result<T, String>;

#[derive(Default)]
pub(crate) struct RowWriter {
    body: Writer,
    table: Vec<String>,
    index: HashMap<String, u64>,
}

impl RowWriter {
    pub fn uint(&mut self, value: u64) {
        self.body.put_uint(value);
    }

    pub fn count(&mut self, value: usize) {
        self.uint(value as u64);
    }

    pub fn i64(&mut self, value: i64) {
        self.uint(((value << 1) ^ (value >> 63)) as u64);
    }

    pub fn bool(&mut self, value: bool) {
        self.body.put_u8(u8::from(value));
    }

    pub fn f64(&mut self, value: f64) {
        for byte in value.to_bits().to_le_bytes() {
            self.body.put_u8(byte);
        }
    }

    pub fn bytes(&mut self, value: &[u8]) {
        self.count(value.len());
        for byte in value {
            self.body.put_u8(*byte);
        }
    }

    pub fn str(&mut self, value: &str) {
        let next = self.table.len() as u64;
        let index = *self.index.entry(value.to_string()).or_insert_with(|| next);
        if index == next {
            self.table.push(value.to_string());
        }
        self.uint(index);
    }

    pub fn opt_str(&mut self, value: Option<&str>) {
        match value {
            None => self.uint(0),
            Some(value) => {
                let next = self.table.len() as u64;
                let index = *self.index.entry(value.to_string()).or_insert_with(|| next);
                if index == next {
                    self.table.push(value.to_string());
                }
                self.uint(index + 1);
            }
        }
    }

    pub fn strs<S: AsRef<str>>(&mut self, values: &[S]) {
        self.count(values.len());
        for value in values {
            self.str(value.as_ref());
        }
    }

    pub fn int(&mut self, value: &IBig) {
        self.body.put_int(value);
    }

    pub fn rat(&mut self, value: &Rat) {
        self.body.put_rat(value);
    }

    pub fn sum(&mut self, value: &SqrtSum) {
        self.body.put_sum(value);
    }

    pub fn value(&mut self, value: &Value) {
        self.body.put_value(value);
    }

    pub fn key(&mut self, key: &[i64]) {
        self.count(key.len());
        for item in key {
            self.i64(*item);
        }
    }

    pub fn finish(self) -> Vec<u8> {
        let mut head = Writer::new();
        head.put_uint(self.table.len() as u64);
        for text in &self.table {
            head.put_uint(text.len() as u64);
            for byte in text.as_bytes() {
                head.put_u8(*byte);
            }
        }
        let mut out = head.into_bytes();
        out.extend_from_slice(&self.body.into_bytes());
        out
    }
}

pub(crate) struct RowReader<'a> {
    body: Reader<'a>,
    /// Shared: a name the rows repeat is one allocation however often it is read ([`RowReader::name`]).
    table: Vec<Arc<str>>,
    text_left: usize,
}

/// The most items a reader reserves ahead of reading them: a count is a claim, the items read are the proof (a count that lies under good
/// checksums must end in a named refusal, not in an allocation of `count * size_of::<T>()`).
pub(crate) const RESERVE_AHEAD: usize = 64;
/// The most string bytes the rows of one section expand to. An index takes one byte and names a string of any length, so without a bound a
/// payload under a good checksum could ask for its longest string a million times; with it every decoded value stays within a constant
/// factor of the raw caps of the container.
pub(crate) const MAX_TEXT_OUT: usize = 64 * 1024 * 1024;

fn named<T, E: std::fmt::Display>(result: Result<T, E>, what: &str) -> Read<T> {
    result.map_err(|error| format!("{what}: {error}"))
}

impl<'a> RowReader<'a> {
    pub fn new(bytes: &'a [u8]) -> Read<RowReader<'a>> {
        let mut body = Reader::new(bytes, true);
        let count = named(body.get_uint(), "string table")?;
        if count > body.remaining() as u64 {
            return Err(format!("string table: {count} strings in {} bytes", body.remaining()));
        }
        let mut table = Vec::with_capacity((count as usize).min(RESERVE_AHEAD));
        for _ in 0..count {
            let length = named(body.get_uint(), "string table")?;
            let raw = named(body.take(usize::try_from(length).map_err(|_| "string table: length".to_string())?), "string table")?;
            table.push(Arc::from(named(std::str::from_utf8(raw), "string table")?));
        }
        Ok(RowReader { body, table, text_left: MAX_TEXT_OUT })
    }

    /// The string at `index` of the table, counted against [`MAX_TEXT_OUT`].
    fn text(&mut self, index: u64) -> Read<String> {
        let text = self.table.get(usize::try_from(index).unwrap_or(usize::MAX)).ok_or_else(|| format!("string index {index} outside the table"))?;
        self.text_left = self.text_left.checked_sub(text.len()).ok_or_else(|| format!("the strings of the rows expand past {MAX_TEXT_OUT} bytes"))?;
        Ok(text.to_string())
    }

    /// The string at `index` of the table, shared rather than copied: a fixed cost per reference, so it is not counted against
    /// [`MAX_TEXT_OUT`] (every reference is at least one byte of the payload).
    fn shared(&self, index: u64) -> Read<Arc<str>> {
        self.table.get(usize::try_from(index).unwrap_or(usize::MAX)).cloned().ok_or_else(|| format!("string index {index} outside the table"))
    }

    /// A name (an id the rows repeat), shared with every other read of it.
    pub fn name(&mut self) -> Read<Arc<str>> {
        let index = self.uint()?;
        self.shared(index)
    }

    pub fn opt_name(&mut self) -> Read<Option<Arc<str>>> {
        match self.uint()? {
            0 => Ok(None),
            index => self.shared(index - 1).map(Some),
        }
    }

    pub fn names(&mut self) -> Read<Vec<Arc<str>>> {
        let count = self.count()?;
        (0..count).map(|_| self.name()).collect()
    }

    pub fn uint(&mut self) -> Read<u64> {
        named(self.body.get_uint(), "uint")
    }

    /// A count of items each at least one byte long: a corrupt count cannot ask for more items than bytes REMAIN (not than the payload
    /// holds: the bound tightens as the rows are read).
    pub fn count(&mut self) -> Read<usize> {
        let value = self.uint()?;
        let remaining = self.body.remaining();
        if value > remaining as u64 {
            return Err(format!("count {value} exceeds the {remaining} bytes left"));
        }
        Ok(value as usize)
    }

    pub fn i64(&mut self) -> Read<i64> {
        let value = self.uint()?;
        Ok(((value >> 1) as i64) ^ -((value & 1) as i64))
    }

    pub fn bool(&mut self) -> Read<bool> {
        match named(self.body.get_u8(), "bool")? {
            0 => Ok(false),
            1 => Ok(true),
            other => Err(format!("bool byte {other}")),
        }
    }

    pub fn f64(&mut self) -> Read<f64> {
        let raw = named(self.body.take(8), "f64")?;
        Ok(f64::from_bits(u64::from_le_bytes(raw.try_into().expect("eight bytes"))))
    }

    pub fn bytes(&mut self) -> Read<Vec<u8>> {
        let length = self.count()?;
        Ok(named(self.body.take(length), "bytes")?.to_vec())
    }

    pub fn str(&mut self) -> Read<String> {
        let index = self.uint()?;
        self.text(index)
    }

    pub fn opt_str(&mut self) -> Read<Option<String>> {
        match self.uint()? {
            0 => Ok(None),
            index => self.text(index - 1).map(Some),
        }
    }

    pub fn strs(&mut self) -> Read<Vec<String>> {
        let count = self.count()?;
        (0..count).map(|_| self.str()).collect()
    }

    pub fn int(&mut self) -> Read<IBig> {
        named(self.body.get_int(), "int")
    }

    pub fn rat(&mut self) -> Read<Rat> {
        named(self.body.get_rat(), "rational")
    }

    pub fn sum(&mut self) -> Read<SqrtSum> {
        named(self.body.get_sum(), "sqrt sum")
    }

    pub fn value(&mut self) -> Read<Value> {
        named(self.body.get_value(), "value")
    }

    pub fn key(&mut self) -> Read<Vec<i64>> {
        let count = self.count()?;
        (0..count).map(|_| self.i64()).collect()
    }

    /// A key of exactly four integers (a lattice span `(x0, y0, x1, y1)`): any other length is refused.
    pub fn quad_key(&mut self) -> Read<[i64; 4]> {
        let found = self.key()?;
        let length = found.len();
        found.try_into().map_err(|_| format!("a key of {length} integers, not 4"))
    }

    pub fn finish(self) -> Read<()> {
        named(self.body.finish(), "rows")
    }
}
