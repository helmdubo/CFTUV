//! `domain_content_key` natively (CONTENT_KEY_NATIVE_V1): the record of a domain's export input that `envelope_content_key._Encoder` writes, written
//! in one walk, joined with the head of the key and hashed (sha256), as `domain_content_key` joins and hashes it.
//!
//! The oracle is the host's encoder (its source is pinned by `tests/test_native_content_key.py`). The walk takes the oracle's branches in the oracle's
//! order, by the EXACT class of the value (`_HANDLERS`): `int`, `float` (`float.hex`, written here bit for bit), `str` (the revision of the encoder
//! written as its mark), `bool`, `None`, `tuple` and `list`, `frozenset` and `set` (the records of the items sorted as Python sorts `str`: by code point,
//! the order of their UTF-8), `dict` (the pairs of records sorted), `Fraction`; then an `Enum` member (`isinstance`), then a dataclass instance (`_record_handler`:
//! a class named `SourceRevision` is its mark; a field named `patch_id` or `neighbor_patch_id` is the rank of its patch, a field `nodes` holding a `dict` is
//! keyed by those ranks; the field names of `dataclasses.fields` come once per class from the host's own function). The run memory of the oracle's shared
//! records changes no byte of a record and is not repeated here. Anything else - a class the oracle refuses, a patch number that is not an `int` or not
//! a patch of the domain, an `int` patch number beyond 64 bits, a lone surrogate - is a refusal of the PORT: the host runs its encoder, which answers
//! (or raises `ContentKeyUnsupported`) as it always did.

use std::collections::HashMap;
use std::fmt::Write as _;
use std::sync::{Arc, Mutex};

use cftuv_canon::fxhash::FxBuild;
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyDict, PyFloat, PyFrozenSet, PyInt, PyList, PySet, PyString, PyTuple, PyType};
use sha2::{Digest, Sha256};

/// The schema of `content_key_digest` (the shim's gate).
pub const CONTENT_KEY_NATIVE_SCHEMA: u32 = 1;

/// Deeper nesting is declined (the oracle would recurse as deep; no export input is near it).
pub const DEPTH_LIMIT: usize = 200;

/// `_REVISION_MARK`, `_REVISION_RECORD`, `_SOURCE_REVISION`, `_PATCH_FIELDS`, `_PATCH_MAP_FIELD` of the oracle.
const REVISION_MARK: &str = "\u{0}R";
const REVISION_RECORD: &str = "\u{0}SRC;";
const SOURCE_REVISION: &str = "SourceRevision";
const PATCH_FIELDS: [&str; 2] = ["patch_id", "neighbor_patch_id"];
const PATCH_MAP_FIELD: &str = "nodes";

enum Fail {
    Py(PyErr),
    Unsupported(String),
}

impl From<PyErr> for Fail {
    fn from(error: PyErr) -> Fail {
        Fail::Py(error)
    }
}

type Walk<T> = Result<T, Fail>;

fn unsupported<T>(text: impl Into<String>) -> Walk<T> {
    Err(Fail::Unsupported(text.into()))
}

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    Plain,
    Patch,
    PatchMap,
}

enum Kind {
    Int,
    Float,
    Str,
    Bool,
    NoneValue,
    Sequence,
    Unordered,
    Dict,
    Fraction,
    Enum(String),
    Revision,
    Record { head: String, fields: Vec<(Py<PyString>, String, Mode)> },
    Unsupported(String),
}

/// A class met and its kind, by the address of the class (the class is held, so the address stays its own).
type KindTable = HashMap<usize, (Py<PyType>, Arc<Kind>), FxBuild>;

/// The kind of every class met.
static KINDS: Mutex<Option<KindTable>> = Mutex::new(None);

fn known(address: usize) -> Option<Arc<Kind>> {
    let guard = KINDS.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    guard.as_ref().and_then(|kinds| kinds.get(&address).map(|(_, kind)| kind.clone()))
}

fn remember(address: usize, class: Py<PyType>, kind: Arc<Kind>) {
    let mut guard = KINDS.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    guard.get_or_insert_with(HashMap::default).entry(address).or_insert((class, kind));
}

fn qualname(kind: &Bound<'_, PyType>) -> PyResult<String> {
    Ok(kind.qualname()?.to_str()?.to_string())
}

/// `float.hex()` of CPython (`float_hex`): `nan`, `inf`, `-inf`, a signed zero `0x0.0p+0`, a subnormal `0x0.<13 hex>p-1022`, a normal `0x1.<13 hex>p<exp>`.
pub fn float_hex(out: &mut String, value: f64) {
    if value.is_nan() {
        out.push_str("nan");
        return;
    }
    if value.is_infinite() {
        out.push_str(if value > 0.0 { "inf" } else { "-inf" });
        return;
    }
    let bits = value.to_bits();
    if bits >> 63 == 1 {
        out.push('-');
    }
    let exponent = ((bits >> 52) & 0x7ff) as i64;
    let mantissa = bits & ((1u64 << 52) - 1);
    if exponent == 0 && mantissa == 0 {
        out.push_str("0x0.0p+0");
        return;
    }
    let (lead, power) = if exponent == 0 { (0, -1022) } else { (1, exponent - 1023) };
    let _ = write!(out, "0x{lead}.{mantissa:013x}p{power:+}");
}

/// The decimal text of a Python `int`: `i64` written here, a larger one by `str`.
fn put_int(out: &mut String, value: &Bound<'_, PyAny>) -> Walk<()> {
    match value.extract::<i64>() {
        Ok(small) => {
            let _ = write!(out, "{small}");
        }
        Err(_) => out.push_str(value.str()?.to_str()?),
    }
    Ok(())
}

struct Encoder<'py, 'a> {
    py: Python<'py>,
    revision: &'a str,
    patches: HashMap<i64, i64, FxBuild>,
    fraction: Bound<'py, PyType>,
    enumeration: Bound<'py, PyType>,
    fields: Bound<'py, PyAny>,
    dataclass_fields: Bound<'py, PyString>,
    numerator: Bound<'py, PyString>,
    denominator: Bound<'py, PyString>,
    name: Bound<'py, PyString>,
}

impl<'py, 'a> Encoder<'py, 'a> {
    fn classify(&self, kind: &Bound<'py, PyType>) -> PyResult<Kind> {
        let py = self.py;
        let is = |other: &Bound<'_, PyType>| kind.is(other);
        if is(&py.get_type::<PyInt>()) {
            return Ok(Kind::Int);
        }
        if is(&py.get_type::<PyFloat>()) {
            return Ok(Kind::Float);
        }
        if is(&py.get_type::<PyString>()) {
            return Ok(Kind::Str);
        }
        if is(&py.get_type::<PyBool>()) {
            return Ok(Kind::Bool);
        }
        if kind.is(py.None().bind(py).get_type()) {
            return Ok(Kind::NoneValue);
        }
        if is(&py.get_type::<PyTuple>()) || is(&py.get_type::<PyList>()) {
            return Ok(Kind::Sequence);
        }
        if is(&py.get_type::<PyFrozenSet>()) || is(&py.get_type::<PySet>()) {
            return Ok(Kind::Unordered);
        }
        if is(&py.get_type::<PyDict>()) {
            return Ok(Kind::Dict);
        }
        if kind.is(&self.fraction) {
            return Ok(Kind::Fraction);
        }
        if kind.is_subclass(&self.enumeration)? {
            return Ok(Kind::Enum(qualname(kind)?));
        }
        // `dataclasses.is_dataclass(value) and not isinstance(value, type)`: the class of a class is a subclass of `type`
        if !kind.is_subclass(&py.get_type::<PyType>())? && kind.hasattr(&self.dataclass_fields)? {
            let name = qualname(kind)?;
            if name == SOURCE_REVISION {
                return Ok(Kind::Revision);
            }
            let mut fields = Vec::new();
            for item in self.fields.call1((kind,))?.try_iter()? {
                let item = item?;
                let text = item.cast::<PyString>()?.to_str()?.to_string();
                let mode = if PATCH_FIELDS.contains(&text.as_str()) {
                    Mode::Patch
                } else if text == PATCH_MAP_FIELD {
                    Mode::PatchMap
                } else {
                    Mode::Plain
                };
                fields.push((PyString::intern(py, &text).unbind(), format!("{text}="), mode));
            }
            return Ok(Kind::Record { head: format!("D{name}["), fields });
        }
        Ok(Kind::Unsupported(format!("{} is not encodable in a content key", qualname(kind)?)))
    }

    fn kind_of(&self, value: &Bound<'py, PyAny>) -> PyResult<Arc<Kind>> {
        let kind = value.get_type();
        let address = kind.as_ptr() as usize;
        if let Some(found) = known(address) {
            return Ok(found);
        }
        let found = Arc::new(self.classify(&kind)?);
        remember(address, kind.unbind(), found.clone());
        Ok(found)
    }

    /// `_Encoder.patch`: the domain's own patch 0, its neighbours by rank, a negative number as it is.
    fn patch(&self, out: &mut String, number: &Bound<'py, PyAny>) -> Walk<()> {
        if !matches!(&*self.kind_of(number)?, Kind::Int) {
            return unsupported("a patch number that is not an int");
        }
        let Ok(number) = number.extract::<i64>() else {
            return unsupported("a patch number beyond 64 bits");
        };
        if number < 0 {
            let _ = write!(out, "p{number};");
            return Ok(());
        }
        let Some(rank) = self.patches.get(&number) else {
            return unsupported(format!("patch {number} is not the domain or one of its neighbours"));
        };
        let _ = write!(out, "p{rank};");
        Ok(())
    }

    fn put(&self, out: &mut String, value: &Bound<'py, PyAny>, depth: usize) -> Walk<()> {
        if depth > DEPTH_LIMIT {
            return unsupported(format!("nesting deeper than {DEPTH_LIMIT}"));
        }
        let kind = self.kind_of(value)?;
        match &*kind {
            Kind::Int => {
                out.push('i');
                put_int(out, value)?;
                out.push(';');
            }
            Kind::Float => {
                out.push('f');
                float_hex(out, value.extract::<f64>()?);
                out.push(';');
            }
            Kind::Str => {
                let Ok(text) = value.cast::<PyString>().map_err(PyErr::from)?.to_str() else {
                    return unsupported("a str with a lone surrogate");
                };
                if text.contains(self.revision) {
                    let marked = text.replace(self.revision, REVISION_MARK);
                    let _ = write!(out, "s{}:{marked};", marked.chars().count());
                } else {
                    let _ = write!(out, "s{}:{text};", text.chars().count());
                }
            }
            Kind::Bool => out.push_str(if value.is_truthy()? { "T;" } else { "F;" }),
            Kind::NoneValue => out.push_str("N;"),
            Kind::Sequence => {
                out.push('(');
                // a snapshot of the items: the walk calls no Python code that could change a list, but the borrow stays simple
                let items: Vec<Bound<'py, PyAny>> = value.try_iter()?.collect::<PyResult<_>>()?;
                for item in &items {
                    self.put(out, item, depth + 1)?;
                }
                out.push(')');
            }
            Kind::Unordered => {
                let mut parts: Vec<String> = Vec::new();
                for item in value.try_iter()? {
                    let mut piece = String::new();
                    self.put(&mut piece, &item?, depth + 1)?;
                    parts.push(piece);
                }
                parts.sort_unstable();
                out.push('{');
                parts.iter().for_each(|part| out.push_str(part));
                out.push('}');
            }
            Kind::Dict => {
                let items: Vec<(Bound<'py, PyAny>, Bound<'py, PyAny>)> = value.cast::<PyDict>().map_err(PyErr::from)?.iter().collect();
                let mut pairs = Vec::with_capacity(items.len());
                for (key, item) in &items {
                    let (mut one, mut other) = (String::new(), String::new());
                    self.put(&mut one, key, depth + 1)?;
                    self.put(&mut other, item, depth + 1)?;
                    pairs.push((one, other));
                }
                self.put_pairs(out, pairs);
            }
            Kind::Fraction => {
                out.push('q');
                put_int(out, &value.getattr(&self.numerator)?)?;
                out.push('/');
                put_int(out, &value.getattr(&self.denominator)?)?;
                out.push(';');
            }
            Kind::Enum(name) => {
                // `f"...{value.name};"`: a name that is not exactly a str (`Flag(0).name` is `None`) the oracle formats; the port declines it by name
                let member = value.getattr(&self.name)?;
                let Ok(member) = member.cast_exact::<PyString>() else {
                    return unsupported(format!("an enum member of {name} whose name is not a str"));
                };
                let Ok(member) = member.to_str() else {
                    return unsupported("an enum member name with a lone surrogate");
                };
                let _ = write!(out, "e{name}.{member};");
            }
            Kind::Revision => out.push_str(REVISION_RECORD),
            Kind::Record { head, fields } => {
                out.push_str(head);
                for (field, prefix, mode) in fields {
                    out.push_str(prefix);
                    let item = value.getattr(field.bind(self.py))?;
                    match mode {
                        Mode::Plain => self.put(out, &item, depth + 1)?,
                        Mode::Patch => self.patch(out, &item)?,
                        Mode::PatchMap => match item.cast_exact::<PyDict>() {
                            Ok(map) => {
                                let items: Vec<(Bound<'py, PyAny>, Bound<'py, PyAny>)> = map.iter().collect();
                                let mut pairs = Vec::with_capacity(items.len());
                                for (key, entry) in &items {
                                    let (mut one, mut other) = (String::new(), String::new());
                                    self.patch(&mut one, key)?;
                                    self.put(&mut other, entry, depth + 1)?;
                                    pairs.push((one, other));
                                }
                                self.put_pairs(out, pairs);
                            }
                            Err(_) => self.put(out, &item, depth + 1)?,
                        },
                    }
                }
                out.push(']');
            }
            Kind::Unsupported(text) => return unsupported(text.clone()),
        }
        Ok(())
    }

    /// `"<" + "".join(key + item for key, item in sorted(pairs)) + ">"`.
    fn put_pairs(&self, out: &mut String, mut pairs: Vec<(String, String)>) {
        pairs.sort_unstable();
        out.push('<');
        for (key, item) in &pairs {
            out.push_str(key);
            out.push_str(item);
        }
        out.push('>');
    }
}

/// `(True, sha256 hex of "\x1e".join([*head, *(prefix + record(value) for prefix, value in named)]))` - the key `domain_content_key` hashes - or
/// `(False, why the port declined)`. `patches` is `{patch number: rank}` (`_patch_ranks`), `fields(class)` the host's field names of a dataclass.
/// A Python error raised while reading goes out as it is.
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn content_key_digest<'py>(
    py: Python<'py>,
    head: Vec<String>,
    named: &Bound<'py, PyAny>,
    revision: &str,
    patches: &Bound<'py, PyDict>,
    fraction: &Bound<'py, PyType>,
    enumeration: &Bound<'py, PyType>,
    fields: &Bound<'py, PyAny>,
) -> PyResult<(bool, Bound<'py, PyAny>)> {
    let mut ranks = HashMap::default();
    for (key, value) in patches.iter() {
        let (Ok(key), Ok(value)) = (key.extract::<i64>(), value.extract::<i64>()) else {
            return Ok((false, PyString::new(py, "a patch rank beyond 64 bits").into_any()));
        };
        ranks.insert(key, value);
    }
    let encoder = Encoder {
        py,
        revision,
        patches: ranks,
        fraction: fraction.clone(),
        enumeration: enumeration.clone(),
        fields: fields.clone(),
        dataclass_fields: PyString::intern(py, "__dataclass_fields__"),
        numerator: PyString::intern(py, "numerator"),
        denominator: PyString::intern(py, "denominator"),
        name: PyString::intern(py, "name"),
    };
    let mut out = String::with_capacity(1 << 16);
    for (index, part) in head.iter().enumerate() {
        if index > 0 {
            out.push('\u{1e}');
        }
        out.push_str(part);
    }
    let walked = (|| -> Walk<()> {
        let mut first = head.is_empty();
        for item in named.try_iter()? {
            let item = item?;
            let pair = item.cast::<PyTuple>().map_err(PyErr::from)?;
            if pair.len() != 2 {
                return unsupported("a named part that is not a (prefix, value) pair");
            }
            if !first {
                out.push('\u{1e}');
            }
            first = false;
            let prefix = pair.get_item(0)?;
            out.push_str(prefix.cast::<PyString>().map_err(PyErr::from)?.to_str()?);
            encoder.put(&mut out, &pair.get_item(1)?, 0)?;
        }
        Ok(())
    })();
    match walked {
        Ok(()) => {
            let digest = Sha256::digest(out.as_bytes());
            let mut text = String::with_capacity(64);
            for byte in digest {
                let _ = write!(text, "{byte:02x}");
            }
            Ok((true, PyString::new(py, &text).into_any()))
        }
        Err(Fail::Unsupported(text)) => Ok((false, PyString::new(py, &text).into_any())),
        Err(Fail::Py(error)) => Err(error),
    }
}

#[cfg(test)]
mod tests {
    use super::float_hex;

    fn hex(value: f64) -> String {
        let mut out = String::new();
        float_hex(&mut out, value);
        out
    }

    #[test]
    fn float_hex_is_cpython_float_hex() {
        assert_eq!(hex(1.0), "0x1.0000000000000p+0");
        assert_eq!(hex(3.0), "0x1.8000000000000p+1");
        assert_eq!(hex(0.1), "0x1.999999999999ap-4");
        assert_eq!(hex(-2.5), "-0x1.4000000000000p+1");
        assert_eq!(hex(0.0), "0x0.0p+0");
        assert_eq!(hex(-0.0), "-0x0.0p+0");
        assert_eq!(hex(5e-324), "0x0.0000000000001p-1022");
        assert_eq!(hex(f64::MAX), "0x1.fffffffffffffp+1023");
        assert_eq!(hex(f64::INFINITY), "inf");
        assert_eq!(hex(f64::NEG_INFINITY), "-inf");
        assert_eq!(hex(f64::NAN), "nan");
    }
}
