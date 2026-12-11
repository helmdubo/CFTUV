//! The exact byte preimage of the host's 96-bit labels. Feed each atom to SHA-256 directly.
use sha2::{Digest, Sha256};

pub(super) enum Part<'a> {
    N(i64),
    Closed(bool),
    Text(&'a str),
    Numbers(&'a [i64]),
    Names(&'a [String]),
}

fn quoted(hash: &mut Sha256, value: &str) {
    hash.update(b"\"");
    let bytes = value.as_bytes();
    let mut start = 0;
    for (at, &byte) in bytes.iter().enumerate() {
        if byte >= 32 && byte != b'\\' && byte != b'"' {
            continue;
        }
        hash.update(&bytes[start..at]);
        hash.update(b"\\");
        match byte {
            8 => hash.update(b"b"),
            9 => hash.update(b"t"),
            10 => hash.update(b"n"),
            12 => hash.update(b"f"),
            13 => hash.update(b"r"),
            b'\\' | b'"' => hash.update([byte]),
            _ => hash.update(format!("u{byte:04x}")),
        }
        start = at + 1;
    }
    hash.update(&bytes[start..]);
    hash.update(b"\"");
}

fn array<'a>(hash: &mut Sha256, items: impl IntoIterator<Item = Part<'a>>) {
    hash.update(b"[");
    for (i, atom) in items.into_iter().enumerate() {
        if i != 0 {
            hash.update(b",");
        }
        atom.feed(hash);
    }
    hash.update(b"]");
}

impl Part<'_> {
    fn feed(&self, hash: &mut Sha256) {
        match self {
            Self::N(n) => hash.update(n.to_string()),
            Self::Closed(b) => hash.update(if *b { "true" } else { "false" }),
            Self::Text(s) => quoted(hash, s),
            Self::Numbers(v) => array(hash, v.iter().copied().map(Part::N)),
            Self::Names(v) => array(hash, v.iter().map(|s| Part::Text(s))),
        }
    }
}

pub(super) fn token(kind: &str, revision: &str, parts: &[Part<'_>]) -> String {
    let mut hash = Sha256::new();
    hash.update(b"[");
    quoted(&mut hash, kind);
    hash.update(b",");
    quoted(&mut hash, revision);
    hash.update(b",[");
    for (i, part) in parts.iter().enumerate() {
        if i != 0 {
            hash.update(b",");
        }
        part.feed(&mut hash);
    }
    hash.update(b"]]");
    format!("{:.24}", format!("{:x}", hash.finalize()))
}

pub(super) fn typed(kind: &str, revision: &str, parts: &[Part<'_>]) -> String {
    format!("host-v0:{kind}:{}", token(kind, revision, parts))
}
