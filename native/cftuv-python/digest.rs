//! Content digest of the Rust sources of the native workspace: the Rust half of `cftuv_native.native_build_id()`; and the digest of the frozen Python
//! reference the build is made against (`reference_digest`, PIN_REFERENCE_CERTIFIED_V1: its rule is in its own note).
//!
//! Shared by `build.rs` (which embeds the digest of the tree it is built from as `CFTUV_NATIVE_SOURCE_DIGEST`) and by the extension itself
//! (`tree_digest`, for the tests to run the algorithm on a tree of their own). The digest depends on CONTENT only, never on the link: the MSVC linker stamps a
//! timestamp and a PDB GUID into every `_core.pyd`, so two builds of the same code differ byte for byte, and hashing the binary would not be an identity.
//!
//! The rule, mirrored by `tools/native_build_id.py::rust_tree_digest`, over the workspace rooted at `native/`:
//!
//! * the files hashed are `Cargo.toml` and `Cargo.lock` of the root; in each crate directory (a direct subdirectory holding a `Cargo.toml`, `target` and
//!   hidden directories excepted) the files directly inside it named `Cargo.toml`, `pyproject.toml` or `*.rs` (`build.rs`, `digest.rs`), and every `*.rs`
//!   below its `src/`, recursively. What links into the extension and how it is built; not tests, examples, data, or the `.py` shim (`buildid.py` hashes that
//!   at run time);
//! * the digest is the sha256 over those files in ascending order of their relative path (UTF-8 bytes, `/` separators), each as
//!   `path 0x00 decimal length 0x00 content 0x0A`, the content with every CRLF turned into LF (a Windows checkout and a Linux one agree).

use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use sha2::{Digest, Sha256};

/// The digest of a tree and what a build script must watch to know when it is out of date.
#[allow(dead_code)]
pub struct TreeDigest {
    /// Lowercase hex sha256.
    pub hex: String,
    /// Every hashed file and every `src` directory (a new file in one changes the digest).
    pub watched: Vec<PathBuf>,
}

fn invalid(message: String) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

fn is_manifest_or_source(name: &str) -> bool {
    name == "Cargo.toml" || name == "pyproject.toml" || name.ends_with(".rs")
}

fn file_name(entry: &fs::DirEntry) -> io::Result<String> {
    entry.file_name().into_string().map_err(|name| invalid(format!("a file name that is not UTF-8: {name:?}")))
}

/// Every `*.rs` under `dir`, recursively, as `(relative path, path)`.
fn collect_sources(dir: &Path, relative: &str, out: &mut Vec<(String, PathBuf)>) -> io::Result<()> {
    for entry in fs::read_dir(dir)? {
        let entry = entry?;
        let name = file_name(&entry)?;
        let found = format!("{relative}/{name}");
        let kind = entry.file_type()?;
        if kind.is_dir() {
            collect_sources(&entry.path(), &found, out)?;
        } else if kind.is_file() && name.ends_with(".rs") {
            out.push((found, entry.path()));
        }
    }
    Ok(())
}

/// The digest of the workspace at `root` (the `native/` directory), by the rule in the module note.
pub fn tree_digest(root: &Path) -> io::Result<TreeDigest> {
    let mut files: Vec<(String, PathBuf)> = Vec::new();
    let mut watched_dirs: Vec<PathBuf> = Vec::new();
    for name in ["Cargo.toml", "Cargo.lock"] {
        let path = root.join(name);
        if !path.is_file() {
            return Err(io::Error::new(io::ErrorKind::NotFound, format!("{} is not a native workspace root: no {name}", root.display())));
        }
        files.push((name.to_string(), path));
    }
    for entry in fs::read_dir(root)? {
        let entry = entry?;
        let name = file_name(&entry)?;
        if name == "target" || name.starts_with('.') || !entry.file_type()?.is_dir() || !entry.path().join("Cargo.toml").is_file() {
            continue;
        }
        for item in fs::read_dir(entry.path())? {
            let item = item?;
            let item_name = file_name(&item)?;
            if item.file_type()?.is_file() && is_manifest_or_source(&item_name) {
                files.push((format!("{name}/{item_name}"), item.path()));
            }
        }
        let source = entry.path().join("src");
        if source.is_dir() {
            collect_sources(&source, &format!("{name}/src"), &mut files)?;
            watched_dirs.push(source);
        }
    }
    files.sort_by(|left, right| left.0.as_bytes().cmp(right.0.as_bytes()));
    let mut hasher = Sha256::new();
    for (relative, path) in &files {
        let raw = fs::read(path)?;
        let mut content = Vec::with_capacity(raw.len());
        let mut index = 0;
        while index < raw.len() {
            if raw[index] == b'\r' && raw.get(index + 1) == Some(&b'\n') {
                index += 1;
                continue;
            }
            content.push(raw[index]);
            index += 1;
        }
        hasher.update(relative.as_bytes());
        hasher.update(b"\0");
        hasher.update(content.len().to_string().as_bytes());
        hasher.update(b"\0");
        hasher.update(&content);
        hasher.update(b"\n");
    }
    let hex: String = hasher.finalize().iter().map(|byte| format!("{byte:02x}")).collect();
    let mut watched: Vec<PathBuf> = files.into_iter().map(|(_, path)| path).collect();
    watched.extend(watched_dirs);
    Ok(TreeDigest { hex, watched })
}

fn hex_of(bytes: &[u8]) -> String {
    bytes.iter().map(|byte| format!("{byte:02x}")).collect()
}

fn without_crlf(raw: &[u8]) -> Vec<u8> {
    let mut content = Vec::with_capacity(raw.len());
    let mut index = 0;
    while index < raw.len() {
        if raw[index] == b'\r' && raw.get(index + 1) == Some(&b'\n') {
            index += 1;
            continue;
        }
        content.push(raw[index]);
        index += 1;
    }
    content
}

/// PIN_REFERENCE_TREE_REFUSED_V1: suffixes of a module Python imports without its `*.py` (compared in lower case).
const SOURCELESS_SUFFIXES: [&str; 4] = [".pyc", ".pyo", ".pyd", ".so"];

/// A symlink, or (Windows) any reparse point: a junction included. `DirEntry::metadata` does not traverse links.
fn is_link(entry: &fs::DirEntry) -> io::Result<bool> {
    let metadata = entry.metadata()?;
    if metadata.file_type().is_symlink() {
        return Ok(true);
    }
    #[cfg(windows)]
    {
        use std::os::windows::fs::MetadataExt;
        const FILE_ATTRIBUTE_REPARSE_POINT: u32 = 0x400;
        if metadata.file_attributes() & FILE_ATTRIBUTE_REPARSE_POINT != 0 {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The refusal of the reference rule (`buildid.ReferenceTreeRefused`): the entry and why, as `InvalidInput` (the build embeds no reference digest then).
fn refused(path: String, why: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidInput, format!("the reference tree is refused: {path}: {why}"))
}

/// Every `*.py` under `dir`, recursively (`__pycache__` and hidden directories skipped), as `(relative path, path)`; a link or a sourceless module is
/// refused (`refused`).
fn collect_reference(dir: &Path, relative: &str, out: &mut Vec<(String, PathBuf)>) -> io::Result<()> {
    for entry in fs::read_dir(dir)? {
        let entry = entry?;
        let name = file_name(&entry)?;
        if is_link(&entry)? {
            return Err(refused(format!("{relative}{name}"), "a link (symlink or junction)"));
        }
        let kind = entry.file_type()?;
        if kind.is_dir() {
            if name != "__pycache__" && !name.starts_with('.') {
                collect_reference(&entry.path(), &format!("{relative}{name}/"), out)?;
            }
        } else if SOURCELESS_SUFFIXES.iter().any(|suffix| name.to_lowercase().ends_with(suffix)) {
            return Err(refused(format!("{relative}{name}"), "a module without its source"));
        } else if kind.is_file() && name.ends_with(".py") {
            out.push((format!("{relative}{name}"), entry.path()));
        }
    }
    Ok(())
}

/// PIN_REFERENCE_CERTIFIED_V1: the digest of the frozen Python reference (the `cftuv_envelope` package at `package`), the `reference` part of the build id.
///
/// The rule, mirrored by `cftuv_native/buildid.py` (`reference_file_digests`, `reference_digest_of`): every `*.py` under the package, recursively,
/// `__pycache__` and hidden directories skipped, a link or a module without its source refused (`InvalidInput`); per file the sha256 of its content with every CRLF turned into LF; the digest is the
/// sha256 over `relative path 0x00 lowercase hex file digest 0x0A`, in ascending order of the relative path (UTF-8 bytes, `/` separators).
///
/// `watched` is the hashed files only (see `build.rs`: a directory would be watched recursively, `__pycache__` included).
pub fn reference_digest(package: &Path) -> io::Result<TreeDigest> {
    let mut files: Vec<(String, PathBuf)> = Vec::new();
    collect_reference(package, "", &mut files)?;
    files.sort_by(|left, right| left.0.as_bytes().cmp(right.0.as_bytes()));
    let mut hasher = Sha256::new();
    for (relative, path) in &files {
        let content = without_crlf(&fs::read(path)?);
        let file = hex_of(&Sha256::digest(&content));
        hasher.update(relative.as_bytes());
        hasher.update(b"\0");
        hasher.update(file.as_bytes());
        hasher.update(b"\n");
    }
    let hex = hex_of(&hasher.finalize());
    let watched: Vec<PathBuf> = files.into_iter().map(|(_, path)| path).collect();
    Ok(TreeDigest { hex, watched })
}
