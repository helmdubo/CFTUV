//! Embeds the digest of the Rust sources (`digest.rs`) into the extension as `CFTUV_NATIVE_SOURCE_DIGEST`: the Rust half of `cftuv_native.native_build_id()`;
//! and the digest of the frozen Python reference of the same checkout (`kernel/src/cftuv_envelope`) as `CFTUV_NATIVE_REFERENCE_DIGEST` (PIN_REFERENCE_CERTIFIED_V1:
//! the shim compares it with the installed kernel once per process, `pin.certified`); "" when the build sees no kernel tree (the shim then checks every pin exactly).
//!
//! The digest is content, not bytes of the binary (a link stamps a timestamp and a GUID into every `.pyd`). Every hashed file, and every `src` directory
//! of the workspace, is watched: an edit anywhere in the native code re-runs this script and so rebuilds this crate with the new digest. Of the reference
//! only the hashed FILES are watched (cargo watches a directory recursively, and the `__pycache__` every Python run writes would rebuild the crate each
//! time): an edited or removed file re-runs the script, a NEW file is seen by a clean build only. A stale embedded digest fails safe: it differs from the
//! installed tree, and the shim checks every pin exactly (`native_status()["reference"]` names it).

use std::env;
use std::path::PathBuf;

#[path = "digest.rs"]
mod digest;

fn main() {
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("cargo sets CARGO_MANIFEST_DIR"));
    let root = manifest.parent().expect("cftuv-python lives in the native workspace");
    let found = digest::tree_digest(root).unwrap_or_else(|error| panic!("cftuv-python: cannot hash the Rust sources under {}: {error}", root.display()));
    println!("cargo:rustc-env=CFTUV_NATIVE_SOURCE_DIGEST={}", found.hex);
    for path in &found.watched {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    let kernel = root.parent().map(|checkout| checkout.join("kernel").join("src").join("cftuv_envelope"));
    match kernel {
        Some(package) if package.is_dir() => match digest::reference_digest(&package) {
            Ok(reference) => {
                println!("cargo:rustc-env=CFTUV_NATIVE_REFERENCE_DIGEST={}", reference.hex);
                for path in &reference.watched {
                    println!("cargo:rerun-if-changed={}", path.display());
                }
            }
            // PIN_REFERENCE_TREE_REFUSED_V1: a tree the rule refuses (a link, a sourceless module) is not vouched for: no digest, the shim checks every pin exactly
            Err(error) if error.kind() == std::io::ErrorKind::InvalidInput => {
                println!("cargo:warning=cftuv-python: {error}; the build embeds no reference digest");
                println!("cargo:rustc-env=CFTUV_NATIVE_REFERENCE_DIGEST=");
                println!("cargo:rerun-if-changed={}", package.display());
            }
            Err(error) => panic!("cftuv-python: cannot hash the Python reference under {}: {error}", package.display()),
        },
        Some(package) => {
            println!("cargo:rustc-env=CFTUV_NATIVE_REFERENCE_DIGEST=");
            println!("cargo:rerun-if-changed={}", package.display());
        }
        None => println!("cargo:rustc-env=CFTUV_NATIVE_REFERENCE_DIGEST="),
    }
}
