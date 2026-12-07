"""The content identity of a build of the native accelerator: what `cftuv_native.native_build_id()` is made of.

Two builds of the same code are not the same bytes (the MSVC link stamps a timestamp and a PDB GUID into every `_core.pyd`), so the identity is never a hash of
the binary. It is a sha256 over the CONTENT of what makes the accelerator what it is, in three parts:

* `rust`: the sha256 of the Rust sources the extension was built from, computed at build time (`native/cftuv-python/build.rs`, rule in
  `native/cftuv-python/digest.rs`) and embedded in the extension: `Cargo.toml` and `Cargo.lock` of the workspace, and per crate its manifest, its `*.rs` next to
  the manifest (`build.rs`, `digest.rs`) and every `*.rs` under `src/`, CRLF turned into LF, in the order of the relative path. Not tests, examples or data:
  they do not link into the extension. `tools/native_build_id.py` computes the same digest of a source tree without building;
* `shim`: the sha256 of the shim's own `*.py` files (this directory, no subdirectories, no `.pyc`), computed when asked, from the files that are imported:
  for each file in the order of its name, `name 0x00 decimal length 0x00 content 0x0A`, CRLF turned into LF (a Windows checkout and a Linux one agree).
  `pin.py` is one of them, so a catch-up of the pins changes the identity;
* `reference` (PIN_REFERENCE_CERTIFIED_V1): the sha256 of the frozen Python reference the build was made against - the `cftuv_envelope` package of the
  same checkout (`kernel/src/cftuv_envelope`), computed at build time by the same `digest.rs` and embedded like `rust` ("" when the build saw no kernel
  tree). The rule (`reference_file_digests`, `reference_digest_of`): every `*.py` under the package, recursively, `__pycache__` and hidden directories
  skipped; per file the sha256 of its content with CRLF turned into LF (the digest `pin.digest` reads, so the file pins are read from the same table);
  the tree digest is the sha256 over `relative path 0x00 file digest 0x0A` in the order of the relative path (UTF-8 bytes, `/`). A tree the rule cannot
  vouch for is REFUSED by name (`ReferenceTreeRefused`), not hashed: an entry that is a link (a symlink, a junction, any reparse point) or a module
  Python imports without its source (`SOURCELESS_SUFFIXES`) outside `__pycache__` and hidden directories - either could make the imported code differ
  from the hashed `*.py` (PIN_REFERENCE_TREE_REFUSED_V1; `digest.rs` and the kernel's `source_files.py` hold the same rule).
  The shim compares it with the installed tree once per process (`pin.certified`): equal is the whole-reference verdict of the product's fast path.

`compose(rust, shim, reference)` is `sha256("cftuv-native-build-id-v2\\nrust:<rust>\\nshim:<shim>\\nreference:<reference>\\n")`, lowercase hex: stable across
relinks and rebuilds of the same content, different whenever the native code, its manifests, the shim or the reference it was built against change. This
module imports no extension: the shim passes the embedded digests in.
"""

from __future__ import annotations

import hashlib
import os
import stat
from pathlib import Path

SCHEME = "cftuv-native-build-id-v2"

#: The directory of the shim's own files: what the `shim` half hashes.
SHIM_DIRECTORY = Path(__file__).resolve().parent


def shim_digest(directory: Path | str | None = None) -> str:
    """The sha256 of the `*.py` files of `directory` (default: the installed shim), by the rule in the module note."""

    root = SHIM_DIRECTORY if directory is None else Path(directory)
    hasher = hashlib.sha256()
    for name in sorted(path.name for path in root.glob("*.py") if path.is_file()):
        content = (root / name).read_bytes().replace(b"\r\n", b"\n")
        hasher.update(name.encode("utf-8") + b"\0" + str(len(content)).encode("ascii") + b"\0" + content + b"\n")
    return hasher.hexdigest()


#: PIN_REFERENCE_TREE_REFUSED_V1: suffixes of a module the import system loads without its `*.py` (compared in lower case).
SOURCELESS_SUFFIXES = (".pyc", ".pyo", ".pyd", ".so")


class ReferenceTreeRefused(ValueError):
    """The reference rule does not hash this tree (a link, a sourceless module): the text names the entry and why."""


def _is_link(entry: os.DirEntry) -> bool:
    if entry.is_symlink():
        return True
    attributes = getattr(entry.stat(follow_symlinks=False), "st_file_attributes", 0)
    return bool(attributes & getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0))


def reference_files(root: Path | str) -> list:
    """The relative paths (`/` separators) of the `*.py` files of the reference package at `root`, in the order of their UTF-8 bytes (the rule in the module
    note); `ReferenceTreeRefused` when the rule refuses the tree."""

    found: list = []

    def walk(directory: str, relative: str) -> None:
        with os.scandir(directory) as entries:
            for entry in entries:
                name = entry.name
                if _is_link(entry):
                    raise ReferenceTreeRefused(f"{relative}{name}: a link (symlink or junction)")
                if entry.is_dir(follow_symlinks=False):
                    if name != "__pycache__" and not name.startswith("."):
                        walk(entry.path, f"{relative}{name}/")
                elif name.lower().endswith(SOURCELESS_SUFFIXES):
                    raise ReferenceTreeRefused(f"{relative}{name}: a module without its source")
                elif name.endswith(".py") and entry.is_file(follow_symlinks=False):
                    found.append(f"{relative}{name}")

    walk(str(root), "")
    return sorted(found, key=lambda name: name.encode("utf-8"))


def _read(root: Path, name: str) -> bytes:
    return (root / name).read_bytes().replace(b"\r\n", b"\n")


def reference_file_digests(root: Path | str, read=None) -> dict:
    """`{relative path: sha256 of its content with CRLF as LF}` of the reference package at `root`; `read(root, name)` reads a file (default: from disk)."""

    root = Path(root)
    read = _read if read is None else read
    table = {}
    for name in reference_files(root):
        content = read(root, name)
        if content is not None:
            table[name] = hashlib.sha256(content).hexdigest()
    return table


def reference_digest_of(table: dict) -> str:
    """The tree digest of a table of file digests (`reference_file_digests`)."""

    hasher = hashlib.sha256()
    for name in sorted(table, key=lambda item: item.encode("utf-8")):
        hasher.update(name.encode("utf-8") + b"\0" + table[name].encode("ascii") + b"\n")
    return hasher.hexdigest()


def reference_digest(root: Path | str) -> str:
    """The `reference` digest of the package at `root` (what `build.rs` embeds for the kernel tree of the checkout it builds)."""

    return reference_digest_of(reference_file_digests(root))


def compose(rust: str, shim: str, reference: str) -> str:
    """The identity of a build whose parts are `rust`, `shim` and `reference`."""

    return hashlib.sha256(f"{SCHEME}\nrust:{rust}\nshim:{shim}\nreference:{reference}\n".encode("ascii")).hexdigest()


def build_id(rust: str, reference: str, shim_directory: Path | str | None = None) -> str:
    """The identity of the build whose embedded digests are `rust` and `reference`, with the shim read from `shim_directory` (default: the installed one)."""

    return compose(rust, shim_digest(shim_directory), reference)
