"""SOURCE_PASS_SHARED_V1: ONE read of the kernel's own `*.py` files per process for every identity that hashes them.

Three readers used to walk the package each on its own (about 40 ms each in a pool worker): the code identity of the clip memory
(`materialize.clip_memo.kernel_code_identity`), the host content key (`cftuv.envelope_content_key.code_identity`) and the whole-reference verdict of the
native shim (`cftuv_native.pin`, PIN_REFERENCE_CERTIFIED_V1). `source_pass(root)` walks once and answers all three:

* `fingerprint` - the law of `envelope_content_key.package_fingerprint` and of the installer: `os.walk` order (directories sorted, `__pycache__`
  skipped, links to directories not entered; the files of a directory sorted, before its subdirectories), every `*.py`, sha256 over `relative path`
  then content with CRLF as LF, the first 16 hex digits;
* `digests` - `{relative path: sha256 of the content with CRLF as LF}` of the files the reference digest of the native build covers (the same files
  minus those under a hidden directory: `cftuv_native/buildid.py` and `native/cftuv-python/digest.rs` hold the same rule);
* `refused` - "" or the first reason the reference rule refuses the tree: an entry that is a link (a symlink, a junction, any reparse point) or a
  module Python imports without its source (`*.pyc`, `*.pyo`, `*.pyd`, `*.so`) outside `__pycache__` and hidden directories: either could make the
  imported code differ from the hashed `*.py`, so the shim's fast path refuses it by name (the exact path stays).

A kernel edited after the pass is a new process's business: the pass is kept until `forget()` (the shim's `pin.refresh()`), never re-read on an mtime.
"""

from __future__ import annotations

import functools
import hashlib
import os
import stat
from typing import NamedTuple

#: Suffixes of a module the import system loads without its `*.py` (lower case: Windows imports regardless of case).
SOURCELESS_SUFFIXES = (".pyc", ".pyo", ".pyd", ".so")


class SourcePassV1(NamedTuple):
    fingerprint: str
    digests: dict
    refused: str


def is_link(entry: os.DirEntry) -> bool:
    """A symlink, or (Windows) any reparse point - a junction is not `is_symlink()` before Python 3.12."""

    if entry.is_symlink():
        return True
    attributes = getattr(entry.stat(follow_symlinks=False), "st_file_attributes", 0)
    return bool(attributes & getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0))


def _walk(directory: str, relative: str, hidden: bool, fingerprint, digests: dict, refused: list) -> None:
    with os.scandir(directory) as found:
        entries = list(found)
    folders = []
    files = []
    for entry in entries:
        name = entry.name
        if not hidden and not refused:
            if is_link(entry):
                refused.append(f"{relative}{name}: a link (symlink or junction)")
            elif not entry.is_dir(follow_symlinks=False) and name.lower().endswith(SOURCELESS_SUFFIXES):
                refused.append(f"{relative}{name}: a module without its source")
        try:
            folder = entry.is_dir()
        except OSError:
            folder = False
        if folder:
            if name != "__pycache__":
                folders.append(entry)
        else:
            files.append(entry)
    for entry in sorted(files, key=lambda item: item.name):
        if not entry.name.endswith(".py"):
            continue
        path = f"{relative}{entry.name}"
        with open(entry.path, "rb") as handle:
            content = handle.read().replace(b"\r\n", b"\n")
        fingerprint.update(path.encode())
        fingerprint.update(content)
        if not hidden:
            digests[path] = hashlib.sha256(content).hexdigest()
    for entry in sorted(folders, key=lambda item: item.name):
        if entry.is_symlink():  # `os.walk(followlinks=False)` lists it and does not enter it
            continue
        _walk(entry.path, f"{relative}{entry.name}/", hidden or entry.name.startswith("."), fingerprint, digests, refused)


def source_pass(root) -> SourcePassV1:
    """The one pass over the package directory `root` (the rule in the module note), kept for the process (until `forget()`); `root` is resolved first,
    so the readers that name the package by `__file__`, by `__path__` or resolved share the pass."""

    return _source_pass(os.path.realpath(str(root)))


@functools.lru_cache(maxsize=None)
def _source_pass(root: str) -> SourcePassV1:
    fingerprint = hashlib.sha256()
    digests: dict = {}
    refused: list = []
    _walk(root, "", False, fingerprint, digests, refused)
    return SourcePassV1(fingerprint.hexdigest()[:16], digests, refused[0] if refused else "")


def forget() -> None:
    """Forgets every pass (the shim's `pin.refresh()`): the next reader walks again."""

    _source_pass.cache_clear()
