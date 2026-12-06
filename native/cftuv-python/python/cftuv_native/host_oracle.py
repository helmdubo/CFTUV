"""The add-on's oracles of two ports, pinned at run time: `graph_facts` (SNAPSHOT_HANDLE_V1) answers as `envelope_snapshot_handle.evaluate_path`, and
`content_key_digest` (CONTENT_KEY_NATIVE_V1) writes what `envelope_content_key._Encoder` writes.

The oracles live in the add-on (`cftuv/`), outside the kernel the pin holds whole, so each port names the definitions its Rust code mirrors with their digest
(`pin.mirrored_digest`: the source and what it reads from its module, MIRRORED_READS_PORTABLE_V1; a class is its body and what the body reads). The shim
hands its oracle (the host function it answers for) and the verdict is read from that function's module, once per process and module (until `pin.refresh()`):
a definition that moved or is gone makes the port decline with `NativePortStale` naming it (counted in `DECLINES`), and the host answers with its oracle.
"""

from __future__ import annotations

import sys
from pathlib import Path

from . import pin

#: `(file, definition, digest)` of `evaluate_path` and what it calls (`graph_facts.rs` mirrors them).
GRAPH_FACTS_FUNCTIONS = (
    ("envelope_snapshot_handle.py", "evaluate_path", "1395b0eef54c874ce14bd97b453e68ce0d6d301f919788ed581e8418b854c2cd"),
    ("envelope_snapshot_handle.py", "_field_names", "47962a90457881b503c92f04aefc75e964a4c4d6ecadb6c7c34fa6e5c951cc5c"),
    ("envelope_snapshot_handle.py", "_absent_class", "27a39c83239aadde36b184227593ddf54d5c44bc3f29f258b16db81b4216c4d6"),
)

#: `(file, definition, digest)` of `_Encoder` and what it calls (`content_key.rs` mirrors them; `_HANDLERS` is read by the class, so its text is in the class's digest).
CONTENT_KEY_FUNCTIONS = (
    ("envelope_content_key.py", "ContentKeyUnsupported", "86d01d0ace397793d82111765854000c4bab0d54a733ae48544aded01651d7b4"),
    ("envelope_content_key.py", "_fields", "860e7d6ac61c20ce9b1d6c165a060257d412c951403d22963f642ed70820af7a"),
    ("envelope_content_key.py", "_Encoder", "29956b17abb6365798ddb7ed06244cc3db8fab6901e837bd718ab41bca888ce9"),
    ("envelope_content_key.py", "_enum_text", "7534c0cb9819c2c3da6f2308e43a86e209fdabca2b5190e48f95ce3bba0cdfeb"),
    ("envelope_content_key.py", "_record_handler", "542796073f8102a22aa632a76678af783a0a73e61b14606a512b6edb7268b5c7"),
    ("envelope_content_key.py", "_shared_kinds", "67511b78955b2446bd691925d389f7e0839fc1f56ad976e9ada4c50ff5cf67dc"),
    ("envelope_content_key.py", "_shared_handler", "4e3b03070e37ef3f27afb0e27673cbd2d3a53acb5a1433e529f9a5319a02e823"),
)

GRAPH_FACTS_OPERATION = "host_oracle.graph_facts"
CONTENT_KEY_OPERATION = "host_oracle.content_key"

#: How many calls declined because the verdict of their oracle was not available, by the verdict's text (named, never silent).
DECLINES: dict = {}


def live_digests(table, oracle) -> dict:
    """`{(file, definition): digest or None}` of a table, read from the module of `oracle` (`None`: the definition, its source or the module is gone)."""

    module = sys.modules.get(getattr(oracle, "__module__", None) or "")
    found = {}
    for file, name, _wanted in table:
        try:
            if module is None or Path(module.__file__).name != file:
                raise AttributeError(file)
            target = module
            for part in name.split("."):
                target = getattr(target, part)
            found[(file, name)] = pin.mirrored_digest(target)
        except (AttributeError, OSError, TypeError):
            found[(file, name)] = None
    return found


def verdict(operation: str, table, oracle) -> tuple:
    """`("available",)`, `("unsupported_python",)` or `("stale", names)` of a table against the module of `oracle`; once per process and module (until `pin.refresh()`)."""

    key = (operation, getattr(oracle, "__module__", None))
    found = pin._VERDICTS.get(key)
    if found is None:
        if not pin.python_supported():
            found = ("unsupported_python",)
        else:
            live = live_digests(table, oracle)
            stale = tuple(f"{file}:{name}" for file, name, wanted in table if live[(file, name)] != wanted)
            found = ("stale", stale) if stale else ("available",)
        pin._VERDICTS[key] = found
    return found


def require(operation: str, table, oracle, label: str) -> None:
    """Returns when the oracle of `label` is the one the port mirrors; otherwise counts the decline and raises it by name."""

    found = verdict(operation, table, oracle)
    if found[0] == "available":
        return
    if found[0] == "unsupported_python":
        text = f"{label}: the native port needs CPython {'.'.join(map(str, pin.MINIMUM_PYTHON))} or newer"
        DECLINES[text] = DECLINES.get(text, 0) + 1
        raise pin.NativeUnsupportedPython(text)
    text = f"{label}: the host oracle moved past the port: {', '.join(found[1])}"
    DECLINES[text] = DECLINES.get(text, 0) + 1
    raise pin.NativePortStale(text)


__all__ = (
    "CONTENT_KEY_FUNCTIONS",
    "CONTENT_KEY_OPERATION",
    "DECLINES",
    "GRAPH_FACTS_FUNCTIONS",
    "GRAPH_FACTS_OPERATION",
    "live_digests",
    "require",
    "verdict",
)
