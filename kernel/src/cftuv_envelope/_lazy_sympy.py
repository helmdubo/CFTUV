"""SymPy on first use (SYMPY_LAZY_IMPORT_V1): `from .._lazy_sympy import sp` instead of `import sympy as sp`.

Importing a kernel module no longer imports SymPy (~0.6 s and ~36 MB per process in Blender 4.5): `sp` is a stand-in module, and the first
attribute read, write or deletion through it (`sp.Rational`, `sp.factor`) imports SymPy and rebinds `sp` to SymPy itself - here (a kernel module
loaded later imports SymPy) and in every loaded kernel module that holds the stand-in. From then on `sp` IS the module, as it was with
`import sympy as sp`: a value, a class, an `isinstance` check and the cost of a read are SymPy's own, and a test that patches `module.sp.name`
patches SymPy. A reference to the stand-in kept elsewhere still answers from SymPy (one attribute lookup slower). A process that never reaches
SymPy (the main process of a pooled press) never imports it; a process that does pays the same import at its first use.

The census of 2026-12-08 (building, cover008) found SymPy reached in the pool workers on every field scene (the angular measure `atan2/pi`,
the angle-interval check `cos(pi*r)`, the angular fan projection, the density references), so the worker imports it before it says "ready"
(`envelope_pool_worker_start.warm_worker_sympy`), where it paid it before.

The digests of mirrored functions that read `sp` (`cftuv_native.pin.definition_reads`) do not depend on whether SymPy was imported yet: the
stand-in is a module of no package of the tree (its name is `sympy`), so the read is the import statement and `imported` - the name is the
object `_lazy_sympy.sp` is - before the first use and after it.

`installed_version` answers the version checks (the host's `sympy==1.14.0`, the Density pin's SymPy and mpmath) without importing either package.
"""

from __future__ import annotations

import ast
import importlib
import importlib.util
from pathlib import Path
import sys
import types

#: The SymPy module once imported here (a module imported through `importlib.import_module` is whole: a thread reading it does not see a half-run `__init__`).
_LOADED: list = []


def _sympy():
    if _LOADED:
        return _LOADED[0]
    module = importlib.import_module("sympy")
    if not _LOADED:
        _LOADED.append(module)
        _rebind(module)
    return _LOADED[0]


def _rebind(module) -> None:
    """`sp` is `module` from now on: in every loaded kernel module that holds the stand-in, then here (a kernel module loaded later binds SymPy)."""

    for name, loaded in list(sys.modules.items()):
        if (name == __package__ or name.startswith(__package__ + ".")) and isinstance(loaded, types.ModuleType) and loaded is not _THIS:
            namespace = vars(loaded)
            if namespace.get("sp") is _STAND_IN:
                namespace["sp"] = module
    globals()["sp"] = module


class LazySympy(types.ModuleType):
    """The name `sp` of a kernel module until SymPy is imported: every attribute read, write and deletion imports SymPy and goes to it."""

    def __getattr__(self, name: str):
        return getattr(_sympy(), name)

    def __setattr__(self, name: str, value) -> None:
        setattr(_sympy(), name, value)

    def __delattr__(self, name: str) -> None:
        delattr(_sympy(), name)

    def __repr__(self) -> str:
        return "<module 'sympy' (imported on first use)>"


_THIS = sys.modules[__name__]
_STAND_IN = sp = LazySympy("sympy")


def _version_binding(path, package: str):
    """The one binding of `__version__` in the module at `path`: `("literal", text)`, `("release", None)` (`from <package>.release import __version__` or
    `from .release import __version__`), or `None` when the source does not say it plainly (no binding, several, a non-literal value, a star import)."""

    try:
        tree = ast.parse(Path(path).read_text(encoding="utf-8"))
    except (OSError, SyntaxError, UnicodeDecodeError, ValueError):
        return None
    if any(isinstance(node, ast.ImportFrom) and any(alias.name == "*" for alias in node.names) for node in tree.body):
        return None
    bindings = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Name) and node.id == "__version__" and not isinstance(node.ctx, ast.Load):
            bindings.append(node)
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            bindings.extend(node for alias in node.names if (alias.asname or alias.name.split(".")[0]) == "__version__")
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) and node.name == "__version__":
            bindings.append(node)
        elif isinstance(node, (ast.Global, ast.Nonlocal)) and "__version__" in node.names:
            bindings.append(node)
    if len(bindings) != 1:
        return None
    (binding,) = bindings
    for statement in tree.body:
        if isinstance(statement, ast.Assign) and statement.targets == [binding]:
            value = statement.value
            return ("literal", value.value) if isinstance(value, ast.Constant) and isinstance(value.value, str) else None
        if statement is binding and isinstance(statement, ast.ImportFrom):
            release = (statement.level, statement.module) in ((1, "release"), (0, f"{package}.release"))
            only = [(alias.name, alias.asname) for alias in statement.names] == [("__version__", None)]
            return ("release", None) if release and only else None
    return None


def _declared_version(package: str):
    """`__version__` of the installed top-level `package` as its source declares it, read without importing it; `None`: the source does not say it plainly."""

    spec = importlib.util.find_spec(package)
    if spec is None or not spec.origin or not spec.submodule_search_locations:
        return None
    found = _version_binding(spec.origin, package)
    if found is None:
        return None
    if found[0] == "literal":
        return found[1]
    for location in spec.submodule_search_locations:
        release = Path(location) / "release.py"
        if release.is_file():
            found = _version_binding(release, package)
            return found[1] if found is not None and found[0] == "literal" else None
    return None


#: `{package: version}` read from the installed source, once per process: the import it replaces was read once too (`sys.modules`), and a read is
#: ~7 ms (find the package, parse `__init__.py` and `release.py`) where the host checks the version at every `_load_kernel`.
_DECLARED: dict = {}


def installed_version(package: str) -> str:
    """`importlib.import_module(package).__version__` without importing a package that is not loaded yet.

    A loaded package answers from its module. Otherwise the literal its `__init__.py` assigns (SymPy: `from sympy.release import __version__`, then
    `release.py`), read once per process (`_DECLARED`); a source that does not say it plainly (`_version_binding`) is imported, as the check did
    before. Not installed: the import's own `ModuleNotFoundError`.
    """

    if package in sys.modules:
        return importlib.import_module(package).__version__
    declared = _DECLARED.get(package)
    if declared is not None:
        return declared
    try:
        declared = _declared_version(package)
    except (ImportError, ValueError):
        declared = None
    if declared is not None:
        _DECLARED[package] = declared
        return declared
    return importlib.import_module(package).__version__


__all__ = ("LazySympy", "installed_version", "sp")
