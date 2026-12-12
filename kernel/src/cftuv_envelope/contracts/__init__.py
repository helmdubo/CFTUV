"""Публичные immutable contracts Envelope kernel."""

from functools import cache as _cache
from importlib import import_module as _import_module


# Порядок прежних import * важен для совпадающих имён. Прямому импорту
# contracts.metric (смещение декали) остальные контракты не нужны.
_MODULES = (
    "analysis", "coverage", "debug", "envelopes", "events", "geometry_batch",
    "metric", "ownership", "plan", "request", "seeds", "surface", "tessellation",
)


@_cache
def _publish():
    exports = {}
    for leaf in _MODULES:
        module = _import_module("." + leaf, __name__)
        names = getattr(module, "__all__", None)
        if names is None:
            names = (key for key in vars(module) if not key.startswith("_"))
        exports.update((key, getattr(module, key)) for key in names)
    globals().update(exports)


def __getattr__(name: str):
    if name in _MODULES or name == "chain_station":
        return _import_module("." + name, __name__)
    if name == "__all__":
        _publish()
        return tuple(key for key in globals() if not key.startswith("_"))
    if not name.startswith("_"):
        _publish()
        if name in globals():
            return globals()[name]
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def __dir__():
    _publish()
    return sorted(globals())
