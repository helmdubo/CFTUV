"""m2 (TICK_DOMAIN_NATIVE_DEFAULT_V1): the two routes of the lean drag tick a host suite runs its whole-run tests on.

`reference` - the hook `CFTUV_TICK_DOMAIN=0` isolates the Python reference (its lean results carry their views as VIEW_BYTES_V1); `native` - the
product's default (no hook): the frame is ticked by the extension and its answers stay in Rust (TICK_ANSWERS_KEPT_V1). A kept answer is labelled
with the run's decal offset, so a press whose arrays are built at an offset states that offset, as the live drag does (`envelope_width_live`:
`decal_offset=offset`); the reference's presses state none, as before. Without the extension's tick the native route is skipped by name; a test
that injects into the reference's Python (which the native tick does not call) names why in its module's `REFERENCE_ROUTE_ONLY` and is collected on
the reference's route alone (`reference_route_only`): no native variant exists to skip, and a strict run (`CFTUV_NATIVE_STRICT`) fails a skip.
"""

from __future__ import annotations

import contextlib
import os

import pytest

ROUTES = ("reference", "native")
#: TICK_BYTES_NORMALIZED_V1: the counters of the path of computation, not of the answer (`tools/native_tick_gate.TICK_BYTES_NORMALIZED`).
NORMALIZED_COUNTER_PREFIXES = ("EXACT_WORK_",)


def skip_without_tick() -> None:
    """The native route needs the extension's tick: without it the route is skipped by name."""

    from cftuv import envelope_tick_domain as shim

    if not shim.tick_available():
        pytest.skip(f"the native route of the drag tick needs the extension's tick (TICK_DOMAIN_SCHEMA {shim.TICK_DOMAIN_SCHEMA})")


@contextlib.contextmanager
def route_environment(route: str):
    """The environment of `route` for a fixture wider than one test (no `monkeypatch` there): the hook `0` on the reference's route, none on the
    native one (skipped without the extension's tick); the variable as it was afterwards."""

    from cftuv.envelope_kernel_backend import TICK_DOMAIN_ENVIRONMENT

    if route != "reference":
        skip_without_tick()
    held = os.environ.pop(TICK_DOMAIN_ENVIRONMENT, None)
    if route == "reference":
        os.environ[TICK_DOMAIN_ENVIRONMENT] = "0"
    try:
        yield
    finally:
        os.environ.pop(TICK_DOMAIN_ENVIRONMENT, None)
        if held is not None:
            os.environ[TICK_DOMAIN_ENVIRONMENT] = held


def use_route(request, monkeypatch, offset: float):
    """Sets the route `request.param` for one test; returns the decal offset its presses state (`None` on the reference's route, `offset` on the
    native one).

    On the native route the arrays and the composite a test builds from its results without naming their frame are built under the frame their
    kept answers state (`stated_frame`: the laws of the press that ticked them, which the product names from the run, `finish_live_run`); every
    answer is still checked against it and against one frame id (TICK_ANSWER_STALE_NAMED_V1). The test module's own bindings of
    `build_mesh_arrays` and `compose_sample` are wrapped too."""

    from cftuv import envelope_production_mesh as production_mesh
    from cftuv import envelope_width_composite as composite
    from cftuv.envelope_kernel_backend import TICK_DOMAIN_ENVIRONMENT

    if request.param == "reference":
        monkeypatch.setenv(TICK_DOMAIN_ENVIRONMENT, "0")
        return None
    assert request.node.originalname not in getattr(request.module, "REFERENCE_ROUTE_ONLY", {}), "a reference-only test is not collected natively"
    monkeypatch.delenv(TICK_DOMAIN_ENVIRONMENT, raising=False)
    skip_without_tick()
    build, compose = production_mesh.build_mesh_arrays, composite.compose_sample

    def build_mesh_arrays(results, offset, *, frame=None, **kwargs):
        return build(results, offset, frame=stated_frame(results) if frame is None else frame, **kwargs)

    def compose_sample(displayed, model, results, *, frame=None, **kwargs):
        return compose(displayed, model, results, frame=stated_frame(results) if frame is None else frame, **kwargs)

    for owner, name, original, wrapped in ((production_mesh, "build_mesh_arrays", build, build_mesh_arrays), (composite, "compose_sample", compose, compose_sample)):
        monkeypatch.setattr(owner, name, wrapped)
        if getattr(request.module, name, None) is original:
            monkeypatch.setattr(request.module, name, wrapped)
    return offset


def reference_route_only(namespace: dict) -> None:
    """Collects the tests a module names in its `REFERENCE_ROUTE_ONLY` on the reference's route alone: the route fixture `_tick_route` is parametrized
    for them with that route (a test's own parametrization takes precedence over the fixture's params). Called at the end of the module."""

    for name, why in namespace["REFERENCE_ROUTE_ONLY"].items():
        assert why and callable(namespace.get(name)), f"REFERENCE_ROUTE_ONLY names a test the module does not define: {name}"
        pytest.mark.parametrize("_tick_route", ["reference"], indirect=True)(namespace[name])


def stated_frame(results):
    """The frame the kept tick answers of `results` state (`TickAnswerV1.laws` of the first; `None` - no kept answer: views alone need no frame)."""

    from cftuv import envelope_tick_domain as shim

    for result in results:
        answer = shim.tick_entry(result) if getattr(result, "is_materialized", False) else None
        if answer is not None:
            return tuple(answer.laws)
    return None


def answer_counters(counters, native: bool) -> tuple:
    """The counters of an answer as the route's acceptance compares them: on the native route without the path-of-computation counters."""

    return tuple(item for item in counters if not (native and str(item[0]).startswith(NORMALIZED_COUNTER_PREFIXES)))
