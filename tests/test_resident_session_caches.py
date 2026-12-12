"""Only the Python conveyor needs the debug session's domain caches."""

import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock

from cftuv import envelope_debug_session as debug, envelope_resident as resident


_CACHES = {
    "_source_state_by_object", "_analysis_bundle_cache", "_topology_export_cache",
    "_patch_metric_cache", "_domain_geometry_cache", "_compiled_envelope_cache",
    "_conveyor_preparation_cache", "_band_chart_cap", "_production_result_cache",
    "_stage_inputs_memo", "_scan_memo", "_snapshot_issues", "_content_bindings",
    "_cache_build_counts", "_content_store",
}


def test_resident_publish_and_reset_do_not_construct_python_caches(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("unexpected Python cache allocation")

    for name in ("ScanMemoV1", "StageInputsMemoV1", "IdentityHeldDict", "ContentStoreV1"):
        monkeypatch.setattr(debug, name, forbidden)
    controller = debug.EnvelopeDebugSessionController()
    engine = NS(native=NS(generation=3), release=Mock())
    resident.publish(controller, NS(seed=NS(engine=engine)))
    assert controller.width_engine is engine
    assert _CACHES.isdisjoint(vars(controller))
    controller._invalidate_revision_scoped()
    controller.clear()
    engine.release.assert_called_once_with()
    assert _CACHES.isdisjoint(vars(controller))
    assert controller._preparation_blobs is None


def test_revision_keeps_content_and_clears_only_allocated_caches_in_place():
    controller = debug.EnvelopeDebugSessionController()
    cache = controller._conveyor_preparation_cache
    assert _CACHES.intersection(vars(controller)) == {"_conveyor_preparation_cache"}
    store = controller.content_store
    scan = controller.scan_memo
    inputs = controller.stage_inputs_memo
    prepared = object()
    cache[("first",)] = prepared
    store.register_preparation("key", prepared, object())
    controller._invalidate_revision_scoped()
    assert controller._conveyor_preparation_cache is cache and not cache.holds(prepared)
    assert controller.scan_memo is scan and controller.stage_inputs_memo is inputs
    assert controller.content_store is store and store.holds(prepared)
    controller.clear()
    assert len(store) == 0
    assert _CACHES.intersection(vars(controller)) == {
        "_conveyor_preparation_cache", "_content_store", "_scan_memo", "_stage_inputs_memo",
    }


def test_blob_cleanup_does_not_construct_missing_store_or_preparation_cache():
    controller = debug.EnvelopeDebugSessionController()
    controller._preparation_blobs = blobs = Mock()
    controller._invalidate_revision_scoped()
    blobs.clear.assert_called_once_with()
    assert _CACHES.isdisjoint(vars(controller))
    prepared = object()
    controller.content_store.register_preparation("key", prepared, object())
    controller.clear()
    blobs.discard.assert_called_once_with(prepared)
    assert _CACHES.intersection(vars(controller)) == {"_content_store"}


def test_shutdown_stops_only_the_already_loaded_pool(monkeypatch):
    module = f"{debug.__package__}.envelope_domain_pool"
    monkeypatch.delitem(sys.modules, module, raising=False)
    debug.shutdown_domain_pool()
    assert module not in sys.modules
    shutdown = Mock()
    monkeypatch.setitem(sys.modules, module, NS(shutdown_domain_pool=shutdown))
    debug.shutdown_domain_pool()
    shutdown.assert_called_once_with()
