"""The direct Blender build can ship without the diagnostic worker package."""

import hashlib
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from cftuv import envelope_worker_python as transport
from cftuv.envelope_debug_profile import EnvelopeDebugProfileBuilderV1
from cftuv.envelope_debug_session import EnvelopeDebugSessionController, shutdown_domain_pool
from cftuv.envelope_kernel_backend import DEFAULT_POOL_WORKERS
from cftuv.envelope_queue_export import build_queue_scene, queue_timing_text


@pytest.fixture
def standalone(tmp_path, monkeypatch):
    transport.transport_available.cache_clear()
    assert transport.transport_available()
    monkeypatch.setattr(transport, "__file__", str(tmp_path / "envelope_worker_python.py"))
    for filename in transport.TRANSPORT_MODULES:
        monkeypatch.setitem(sys.modules, f"{transport.__package__}.{Path(filename).stem}", None)
    transport.transport_available.cache_clear()
    try:
        yield tmp_path
    finally:
        transport.transport_available.cache_clear()


@pytest.mark.parametrize("absent", transport.TRANSPORT_MODULES)
def test_incomplete_overlay_is_unavailable_until_restarted(standalone, absent):
    for name in transport.TRANSPORT_MODULES:
        if name != absent:
            (standalone / name).touch()
    assert not transport.transport_available()
    assert transport.reference_refusal("") == ""
    assert transport.reference_refusal("NATIVE_SESSION_UNAVAILABLE") == "NATIVE_SESSION_UNAVAILABLE"
    for reason in ("REFERENCE_REQUESTED", "RESIDENT_DISABLED"):
        assert transport.reference_refusal(reason) == f"DIAGNOSTIC_TRANSPORT_UNAVAILABLE: {reason}"
    layout = Mock()
    transport.draw_worker_python_row(layout)
    layout.label.assert_called_once()
    layout.prop.assert_not_called()

    (standalone / absent).touch()
    assert not transport.transport_available()
    transport.transport_available.cache_clear()
    assert transport.transport_available()
    assert transport.reference_refusal("NATIVE_SESSION_UNAVAILABLE") == ""
    assert transport.reference_refusal("REFERENCE_REQUESTED") == ""


def test_release_requires_the_matching_transport_bytes(standalone):
    sources = {name: f"# {name}\r\n".encode() for name in transport.TRANSPORT_MODULES}
    for name, data in sources.items():
        (standalone / name).write_bytes(data)
    stamp = standalone / "_transport_sha256.txt"
    expected = hashlib.sha256(b"".join(hashlib.sha256(sources[k]).digest() for k in sorted(sources)))
    stamp.write_bytes((expected.hexdigest() + "\n").encode("ascii"))
    assert transport.transport_available()
    name = "envelope_domain_pool.py"
    (standalone / name).write_bytes(sources[name].replace(b"\r\n", b"\n"))
    transport.transport_available.cache_clear()
    assert not transport.transport_available()
    (standalone / name).write_bytes(sources[name])
    stamp.write_bytes(b"damaged")
    transport.transport_available.cache_clear()
    assert not transport.transport_available()
    assert transport.reference_refusal("NATIVE_SESSION_UNAVAILABLE") == "NATIVE_SESSION_UNAVAILABLE"


@pytest.mark.parametrize("engine, workers, expected", [
    ("LEGACY", DEFAULT_POOL_WORKERS, "RESOLVED"),
    ("QUEUE", 0, "QUEUE_RESOLVED"),
    ("QUEUE", 1, "QUEUE_RESOLVED"),
    ("QUEUE", max(2, DEFAULT_POOL_WORKERS), "QUEUE_RESOLVED"),
])
def test_standalone_debug_and_slider(standalone, engine, workers, expected, capsys):
    from envelope_fixture_bundles import planar_quad_bundle

    controller = EnvelopeDebugSessionController()
    profile = EnvelopeDebugProfileBuilderV1("quad", engine)
    try:
        evaluation = controller.evaluate_staged(
            planar_quad_bundle(), frozenset({1}), 0.25, profile=profile,
            source_object_key="obj", source_data_key="mesh", density="1",
            engine=engine, workers=workers,
        )
        receipt, = evaluation.receipts
        assert receipt.stage.value == expected
        assert controller.slider_coverage_pool(workers, profile) is None
        if engine == "QUEUE":
            text = queue_timing_text(build_queue_scene(evaluation.queue_domains), profile.snapshot())
            assert ("pool unavailable, ran sequentially" in text) == (workers >= 2)
        assert ("DIAGNOSTIC_TRANSPORT_UNAVAILABLE" in capsys.readouterr().out) == (engine == "QUEUE" and workers >= 2)
    finally:
        controller.clear()
        shutdown_domain_pool()


def test_reference_api_without_transport_declines_before_touching_the_controller(standalone):
    from cftuv.envelope_production_export import run_production

    with pytest.raises(RuntimeError, match="DIAGNOSTIC_TRANSPORT_UNAVAILABLE"):
        run_production(None, None, (), .25, source_object_key=1, source_data_key=2, density=1, domain_pool=None)


def test_only_the_reference_width_path_requires_transport(standalone, monkeypatch):
    from cftuv import envelope_width_live as live
    from cftuv.envelope_alpha_preview import PreviewUnavailable

    record = SimpleNamespace(analysis_bundle=SimpleNamespace(contours=()))
    monkeypatch.setattr(live, "_checked_objects", lambda *_: (record, None, None))
    job = object()
    monkeypatch.setattr(live, "_resident_job", lambda *_: job)
    request = SimpleNamespace(alpha=0.25, payload=object())
    assert live._begin(object(), request) is job
    del record.analysis_bundle.contours
    with pytest.raises(PreviewUnavailable, match="DIAGNOSTIC_TRANSPORT_UNAVAILABLE"):
        live._begin(object(), request)
