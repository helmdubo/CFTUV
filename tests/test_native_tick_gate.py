"""`tools/native_tick_gate.py compare` сверяет проекцию продукта (NATIVE_PATH_PRODUCT_CONTRACT_V1) и не проходит пусто.

Вид - SEMANTIC_DECAL_EQUIVALENCE_V1 (другой порядок вершин проходит, сдвинутая вершина и другая нормаль смещения - нет); интервал и сертификат здравы
(шире эталона - провал, уже - только под именем решения); отказ по ресурсу - провал без `--allow-resource`; сторона-натив, у которой тик отказал на всех
ширинах, - провал; файлы чужой схемы, смешанных колёс и одного колеса при `--cross-wheel` не сверяются.
"""

from __future__ import annotations

import json
import struct
import sys
import zipfile
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
for entry in (ROOT, ROOT / "kernel" / "src"):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

from cftuv.envelope_production_view import DomainViewV1, structure_token  # noqa: E402
from cftuv.envelope_tick_buffers import _TEXT_FIELDS, decode_tick_buffers, encode_tick_buffers  # noqa: E402
from cftuv.envelope_production_weld import DomainVerticesV1  # noqa: E402
from cftuv.envelope_view_bytes import encode_view  # noqa: E402
from tools import native_tick_gate as gate  # noqa: E402

UP = (0.0, 0.0, 1.0)
SQUARE = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 1.0, 0.0), (0.0, 1.0, 0.0))


def _view(positions=SQUARE, normals=None, order=(0, 1, 2, 3)) -> bytes:
    """A unit square of two triangles; `order` renumbers the vertices (the same product), `positions` / `normals` move them (another product)."""

    where = {old: new for new, old in enumerate(order)}
    points = tuple(positions[old] for old in order)
    shifts = tuple((normals or (UP,) * 4)[old] for old in order)
    refs = tuple(("location:src:1" if old == 1 else None) for old in order)
    rings = ((0, 1, 2), (0, 2, 3))
    faces = tuple(tuple(where[v] for v in face) for face in rings)
    vertices = DomainVerticesV1(7, points, shifts, refs, (), faces)
    uvs = tuple(SQUARE[v][:2] for face in rings for v in face)
    view = DomainViewV1(None, vertices, faces, uvs, (0, 0), (), (("boundary:OPEN:y", ("a", "b")),), "rev-1")
    return encode_view(view, structure_token(view))


CERT = {
    "law": "AFFINE_DRAG_CERTIFICATE_V1", "alpha": "1/40", "scale": "7", "markers": [], "approximate": [],
    "slopes": [0.5.hex()] * 12, "loop_slopes": [], "limits": [0.03.hex()] * 4, "floors": [0.02.hex()] * 4,
}
INTERVAL = ["CERTIFIED", 0.02.hex(), 0.03.hex()]


def _text(value: str) -> bytes:
    data = value.encode("utf-8")
    return struct.pack("<I", len(data)) + data


def _reals(values) -> bytes:
    return struct.pack("<I", len(values)) + b"".join(struct.pack("<d", value) for value in values)


def _certificate(memo="MISS", limits=(0.5,), slopes=(0.25, 0.0, 1.0)) -> bytes:
    """The certificate part of TICK_BUFFERS_V1 (`_CERTIFICATE`): law, alpha, scale, markers, detail, counts, slopes, counters, approximate, rate, memo, limits, floors."""

    data = b"".join(_text(item) for item in ("AFFINE_DRAG_CERTIFICATE_V1", "1", "50", "1024")) + struct.pack("<I", 0) + _text("")
    data += struct.pack("<qq", 1, 0) + _reals(slopes) + _reals(()) + struct.pack("<I", 0) + struct.pack("<I", 0) + struct.pack("<d", 0.0)
    return data + _text(memo) + _reals(limits) + _reals((-1.0,) * len(limits))


def _tick(*, detail="", step_path="FULL", clip_memo="MISS", counters=(("EXACT_WORK_SPENT", 5), ("MATERIALIZE_DOMAIN_REGIONS", 2)), diagnostics=(), certificate=None) -> bytes:
    """TICK_BUFFERS_V1 bytes of a refused domain (outcome, the texts in `_TEXT_FIELDS` order, counters, diagnostics; no interval or view), with the certificate
    bytes `certificate` when given."""

    texts = {"outcome": "COVERAGE_IS_NOT_EXACT", "detail": detail, "step_path": step_path, "clip_memo": clip_memo}
    data = struct.pack("<4sHH", b"CFTK", 1, 0 if certificate is None else 2) + b"".join(_text(texts.get(name, "")) for name in _TEXT_FIELDS)
    data += struct.pack("<I", len(counters)) + b"".join(_text(name) + struct.pack("<q", value) for name, value in counters)
    data += struct.pack("<I", len(diagnostics)) + b"".join(_text(item) for item in diagnostics)
    return data if certificate is None else data + certificate


def _width(label="cold", outcome="MATERIALIZED", view=None, interval=INTERVAL, cert=CERT, backend="REFERENCE", tick=None) -> dict:
    materialized = outcome == "MATERIALIZED"
    return {
        "label": label, "outcome": outcome, "backend": backend, "view_bytes": (view or _view()) if materialized else None,
        "interval": interval if materialized else None, "cert_value": cert if materialized else None, "tick": _tick() if tick is None else tick,
    }


def _write(path: Path, wheel: str, widths, *, mode="reference", schema=gate.SCHEMA, extra=(), offset=None) -> str:
    records = [{"schema": schema, "domain": "patch:1/domain:0", "mode": mode, "wheel": wheel, "widths": []}, *extra]
    if offset is not None:
        records[0]["offset"] = offset
    with zipfile.ZipFile(gate.side_path(str(path)), "w") as archive:
        for index, width in enumerate(widths):
            entry = {key: width[key] for key in ("label", "outcome", "backend", "interval")}
            entry.update(view=None, token=None, cert=None)
            if width["view_bytes"] is not None:
                entry["view"] = gate._digest(width["view_bytes"])
                archive.writestr(f"0/{index}/view", width["view_bytes"])
            if width["cert_value"] is not None:
                data = gate._canonical(width["cert_value"])
                entry["cert"] = gate._digest(data)
                archive.writestr(f"0/{index}/cert", data)
            if width["tick"]:
                entry["tick"] = gate._digest(gate.normalized_tick_bytes(width["tick"]))
                archive.writestr(f"0/{index}/tick", width["tick"])
            records[0]["widths"].append(entry)
    path.write_text("".join(json.dumps(record) + "\n" for record in records), encoding="utf-8")
    return str(path)


def _pair(tmp_path, first, second, *, mode="reference", wheels=("wheel-a", "wheel-b")):
    return _write(tmp_path / "a.jsonl", wheels[0], first), _write(tmp_path / "b.jsonl", wheels[1], second, mode=mode)


def _summary(capsys) -> dict:
    return json.loads(capsys.readouterr().out.splitlines()[0])


def test_equal_runs_of_two_wheels_pass(tmp_path, capsys):
    a, b = _pair(tmp_path, [_width()], [_width()])

    assert gate.compare([a, b, "--cross-wheel"]) == 0
    assert _summary(capsys)["verdicts"] == {"certificate EQUAL": 1, "interval EQUAL": 1, "view EQUAL": 1}


def test_a_renumbered_view_is_equivalent(tmp_path, capsys):
    a, b = _pair(tmp_path, [_width()], [_width(view=_view(order=(2, 0, 3, 1)))])

    assert gate.compare([a, b]) == 0
    assert _summary(capsys)["verdicts"]["view EQUIVALENT"] == 1


def test_a_moved_vertex_is_a_geometry_error(tmp_path, capsys):
    moved = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.25), (1.0, 1.0, 0.0), (0.0, 1.0, 0.0))
    a, b = _pair(tmp_path, [_width()], [_width(view=_view(positions=moved))])

    assert gate.compare([a, b]) == 1
    assert "VIEW_GEOMETRY_ERROR" in capsys.readouterr().out


def test_another_offset_normal_is_a_geometry_error(tmp_path, capsys):
    tilted = (UP, (0.0, 0.6, 0.8), UP, UP)
    a, b = _pair(tmp_path, [_width()], [_width(view=_view(normals=tilted))])

    assert gate.compare([a, b]) == 1
    assert "offset normal differs" in capsys.readouterr().out


def test_a_wider_interval_fails_and_a_narrower_one_needs_a_name(tmp_path):
    for wider in (["CERTIFIED", 0.01.hex(), 0.03.hex()], ["CERTIFIED", 0.02.hex(), None]):
        a, b = _pair(tmp_path, [_width()], [_width(interval=wider)])
        assert gate.compare([a, b]) == 1
        assert gate.compare([a, b, "--narrower-named", "NATIVE_PATH_PRODUCT_CONTRACT_V1"]) == 1
    narrower = ["CERTIFIED", 0.021.hex(), 0.03.hex()]
    a, b = _pair(tmp_path, [_width()], [_width(interval=narrower)])
    assert gate.compare([a, b]) == 1
    assert gate.compare([a, b, "--narrower-named", "NATIVE_PATH_PRODUCT_CONTRACT_V1"]) == 0
    assert gate.compare([a, b, "--narrower-named", "NO_SUCH_DECISION_V9"]) == 2


def test_a_certificate_must_keep_its_slopes_and_stay_inside_its_bounds(tmp_path, capsys):
    a, b = _pair(tmp_path, [_width()], [_width(cert={**CERT, "limits": [0.04.hex()] + [0.03.hex()] * 3})])
    assert gate.compare([a, b]) == 1
    assert "CERTIFICATE_WIDER" in capsys.readouterr().out
    a, b = _pair(tmp_path, [_width()], [_width(cert={**CERT, "slopes": [0.25.hex()] * 12})])
    assert gate.compare([a, b]) == 1
    assert "CERTIFICATE_DIFFERS" in capsys.readouterr().out
    a, b = _pair(tmp_path, [_width()], [_width(cert={**CERT, "floors": [0.025.hex()] + [0.02.hex()] * 3})])
    assert gate.compare([a, b]) == 1
    assert gate.compare([a, b, "--narrower-named", "NATIVE_PATH_PRODUCT_CONTRACT_V1"]) == 0


def test_another_outcome_fails_and_a_resource_refusal_only_with_leave(tmp_path):
    a, b = _pair(tmp_path, [_width()], [_width(outcome="COVERAGE_IS_NOT_EXACT")])
    assert gate.compare([a, b]) == 1
    assert gate.compare([a, b, "--allow-resource"]) == 1
    a, b = _pair(tmp_path, [_width(), _width("x1.005")], [_width(), _width("x1.005", outcome="EXACT_WORK_BUDGET_EXHAUSTED")])
    assert gate.compare([a, b]) == 1
    assert gate.compare([a, b, "--allow-resource"]) == 0


def test_a_native_side_whose_tick_declined_every_width_fails(tmp_path, capsys):
    reason = "DECLINED:UNSUPPORTED:UV_ANOTHER_LAW_V1"
    a, b = _pair(tmp_path, [_width(), _width("x1.005")], [_width(backend=reason), _width("x1.005", backend=reason)], mode="native")

    assert gate.compare([a, b]) == 1
    out = capsys.readouterr().out
    assert "TICK_DECLINES" in out and "every width declined" in out
    a, b = _pair(tmp_path, [_width(), _width("x1.005")], [_width(backend="NATIVE"), _width("x1.005", backend="NATIVE")], mode="native")
    assert gate.compare([a, b]) == 0


def test_no_materialized_width_fails(tmp_path):
    refused = [_width(outcome="COVERAGE_IS_NOT_EXACT")]
    a, b = _pair(tmp_path, refused, refused)

    assert gate.compare([a, b]) == 1


def test_runs_that_cannot_be_compared_are_refused(tmp_path):
    a, b = _pair(tmp_path, [_width()], [_width()], wheels=("wheel-a", "wheel-a"))
    with pytest.raises(SystemExit, match="both runs come from the wheel"):
        gate.compare([a, b, "--cross-wheel"])
    assert gate.compare([a, b]) == 0
    other = {"schema": gate.SCHEMA, "domain": "patch:2/domain:0", "mode": "reference", "wheel": "wheel-c", "widths": []}
    mixed = _write(tmp_path / "mixed.jsonl", "wheel-a", [_width()], extra=(other,))
    with pytest.raises(SystemExit, match="mixes wheels"):
        gate.compare([mixed, b])
    old = _write(tmp_path / "old.jsonl", "wheel-a", [_width()], schema=None)
    with pytest.raises(SystemExit, match="not a tick-gate.v2 run"):
        gate.compare([old, b])


def test_fewer_than_two_paths_is_a_usage_error(tmp_path):
    assert gate.compare([]) == 2
    assert gate.compare([_write(tmp_path / "a.jsonl", "wheel-a", [_width()])]) == 2


def test_native_mode_needs_a_wheel_with_the_tick(tmp_path, monkeypatch):
    from cftuv import envelope_tick_domain as shim

    monkeypatch.setattr(shim, "tick_available", lambda: False)
    assert gate.run(["tasks.xz", "--out", str(tmp_path / "x.jsonl"), "--mode", "native"]) == 2


def test_a_domain_that_changes_its_backend_between_widths_fails(tmp_path, capsys):
    reason = "DECLINED:INTERNAL:a defect"
    a, b = _pair(tmp_path, [_width(), _width("x1.005")], [_width(backend="NATIVE"), _width("x1.005", backend=reason)], mode="native")

    assert gate.compare([a, b]) == 1
    assert "TICK_BACKEND_FLIPPED" in capsys.readouterr().out
    a, b = _pair(tmp_path, [_width(), _width("x1.005")], [_width(backend="NATIVE"), _width("x1.005", backend="NATIVE")], mode="native")
    assert gate.compare([a, b]) == 0


def test_a_named_transition_at_a_width_is_one_way_and_reported(tmp_path, capsys):
    """TICK_DOMAIN_NATIVE_V1: a decline that depends on the width leaves the tick for good, named `AT_WIDTH:`; it is reported, not a flip."""

    moved = "DECLINED:AT_WIDTH:UNSUPPORTED:RESOLVE_ALPHAS:DEFER: a contact with a non-positive side"
    labels = ("cold", "x1.005", "x1.01")
    reference = [_width(label) for label in labels]
    a, b = _pair(tmp_path, reference, [_width("cold", backend="NATIVE"), _width("x1.005", backend=moved), _width("x1.01", backend=moved)], mode="native")
    assert gate.compare([a, b]) == 0
    out = capsys.readouterr().out
    assert "TICK_TRANSITIONS_AT_WIDTH" in out and "TICK_BACKEND_FLIPPED" not in out
    assert '"DECLINED:AT_WIDTH:UNSUPPORTED:RESOLVE_ALPHAS:DEFER": 1' in out
    for path in ([moved, "NATIVE", "NATIVE"], ["NATIVE", moved, "NATIVE"], ["NATIVE", "DECLINED:UNSUPPORTED:NOT_PORTED:SURFACE_LIFT", moved]):
        a, b = _pair(tmp_path, reference, [_width(label, backend=backend) for label, backend in zip(labels, path)], mode="native")
        assert gate.compare([a, b]) == 1, path
        assert "TICK_BACKEND_FLIPPED" in capsys.readouterr().out


def test_the_path_of_a_domain_across_widths():
    native, sticky, run = "NATIVE", "DECLINED:UNSUPPORTED:NOT_PORTED:SURFACE_LIFT", "DECLINED:RUN:ALPHA: 0 is not positive"
    moved = "DECLINED:AT_WIDTH:UNSUPPORTED:NOT_PORTED:SURFACE_LIFT"
    assert gate.backend_path([]) == gate.backend_path([native, native]) == gate.backend_path([sticky, sticky]) == ""
    assert gate.backend_path([native, run, native]) == gate.backend_path([run, sticky]) == ""  # a decline of the run is off the path
    assert gate.backend_path([native, moved, moved]) == gate.backend_path([native, run, moved]) == gate.TRANSITION
    for path in ([sticky, native], [native, sticky], [native, moved, native], [moved, native]):
        assert gate.backend_path(path) == gate.FLIPPED, path


def test_the_drag_history_revisits_widths_and_starts_a_fresh_history_on_an_arrival():
    """TICK_GATE_DRAG_HISTORY_V1: after the widths of a domain the same width again, CERTIFICATE_LIMIT + 1 widths elsewhere and a return; on a
    fresh memory three ticks on an arrival (the end of the cold width's certified interval) and the cold width. The fresh widths are a path of
    their own (a fresh side of the tick)."""

    from cftuv_envelope.materialize.step import CERTIFICATE_LIMIT, TEMPLATE_ATTEMPT_LIMIT

    plain = gate.widths_of("0.25", "domain")
    dragged = gate.widths_of("0.25", "domain", drag=True)
    assert dragged[: len(plain)] == plain
    extra = dragged[len(plain):]
    assert extra[0] == ("d:again", plain[-1][1]) and extra[-1] == ("d:return", "0.25050")
    assert len(gate.DRAG_FAR_FACTORS) == CERTIFICATE_LIMIT + 1 and gate.DRAG_ARRIVAL_TICKS == TEMPLATE_ATTEMPT_LIMIT
    assert [width for _, width in extra[1:-1]] == ["0.125", "0.175", "0.400", "0.550"]
    interval = SimpleNamespace(status="CERTIFIED", low=0.2, high=0.30000000000000004)
    assert gate.arrival_of(SimpleNamespace(alpha_interval=interval)) == "0.30000000000000004"
    assert gate.arrival_of(SimpleNamespace(alpha_interval=SimpleNamespace(status="CERTIFIED", low=0.2, high=None))) == "0.2"
    assert gate.arrival_of(SimpleNamespace(alpha_interval=SimpleNamespace(status="AT_EVENT", low=0.2, high=0.2))) is None
    assert gate.arrival_of(SimpleNamespace(alpha_interval=None)) is None
    fresh = gate.fresh_widths("0.3", "0.25")
    assert [label for label, _ in fresh] == ["fresh:arrive1", "fresh:arrive2", "fresh:arrive3", "fresh:normal"]
    assert [width for _, width in fresh] == ["0.3", "0.3", "0.3", "0.25"]
    sticky = "DECLINED:UNSUPPORTED:NOT_PORTED:SURFACE_LIFT"
    widths = [{"label": "cold", "backend": sticky}, {"label": "d:again", "backend": sticky}, {"label": "fresh:arrive1", "backend": "NATIVE"}]
    assert [[item["backend"] for item in segment] for segment in gate.history_segments(widths)] == [[sticky, sticky], ["NATIVE"]]


def test_the_offset_history_moves_the_offset_with_the_width_on_a_fresh_history_of_its_own(tmp_path, capsys):
    """TICK_GATE_OFFSET_HISTORY_V1: the gate holds one offset per run, so the slots that read the request's offset never saw it move. The history
    changes the offset along with the width on one preparation and one tick side; it returns to the reference offset, reaches both sides of the
    opposition judge's switch and the law's upper limit, and is a path of its own (like the fresh history)."""

    steps = gate.offset_history_widths("0.25")
    assert [label for label, _, _ in steps] == [f"mix:{index}" for index in range(len(gate.OFFSET_HISTORY))]
    offsets = [offset for _, _, offset in steps]
    assert offsets[0] == "" and {"0.0071", "0.0072", "0.5", "0.0001"} <= set(offsets) and len(set(offsets)) > 8
    assert all(Fraction(offset) <= Fraction(1, 2) for offset in offsets if offset)  # lawful: the run never declines on the offset
    assert steps[1][1] == "0.2525" and len({width for _, width, _ in steps}) > 4  # the width moves too
    sticky = "DECLINED:UNSUPPORTED:NOT_PORTED:CERTIFICATE"
    widths = [{"label": "cold", "backend": sticky}, {"label": "fresh:arrive1", "backend": "NATIVE"}, {"label": "mix:0", "backend": "NATIVE"},
              {"label": "mix:1", "backend": "NATIVE"}]
    assert [[item["label"] for item in segment] for segment in gate.history_segments(widths)] == [["cold"], ["fresh:arrive1"], ["mix:0", "mix:1"]]
    labels = ("cold", "fresh:arrive1", "mix:0", "mix:1")
    reference = [_width(label) for label in labels]
    a, b = _pair(tmp_path, reference, [_width(label, backend=backend) for label, backend in zip(labels, (sticky, "NATIVE", "NATIVE", "NATIVE"))], mode="native")
    assert gate.compare([a, b]) == 0
    a, b = _pair(tmp_path, reference, [_width(label, backend=backend) for label, backend in zip(labels, (sticky, "NATIVE", "NATIVE", sticky))], mode="native")
    assert gate.compare([a, b]) == 1  # a domain that leaves the tick inside the offset history, unnamed, fails as it does anywhere
    assert "TICK_BACKEND_FLIPPED" in capsys.readouterr().out


def test_a_fresh_history_is_its_own_path_of_the_domain(tmp_path, capsys):
    sticky = "DECLINED:UNSUPPORTED:NOT_PORTED:CERTIFICATE"
    labels = ("cold", "d:again", "fresh:arrive1", "fresh:normal")
    reference = [_width(label) for label in labels]
    a, b = _pair(tmp_path, reference, [_width(label, backend=backend) for label, backend in zip(labels, (sticky, sticky, "NATIVE", "NATIVE"))], mode="native")
    assert gate.compare([a, b]) == 0
    assert "TICK_BACKEND_FLIPPED" not in capsys.readouterr().out
    a, b = _pair(tmp_path, reference, [_width(label, backend=backend) for label, backend in zip(labels, ("NATIVE", "NATIVE", sticky, "NATIVE"))], mode="native")
    assert gate.compare([a, b]) == 1
    assert "TICK_BACKEND_FLIPPED" in capsys.readouterr().out


def _names_certificate_widths(node) -> bool:
    """`<x>.vertex_limit_widths`, `<x>.vertex_floor_widths`, the field names as texts or keywords, or the preview model's names of them."""

    import ast

    fields = {"vertex_limit_widths", "vertex_floor_widths"}
    return (
        isinstance(node, ast.Attribute) and node.attr in fields
        or isinstance(node, ast.Constant) and node.value in fields
        or isinstance(node, ast.keyword) and node.arg in fields
        or isinstance(node, ast.Name) and node.id in {"KERNEL_LIMIT_FIELD", "KERNEL_FLOOR_FIELD"}
    )


def test_no_host_code_hashes_or_compares_the_widths_of_a_certificate():
    """TICK_CERTIFICATE_WIDTHS_HISTORY_V1: the widths of a drag certificate (`vertex_limit_widths`, `vertex_floor_widths`) may differ in the last ulp
    between two histories of a domain (the tick's and a reference's, or two pool workers'). The host only encodes (`envelope_tick_buffers`), decodes
    (`envelope_tick_domain`), carries (`envelope_content_store`) and clamps by them (`envelope_width_preview_model`): no comparison and no hash reads
    them, so no key, digest or decision depends on which history computed a certificate."""

    import ast

    readers = {}
    for path in sorted((ROOT / "cftuv").glob("*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        judged = set()
        for node in ast.walk(tree):
            hashing = isinstance(node, ast.Call) and any(word in ast.unparse(node.func).lower() for word in ("hash", "digest", "sha", "blake", "update"))
            if isinstance(node, ast.Compare) or hashing:
                judged.update(id(inner) for inner in ast.walk(node))
        for node in ast.walk(tree):
            if _names_certificate_widths(node):
                readers.setdefault(path.name, []).append(id(node) in judged)
    assert set(readers) == {"envelope_content_store.py", "envelope_tick_buffers.py", "envelope_tick_domain.py", "envelope_width_preview_model.py"}, readers
    assert not any(judged for found in readers.values() for judged in found), readers


def test_runs_of_other_decal_offsets_are_not_compared(tmp_path):
    a = _write(tmp_path / "a.jsonl", "wheel-a", [_width()], offset="1/200")
    b = _write(tmp_path / "b.jsonl", "wheel-b", [_width()])
    with pytest.raises(SystemExit, match="other decal offsets"):
        gate.compare([a, b])
    b = _write(tmp_path / "b.jsonl", "wheel-b", [_width()], offset="1/200")
    assert gate.compare([a, b]) == 0


def test_interval_soundness_cases():
    ref = ["CERTIFIED", 0.02.hex(), 0.03.hex()]
    assert gate.interval_verdict(ref, ref) == gate.EQUAL
    assert gate.interval_verdict(ref, None) == gate.NARROWER
    assert gate.interval_verdict(None, ref) == gate.WIDER
    assert gate.interval_verdict(ref, ["NOT_CERTIFIED", 0.02.hex(), 0.03.hex()]) == gate.DIFFERS
    assert gate.interval_verdict(["CERTIFIED", 0.02.hex(), None], ref) == gate.NARROWER


def test_a_repeated_label_keeps_each_width_apart(tmp_path, capsys):
    moved = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.25), (1.0, 1.0, 0.0), (0.0, 1.0, 0.0))
    a, b = _pair(tmp_path, [_width("s0.873"), _width("s0.873")], [_width("s0.873"), _width("s0.873", view=_view(positions=moved))])

    assert gate.compare([a, b]) == 1
    assert "VIEW_GEOMETRY_ERROR" in capsys.readouterr().out

def test_the_tick_bytes_normalize_only_the_named_fields():
    """TICK_BYTES_NORMALIZED_V1: the list is a constant of the gate; the path texts and the exact-work counters are blanked, nothing else."""

    assert gate.TICK_BYTES_NORMALIZED == {"texts": ("step_path", "clip_memo"), "certificate_texts": ("memo",), "counter_prefixes": ("EXACT_WORK_",)}
    assert set(gate.TICK_BYTES_NORMALIZED["texts"]) <= set(_TEXT_FIELDS)
    base = _tick()
    assert encode_tick_buffers(decode_tick_buffers(base, 1, "patch:1/domain:0")) == base  # the helper writes the codec's layout
    free = _tick(step_path="REBASED", clip_memo="HIT", counters=(("EXACT_WORK_SPENT", 9), ("EXACT_WORK_GCD_OPERATIONS", 3), ("MATERIALIZE_DOMAIN_REGIONS", 2)))
    assert gate.normalized_tick_bytes(free) == gate.normalized_tick_bytes(base) and gate.tick_bytes_difference(base, free) == ""
    for other, section in (
        (_tick(detail="x"), "detail"), (_tick(counters=(("EXACT_WORK_SPENT", 5), ("MATERIALIZE_DOMAIN_REGIONS", 3))), "counters"),
        (_tick(diagnostics=("NOTE",)), "diagnostics"), (base + b"\0", "tail"),
    ):
        assert gate.normalized_tick_bytes(other) != gate.normalized_tick_bytes(base)
        assert gate.tick_bytes_difference(base, other) == section
    assert gate.tick_bytes_difference(base, base[:-2]).startswith("unreadable")


def test_the_certificate_bytes_normalize_only_the_label_of_the_slope_memory():
    """TICK_BYTES_NORMALIZED_V1, PARAMETRIC_SLOPE_MEMO_V1: `certificate.memo` is a label of the run (a cache hit or miss of the slopes), blanked like `clip_memo`;
    the numbers of the certificate, its limits and floors stay byte for byte."""

    base = _tick(certificate=_certificate())
    names = [name for name, _ in gate.tick_sections(base)]
    assert names[-3:] == ["certificate", "certificate.memo", "certificate.widths"]
    for label in ("HIT", "PARTIAL", "NOT_REACHED", "OFF"):
        assert gate.tick_bytes_difference(base, _tick(certificate=_certificate(memo=label))) == ""
    assert gate.tick_bytes_difference(base, _tick(certificate=_certificate(slopes=(0.25, 0.0, 2.0)))) == "certificate"
    assert gate.tick_bytes_difference(base, _tick(certificate=_certificate(limits=(0.75,)))) == "certificate.widths"
    assert gate.tick_bytes_difference(base, _tick()) == "head"  # the flag of the certificate


def _reads_certificate_memo(node) -> bool:
    """`<certificate>.memo` (an owner named `certificate` or `parametric`) or `getattr(..., "memo", ...)`."""

    import ast

    if isinstance(node, ast.Attribute) and node.attr == "memo":
        owner = ast.unparse(node.value)
        return "certificate" in owner or "parametric" in owner
    return (
        isinstance(node, ast.Call) and ast.unparse(node.func) == "getattr" and len(node.args) >= 2
        and isinstance(node.args[1], ast.Constant) and node.args[1].value == "memo"
    )


def test_no_host_consumer_branches_on_the_label_of_the_slope_memory():
    """PARAMETRIC_SLOPE_MEMO_V1 under TICK_BYTES_NORMALIZED_V1: the host only counts (`envelope_frame_tally`: the run's tally, RUN_TALLY_NATIVE_V1), encodes (`envelope_tick_buffers`) and carries
    (`envelope_content_store`) a certificate's `memo`; no test of an `if`, a loop, a comparison or a match reads it. The tick writes labels of `parametric.MEMO_LABELS`
    only (`MEMO_LABELS_WRITTEN` of `native/cftuv-tick/src/certificate.rs`, read from the source: no extension needed)."""

    import ast
    import re

    readers = {}
    for path in sorted((ROOT / "cftuv").glob("*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        tested = set()
        for node in ast.walk(tree):
            tests = []
            if isinstance(node, (ast.If, ast.While, ast.IfExp, ast.Assert)):
                tests.append(node.test)
            elif isinstance(node, ast.comprehension):
                tests.extend(node.ifs)
            elif isinstance(node, ast.Match):
                tests.append(node.subject)
            elif isinstance(node, ast.Compare):
                tests.append(node)
            for test in tests:
                tested.update(id(inner) for inner in ast.walk(test))
        for node in ast.walk(tree):
            if _reads_certificate_memo(node):
                readers.setdefault(path.name, []).append(id(node) in tested)
    assert set(readers) == {"envelope_frame_tally.py", "envelope_tick_buffers.py", "envelope_content_store.py"}, readers
    assert not any(branch for found in readers.values() for branch in found), readers

    from cftuv_envelope.materialize.parametric import MEMO_LABELS

    source = (ROOT / "native" / "cftuv-tick" / "src" / "certificate.rs").read_text(encoding="utf-8")
    constants = dict(re.findall(r'pub const (MEMO_[A-Z_]+): &str = "([A-Z_]+)";', source))
    written = re.search(r"pub const MEMO_LABELS_WRITTEN: \[&str; \d+\] = \[([A-Z_, ]+)\];", source)
    assert written is not None
    labels = {constants[name.strip()] for name in written.group(1).split(",")}
    assert labels and labels <= set(MEMO_LABELS) and not labels & {"HIT", "PARTIAL"}


def test_an_answered_width_is_byte_equal_but_for_the_normalized_fields(tmp_path, capsys):
    reference = [_width(), _width("x1.005")]
    free = _tick(step_path="REBASED", counters=(("EXACT_WORK_SPENT", 1), ("MATERIALIZE_DOMAIN_REGIONS", 2)))
    a, b = _pair(tmp_path, reference, [_width(backend="NATIVE", tick=free), _width("x1.005", backend="NATIVE")], mode="native")
    assert gate.compare([a, b]) == 0
    assert _summary(capsys)["verdicts"]["tick bytes EQUAL"] == 2
    a, b = _pair(tmp_path, reference, [_width(backend="NATIVE"), _width("x1.005", backend="NATIVE", tick=_tick(detail="moved"))], mode="native")
    assert gate.compare([a, b]) == 1
    assert '"TICK_BYTES_DIFFER", "first at detail"' in capsys.readouterr().out
    a, b = _pair(tmp_path, [_width(tick=b""), _width("x1.005")], [_width(backend="NATIVE"), _width("x1.005", backend="NATIVE")], mode="native")
    assert gate.compare([a, b]) == 1
    assert "TICK_BYTES_UNVERIFIED" in capsys.readouterr().out

def test_the_gate_compares_the_reference_with_the_tick_whatever_the_product_orders():
    """TICK_DOMAIN_NATIVE_DEFAULT_V1: the product ticks natively by default, so the gate never asks the product's route (`tick_route`, the hook
    `CFTUV_TICK_DOMAIN`, `parent_tick`, `tick_frame`): its reference side calls `produce_domain` itself, its native side asks the tick through
    `ticked` with its own side - after the flip it still compares the reference with the tick, never the tick with itself."""

    source = (ROOT / "tools" / "native_tick_gate.py").read_text(encoding="utf-8")
    for name in ("tick_route", "parent_tick", "tick_frame", "TICK_DOMAIN_ENV", "CFTUV_TICK_DOMAIN", "tick_domain_order"):
        assert name not in source, name
    assert "return task_module.produce_domain(" in source and "result, backend = reference(), REFERENCE" in source
    assert "result, backend = ticked(" in source