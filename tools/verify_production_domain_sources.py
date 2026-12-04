"""Compare complete domain source plans through the public compiler in each master mode."""

from __future__ import annotations

import argparse
import hashlib
import inspect
import json
import sys
from collections import Counter
from contextlib import ExitStack
from dataclasses import fields, replace
from pathlib import Path
from unittest.mock import patch

from verify_production_domain_topology import (
    ROOT,
    field_cases,
    neighboring_cases,
    shape_cases,
)


def cases():
    from cftuv_envelope import (
        JunctionRelationKind,
        LocalVector3V1,
        OwnerSectorId,
        PatchDomainId,
    )
    from reference_factories import (
        angular_snapshot,
        junction_snapshot,
        physical_seam_snapshot,
    )
    from test_corner_join import _snapshot as soft_bend_snapshot

    for name, snapshot, request in (
        *field_cases(),
        *shape_cases(),
        *neighboring_cases(),
    ):
        yield name, snapshot, request, None, "EXACT"
    yield "soft_bend_join", *soft_bend_snapshot(), None, "EXACT"
    for kind in (
        JunctionRelationKind.T,
        JunctionRelationKind.X,
        JunctionRelationKind.Y,
    ):
        yield f"junction_{kind.value}", *junction_snapshot(kind), None, "EXACT"
    for count in (0, 1, 2):
        yield f"angular_{count}", *angular_snapshot(count), None, "EXACT"
    snapshot, request, domains = physical_seam_snapshot(cross_junction=True)
    for domain in domains:
        yield f"shared_request_{domain.value}", snapshot, request, domain, "EXACT"
    for name, domain in (
        ("omitted_domain", None),
        ("absent_domain", PatchDomainId("absent")),
    ):
        yield (
            name,
            snapshot,
            request,
            domain,
            "REFERENCE_PATCH_DOMAIN_SELECTION_REQUIRED",
        )
    snapshot, request = angular_snapshot(1)
    (domain,) = snapshot.patch_domains
    sector = min(domain.sectors, key=lambda item: item.owner_sector_id.value)
    extra = replace(sector, owner_sector_id=OwnerSectorId("extra-sector"))
    snapshot = replace(
        snapshot,
        patch_domains=frozenset({replace(domain, sectors=domain.sectors | {extra})}),
    )
    yield (
        "multiple_owner_sectors",
        snapshot,
        request,
        None,
        "REFERENCE_MULTISECTOR_CHAIN_USE_UNSUPPORTED",
    )
    (frame,) = snapshot.surface_metric_descriptors
    bad_frame = replace(frame, axis_u=LocalVector3V1(2, 0, 0))
    yield (
        "invalid_frame_before_multisector",
        replace(snapshot, surface_metric_descriptors=frozenset({bad_frame})),
        request,
        None,
        "REFERENCE_PLANAR_FRAME_CERTIFICATE_MISMATCH",
    )


def check(name, snapshot, request, domain, expected, core):
    from cftuv_envelope.reference import compile as compiler

    from cftuv.envelope_kernel_backend import entered_backend

    with (
        entered_backend("PYTHON"),
        patch.object(
            core,
            "compile_domain_sources_v1",
            side_effect=AssertionError("Python called Rust source compiler"),
        ) as forbidden,
    ):
        oracle = compiler.compile_reference_envelopes(snapshot, request, domain)
        forbidden.assert_not_called()
    assert oracle.outcome.value == expected, (name, oracle.outcome, oracle.diagnostics)
    raw = core.compile_domain_sources_v1
    assert inspect.isbuiltin(raw), (
        "source compiler is not a compiled extension function"
    )
    with ExitStack() as stack:
        guards = [
            stack.enter_context(
                patch.object(compiler, helper, side_effect=AssertionError(helper))
            )
            for helper in ("_python_domain_selection", "_python_source_graph")
        ]
        probe = stack.enter_context(
            patch.object(core, "compile_domain_sources_v1", wraps=raw)
        )
        ledger = stack.enter_context(entered_backend("NATIVE"))
        actual = compiler.compile_reference_envelopes(snapshot, request, domain)
        assert probe.call_count > 0, (name, "native extension was bypassed")
        assert ledger.record().domain_plan_native_calls == probe.call_count
        for guard in guards:
            guard.assert_not_called()
    assert (actual.outcome, actual.diagnostics) == (
        oracle.outcome,
        oracle.diagnostics,
    ), (actual.outcome, actual.diagnostics, oracle.outcome, oracle.diagnostics)
    row = {"case": name, "outcome": expected, "native_calls": probe.call_count}
    if oracle.compilation is None:
        assert actual.compilation is None
    else:
        assert type(actual.compilation) is type(oracle.compilation)
        for field in fields(oracle.compilation):
            assert getattr(actual.compilation, field.name) == getattr(
                oracle.compilation, field.name
            ), (name, "compiled field differs", field.name)
        specs = Counter(
            type(spec).__name__ for spec in actual.compilation.envelope_specs
        )
        if name == "soft_bend_join":
            (treatment,) = actual.compilation.corner_treatments
            assert treatment.treatment.value == "CORNER_JOIN_CONTINUATION"
        row.update(
            specs=dict(sorted(specs.items())),
            components=len(actual.compilation.front_components),
        )
    return row


def check_native_authority(core):
    """Pass a distinguishable Rust interface set through the actual public compiler."""
    from cftuv_envelope.reference import compile_reference_envelopes
    from reference_factories import angular_snapshot

    from cftuv.envelope_kernel_backend import entered_backend

    marker = "gate-only-native-interface"

    def add_marker(raw):
        plan = json.loads(original(raw))
        plan["fronts"][0]["interfaces"].append(marker)
        return json.dumps(plan).encode("utf-8")

    original = core.compile_domain_sources_v1
    snapshot, request = angular_snapshot(1)
    with (
        entered_backend("NATIVE"),
        patch.object(
            core, "compile_domain_sources_v1", side_effect=add_marker
        ) as probe,
    ):
        result = compile_reference_envelopes(snapshot, request)
    assert result.compilation is not None, result.diagnostics
    assert probe.call_count == 1
    assert any(
        any(i.value == marker for i in getattr(spec, "terminal_interface_spec_ids", ()))
        for spec in result.compilation.envelope_specs
    ), "public plan discarded the compiled interface list"


def main():
    if not __debug__:
        raise RuntimeError("Run with assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native-root", type=Path, required=True)
    args = parser.parse_args()
    native = args.native_root.resolve()
    sys.path[:0] = [
        str(native),
        str(ROOT),
        str(ROOT / "kernel/src"),
        str(ROOT / "kernel/tests"),
    ]
    from cftuv_envelope import backend

    module, reason = backend._native()
    assert module is not None, reason
    core = module._core
    binary = Path(core.__file__).resolve()
    assert binary.parent == native / "cftuv_native", binary
    report = {
        "binary": str(binary),
        "sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
        "checks": [],
    }
    for args in cases():
        try:
            row = check(*args, core)
        except Exception as exc:  # noqa: BLE001 - keep all fixture failures in the report.
            row = {"case": args[0], "error": f"{type(exc).__name__}: {exc}"}
        report["checks"].append(row)
    try:
        check_native_authority(core)
        report["native_interface_consumed"] = True
    except Exception as exc:  # noqa: BLE001 - include this gate in the same receipt.
        report["native_interface_consumed"] = f"{type(exc).__name__}: {exc}"
    print(json.dumps(report, indent=2))
    return int(
        report["native_interface_consumed"] is not True
        or any("error" in row for row in report["checks"])
    )


if __name__ == "__main__":
    raise SystemExit(main())
