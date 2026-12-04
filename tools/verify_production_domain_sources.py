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
from decimal import Decimal, localcontext
from fractions import Fraction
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
    yield from profile_cases()


def profile_cases():
    from cftuv_envelope import IntervalEndpointKind
    from cftuv_envelope._canonical_angle import (
        CANONICAL_RESTORATION_ARTIST_ERROR,
        PI_RATIONAL_UPPER_BOUND,
    )
    from reference_factories import angular_snapshot
    from test_corner_density_zero_miter import _case, _density_zero
    from test_corner_join import _density_request
    from test_density_selection_policy import _narrow_high_angle_snapshot

    snapshot, legacy = _narrow_high_angle_snapshot()
    for density in range(5):
        request = (
            _density_zero(legacy) if density == 0 else _density_request(legacy, density)
        )
        yield f"profile_high_d{density}", snapshot, request, None, "EXACT"
    yield "profile_half_exact", *_case(90, density=2), None, "EXACT"
    snapshot, request = _case(90.2, density=2, bounds=("0.5", "0.503"))
    (angle,) = snapshot.reflex_angle_certificates
    measure = angle.measure_payload
    yield (
        "profile_half_closed_overlap",
        snapshot,
        request,
        None,
        "ANGULAR_PROFILE_SELECTION_UNCERTAIN",
    )
    opened = replace(
        measure,
        reflex_excess_over_pi=replace(
            measure.reflex_excess_over_pi, lower_kind=IntervalEndpointKind.OPEN
        ),
        phi_over_pi=replace(measure.phi_over_pi, lower_kind=IntervalEndpointKind.OPEN),
    )
    yield (
        "profile_half_open",
        replace(
            snapshot,
            reflex_angle_certificates=frozenset(
                {replace(angle, measure_payload=opened)}
            ),
        ),
        request,
        None,
        "EXACT",
    )
    # The tolerance boundary has a nonterminating decimal expansion. Check the
    # two adjacent finite input values bracketing the exact rational threshold.
    edge = Fraction(1, 2) + CANONICAL_RESTORATION_ARTIST_ERROR / PI_RATIONAL_UPPER_BOUND
    scale = 10**18
    below = edge.numerator * scale // edge.denominator
    for name, integer in (("inside", below), ("outside", below + 1)):
        with localcontext() as ctx:
            ctx.prec = 30
            point = Decimal(integer).scaleb(-18)
        yield (
            f"profile_tolerance_{name}",
            *_case(90.099, density=2, bounds=("0.50054", str(point))),
            None,
            "EXACT",
        )
    snapshot, selected = _case(60, density=1, bounds=("0.32", "0.35"))
    _, legacy = angular_snapshot(1)
    yield (
        "profile_min_k_ambiguous",
        snapshot,
        replace(legacy, selected_chain_use_ids=selected.selected_chain_use_ids),
        None,
        "ANGULAR_PROFILE_SELECTION_UNCERTAIN",
    )
    yield (
        "profile_density_ambiguous",
        *_case(151, density=4, bounds=("0.82", "0.90")),
        None,
        "ANGULAR_PROFILE_SELECTION_UNCERTAIN",
    )


def check(name, snapshot, request, domain, expected, core):
    from cftuv_envelope.reference import compile as compiler
    from cftuv_envelope.reference import source_plan_reference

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
                patch.object(module, helper, side_effect=AssertionError(helper))
            )
            for module, helper in (
                (source_plan_reference, "python_domain_selection"),
                (source_plan_reference, "python_source_graph"),
                (compiler, "_resolve_angular_profile_selection"),
            )
        ]
        probe = stack.enter_context(
            patch.object(core, "compile_domain_sources_v1", wraps=raw)
        )
        ledger = stack.enter_context(entered_backend("NATIVE"))
        actual = compiler.compile_reference_envelopes(snapshot, request, domain)
        assert probe.call_count == 1, (
            name,
            "native extension call count",
            probe.call_count,
        )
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
        if name.startswith("profile_"):
            (selection,) = actual.compilation.profile_selection_certificates
            expected_hidden = (
                int(name[-1]) + 1
                if name.startswith("profile_high_d")
                else 2
                if name in ("profile_half_open", "profile_tolerance_outside")
                else 1
            )
            assert selection.resolved_hidden_edge_count == expected_hidden
            restorations = len(actual.compilation.canonical_angle_restorations)
            assert restorations == int(name == "profile_tolerance_inside")
            row.update(
                selection_law=selection.selection_law.value,
                hidden_count=expected_hidden,
                restorations=restorations,
            )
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


def check_profile_authority(core):
    from cftuv_envelope._canonical_angle import (
        CANONICAL_RESTORATION_ARTIST_ERROR,
        PI_RATIONAL_UPPER_BOUND,
    )
    from cftuv_envelope.reference import compile_reference_envelopes
    from reference_factories import angular_snapshot

    from cftuv.envelope_kernel_backend import entered_backend

    original = core.compile_domain_sources_v1

    def mark_uncertain(raw):
        plan = json.loads(original(raw))
        (corner,) = plan["corners"]
        assert corner["profile"] is not None
        corner["profile"] = None
        return json.dumps(plan).encode()

    with (
        entered_backend("NATIVE"),
        patch.object(
            core, "compile_domain_sources_v1", side_effect=mark_uncertain
        ) as probe,
    ):
        result = compile_reference_envelopes(*angular_snapshot(1))
    assert probe.call_count == 1
    assert (
        result.compilation is None
        and result.outcome.value == "ANGULAR_PROFILE_SELECTION_UNCERTAIN"
    ), result.outcome
    # Decimal snapshots can only approach this nonterminating rational limit.
    # The native facts ABI also admits the exact value; test equality there.
    facts = json.loads(probe.call_args.args[0])
    (corner,) = facts["corners"]
    limit = (
        Fraction(1, 2) + CANONICAL_RESTORATION_ARTIST_ERROR / PI_RATIONAL_UPPER_BOUND
    )
    for excess, included in ((limit, True), (limit + Fraction(1, 10**36), False)):
        point = [str(excess.numerator), str(excess.denominator)]
        corner["angle"].update(
            lower=point, upper=point, lower_kind="CLOSED", upper_kind="CLOSED"
        )
        response = json.loads(original(json.dumps(facts).encode()))
        restoration = response["corners"][0]["profile"]["canonical_restoration"]
        assert (restoration is not None) == included
        if included:
            n, d = restoration["deviation_upper_bound_radians"]
            assert Fraction(int(n), int(d)) == CANONICAL_RESTORATION_ARTIST_ERROR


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
    for name, verify in (
        ("native_interface_consumed", check_native_authority),
        ("native_profile_consumed", check_profile_authority),
    ):
        try:
            verify(core)
            report[name] = True
        except Exception as exc:  # noqa: BLE001 - include this gate in the same receipt.
            report[name] = f"{type(exc).__name__}: {exc}"
    print(json.dumps(report, indent=2))
    return int(
        report["native_interface_consumed"] is not True
        or report["native_profile_consumed"] is not True
        or any("error" in row for row in report["checks"])
    )


if __name__ == "__main__":
    raise SystemExit(main())
