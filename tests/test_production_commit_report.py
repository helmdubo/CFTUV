from types import SimpleNamespace

from cftuv.envelope_production_report import production_timing_text, receipt_console_lines


def _run(*, cold=False, refresh="COMMIT", **counters):
    profile = SimpleNamespace(
        counters=tuple(
            SimpleNamespace(patch_domain_id=None, name=name, value=value)
            for name, value in counters.items()
        ),
        stage_totals={},
    )
    return SimpleNamespace(
        profile=profile, cold=cold, refresh=refresh, wall_seconds=0.5, counter=counters.get,
        results=(), kernel_backend="NATIVE", skeleton_backend=None, embedding_backend=None, density_backend=None,
    )


def test_commit_panel_and_receipt_count_answers_fallbacks_and_retries():
    run = _run(
        TICK_COMMIT_ANSWERED=12,
        TICK_COMMIT_DECLINED_UNSUPPORTED_LIFT_LAW=2,
        TICK_COMMIT_DECLINED_INPUT_COMMIT_RESULT=1,
        TICK_SNAP_RETRY_TICK_COMMIT_ANSWERED=1,
        TICK_SNAP_RETRY_TICK_COMMIT_DECLINED_INPUT_COMMIT_RESULT=2,
    )
    timing = production_timing_text(run)
    assert " | COMMIT native route: 12 answered, 3 to the regular full path" in timing
    assert " | snap retry COMMIT native route: 1 answered, 2 to the regular full path" in timing
    assert "drag tick" not in timing
    assert "materialize 12" not in timing
    receipt = SimpleNamespace(domains=(), skipped=(), warnings=())
    assert receipt_console_lines(receipt, run.results, profile=run.profile) == [
        "[CFTUV][Production] COMMIT native route: 12 answered, 3 to the regular full path (INPUT_COMMIT_RESULT x1, UNSUPPORTED_LIFT_LAW x2)",
        "[CFTUV][Production] snap retry COMMIT native route: 1 answered, 2 to the regular full path (INPUT_COMMIT_RESULT x2)",
        "[CFTUV][Production] MATERIALIZED 0 / refused 0",
    ]


def test_cold_and_lean_reports_keep_their_existing_routes():
    from cftuv.envelope_production_result import REFRESH_LEAN

    cold = _run(cold=True)
    lean = _run(refresh=REFRESH_LEAN, TICK_DOMAIN_ANSWERED=5, TICK_COMMIT_ANSWERED=0)
    receipt = SimpleNamespace(domains=(), skipped=(), warnings=())
    for run in (cold, lean):
        assert "COMMIT native route" not in production_timing_text(run)
        assert receipt_console_lines(receipt, run.results, profile=run.profile) == receipt_console_lines(receipt, run.results)
    assert " | drag tick NATIVE 5 answered, 0 to the reference" in production_timing_text(lean)
