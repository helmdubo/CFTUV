"""The CFTUV host and its saved decals remain usable without Scaffold."""

import sys

import pytest


def test_missing_scaffold_only_refuses_wall_cut(monkeypatch):
    from cftuv import envelope_wall_cut

    for name in tuple(sys.modules):
        if name.startswith("scaffold_core."):
            monkeypatch.delitem(sys.modules, name)
    monkeypatch.setitem(sys.modules, "scaffold_core", None)
    with pytest.raises(ValueError, match="WALL_CUT_SCAFFOLD_UNAVAILABLE"):
        envelope_wall_cut._scaffold()


def test_height_axis_fallback_is_visible_without_claiming_zero_error():
    from cftuv.envelope_wall_cut import layout_status

    assert layout_status(None) == ""
    status = layout_status(dict(mode="NEAREST", aligned=0, unsupported=2, max_error=0,
                                diagnostics=["HEIGHT_AXIS_AMBIGUOUS", "HEIGHT_NO_UPRIGHT_EDGE island:0"]))
    assert "WORLD" in status and "HEIGHT_AXIS_AMBIGUOUS" in status
    assert "0 aligned, 2 centered" in status and "offset" not in status


def test_rows_are_explicit_and_retain_the_reason_for_a_skipped_constraint(capsys):
    from types import SimpleNamespace
    from unittest.mock import Mock
    from cftuv.envelope_wall_cut import rows_status, solve_rows

    result = SimpleNamespace(row_diagnostics=("ROW_ALIGNED f7", "ROW_SKIPPED_CONFLICT f8", "ROW_ALREADY_ALIGNED f9"))
    api = SimpleNamespace(solve_quilts=Mock(return_value=(result, ("PLAN",))))
    pipeline = object()
    assert solve_rows(api, pipeline, enabled=False) == (result, None, ("PLAN",))
    api.solve_quilts.assert_called_once_with(pipeline, structural_rows=False)
    assert rows_status(None) == ""
    assert "No rows to adjust" in rows_status(())
    solved, notes, checks = solve_rows(api, pipeline, enabled=True)
    api.solve_quilts.assert_called_with(pipeline, structural_rows=True)
    assert checks == ("PLAN",)
    assert solved is result and "1 adjusted, 1 already straight, 1 skipped" in rows_status(notes)
    assert "ROW_SKIPPED_CONFLICT f8" in capsys.readouterr().out
