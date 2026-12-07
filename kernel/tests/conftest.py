from __future__ import annotations

import os
from pathlib import Path

# PIN_REFERENCE_CERTIFIED_V1: the product checks the native pins by one digest of the whole reference; the kernel tests (as CI) check every pin exactly and
# move reference functions on purpose (`ORACLE_MOVED`). Set before anything imports the extension; a value given from outside is respected.
os.environ.setdefault("CFTUV_NATIVE_PINS", "exact")

import pytest  # noqa: E402

from cftuv_envelope.exact_sqrt_sum import set_canonical_audit  # noqa: E402
from ec0_adapter import load_projection  # noqa: E402
from kernel_test_paths import installed_kernel_guard  # noqa: E402
from kernel_test_tiers import strict_tier, tier_switches  # noqa: E402


_WHEEL_GUARD = installed_kernel_guard() if os.environ.get("CFTUV_TEST_REQUIRE_WHEEL") == "1" else None


def pytest_sessionstart(session):
    if _WHEEL_GUARD is not None:
        _WHEEL_GUARD.check()


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_call(item):
    # До удаления monkeypatch: подмена источника импорта не должна исчезнуть вместе с фикстурой.
    yield
    if _WHEEL_GUARD is not None:
        _WHEEL_GUARD.check()


@pytest.hookimpl(trylast=True)
def pytest_runtest_teardown(item, nextitem):
    if _WHEEL_GUARD is not None:
        _WHEEL_GUARD.check()

# TEST_TIERS_V1 (`kernel_test_tiers.py`): строгий уровень (CI до слияния: `CFTUV_STRICT_TESTS=1` или `CI`) гоняет набор с полным
# аудитом каноники сумм корней (каждая величина машины времён проверяется на бесквадратность независимо от памяти канонизации:
# без аудита `times_are_equal` и `compare_times == 0` расходятся на неканоническом входе молча) и с самопроверкой детерминизма
# замыкания пакета (второй проход замыкания на тех же входах обязан дать то же множество контактов и ту же подпись,
# `symbolic_superlevel_coordinator`). Локальный прогон по умолчанию — уровень продукта: обе проверки выключены, как в продукте.
# Отдельные переключатели (`CFTUV_CANONICAL_AUDIT`, `CFTUV_SYMBOLIC_REPLAY_CHECK`) сильнее уровня; тест, которому нужен путь
# продукта, по-прежнему снимает самопроверку явно (`monkeypatch.delenv`).
_AUDIT, _REPLAY = tier_switches()
set_canonical_audit(_AUDIT)
if _REPLAY is not None:
    os.environ.setdefault("CFTUV_SYMBOLIC_REPLAY_CHECK", _REPLAY)

# `CFTUV_SYMBOLIC_BACKEND=SYMPY|SHADOW|NATIVE_EXACT` гоняет ВЕСЬ набор ядра под выбранным символьным
# бэкендом (SHADOW с политикой RAISE: любое расхождение значений роняет тест, на котором случилось).
# Без переменной действует умолчание `DEFAULT_BACKEND` = `NATIVE_EXACT` (`reference/symbolic_backend.py`).
_SYMBOLIC_BACKEND = os.environ.get("CFTUV_SYMBOLIC_BACKEND", "")
if _SYMBOLIC_BACKEND:
    from cftuv_envelope.reference import symbolic_backend as _symbolic_backend

    _symbolic_backend.set_backend_mode(_symbolic_backend.SymbolicBackendV1(_SYMBOLIC_BACKEND))


def pytest_report_header(config):
    return f"TEST_TIER {'STRICT' if strict_tier() else 'PRODUCT'} canonical_audit={_AUDIT} replay_check={os.environ.get('CFTUV_SYMBOLIC_REPLAY_CHECK', '')!r}"


def pytest_sessionfinish(session, exitstatus):
    """Под выбранным бэкендом сессия печатает свод счётчиков: сколько сверено и чем решено."""

    if _WHEEL_GUARD is not None:
        _WHEEL_GUARD.check()
        print(f"\nKERNEL_WHEEL_ORIGIN_OK checks={_WHEEL_GUARD.checks} path_resolutions={_WHEEL_GUARD.path_resolutions}")
    if not _SYMBOLIC_BACKEND:
        return
    from cftuv_envelope.reference import planar_types

    counts = dict(sorted(_symbolic_backend.BACKEND_COUNTS.items()))
    print(
        f"\nSYMBOLIC_BACKEND_SUMMARY {_SYMBOLIC_BACKEND} "
        f"text_differences={len(planar_types.TEXT_DIFFERENCES)} {counts}"
    )
    for legacy, native in planar_types.SINGLE_TERM_TEXT_DIFFERENCES[:4]:
        print(f"SINGLE_TERM_TEXT_DIFFERENCE legacy={legacy[:300]} native={native[:300]}")


@pytest.fixture(autouse=True)
def _fresh_developable_chart_memory():
    """Память построителя карты развёртки (по входам) не переживает тест: он подменяет внутренности построителя."""

    from cftuv_envelope._band_chart import clear_band_chart_memory
    from cftuv_envelope._developable import clear_developable_chart_memory

    clear_developable_chart_memory()
    clear_band_chart_memory()
    yield


@pytest.fixture(autouse=True)
def _fresh_clip_memo():
    """Память стадии резки (по содержимому входа) не переживает тест: тесты, подсматривающие за стадией, видят её запуск."""

    from cftuv_envelope.materialize.clip_memo import MEMO

    MEMO.clear()
    MEMO.reset_stats()
    yield


@pytest.fixture(autouse=True)
def _fresh_materialize_memo():
    """Память alpha-независимой работы материализатора (в подготовке) не переживает тест: подготовки лежат в общих кэшах фикстур."""

    from cftuv_envelope.materialize.memo import clear_live_memos

    clear_live_memos()
    yield


FIXTURE_ROOT = Path(__file__).resolve().parents[1] / "fixtures" / "session_a_v5"
CASE_PATHS = tuple(sorted((FIXTURE_ROOT / "cases").glob("*.json")))


@pytest.fixture(scope="session")
def fixture_root() -> Path:
    return FIXTURE_ROOT


@pytest.fixture(scope="session")
def projections():
    return tuple(load_projection(path) for path in CASE_PATHS)

