"""Числовая граница R3: V2-лист, целые решающие пути, память одной транзакции."""

from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
CRATE = ROOT / "native" / "cftuv-density"


def test_density_depends_on_radical_v2_without_the_v1_runtime_stack():
    manifest = (CRATE / "Cargo.toml").read_text(encoding="utf-8")
    dependencies = re.search(r"^\[dependencies\]\s*$(.*?)(?=^\[|\Z)", manifest, re.MULTILINE | re.DOTALL).group(1)
    assert {line.strip() for line in dependencies.splitlines() if line.strip()} == {'cftuv-radical = { path = "../cftuv-radical" }'}
    workspace = (ROOT / "native" / "Cargo.toml").read_text(encoding="utf-8")
    assert '"cftuv-density"' in workspace


_PROFILE_MODULE = re.compile(r'#\[cfg\(feature = "profile"\)\]\s*mod enabled \{.*?\n\}\n', re.DOTALL)


def _without_the_profile_counters(path: Path, source: str) -> str:
    """Счётчики фазовых таймеров (`profile.rs`) — единственное процессное состояние крейта, и только под фичей `profile`."""

    if path.name != "profile.rs":
        return source
    module = _PROFILE_MODULE.search(source)
    assert module, path
    return source[: module.start()] + source[module.end() :]


def test_density_decisions_have_no_float_program_bridge_or_process_cache():
    sources = list((CRATE / "src").rglob("*.rs"))
    assert sources
    for path in sources:
        source = re.sub(r"//[^\n]*|/\*.*?\*/", "", path.read_text(encoding="utf-8"), flags=re.DOTALL)
        source = _without_the_profile_counters(path, source)
        assert not re.search(r"\bf(?:32|64)\b|\blibm\b|\bmpmath\b", source), path
        assert not re.search(r"cftuv_radical\s*::\s*program\b", source), path
        assert not re.search(r"(?m)^\s*(?:pub\s+)?static\s|\b(?:LazyLock|OnceLock)\b|thread_local!", source), path


def test_the_density_phase_timers_are_write_only_and_off_in_the_product_wheel():
    """DENSITY_CANONICAL_FAN_ONCE_PER_SPEC_V1: таймеры фаз — диагностика; решение их не читает, продуктовое колесо их не собирает."""

    features = re.search(r"^\[features\]\s*$(.*?)(?=^\[|\Z)", (CRATE / "Cargo.toml").read_text(encoding="utf-8"), re.MULTILINE | re.DOTALL)
    assert {line.split("=")[0].strip() for line in features.group(1).splitlines() if line.strip() and not line.strip().startswith("#")} == {"profile"}
    python = ROOT / "native" / "cftuv-python"
    manifest = (python / "Cargo.toml").read_text(encoding="utf-8")
    assert 'cftuv-density = { path = "../cftuv-density" }' in manifest
    assert 'density-profile = ["cftuv-density/profile"]' in manifest
    assert not re.search(r"(?m)^\s*default\s*=", manifest)
    assert "profile" not in re.search(r"(?ms)^\[tool\.maturin\]\s*$(.*?)(?=^\[|\Z)", (python / "pyproject.toml").read_text(encoding="utf-8")).group(1)
    for path in (CRATE / "src").rglob("*.rs"):
        if path.name != "profile.rs":
            assert not re.search(r"\bprofile\s*::\s*take\b", path.read_text(encoding="utf-8")), path
    binding = (python / "src" / "density.rs").read_text(encoding="utf-8")
    assert re.search(r'#\[cfg\(feature = "density-profile"\)\]\s*#\[pyfunction\]\s*pub fn density_phase_timings\b', binding)
    assert binding.count("profile::take") == 1


def test_density_transaction_owns_its_exact_memory():
    source = (CRATE / "src" / "transaction.rs").read_text(encoding="utf-8")
    assert "pub struct DensityTransaction" in source
    assert "HashMap" in source
    assert "signum(None)" in source
