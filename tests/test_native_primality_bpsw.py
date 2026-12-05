"""PRIMALITY_BPSW_V1: the native primality of the canonicalization (`cftuv-canon/src/factor.rs::is_prime`) is Baillie-PSW: the twelve fixed bases of the
oracle's `_is_prime`, then an unpriced strong Lucas test. Every number the fixed bases decide correctly costs and answers the same as the oracle; a strong
pseudoprime to all twelve bases (the smallest is psi_12 = 318665857834031151167461, below the 3.3e24 the oracle's docstring promises) is composite
natively, where the oracle calls it prime.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT / "kernel" / "src",):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

try:
    import cftuv_native
except ModuleNotFoundError as error:
    if error.name != "cftuv_native":
        raise
    cftuv_native = None

needs_native = pytest.mark.skipif(cftuv_native is None or getattr(cftuv_native, "STATION_RADICALS_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано")

#: The smallest strong pseudoprimes to the first twelve and thirteen prime bases (Jiang and Deng; Sorenson and Webster): both fool `_is_prime`.
PSEUDOPRIMES = ((399_165_290_221, 798_330_580_441), (1_287_836_182_261, 2_575_672_364_521))


def _price(function, value):
    from cftuv_envelope.exact_sqrt_sum import ExactWorkBudgetModeV1, ExactWorkBudgetV1, isolated_factorization_memory

    budget = ExactWorkBudgetV1(mode=ExactWorkBudgetModeV1.BOUNDED, cap=10**12, stage="TEST")
    with isolated_factorization_memory():
        answer = function(value, budget)
    return answer, budget.spent_by_article()


@needs_native
def test_numbers_the_fixed_bases_decide_cost_and_answer_the_same():
    from cftuv_envelope.exact_sqrt_sum import prime_support

    for value in (2 * 3 * 5 * 7 * 11 * 13, 1_000_000_007, 1_000_003 * 999_983, 2**61 - 1, (2**61 - 1) * 1_000_003, 3_215_031_751, 2**89 - 1):
        assert _price(cftuv_native.prime_support, value) == _price(prime_support, value), value


@needs_native
def test_a_strong_pseudoprime_to_the_twelve_bases_is_composite_natively():
    from cftuv_envelope.exact_sqrt_sum import prime_support

    for factors in PSEUDOPRIMES:
        value = factors[0] * factors[1]
        native, _price_native = _price(cftuv_native.prime_support, value)
        oracle, _price_oracle = _price(prime_support, value)
        assert tuple(native) == factors
        # the oracle's fixed bases are fooled: the divergence is the oracle's defect, and this test names it
        assert tuple(oracle) == (value,)
