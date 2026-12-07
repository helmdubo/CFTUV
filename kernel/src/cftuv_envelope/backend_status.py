"""Запись статуса нативного ядра (`backend.native_status()`): статус каждой операции, номер и отпечаток колеса, дрейф эталона и режим проверки пинов.

NATIVE_STATUS_SPLIT_V1: вынесено из `backend.py` (бюджет строк модуля); `backend` реэкспортирует `NativeStatusV1` и `UNAVAILABLE`. Модуль не импортирует ничего из ядра.
"""

from __future__ import annotations

from dataclasses import dataclass, field

#: Статус операции нативного ядра, когда `cftuv_native` не импортируется.
UNAVAILABLE = "unavailable"


@dataclass(frozen=True, slots=True)
class NativeStatusV1:
    """Статус нативных операций: `available`, `stale(<файлы>)`, `unsupported_python` либо `unavailable`.

    `version` — номер колеса (для панели), `build_id` — содержательный отпечаток сборки (`native_build_id()`, то, что входит в идентичность бэкенда).
    `skeleton` — статус третьей операции: колесо без ключа `skeleton` в `native_status()` (старое колесо) — именованный `unavailable`.
    `available` говорит о покрытии и резке (стадиях, которые продукт уже считает нативно); готовность скелета — `skeleton_available`.
    """

    coverage: str
    clip: str
    version: str = ""
    detail: str = ""
    build_id: str = ""
    skeleton: str = UNAVAILABLE
    embedding: str = UNAVAILABLE
    effective_alpha: str = UNAVAILABLE
    materialize_w1: str = UNAVAILABLE
    snapshot_check: str = UNAVAILABLE
    frame: str = UNAVAILABLE
    density: str = field(default=UNAVAILABLE, kw_only=True)
    angular: str = field(default=UNAVAILABLE, kw_only=True)
    chain_station: str = field(default=UNAVAILABLE, kw_only=True)
    domain_topology: str = field(default=UNAVAILABLE, kw_only=True)
    #: CONTRACT_PARITY_V1: the frozen Python reference of a Rust-product stage moved past its pin (`cftuv_native.pin.REFERENCE_DRIFT_KEY`): reported, the stage stays `available`; "" — no drift.
    reference_drift: str = field(default="", kw_only=True)
    #: PIN_REFERENCE_CERTIFIED_V1: how the pins were checked (`cftuv_native.pin.REFERENCE_KEY`): `available` - the whole-reference verdict (the product's fast path),
    #: `exact(<why>)` - every pin exactly, `unsupported_python`; `unavailable` - no extension, or a wheel older than the key.
    reference: str = field(default=UNAVAILABLE, kw_only=True)

    @property
    def available(self) -> bool:
        return self.coverage == "available" and self.clip == "available"

    @property
    def skeleton_available(self) -> bool:
        return self.skeleton == "available"

    @property
    def embedding_available(self) -> bool:
        return self.embedding == "available"

    @property
    def effective_alpha_available(self) -> bool:
        return self.effective_alpha == "available"

    @property
    def materialize_w1_available(self) -> bool:
        return self.materialize_w1 == "available"

    @property
    def snapshot_check_available(self) -> bool:
        return self.snapshot_check == "available"

    @property
    def frame_available(self) -> bool:
        return self.frame == "available"

    @property
    def density_available(self) -> bool:
        return self.density == "available"

    @property
    def angular_available(self) -> bool:
        return self.angular == "available"

    @property
    def domain_topology_available(self) -> bool:
        return self.domain_topology == "available"

    @property
    def chain_station_available(self) -> bool:
        return self.chain_station == "available"

    def as_record(self) -> dict:
        return {
            "angular": self.angular,
            "chain_station": self.chain_station,
            "domain_topology": self.domain_topology,
            "density": self.density,
            "snap_embedding": self.embedding,
            "effective_alpha": self.effective_alpha,
            "materialize_w1": self.materialize_w1,
            "snapshot_check": self.snapshot_check,
            "frame": self.frame,
            "coverage": self.coverage,
            "clip": self.clip,
            "skeleton": self.skeleton,
            "version": self.version,
            "detail": self.detail,
            "build_id": self.build_id,
            "reference_drift": self.reference_drift,
            "reference": self.reference,
        }
