from __future__ import annotations

import importlib.util
import math
import os
import sys
import types
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

# Host tests also run individually in a clean checkout, before any test has loaded the kernel.
if str(ROOT / "kernel" / "src") not in sys.path:
    sys.path.insert(1, str(ROOT / "kernel" / "src"))

# SNAPSHOT_BYTE_CHECK_SAMPLED_V1: на кнопке продукта круг кодека над снапшотом идёт на выборке, а тесты (как CI и полевые ворота) проверяют каждый домен
# целиком. Значение, заданное снаружи (`sample` для проверки выборки), уважается.
os.environ.setdefault("CFTUV_SNAPSHOT_BYTE_CHECK", "all")

# PIN_REFERENCE_CERTIFIED_V1: the product checks the pins by ONE digest of the whole reference (`cftuv_native.pin.certified`); the tests (as CI) check every
# pin exactly - the digests of the mirrored functions, the density closure, the per-call guards - and many of them move a reference function on purpose.
# The tests of the fast path itself unset it (`monkeypatch.delenv`); a value given from outside is respected.
os.environ.setdefault("CFTUV_NATIVE_PINS", "exact")

# A source checkout can exercise Blender-free host behavior without building the
# extension. Tests of the product's native contract remove this explicit QA order.
if importlib.util.find_spec("cftuv_native") is None:
    os.environ.setdefault("CFTUV_DOMAIN_TOPOLOGY_BACKEND", "PYTHON")


if "mathutils" not in sys.modules:
    mathutils = types.ModuleType("mathutils")

    class Vector:
        def __init__(self, values=(0.0, 0.0, 0.0)):
            self._values = tuple(float(value) for value in values)

        def copy(self):
            return Vector(self._values)

        def __iter__(self):
            return iter(self._values)

        def __len__(self):
            return len(self._values)

        def __getitem__(self, index):
            return self._values[index]

        @property
        def x(self):
            return self._values[0] if len(self._values) > 0 else 0.0

        @property
        def y(self):
            return self._values[1] if len(self._values) > 1 else 0.0

        @property
        def z(self):
            return self._values[2] if len(self._values) > 2 else 0.0

        @property
        def length_squared(self):
            return sum(value * value for value in self._values)

        @property
        def length(self):
            return math.sqrt(self.length_squared)

        def dot(self, other):
            return sum(a * b for a, b in zip(self._values, other._values))

        def cross(self, other):
            ax, ay, az = self.x, self.y, self.z
            bx, by, bz = other.x, other.y, other.z
            return Vector((ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx))

        def normalized(self):
            if self.length <= 1e-12:
                return Vector(self._values)
            return Vector(tuple(value / self.length for value in self._values))

        def normalize(self):
            normalized = self.normalized()
            self._values = normalized._values
            return self

        def angle(self, other, fallback=0.0):
            denominator = max(self.length * other.length, 1e-12)
            if denominator <= 1e-12:
                return fallback
            cosine = max(-1.0, min(1.0, self.dot(other) / denominator))
            return math.acos(cosine)

        def lerp(self, other, factor):
            return self + (other - self) * float(factor)

        def __add__(self, other):
            size = max(len(self), len(other))
            return Vector(
                tuple(
                    (self._values[index] if index < len(self) else 0.0)
                    + (other._values[index] if index < len(other) else 0.0)
                    for index in range(size)
                )
            )

        def __sub__(self, other):
            size = max(len(self), len(other))
            return Vector(
                tuple(
                    (self._values[index] if index < len(self) else 0.0)
                    - (other._values[index] if index < len(other) else 0.0)
                    for index in range(size)
                )
            )

        def __mul__(self, scalar):
            return Vector(tuple(value * scalar for value in self._values))

        def __rmul__(self, scalar):
            return self.__mul__(scalar)

        def __truediv__(self, scalar):
            return Vector(tuple(value / scalar for value in self._values))

        def __repr__(self):
            return f"Vector({self._values!r})"

    class Quaternion:
        def __init__(self, axis=(0.0, 0.0, 1.0), angle=0.0):
            self.axis = Vector(axis)
            self.angle = float(angle)

        def copy(self):
            return Quaternion(self.axis, self.angle)

        def normalized(self):
            return self.copy()

        def __matmul__(self, other):
            return other.copy() if hasattr(other, "copy") else other

    mathutils.Vector = Vector
    mathutils.Quaternion = Quaternion
    sys.modules["mathutils"] = mathutils


if "bmesh" not in sys.modules:
    sys.modules["bmesh"] = types.ModuleType("bmesh")


if "bpy" not in sys.modules:
    sys.modules["bpy"] = types.ModuleType("bpy")




def pytest_configure(config):
    """Нативные ворота (строгий режим CI, уровень `native_field`) — плагин всех запусков: `tests/native_gate.py`; без `CFTUV_NATIVE_STRICT` он только называет снятый полевой уровень."""

    import native_gate

    if not config.pluginmanager.is_registered(native_gate):
        config.pluginmanager.register(native_gate, "cftuv-native-gate")


import os  # noqa: E402

import pytest  # noqa: E402


@pytest.fixture(autouse=True)
def _the_replay_check_of_the_closure_is_given_back():
    """`CFTUV_SYMBOLIC_REPLAY_CHECK` is process state the oracle reads at every closure of a packet and the native differential harness sets with the state of a recorded call
    (`native_corpus.restore_state`): a test that restored a call leaves the variable as it found it, whatever the call was recorded under."""

    name = "CFTUV_SYMBOLIC_REPLAY_CHECK"
    held = os.environ.get(name)
    yield
    if held is None:
        os.environ.pop(name, None)
    else:
        os.environ[name] = held


@pytest.fixture(autouse=True)
def _the_embedding_memo_does_not_outlive_a_test():
    """Память сертификата вложения (`cftuv_envelope._embedding._memo`) - состояние ПРОЦЕССА, ключ - значения входа, и новая сессия хоста её не сбрасывает
    (сбрасывает только полный `clear()`): попадание после чужого теста корректно по продукту, но тест, чей сценарий объявляет «домен считается», видел
    `embedding memo K` вместо `embedding K (...)`. Каждый тест начинает и оставляет память пустой; тесты, которым нужна тёплая память, греют её сами внутри теста."""

    def forget():
        embedding = sys.modules.get("cftuv_envelope._embedding")
        if embedding is not None:
            embedding.clear_embedding_memo()

    forget()
    yield
    forget()
