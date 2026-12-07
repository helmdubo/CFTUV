"""Blender 4.5 background smoke: снапшот холодного домена байтами (SNAPSHOT_HANDLE_V1) у родителя - обычный снапшот (ревью HOST-2).

Регрессия ревью: нажатие 1 через пул (воркеры 2) кладёт в сессию снапшоты байтами; нажатие 2 с другой плотностью веера и без воркеров считает
холодные домены в родителе (`_produce_cold_in_parent`) из этих снапшотов. Прежде писатель кодека отказывал подклассу по имени (`ContractCodecError`
из записи восстановления нативной подготовки), и каждый такой домен падал `PRODUCTION_DOMAIN_RAISED`. Утверждения:

1. на нажатии 2 родитель считал холодные домены, и снапшот каждого - снапшот байтами (класс `cftuv.envelope_snapshot_handle`);
2. каждый домен обоих нажатий `MATERIALIZED`, ни одного отказа и ни одного `PRODUCTION_DOMAIN_RAISED`;
3. меш обоих нажатий побитово (дайджест того, что лежит в Blender) тот же, что при снапшоте пиклом (`CFTUV_SNAPSHOT_HANDLE=PICKLE`), где родитель
   получает обычный снапшот; тот же и ответ бэкенда (строка `BACKEND` - те же стадии портом, те же откаты).

Колесо с `graph_facts` обязательно (`CFTUV_NATIVE_SITE` - каталог колеса впереди `sys.path`): без него ни один снапшот не придёт байтами, и проверка
названо падает, а не пропускается.

Прогон: blender --factory-startup -b --python-exit-code 1 --python <этот файл>
Последняя строка при успехе: ENVELOPE_SNAPSHOT_HANDLE_BLENDER_SMOKE_OK
"""

from __future__ import annotations

import os
from pathlib import Path
import sys

import bpy


REPO_ROOT = Path(__file__).resolve().parents[2]
_SITE = os.environ.get("CFTUV_NATIVE_SITE", "")
for path in (REPO_ROOT / "kernel" / "src", REPO_ROOT, *((Path(_SITE),) if _SITE else ())):
    if str(path) in sys.path:
        sys.path.remove(str(path))
    sys.path.insert(0, str(path))
# sympy Blender 4.5 живёт в профиле пользователя: при `--factory-startup` каталог модулей профиля не на пути
sys.path.append(os.path.join(os.environ.get("APPDATA", ""), "Blender Foundation", "Blender", "4.5", "scripts", "modules"))
for module_name in tuple(sys.modules):
    if module_name.split(".")[0] in ("cftuv", "cftuv_envelope", "cftuv_native"):
        del sys.modules[module_name]

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_envelope_debug_bridge import _build_two_patch_seam, _reset_scene  # noqa: E402


SOURCE = "EnvelopeTwoPatch"
DECAL = SOURCE + ".CFTUV_Decal"


def _settings():
    return bpy.context.scene.hotspotuv_settings


def _decal_settings():
    return bpy.context.scene.hotspotuv_decal_mesh


def _session(order: str) -> dict:
    """Два нажатия на свежей сцене под заказом `order` (`NATIVE` | `PICKLE`): дайджесты мешей, статусы, снапшоты домена родителя, строки бэкенда."""

    from cftuv import envelope_domain_pool, envelope_production_export, envelope_production_operator
    from cftuv import envelope_snapshot_handle as handle
    from cftuv.envelope_production_mesh import mesh_content_digest

    # воркеры читают заказ из своей среды: пул поднимается заново под новым заказом
    envelope_domain_pool.shutdown_domain_pool()
    os.environ[handle.HANDLE_ENVIRONMENT] = order
    _reset_scene()
    controller = bpy.context.window_manager._cftuv_envelope_debug_session
    if controller is not None:
        controller.clear()
    _build_two_patch_seam()
    settings, options = _settings(), _decal_settings()
    settings.envelope_debug_engine = "QUEUE"
    settings.envelope_debug_alpha = 0.25
    options.offset = 0.02
    options.kernel_backend = "NATIVE"

    seen = []
    original = envelope_production_export._produce_cold_in_parent

    def recorded(run, entry, inputs, placement):
        result = original(run, entry, inputs, placement)
        seen.append((type(inputs[0]).__module__, str(getattr(result, "outcome", None)), str(getattr(result, "detail", ""))[:300]))
        return result

    lines = []
    console = envelope_production_operator.backend_console_lines

    def backend_lines(*args, **kwargs):
        found = console(*args, **kwargs)
        lines.extend(found)
        return found

    envelope_production_export._produce_cold_in_parent = recorded
    envelope_production_operator.backend_console_lines = backend_lines
    try:
        presses = []
        for workers, density in ((2, "1"), (0, "2")):
            settings.envelope_debug_workers = workers
            settings.envelope_debug_fan_density = density
            seen.clear()
            before = dict(handle.COUNTS)
            assert bpy.ops.hotspotuv.build_envelope_decal_mesh() == {"FINISHED"}
            decal = bpy.data.objects[DECAL]
            presses.append({
                "digest": mesh_content_digest(decal.data),
                "status": options.status,
                "parent": list(seen),
                "received": handle.COUNTS["received"] - before["received"],
                "materialized": handle.COUNTS["materialized"] - before["materialized"],
                "timing": options.timing,
            })
    finally:
        envelope_production_export._produce_cold_in_parent = original
        envelope_production_operator.backend_console_lines = console
        envelope_domain_pool.shutdown_domain_pool()
        os.environ.pop(handle.HANDLE_ENVIRONMENT, None)
    return {"presses": presses, "backend": lines}


def _main():
    import cftuv

    try:
        cftuv.register()
    except Exception:  # уже зарегистрирован установленной копией
        pass
    from cftuv import envelope_snapshot_handle as handle

    native = _session(handle.HANDLE_NATIVE)
    pickled = _session(handle.HANDLE_PICKLE)
    for name, session in (("NATIVE", native), ("PICKLE", pickled)):
        for index, press in enumerate(session["presses"]):
            print(f"{name} press {index + 1}: {press['status']} | received {press['received']} materialized {press['materialized']} | parent {len(press['parent'])}")
            assert press["status"].startswith("MATERIALIZED") and "refused 0" in press["status"], (name, index, press["status"])
            raised = [row for row in press["parent"] if "MATERIALIZED" not in row[1]]
            assert not raised, (name, index, raised)
            assert "PRODUCTION_DOMAIN_RAISED" not in press["timing"], (name, index, press["timing"])

    first, second = native["presses"]
    # нажатие 1: снапшоты пришли от воркеров байтами (нет - колесо без `graph_facts`: CFTUV_NATIVE_SITE - каталог колеса этого дерева)
    assert first["received"] > 0, ("no snapshot arrived as bytes: set CFTUV_NATIVE_SITE to a wheel site of this tree", first["timing"])
    assert second["parent"], second  # нажатие 2: холодные домены считает родитель
    handles = [row for row in second["parent"] if row[0] == "cftuv.envelope_snapshot_handle"]
    assert len(handles) == len(second["parent"]), second["parent"]  # ... из снапшотов байтами
    assert second["materialized"] == len(handles), second
    assert all(press["received"] == 0 for press in pickled["presses"]), pickled["presses"]
    assert all(row[0] == "cftuv_envelope.contracts.analysis" for row in pickled["presses"][1]["parent"]), pickled["presses"][1]["parent"]

    for index in range(2):
        assert native["presses"][index]["digest"] == pickled["presses"][index]["digest"], index
        assert native["presses"][index]["status"] == pickled["presses"][index]["status"], index
    assert len(native["backend"]) == 2 and native["backend"] == pickled["backend"], (native["backend"], pickled["backend"])
    print(*native["backend"], sep="\n")
    print("ENVELOPE_SNAPSHOT_HANDLE_BLENDER_SMOKE_OK")


if __name__ == "__main__":
    _main()
