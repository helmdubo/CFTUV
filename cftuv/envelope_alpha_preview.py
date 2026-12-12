"""Фоновое превью alpha: ползунок ЗАКАЗЫВАЕТ счёт, а не считает его.

ЗАЧЕМ. Калбэк `update` ползунка alpha раньше считал покрытие точно, на месте: на
каждое движение мыши интерфейс стоял 0.3 с (`2`) и до 1.2 с (`building`). Здесь
счёт уходит из главного потока: калбэк только записывает заказ (микросекунды), таймер
`bpy.app.timers` выдерживает паузу, запускает счёт, опрашивает его и применяет
результат на главном потоке. Пока считается, на экране остаётся ПРЕЖНИЙ результат.

ЗАКОН ЗАКАЗА (всё это держат тесты `tests/test_envelope_alpha_preview.py`).

- ПАУЗА (debounce): счёт стартует через `DEBOUNCE_SECONDS` после ПОСЛЕДНЕГО
  изменения. Каждое новое значение сдвигает срок.
- СЛИЯНИЕ (coalescing): значение, замещённое до старта, не считается вовсе;
  счётчик `coalesced` называет, сколько таких было.
- ОДИН ПОЛЁТ. Воркеры пула однопоточны по кадрам, поэтому в полёте не больше
  одного счёта. Новое значение отменяет полёт кооперативно (`cancel` — событие,
  которое пул проверяет между задачами), а следующий счёт стартует, когда прежний
  вернулся.
- УСТАРЕВШЕЕ НЕ ПРИМЕНЯЕТСЯ. Результат счёта, чьё значение уже не последнее,
  выбрасывается и считается в `stale`; результат последнего значения применяется,
  только если цель за время счёта не сменилась (`valid`: другая тёплая сессия,
  исчезнувший объект) — иначе `invalid` с названной причиной.
- ПОСЛЕДНИЙ РЕЗУЛЬТАТ ТОТ ЖЕ, ЧТО У КНОПКИ: счёт — тот же вызов, что и в
  последовательном ползунке, на тех же тёплых подготовках, и применяется тем же
  кодом, что и после кнопки; равенство держит тест, а не слово.
- НИКАКИХ ДАННЫХ BLENDER В ПОТОКЕ СЧЁТА. Поток получает замкнутую на питоновские
  объекты функцию `compute(cancel)`; всё, что читает или пишет `bpy`, —
  `begin`/`valid`/`apply` — выполняется на главном потоке из `step`. Этот модуль
  `bpy` не импортирует (стена `tests/test_architecture.py`): таймеры приходят
  параметром.
- НИЧЕГО НЕ ПРОПАДАЕТ МОЛЧА: каждая отброшенная работа — счётчик, каждая причина —
  строка статуса панели (`status_text`), а ошибка потока — строка консоли и статус.

ПОТОК ЗАКАЗОВ (LIVE_DRAG_STREAM_V1, `request(stream=True)`; только когда его заказывают: без потоковых заказов всё выше прежнее побитово).
Перетаскивание с живым точным мешем заказывает каждое событие мыши потоковым заказом:
- срок — сейчас, если Coherent не отложил старт (`defer_pending_stream`), опрос чаще (`STREAM_POLL_SECONDS`);
- полёт НЕ отменяется новым значением: он доходит до конца, а следующим стартует ПОСЛЕДНЕЕ значение (последнее побеждает);
  промежуточные, замещённые до старта, не считаются вовсе (`coalesced`);
- результат полёта, после которого приходили только потоковые заказы, ПРИМЕНЯЕТСЯ, хотя значение уже не последнее: это точный ответ
  ближайшей ширины (`nearest`); обычный заказ (подтверждение) после него делает его устаревшим, как прежде;
- простой: когда потоковый полёт применён и ничего не ждёт, планировщик один раз спрашивает `idle()`; ответ `(значение, заказ)` — такой же
  потоковый заказ (такт сверки в простое): рука его не отменяет, а следующий её шаг просто стартует после него;
- оседание (LIVE_DRAG_SETTLE_ON_PAUSE_V1, `settle`): готовый потоковый результат, который `settle(заказ, сейчас)` держит (рука движется), ждёт в `settling`
  и применяется на первом шаге, где `settle` его отпустил; более новый результат заменяет ждавший (`stale`), снятие (`supersede`, `retire_stream`) его выбрасывает;
- вытеснение (LIVE_DRAG_STALE_TICK_PREEMPTED_V1, `preempt`): ждущее потоковое значение, для которого `preempt(в полёте, ждущее, сейчас)` сказал «полёт не ляжет», отменяет полёт кооперативно
  (пул дочитывает ушедшие задачи, новых не берёт); вернувшийся полёт - отменой или значением - выброшен (`stale`) и назван (`preempted`), следующий стартует последним значением;
  с `start_past_preempted` (LIVE_DRAG_PREEMPTED_TICK_NOT_AWAITED_V1) следующий стартует тем же шагом, а вытесненный дожидается в `_draining` (один счёт в пуле держит `begin`).

ОТМЕНА ПЕРЕД ТЯЖЁЛЫМ СИНХРОННЫМ ПУТЁМ. Кнопки считают на главном потоке на тех же
подготовках (их память растёт от покрытий), поэтому `quiesce` останавливает полёт и
ЖДЁТ его конца ДО их работы; `supersede` — то же без ожидания (калбэки свойств).
"""

from __future__ import annotations

import sys
import threading
import time
import traceback
from dataclasses import dataclass
from operator import attrgetter
from typing import Callable

from .envelope_gc_pause import released

#: Пауза после последнего изменения до старта счёта.
DEBOUNCE_SECONDS = 0.15
PREPARE_SECONDS = 0.22
#: Шаг опроса таймером, пока счёт в полёте.
POLL_SECONDS = 0.03
#: Сколько `quiesce` ждёт конца отменённого полёта (кооперативная отмена: до одной задачи пула).
QUIESCE_TIMEOUT_SECONDS = 30.0
#: Нижняя граница шага таймера (нулевой шаг крутил бы главный цикл вхолостую).
MIN_DELAY_SECONDS = 0.005
#: LIVE_DRAG_STREAM_V1: шаг опроса потокового полёта (такт перетаскивания стоит десятки миллисекунд: опрос 0.03 с добавлял бы к нему в среднем 15 мс).
STREAM_POLL_SECONDS = 0.01

STATUS_COMPUTING = "computing"
STATUS_READY = "ready"
STATUS_UNAVAILABLE = "unavailable"
STATUS_INVALID = "discarded"
STATUS_FAILED = "failed"
STATUS_CANCELLED = "cancelled"

_COUNTER_NAMES = (
    "requested",
    "coalesced",
    "started",
    "applied",
    "stale",
    "invalid",
    "unavailable",
    "failed",
    "cancelled",
    "nearest",
    "preempted",
)


class PreviewUnavailable(RuntimeError):
    """Счёт или применение невозможны: причина — текст для панели."""


class PreviewCancelled(RuntimeError):
    """Счёт остановлен по заказу: результата нет и не будет."""


@dataclass(frozen=True, slots=True)
class PreviewRequestV1:
    """Один заказ: порядковый номер, значение, что нужно цели, момент заказа."""

    sequence: int
    alpha: float
    payload: object
    requested_at: float
    #: LIVE_DRAG_STREAM_V1: потоковый заказ (без паузы, полёт не отменяет, результат ложится как ближайший).
    stream: bool = False


@dataclass(frozen=True, slots=True)
class PreviewCountersV1:
    """Куда ушла каждая заказанная работа (сумма исходов не теряет ни одного заказа)."""

    requested: int = 0
    #: Значение замещено до старта: не считалось вовсе.
    coalesced: int = 0
    started: int = 0
    applied: int = 0
    #: Счёт пошёл, но значение успело устареть: результат выброшен.
    stale: int = 0
    #: Счёт последнего значения готов, но цель сменилась: результат выброшен.
    invalid: int = 0
    unavailable: int = 0
    failed: int = 0
    #: Остановлено `quiesce`/`supersede` (кнопка, сброс сессии).
    cancelled: int = 0
    #: LIVE_DRAG_STREAM_V1: из `applied` - применены, хотя за ними пришли потоковые значения (точный ответ ближайшей ширины).
    nearest: int = 0
    #: LIVE_DRAG_STALE_TICK_PREEMPTED_V1: из `stale` - потоковые полёты, остановленные новым потоковым значением (`preempt`) и вернувшиеся отменой.
    preempted: int = 0


@dataclass(frozen=True, slots=True)
class PreviewAppliedV1:
    """Последний применённый результат и его цена (`latency` — от ПОСЛЕДНЕГО заказа)."""

    sequence: int
    alpha: float
    compute_seconds: float
    apply_seconds: float
    latency_seconds: float


class CancelOrderV1(threading.Event):
    """Заказ остановки счёта: `threading.Event`, чей `set` ставит и связанные с ним флаги (TICK_BATCH_THREADS_V1, THREAD-1a2: флаг отмены
    пакетного тика кадра, который потоки Rust читают без GIL). Флаг, связанный после `set`, ставится сразу."""

    def __init__(self) -> None:
        super().__init__()
        self._linked: list = []

    def link(self, flag) -> None:
        self._linked.append(flag)
        if self.is_set():
            flag.set()

    def unlink(self, flag) -> None:
        if flag in self._linked:
            self._linked.remove(flag)

    def set(self) -> None:
        super().set()
        for flag in tuple(self._linked):
            flag.set()


class ThreadedPreviewJob:
    """Счёт в потоке: `compute(cancel)` и больше ничего.

    `context` — то, что вызывающий кладёт для `valid`/`apply` (читает только главный
    поток). Поток не трогает ничего, кроме собственного слота результата.
    """

    def __init__(self, compute: Callable[[threading.Event], object], *, context=None):
        self.context = context
        self.seconds = 0.0
        self.started_at = self.finished_at = 0.0
        self._cancel = CancelOrderV1()
        self._value = None
        self._error: BaseException | None = None
        self._handed = ""
        self._thread = threading.Thread(
            target=self._run, args=(compute,), name="CFTUV-alpha-preview", daemon=True
        )
        self._thread.start()

    def _run(self, compute) -> None:
        started = time.perf_counter()
        self.started_at = time.perf_counter()  # моменты старта и конца счёта (`time.perf_counter`; инструмент замера ставит планировщику тот же счётчик): разбор задержки «рука -> меш»
        try:
            self._value = compute(self._cancel)
        except PreviewCancelled as exc:
            # CANCELLED_TICK_WITHOUT_TRACE_V1: отмена - ход управления, а не сбой: её трасса держала бы кадры счёта (рабочий набор прогона) в цикле с этой работой
            # (`_error` -> трасса -> кадр `_run` -> работа), даже если результат никто не возьмёт.
            self._error = released(exc)
        except BaseException as exc:  # noqa: BLE001 - причина идёт в главный поток
            self._error = exc
        self.seconds = time.perf_counter() - started
        self.finished_at = time.perf_counter()

    @property
    def finished(self) -> bool:
        return not self._thread.is_alive()

    def cancel(self) -> None:
        self._cancel.set()

    def join(self, timeout: float | None = None) -> None:
        self._thread.join(timeout)

    def result(self):
        """Значение либо исключение потока (`PreviewCancelled` — отмена).

        Исключение отдаётся ОДИН раз (CANCELLED_TICK_WITHOUT_TRACE_V1): поднятое из этого метода, оно получает в трассу его кадр, а кадр держит работу; работа, которая
        и дальше держала бы исключение, замкнула бы цикл, который ждёт сборщика (среди замороженного - вечно). Повторный вызов - названный `RuntimeError`, а не тихое `None`.
        """

        if not self.finished:
            raise RuntimeError("preview job is still running")
        if self._error is not None:
            raise self._hand_over()
        if self._handed:
            raise RuntimeError(f"the error of this preview job was handed over already: {self._handed}")
        return self._value

    def _hand_over(self) -> BaseException:
        error, self._error = self._error, None
        self._handed = f"{type(error).__name__}: {error}"
        return error


@dataclass(slots=True)
class _Preparation:
    alpha: float
    deadline: float
    begin: Callable
    job: object = None
    ready: bool = False
    value: object = None

    def collect(self) -> str | None:
        if not self.ready and self.job.finished:
            try:
                self.value = self.job.result()
            except PreviewCancelled:
                return "COMPUTE_CANCELLED"
            except PreviewUnavailable as exc:
                return str(exc) or "COMPUTE_FAILED"
            except Exception:
                return "COMPUTE_FAILED"
            self.ready = True
        return None


class AlphaPreviewScheduler:
    """Пауза, слияние, один полёт, выбрасывание устаревшего. Только главный поток.

    `begin(request) -> job` стартует счёт (может бросить `PreviewUnavailable`);
    `valid(request, job) -> str | None` — причина, по которой результат применять
    нельзя, либо `None`; `apply(request, job, value)` пишет результат в цель
    (может бросить `PreviewUnavailable`). `job` — `ThreadedPreviewJob` либо любой
    объект с `finished`, `cancel()`, `join(timeout)`, `result()`.
    `timers` — объект с `register(function, first_interval)` и
    `is_registered(function)` (во Blender — `bpy.app.timers`).
    `label` — имя величины в строках статуса (`alpha` у отладки, `width` у живой ширины декали).
    `hold() -> bool` — старт откладывается, пока вернул `True`: два планировщика одного контроллера
    (отладка и живая ширина) делят подготовки сессии и пул, поэтому не летят одновременно; заказ при
    этом не теряется и стартует, когда второй вернулся.
    """

    def __init__(
        self,
        *,
        begin: Callable,
        apply: Callable,
        timers,
        valid: Callable | None = None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
        on_change: Callable[[str], None] | None = None,
        debounce: float = DEBOUNCE_SECONDS,
        poll: float = POLL_SECONDS,
        quiesce_timeout: float = QUIESCE_TIMEOUT_SECONDS,
        label: str = "alpha",
        hold: Callable[[], bool] | None = None,
        idle: Callable[[], tuple | None] | None = None,
        settle: Callable[[PreviewRequestV1, float], bool] | None = None,
        defer: Callable[[PreviewRequestV1, object], bool] | None = None,
        preempt: Callable[[PreviewRequestV1, PreviewRequestV1, float], bool] | None = None,
        start_past_preempted: bool = False,
    ) -> None:
        self._label = label
        #: LIVE_DRAG_PREEMPTED_TICK_NOT_AWAITED_V1: вытесненный полёт не ждут - он уходит в `_draining` (его возврат выброшен и назван `preempted`), а ждущий стартует тем же шагом;
        #: что новый счёт не летит в пул вместе с вытесненным, держит `begin` (его поток ждёт конца вытесненного), а не планировщик. `False` - ждущий стартует после возврата полёта.
        self._start_past_preempted = bool(start_past_preempted)
        self._draining: list = []
        #: LIVE_DRAG_STALE_TICK_PREEMPTED_V1: в полёте потоковый счёт, а ждёт новое потоковое значение - `preempt(в полёте, ждущее, сейчас) -> True` отменяет полёт (его результат
        #: не ляжет никогда: связное перетаскивание кладёт только такт ширины покоя), и ждущий стартует, как только пул дочитает ушедшие задачи; номер отменённого - `_preempted`.
        self._preempt = preempt
        self._preempted = 0
        self._idle = idle
        #: LIVE_DRAG_SETTLE_ON_PAUSE_V1: `settle(заказ, сейчас) -> True` - готовый потоковый результат ждёт (рука движется); ждущий - `_settling`.
        self._settle = settle
        #: LIVE_DRAG_SETTLE_NO_DOUBLE_SWAP_V1: рука остановилась, а в полёте потоковый заказ НОВЕЕ и другой ширины - `defer(заказ, результат) -> True` оставляет ждавший
        #: ждать новейшего (он заменит ждавший, когда ляжет); `False` - ждавший ложится сейчас.
        self._defer = defer
        self._settling = None
        #: Номер последнего НЕпотокового заказа (и снятия): результат с номером не ниже применяется, если после него шли только потоковые.
        self._last_plain = 0
        #: Потоковый полёт применён или снят, а простой ещё не спрашивали.
        self._stream_open = False
        self._hold = hold
        self._begin = begin
        self._apply = apply
        self._valid = valid
        self._timers = timers
        self._clock = clock
        self._sleep = sleep
        self._on_change = on_change
        self._debounce = float(debounce)
        self._poll = float(poll)
        self._quiesce_timeout = float(quiesce_timeout)
        # Одна связанная функция на всё время жизни: `bpy.app.timers.is_registered`
        # сравнивает ОБЪЕКТ функции, а новая связка метода при каждом обращении — другой объект.
        self._callback = self._tick
        self._sequence = 0
        # Заказы с номером не выше этого сняты `supersede`/`quiesce` и уже посчитаны как `cancelled`:
        # их поздний результат выбрасывается без второй записи.
        self._retired_through = 0
        self._pending: PreviewRequestV1 | None = None
        self._deadline = 0.0
        self._job = None
        self._job_request: PreviewRequestV1 | None = None
        self._preparation: _Preparation | None = None
        self._adopted: _Preparation | None = None
        self._discarding = None
        self.preparation_outcome = "NO_PREPARATION"
        self._counts = dict.fromkeys(_COUNTER_NAMES, 0)
        self._burst_dropped = 0
        self._phase = ""
        self._phase_text = ""
        self._status = ""
        self.last_applied: PreviewAppliedV1 | None = None

    # ------------------------------------------------------------------
    # Состояние для панели и тестов
    # ------------------------------------------------------------------

    @property
    def counters(self) -> PreviewCountersV1:
        return PreviewCountersV1(**self._counts)

    @property
    def latest_request(self) -> PreviewRequestV1 | None:
        request = self._pending or self._job_request
        if request is not None and self._retired_through < request.sequence == self._sequence:
            return request
        return None

    @property
    def busy(self) -> bool:
        """Есть заказ, который ещё не дошёл до применения или названного исхода."""

        slot = self._preparation
        return self._ordinary_busy() or self._discarding is not None or (slot is not None and not slot.ready)

    def _ordinary_busy(self) -> bool:
        return self._pending is not None or self._job is not None or self._settling is not None or bool(self._draining)

    @property
    def in_flight(self) -> bool:
        slot = self._preparation
        return (self._job is not None or bool(self._draining) or self._discarding is not None
                or (slot is not None and slot.job is not None and not slot.ready))

    @property
    def rejected(self) -> bool:
        return self._phase in (STATUS_FAILED, STATUS_INVALID, STATUS_UNAVAILABLE)

    @property
    def status_text(self) -> str:
        return self._status

    # ------------------------------------------------------------------
    # Заказ
    # ------------------------------------------------------------------

    def prepare(self, alpha: float, begin: Callable) -> None:
        """Полный счёт после паузы. До подтверждения у него нет публичного заказа."""

        self.drop_preparation("SUPERSEDED")
        self._preparation = _Preparation(float(alpha), self._clock() + PREPARE_SECONDS, begin)
        self.preparation_outcome = "NOT_STARTED"
        self._arm(STREAM_POLL_SECONDS)

    def drop_preparation(self, reason: str) -> None:
        slot, self._preparation = self._preparation, None
        if slot is None:
            return
        self.preparation_outcome = reason
        self._discard_prepared_job(slot.job)

    def _discard_prepared_job(self, job) -> None:
        if job is not None and not job.finished:
            self._discarding = job
            job.cancel()

    def _prepare_if_due(self) -> None:
        slot = self._preparation
        if slot is None or slot.ready or self._ordinary_busy() or self._discarding is not None:
            return
        if slot.job is None:
            if self._clock() < slot.deadline or (self._hold is not None and self._hold()):
                return
            try:
                slot.job = slot.begin()
            except PreviewUnavailable as exc:
                if self._preparation is slot:
                    self.drop_preparation(str(exc) or "UNAVAILABLE")
                return
            except Exception:
                if self._preparation is slot:
                    self.drop_preparation("START_FAILED")
                return
            if self._preparation is not slot:
                self._discard_prepared_job(slot.job)
                return
        reason = slot.collect()
        if reason:
            self.drop_preparation(reason)
        else:
            self.preparation_outcome = "READY" if slot.ready else "IN_FLIGHT"

    def adopt(self, alpha: float, payload, check: Callable) -> PreviewRequestV1 | None:
        """Подтверждение передаёт тот же полёт обычному таймеру. Задержка считается с подтверждения."""

        now = self._clock()
        slot = self._preparation
        if slot is None:
            return None
        if slot.job is None:
            reason = "NOT_STARTED"
        elif slot.alpha != alpha:
            reason = "WIDTH_CHANGED"
        else:
            try:
                reason = check(slot.job) or slot.collect()
            except PreviewUnavailable as exc:
                reason = str(exc) or "UNAVAILABLE"
            except Exception:
                reason = "CHECK_FAILED"
        if self._preparation is not slot:
            return None
        if reason:
            self.drop_preparation(reason)
            return None
        self._preparation, self._adopted = None, slot
        self.preparation_outcome = "READY" if slot.ready else "IN_FLIGHT"
        self._sequence += 1
        self._last_plain = self._sequence
        self._stream_open = False
        self._burst_dropped = 0
        request = PreviewRequestV1(self._sequence, slot.alpha, payload, now)
        self._job_request, self._job = request, slot.job
        self._counts["requested"] += 1
        self._counts["started"] += 1
        self._set_phase(STATUS_COMPUTING)
        self._arm(MIN_DELAY_SECONDS)
        return request

    def request(self, alpha: float, payload=None, *, stream: bool = False, immediate: bool = False) -> PreviewRequestV1:
        """Новое значение: запись и сдвиг срока. Микросекунды, ничего не считает.

        `stream` (LIVE_DRAG_STREAM_V1): без паузы, полёт не отменяется, его результат применится как ближайший.
        """

        self.drop_preparation("SUPERSEDED")
        return self._request(alpha, payload, stream, immediate)

    def _request(self, alpha: float, payload, stream: bool, immediate: bool = False) -> PreviewRequestV1:
        now = self._clock()
        if not self._ordinary_busy():
            self._burst_dropped = 0
        self._sequence += 1
        stream = bool(stream)
        request = PreviewRequestV1(self._sequence, float(alpha), payload, now, stream)
        self._counts["requested"] += 1
        if self._pending is not None:
            self._counts["coalesced"] += 1
            self._burst_dropped += 1
        self._pending = request
        if not stream:
            self._last_plain = self._sequence
            self._deadline = now if immediate else now + self._debounce
            if self._job is not None:
                self._job.cancel()
            self._set_phase(STATUS_COMPUTING)
            self._arm(MIN_DELAY_SECONDS if immediate else None, expedite=immediate)
            return request
        if self._adopted is not None:
            self._job.cancel()
        self._deadline = now
        self._set_phase(STATUS_COMPUTING)
        self._arm(MIN_DELAY_SECONDS)
        return request

    def defer_pending_stream(self, request, seconds: float) -> None:
        """Keep only the newest stream order eligible at the supplied offset from the event."""
        if self._pending is request and request.stream:
            self._deadline = request.requested_at + seconds

    def due_stream(self) -> PreviewRequestV1 | None:
        """A motion frame may submit the same job the timer would start."""
        request = self.latest_request
        if request is not None and request is self._pending and request.stream and self._clock() >= self._deadline:
            return request
        return None

    def note_unavailable(self, reason: str) -> None:
        """Именованное «счёта не будет» (нет тёплой сессии и т. п.): строка и счётчик."""

        self._counts["unavailable"] += 1
        self._set_phase(STATUS_UNAVAILABLE, reason)

    def _arm(self, first_interval: float | None = None, *, expedite: bool = False) -> None:
        if self._timers.is_registered(self._callback):
            # A pending exact tick may have armed the ordinary slider delay before confirmation.
            if not expedite or not hasattr(self._timers, "unregister"):
                return
            self._timers.unregister(self._callback)
        self._timers.register(self._callback, first_interval=self._debounce if first_interval is None else first_interval)

    # ------------------------------------------------------------------
    # Шаг таймера
    # ------------------------------------------------------------------

    def _tick(self):
        return self.step()

    def step(self) -> float | None:
        """Один шаг: принять готовый счёт, стартовать назревший. Следующий шаг либо `None`."""

        try:
            self._collect_draining()
            self._collect()
            self._preempt_if_due()
            self._release_settled()
            self._start_if_due()
            self._prepare_if_due()
            if self._ask_idle():
                self._start_if_due()  # такт простоя стартует тем же шагом: без лишнего захода таймера
        except Exception as exc:  # noqa: BLE001 - таймер не должен умирать молча
            self._counts["failed"] += 1
            self._report_failure("scheduler step", exc)
        return self._next_delay()

    def _ask_idle(self) -> bool:
        """LIVE_DRAG_STREAM_V1: потоковый полёт кончился и ничего не ждёт - один вопрос `idle()`; ответ `(значение, заказ)` становится потоковым заказом (`True`)."""

        if not self._stream_open or self._ordinary_busy() or self._discarding is not None:
            return False
        if self._preparation is not None and self._clock() >= self._preparation.deadline:
            return False
        self._stream_open = False
        answer = None if self._idle is None else self._idle()
        if answer is None:
            return False
        alpha, payload = answer
        self._request(alpha, payload, stream=True)
        return True

    def _preempt_if_due(self) -> None:
        """LIVE_DRAG_STALE_TICK_PREEMPTED_V1: в полёте потоковый счёт, а ждёт более новое потоковое значение - `preempt(в полёте, ждущее, сейчас)` решает, отменить ли полёт сейчас.

        Отмена кооперативна (пул дочитывает ушедшие задачи и новых не берёт, поток счёта не собирает меш): поток кончается сам, а `_collect` выбрасывает его результат как `preempted`.
        Каждый полёт спрашивается, пока не отменён.
        """

        running, waiting = self._job_request, self._pending
        if (
            self._preempt is None
            or self._job is None
            or running is None
            or waiting is None
            or not (running.stream and waiting.stream)
            or running.sequence <= self._preempted
            or not self._preempt(running, waiting, self._clock())
        ):
            return
        self._preempted = running.sequence
        self._job.cancel()
        if self._start_past_preempted:
            # LIVE_DRAG_PREEMPTED_TICK_NOT_AWAITED_V1: полёт не ждут - `_start_if_due` этого же шага стартует ждущий.
            self._draining.append((running, self._job))
            self._job = None
            self._job_request = None

    def _collect_draining(self) -> None:
        """LIVE_DRAG_PREEMPTED_TICK_NOT_AWAITED_V1: вернувшийся вытесненный полёт - отменой или значением - выброшен (`stale`) и назван (`preempted`); ошибка - `failed`."""

        if self._discarding is not None and self._discarding.finished:
            self._discarding = None
        if not self._draining:
            return
        left = []
        for request, job in self._draining:
            if not job.finished:
                left.append((request, job))
                continue
            try:
                job.result()
            except PreviewCancelled:
                pass
            except Exception as exc:  # noqa: BLE001 - причина идёт в статус и консоль
                self._counts["failed"] += 1
                self._report_failure(f"{self._label}={request.alpha:.4g} compute", exc)
                continue
            if request.sequence > self._retired_through:
                self._counts["preempted"] += 1
                self._discard_as_stale(request)
        self._draining = left

    def _collect(self) -> None:
        job = self._job
        if job is None or not job.finished:
            return
        request = self._job_request
        adopted, self._adopted = self._adopted, None
        self._job = None
        self._job_request = None
        if request.sequence <= self._retired_through:
            return
        if adopted is not None:
            if request.sequence != self._sequence:
                self._discard_as_stale(request)
                return
            try:
                self._apply_value(request, job, None, adopted=adopted)
            except PreviewUnavailable as exc:  # только проверка до записи может разрешить повтор
                if request.sequence == self._sequence:
                    self.preparation_outcome = str(exc) or "VALIDATION_UNAVAILABLE"
                    self._pending, self._deadline = request, self._clock()
            return
        self._stream_open = self._stream_open or request.stream
        try:
            value = job.result()
        except PreviewCancelled:
            if request.sequence == self._preempted:
                self._counts["preempted"] += 1  # LIVE_DRAG_STALE_TICK_PREEMPTED_V1: отменён новым потоковым значением - выброшен (в `stale`) и назван
            self._discard_as_stale(request)
            return
        except Exception as exc:  # noqa: BLE001 - причина идёт в статус и консоль
            self._counts["failed"] += 1
            self._report_failure(f"{self._label}={request.alpha:.4g} compute", exc)
            return
        if request.sequence != self._sequence and request.sequence < self._last_plain:
            self._discard_as_stale(request)
            return
        if request.sequence == self._preempted and request.sequence != self._sequence:
            self._counts["preempted"] += 1  # LIVE_DRAG_STALE_TICK_PREEMPTED_V1: отмена пришла после последней точки остановки - результат всё равно не ляжет, выброшен и назван
            self._discard_as_stale(request)
            return
        if request.stream and self._settle is not None and self._settle(request, self._clock()):
            # LIVE_DRAG_SETTLE_ON_PAUSE_V1: рука движется - готовый потоковый результат ждёт её остановки; прежний ждавший заменён новым (устарел).
            if self._settling is not None:
                self._discard_as_stale(self._settling[0])
            self._settling = (request, job, value)
            return
        if request.stream and self._settling is not None and self._settling[0].sequence < request.sequence:
            # LIVE_DRAG_SETTLE_NO_DOUBLE_SWAP_V1: ждавший (старше) не ляжет после новейшего - выброшен как устаревший.
            self._discard_as_stale(self._settling[0])
            self._settling = None
        self._apply_value(request, job, value)

    def _release_settled(self) -> None:
        """LIVE_DRAG_SETTLE_ON_PAUSE_V1: ждавший результат применяется, как только `settle` его отпустил (рука остановилась).

        LIVE_DRAG_SETTLE_NO_DOUBLE_SWAP_V1: в полёте потоковый заказ новее и другой ширины - `defer` решает, ждать ли его (иначе на остановке легли бы два такта подряд).
        """

        if self._settling is None:
            return
        request, job, value = self._settling
        if self._settle is not None and self._settle(request, self._clock()):
            return
        newer = self._job_request
        if (
            self._defer is not None
            and self._job is not None
            and newer is not None
            and newer.stream
            and newer.sequence > request.sequence
            and newer.alpha != request.alpha
            and self._defer(request, value)
        ):
            return
        self._settling = None
        if request.sequence <= self._retired_through or (request.sequence != self._sequence and request.sequence < self._last_plain):
            self._discard_as_stale(request)
            return
        self._apply_value(request, job, value)

    def release_settled_now(self) -> bool:
        """LIVE_DRAG_SETTLE_AT_CONFIRM_V1: ждавший остановки руки результат ложится СЕЙЧАС (подтверждение: рука отпустила, и посчитанный такт свежее кадра на экране). `True` - он был и не устарел."""

        if self._settling is None:
            return False
        request, job, value = self._settling
        self._settling = None
        if request.sequence <= self._retired_through or (request.sequence != self._sequence and request.sequence < self._last_plain):
            self._discard_as_stale(request)
            return False
        self._apply_value(request, job, value)
        return True

    @property
    def settling(self):
        """Ждущий остановки руки потоковый результат (`PreviewRequestV1`) либо `None`."""

        return None if self._settling is None else self._settling[0]

    def _apply_value(self, request: PreviewRequestV1, job, value, *, adopted: _Preparation | None = None) -> None:
        nearest = request.sequence != self._sequence
        failure = adopted.collect() if adopted is not None else None
        reason = None if self._valid is None else self._valid(request, job)
        if reason:
            if adopted is not None:
                self.preparation_outcome = reason
            self._counts["invalid"] += 1
            self._set_phase(STATUS_INVALID, f"discarded {self._label}={request.alpha:.4g}: {reason}")
            return
        if adopted is not None:
            if request.sequence != self._sequence:
                self._discard_as_stale(request)
                return
            if failure:
                raise PreviewUnavailable(failure)
            value = adopted.value
        started = self._clock()
        try:
            self._apply(request, job, value)
        except PreviewUnavailable as exc:
            self._counts["invalid"] += 1
            self._set_phase(STATUS_INVALID, f"discarded {self._label}={request.alpha:.4g}: {exc}")
            return
        except Exception as exc:  # noqa: BLE001
            self._counts["failed"] += 1
            self._report_failure(f"{self._label}={request.alpha:.4g} apply", exc)
            return
        finished = self._clock()
        self._counts["applied"] += 1
        if nearest:
            self._counts["nearest"] += 1
        self.last_applied = PreviewAppliedV1(
            request.sequence,
            request.alpha,
            float(getattr(job, "seconds", 0.0)),
            finished - started,
            finished - request.requested_at,
        )
        self._set_phase(STATUS_READY)

    def _discard_as_stale(self, request: PreviewRequestV1) -> None:
        self._counts["stale"] += 1
        self._burst_dropped += 1
        self._set_phase(self._phase or STATUS_COMPUTING)

    def _start_if_due(self) -> None:
        if self._job is not None or self._pending is None or self._discarding is not None:
            return
        if self._clock() < self._deadline:
            return
        if self._hold is not None and self._hold():
            return
        request, self._pending = self._pending, None
        try:
            job = self._begin(request)
        except PreviewUnavailable as exc:
            self._counts["unavailable"] += 1
            self._set_phase(STATUS_UNAVAILABLE, str(exc))
            return
        except Exception as exc:  # noqa: BLE001
            self._counts["failed"] += 1
            self._report_failure(f"{self._label}={request.alpha:.4g} start", exc)
            return
        self._job = job
        self._job_request = request
        self._counts["started"] += 1

    def _next_delay(self) -> float | None:
        if self._discarding is not None or self._adopted is not None:
            return min(self._poll, STREAM_POLL_SECONDS)
        if self._job is None and self._draining and self._pending is None and self._settling is None:
            return min(self._poll, STREAM_POLL_SECONDS)  # LIVE_DRAG_PREEMPTED_TICK_NOT_AWAITED_V1: ждём возврата вытесненного
        if self._job is not None:
            return min(self._poll, STREAM_POLL_SECONDS) if self._job_request is not None and self._job_request.stream else self._poll
        if self._pending is not None:
            if self._hold is not None and self._clock() >= self._deadline:
                return self._poll  # срок назрел, но старт придержан: опрос, а не вращение вхолостую
            poll = min(self._poll, STREAM_POLL_SECONDS) if self._pending.stream else self._poll
            return max(MIN_DELAY_SECONDS, min(poll, self._deadline - self._clock()))
        if self._settling is not None:
            return min(self._poll, STREAM_POLL_SECONDS)  # LIVE_DRAG_SETTLE_ON_PAUSE_V1: ждём остановки руки
        if self._preparation is not None and not self._preparation.ready:
            return min(self._poll, STREAM_POLL_SECONDS)
        return None

    # ------------------------------------------------------------------
    # Отмена
    # ------------------------------------------------------------------

    def supersede(self, reason: str) -> bool:
        """Снимает заказ и просит полёт остановиться, НЕ ЖДА. Результат полёта будет выброшен."""

        had_work = self._ordinary_busy()
        preparing = self._preparation is not None or self._discarding is not None
        self.drop_preparation(reason)
        self._retired_through = self._sequence
        self._sequence += 1
        self._last_plain = self._sequence
        self._stream_open = False
        self._pending = None
        self._settling = None
        if self._job is not None:
            self._job.cancel()
        if had_work:
            self._counts["cancelled"] += 1
            self._set_phase(STATUS_CANCELLED, f"cancelled: {reason}")
        return had_work or preparing

    def retire_stream(self, reason: str, *, matches: Callable = attrgetter("stream")) -> bool:
        """Снимает работу завершённого перетаскивания. По умолчанию снимаются потоковые заказы.

        Исполнитель ширины выбирает заказы по классу обновления, включая обычный точный такт мыши.
        """

        hit = False
        if self._pending is not None and matches(self._pending):
            self._pending = None
            hit = True
        request = self._job_request
        if self._job is not None and request is not None and matches(request):
            self._retired_through = max(self._retired_through, request.sequence)
            self._job.cancel()
            hit = True
        for drained, _job in self._draining:  # LIVE_DRAG_PREEMPTED_TICK_NOT_AWAITED_V1: вытесненный полёт снят так же, как полёт: его возврат - `cancelled`, без второго счёта
            if matches(drained):
                self._retired_through = max(self._retired_through, drained.sequence)
                hit = True
        if self._settling is not None and matches(self._settling[0]):  # LIVE_DRAG_SETTLE_ON_PAUSE_V1
            self._settling = None
            hit = True
        self._stream_open = False
        if hit:
            self._counts["cancelled"] += 1
            self._set_phase(STATUS_CANCELLED, f"cancelled: {reason}")
        return hit

    def quiesce(self, reason: str) -> bool:
        """`supersede` и ожидание конца полёта: после возврата поток счёта не пишет в подготовки."""

        had_work = self.supersede(reason)
        if self._discarding is not None:
            self._discarding.join(self._quiesce_timeout)
        for _request, drained in self._draining:  # LIVE_DRAG_PREEMPTED_TICK_NOT_AWAITED_V1: вытесненный полёт тоже дописывает подготовки - ждём и его
            drained.join(self._quiesce_timeout)
        self._collect_draining()
        job = self._job
        if job is not None:
            job.join(self._quiesce_timeout)
            if job.finished:
                self._job = None
                self._job_request = None
                self._adopted = None
            else:
                print(
                    f"[CFTUV][AlphaPreview] cancelled job still running after "
                    f"{self._quiesce_timeout:.0f} s ({reason})",
                    file=sys.stderr,
                    flush=True,
                )
        return had_work

    def settle(self, timeout: float = 120.0) -> None:
        """Блокирующий слив для тестов и пакетных инструментов: без паузы, до тишины.

        Таймер сам этого не делает; сюда приходят смоки и свипы, у которых нет главного
        цикла, а ответ после изменения значения нужен до следующей строки.
        """

        if self._pending is not None:
            self._deadline = self._clock()
        if self._preparation is not None:
            self._preparation.deadline = self._clock()
        end = self._clock() + timeout
        while self.busy:
            self.step()
            if not self.busy:
                return
            if self._clock() > end:
                raise TimeoutError(f"alpha preview did not settle in {timeout} s")
            self._sleep(self._poll)

    # ------------------------------------------------------------------
    # Строка статуса
    # ------------------------------------------------------------------

    def _report_failure(self, what: str, exc: BaseException) -> None:
        print(f"[CFTUV][AlphaPreview] {what} failed: {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
        traceback.print_exception(type(exc), exc, exc.__traceback__, file=sys.stderr)
        self._set_phase(STATUS_FAILED, f"failed ({what}): {type(exc).__name__}")

    def _set_phase(self, phase: str, text: str = "") -> None:
        self._phase = phase
        self._phase_text = text
        status = self._compose()
        if status == self._status:
            return
        self._status = status
        if self._on_change is None:
            return
        try:
            self._on_change(status)
        except Exception as exc:  # noqa: BLE001 - перерисовка косметична, счёт она не ломает
            print(f"[CFTUV][AlphaPreview] status redraw failed: {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)

    def _compose(self) -> str:
        latest = self._pending or self._job_request
        if self._phase == STATUS_COMPUTING:
            alpha = "" if latest is None else f" {self._label}={latest.alpha:.4g}"
            text = f"computing{alpha}..."
        elif self._phase == STATUS_READY:
            applied = self.last_applied
            text = "ready" if applied is None else (
                f"ready {self._label}={applied.alpha:.4g} (compute {applied.compute_seconds:.2f} s, "
                f"apply {applied.apply_seconds:.2f} s)"
            )
        else:
            text = self._phase_text
        if self._burst_dropped and text:
            text += f" | superseded {self._burst_dropped}"
        return text


__all__ = (
    "AlphaPreviewScheduler",
    "CancelOrderV1",
    "DEBOUNCE_SECONDS",
    "MIN_DELAY_SECONDS",
    "POLL_SECONDS",
    "PREPARE_SECONDS",
    "PreviewAppliedV1",
    "PreviewCancelled",
    "PreviewCountersV1",
    "PreviewRequestV1",
    "PreviewUnavailable",
    "QUIESCE_TIMEOUT_SECONDS",
    "STREAM_POLL_SECONDS",
    "ThreadedPreviewJob",
)
