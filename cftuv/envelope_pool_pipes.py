"""Труба ответов воркера пула: широкий буфер, чтобы запись ответа не ждала поток-читатель родителя (REPLY_PIPE_WIDE_V1).

ЗАЧЕМ. `subprocess.PIPE` на Windows - анонимная труба с буфером системы по умолчанию (4 КБ). Ответ домена - десятки КБ (медиана 20 КБ, наибольший
~165 КБ на `cover.008`), и `WriteFile` воркера стоит, пока родитель не вычитает трубу кусками по 4 КБ. Каждый кусок поток-читатель родителя
берёт под GIL, а GIL в это время держат главный поток (досчёт очереди за пулом, приём ответов) и одиннадцать других читателей: на каждый кусок
приходится ждать переключения (5 мс). Зонд воркеров на холодной `cover.008` (12 воркеров, тёплый пул): промежуток между концом задачи и началом
следующей - медиана 3-6 мс, чтение следующей задачи из трубы ~0 (она уже лежит), то есть воркер стоит в записи ответа; ~4 воркеро-секунды на
прогон. Синтетика (12 детей, ответ 20 КБ, главный поток занят Python): запись ответа 16.4 мс медиана в трубе по умолчанию против 0.03 мс в трубе
на 1 МБ.

ЧТО. На Windows труба stdout воркера создаётся `CreatePipe` с буфером `REPLY_PIPE_BYTES`: ответ ложится в трубу целиком, воркер сразу берёт
следующую задачу, а родитель читает кадр одним `ReadFile`. Ответ от трубы не зависит ни в одном байте: меняется только, кто кого ждёт.

ИСХОД НАЗВАН. `REPLY_PIPE_WIDE` - широкая труба; `REPLY_PIPE_SYSTEM` - не Windows (труба системы, на Linux 64 КБ); `REPLY_PIPE_WIDE_UNAVAILABLE` -
`CreatePipe` либо привязка дескрипторов отказали: воркер идёт на `subprocess.PIPE` (прежнее поведение), причина - текст исхода и строка консоли.
"""

from __future__ import annotations

import os
import subprocess

#: Буфер трубы ответов: с запасом больше наибольшего ответа (~165 КБ) и двух ответов конвейера (PIPELINE_DEPTH).
REPLY_PIPE_BYTES = 1 << 20

REPLY_PIPE_WIDE = "ENVELOPE_DOMAIN_POOL_REPLY_PIPE_WIDE"
REPLY_PIPE_SYSTEM = "ENVELOPE_DOMAIN_POOL_REPLY_PIPE_SYSTEM"
REPLY_PIPE_WIDE_UNAVAILABLE = "ENVELOPE_DOMAIN_POOL_REPLY_PIPE_WIDE_UNAVAILABLE"


def _create_pipe(size: int) -> tuple[int, int]:
    """`(дескриптор чтения, дескриптор записи)` трубы Windows с буфером `size`; обе ручки не наследуются."""

    import _winapi
    import msvcrt

    read_handle, write_handle = _winapi.CreatePipe(None, size)
    try:
        read_fd = msvcrt.open_osfhandle(read_handle, os.O_RDONLY)
    except Exception:
        _winapi.CloseHandle(read_handle)
        _winapi.CloseHandle(write_handle)
        raise
    try:
        write_fd = msvcrt.open_osfhandle(write_handle, 0)
    except Exception:
        os.close(read_fd)
        _winapi.CloseHandle(write_handle)
        raise
    return read_fd, write_fd


def open_reply_pipe(size: int = REPLY_PIPE_BYTES, *, create=_create_pipe):
    """`(stdout для Popen, поток чтения родителя либо None, исход, причина)`.

    Широкая труба: stdout - дескриптор записи (вызывающий закрывает его после `Popen`, см. `close_child_end`), поток чтения - его второй конец.
    Иначе stdout - `subprocess.PIPE`, а поток чтения берётся у процесса (`process.stdout`).
    """

    if os.name != "nt":
        return subprocess.PIPE, None, REPLY_PIPE_SYSTEM, ""
    try:
        read_fd, write_fd = create(size)
    except Exception as exc:  # noqa: BLE001 - труба по умолчанию отвечает тем же, исход назван
        reason = f"{type(exc).__name__}: {exc}"
        print(f"[CFTUV][EnvelopeDomainPool] {REPLY_PIPE_WIDE_UNAVAILABLE}: {reason}; the worker replies through the system pipe", flush=True)
        return subprocess.PIPE, None, REPLY_PIPE_WIDE_UNAVAILABLE, reason
    return write_fd, os.fdopen(read_fd, "rb"), REPLY_PIPE_WIDE, ""


def close_child_end(stdout) -> None:
    """Родитель закрывает свою копию конца записи широкой трубы после `Popen` (у ребёнка своя): иначе конец потока ответов не наступит никогда."""

    if stdout is not subprocess.PIPE:
        os.close(stdout)


__all__ = (
    "REPLY_PIPE_BYTES",
    "REPLY_PIPE_SYSTEM",
    "REPLY_PIPE_WIDE",
    "REPLY_PIPE_WIDE_UNAVAILABLE",
    "close_child_end",
    "open_reply_pipe",
)
