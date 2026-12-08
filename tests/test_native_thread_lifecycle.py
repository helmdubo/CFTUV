"""MIMALLOC_V2_V1: the extension survives being first loaded on a thread that then exits, followed by many short-lived threads calling into it.

That is the drag in Blender: every width tick runs on a fresh `threading.Thread`, and the first call into `_core` can come from one of them. With
mimalloc v3 the next threads then read a theap whose `tld` is NULL and the process dies with EXCEPTION_ACCESS_VIOLATION in `_mi_subproc`
(reproduced in under a second of churn); the v2 line does not.
"""
from __future__ import annotations

import os
import subprocess
import sys
import textwrap

import pytest

try:
    import cftuv_native  # noqa: F401
except ModuleNotFoundError as error:
    if error.name != "cftuv_native":
        raise
    pytest.skip("cftuv_native is not built; the allocator of the extension cannot be exercised", allow_module_level=True)

SCRIPT = textwrap.dedent(
    """
    import os, random, sys, threading
    from importlib import import_module

    def first_load():
        import_module("cftuv_native").pack_cold_reply_v1(b"first" * 64)

    loader = threading.Thread(target=first_load)
    loader.start()
    loader.join()
    core = import_module("cftuv_native")  # the shim, already loaded by the thread above: this only binds it
    payloads = [os.urandom(size) for size in (64, 1000, 17000, 300000)]
    kept, lock = [], threading.Lock()

    def tick(rounds):
        rng = random.Random()
        for _ in range(rounds):
            data = rng.choice(payloads)
            checksum, block = core.pack_cold_reply_v1(data)
            assert core.unpack_cold_reply_v1(len(data), checksum, block) == data
            with lock:
                kept.append(block)
                del kept[: max(0, len(kept) - 64)]

    live, spawned = [], 0
    while spawned < int(sys.argv[1]):
        live = [thread for thread in live if thread.is_alive()]
        while len(live) < 6 and spawned < int(sys.argv[1]):
            thread = threading.Thread(target=tick, args=(random.randrange(1, 6),))
            thread.start()
            live.append(thread)
            spawned += 1
        tick(1)
    for thread in live:
        thread.join()
    print("SURVIVED", spawned)
    """
)


@pytest.mark.skipif(os.name != "nt", reason="the crash is in mimalloc's Windows thread-local slot path")
def test_the_extension_survives_its_first_load_on_a_thread_that_exits():
    completed = subprocess.run([sys.executable, "-c", SCRIPT, "4000"], capture_output=True, text=True, timeout=300)
    assert completed.returncode == 0, f"exit 0x{completed.returncode & 0xFFFFFFFF:08X}: {completed.stderr[-600:]}"
    assert completed.stdout.strip().endswith("SURVIVED 4000")
