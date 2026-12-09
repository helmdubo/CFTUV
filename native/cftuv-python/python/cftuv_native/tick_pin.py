"""TICK_DOMAIN_PINNED_V1: the Python reference the native drag tick (`native/cftuv-tick`) mirrors, pinned at run time.

The tick answers a lean domain the way the reference's `produce_domain(lean=True)` does, and the reference still runs in the product (the cold press,
the domains the tick declines, the pool's fallback). A reference that moved while the Rust did not would mix two laws in one mesh, so the functions the
crate mirrors are named here with their digest (`pin.mirrored_digest`: the source and what it reads from its module, MIRRORED_READS_PORTABLE_V1):

* `KERNEL_FUNCTIONS` - of `cftuv_envelope` (most of what the crate mirrors that no other table pins: the admission, the domain's assembly, the
  certificate, the step, the interval, the frames, the batch, the opposition, the source lift); under the whole-reference verdict (`pin.certified`, the
  installed kernel IS the tree the build embeds) they are `available` without the digests.
* `HOST_FUNCTIONS` - of the add-on (`produce_domain`'s lean path, the summary normal, the lean result, the view bytes): outside the kernel tree, so
  always checked, read from the host package the shim names.

The verdict is computed once per process (until `pin.refresh()`). A moved or missing definition makes the host decline the run by name
(`envelope_tick_domain._tick_pin`, `UNSUPPORTED:TICK_PORT_STALE`) and the reference ticks; CI fails on it (`tests/test_architecture.py`). The tables are
renewed with the port by the Rust session: `python -m cftuv_native.tick_pin` prints them from the live tree.
"""

from __future__ import annotations

import importlib
import sys

from . import pin

OPERATION = "tick_domain"
HOST_OPERATION = "tick_domain.host"

#: `(file, definition, digest)` of the kernel functions `cftuv-tick` mirrors (module docs of `native/cftuv-tick/src`).
KERNEL_FUNCTIONS = (
    ("materialize/admit.py", "admit_domain", "9fbdd5df2359cf627e5d0db8624f418fc670650db6870874e6af3f923c848e75"),
    ("materialize/admit.py", "_developable_refusal", "6e485218f0e651589c3cbadb8c310876ad07d5acfa929fbe99c40d6f48841d55"),
    ("materialize/admit.py", "_lift_refusal", "de294f56fb483a8ad69fef038d160fe2735d66b48d2a544384da5e484beff492"),
    ("materialize/domain.py", "_assemble", "39ab68af3ca32425cb4a50676c3da1b26a4dffc36681db8fa6adfe16166bd19a"),
    ("materialize/domain.py", "_materialize_domain", "5c872e889ad1ca9fd510e46034099429589004b7de359079361a580a6732dddc"),
    ("materialize/domain.py", "_diagnostics", "7dfd49c4117da7101aa94cac1998059b375030a2d642138ceb2eb3e334d59662"),
    ("materialize/domain.py", "_lift_of", "ee0f328bf330983a0744a014b8d5661e10fcc412236fd4e54ff6a9c20a41239a"),
    ("materialize/domain.py", "_counters", "8cd009925cebaf880e6655ae89525149c1ab3836eb61521a9c47c81d4faaf1ee"),
    ("materialize/domain.py", "_chord_counters", "83da720340cf63bc418ba39cc404a3b528ff737b7437ea7471e3569a492120c3"),
    ("materialize/domain.py", "_at_host_positions", "eb26c9058aa0119a6a19813f91d8d07b44ab8a9cc75040acf26b89dc1605d6e1"),
    ("materialize/parametric.py", "certificate_of", "79986989eba9744c4ad54a4e248675bfb6a4c4f9c1374a415fd3e816c2a8595b"),
    ("materialize/parametric.py", "_certificate", "2ceff293984d3f929e73f710616377cba91665c117ec5ecd53d909148daed3ac"),
    ("materialize/parametric.py", "_clip_slopes", "f02385a5bb6ef7c76d236fd0c899cc7cb6a61432fcc16106b94b464faa45d903"),
    ("materialize/parametric.py", "_step_for", "44a3da6c1f8293f92d13891f9ed588a36001369ada1d39e359b8953d846cabe1"),
    ("materialize/step.py", "_step_domain", "9f6a3462079e6192414488b561a8c89645f870e1ab158658271a393453e0e846"),
    ("materialize/interval.py", "alpha_interval", "552089c3597475a285c035d9bc59f32071b90af1acfcb358afdf81f4fb6954f9"),
    ("materialize/interval.py", "_interval_between", "67b0f0892b61a8b8d7cb3f1a0dc3c4f3ef6b056da02ccc9ef63f3c7d9fba1a97"),
    ("materialize/chord_station.py", "station_chord_vertices", "5fd59e521e06851b1849e0c21ee77a7d7f9a1676ab7f61a3ec0795b76431911b"),
    ("materialize/frames.py", "resolve_frame", "2d341c689b42c6ea7aa7468066302572fbf5f49e81ed57c50df8761fac1e6257"),
    ("materialize/assemble.py", "assemble_batch", "0ac509f232a87c2d3775fa81cf7d570aa35e3cfc508e600cfa870a00e873c1e5"),
    ("materialize/assemble.py", "settle_topology", "c4c85821c489921f2f7b885da45fce586472d92ca54724f758397dc3b84442fc"),
    ("materialize/assemble.py", "lift_vertices", "4423ade3492a58515b23c41902e55d77505957965e04b6f7c14f360e10f0bfab"),
    ("materialize/assemble.py", "Layout", "2869c252b77bcd6ecd3cf75d62de6e35de56c1c0bca91fa747a50c4c053fa029"),
    ("materialize/clip.py", "cut_domain", "73ba9cb8a79c5ed1e0edcd4337866bae117a54e1d8d9b8fe37e3b77f7674fa62"),
    ("materialize/clip.py", "piece_triangles", "eec5fe0ac027ffbaa31a9f74a9fa3317154f936bf668caceae7655dbde6a2cc7"),
    ("materialize/clip_cells.py", "chord_budget", "8ebef1e1d8c82ea525e4d0c782ff5a80faafd695b73488d97953f3328857e8e7"),
    ("materialize/mesh.py", "exact_mesh", "45ce9997fac627171485fe2e8e72e19c4a6b4102a03b38154936ea0ed7e5699f"),
    ("materialize/mesh.py", "canonical_triangles", "ec05b7dc5aae6fa5e8f74e81022151ee0c791f8a6624163f11e8d47a477c4111"),
    ("materialize/offset_normal.py", "_judge_opposition", "cd0d62f145159378bcad27d0aed123020043be80d6fe2f928b6bc6429f462f65"),
    ("materialize/offset_normal.py", "opposition_bound", "8ae1d70a9ddb1e25c4043b3eb17b275501455af700d0c775b586b20d70dc9a41"),
    ("materialize/source_lift.py", "lift_source_vertices", "4fce4f0c606cdaee5c9f8570f6e710728497bd6579abcc43b624f99723dba717"),
    ("materialize/source_lift.py", "settle_emitted_faces", "63b29fd2adb73e8e755be64be6299eed36fedb1682bf279f09b038b56e8da2de"),
    ("materialize/source_lift.py", "rebind_offset_normals", "983877c073d5f0146373191a043ccbbfccdf8d1cfe082132bb7e6cbe5656f417"),
    ("materialize/silhouette.py", "apply_silhouette", "eabb71fe3ab4cf3bfe16b60a30f602b24143c37705d20e053fec3abbf7b845c7"),
    ("materialize/audit.py", "audit_batch", "0cb340cef2df71528085188c7f2d59b910968e86f1ba7023c4e21c0816c21eeb"),
    ("materialize/structure.py", "batch_structure", "31f6368c19fdae193a7c8252947977028e7e53271f7bc028989e722910cde176"),
    ("wavefront/conveyor.py", "conveyor_coverage", "ce1e3ad9bd8df2d58abbe1851875b9b3fbf62f9a7f4a68186a00f7125e6f48f0"),
)

#: `(file, definition, digest)` of the add-on functions whose answer the tick gives (`materialized.rs`: `produce_domain`, `lean_result`; `view.rs`: the view bytes).
HOST_FUNCTIONS = (
    ("envelope_production_task.py", "produce_domain", "cf5ebfb9d0dac38b48b407f0426ae5d25f03c8350132755f003558abe7d47ab5"),
    ("envelope_production_task.py", "_source_normal", "db260a972f88fc70b995de3b7f6feaf8aa051ef2a7912c15eba77bad831c9e1d"),
    ("envelope_production_task.py", "_summary_normal", "31d7265020d3dff856d6e35cc32bb152e226f0ad342d5d8835e80f76052fb6da"),
    ("envelope_production_task.py", "_has_faces_and_vertices", "cf09c9835d0e86132306ff0e52523e30269c76c2cb4acdeb8a0467524836ea37"),
    ("envelope_production_result.py", "lean_result", "0dc827cd93eb6e63b798afa5dcbb51becb6b7162ac275672e6ef7a894d372a84"),
    ("envelope_view_bytes.py", "encode_view", "b4f361221e44d180ab67dc73852e205ee029a747d509603f70edb8df63ec453c"),
    ("envelope_view_bytes.py", "_encode", "ae2068ae6587a16184d5c56bb2fb07f1144f1fd4ae0548b88d26daf159a6f026"),
    ("envelope_view_bytes.py", "_pack", "4a2e0425c782a0c2dd23837c78a8700a21bd5f39c14f5385daf720cf81280baa"),
    ("envelope_view_bytes.py", "_float_rows", "9a44f26e57b82eb830a0da5329f5678993eaec6c59170b1bf5c164b9e13cfce8"),
    ("envelope_view_bytes.py", "_index_rows", "55a74da7c6e039b4906cebe4668e33bfbb9fda658a50f18108963d60a8d86e10"),
    ("envelope_view_bytes.py", "view_token", "fb407a9a0a9f01f7aa0798a1b112bbb67c7dc049dc9ff2bbf974d500a35e1c55"),
)


def _module_name(package: str, file: str) -> str:
    return f"{package}.{file[: -len('.py')].replace('/', '.')}"


def live_digest(package: str, file: str, name: str):
    """The digest of a definition as the live module of `package` has it (`pin.mirrored_digest`), or `None` (the module or the definition is gone)."""

    try:
        target = importlib.import_module(_module_name(package, file))
        for part in name.split("."):
            target = getattr(target, part)
        return pin.mirrored_digest(target)
    except (AttributeError, ImportError, OSError, TypeError):
        return None


def _table_verdict(key, package: str, table) -> tuple:
    found = pin._VERDICTS.get(key)
    if found is None:
        stale = tuple(f"{file}:{name}" for file, name, wanted in table if live_digest(package, file, name) != wanted)
        found = pin._VERDICTS[key] = ("stale", stale) if stale else ("available",)
    return found


def verdict(host_package: str = "cftuv") -> tuple:
    """`("available",)`, `("unsupported_python",)` or `("stale", names)` of both tables; once per process and host package (until `pin.refresh()`)."""

    if not pin.python_supported():
        return ("unsupported_python",)
    if pin.certified():
        # PIN_REFERENCE_CERTIFIED_V1: the digests of the kernel functions are the exact path's (a function of the certified tree's text)
        kernel = pin._VERDICTS.setdefault(OPERATION, ("available",))
    else:
        kernel = _table_verdict(OPERATION, "cftuv_envelope", KERNEL_FUNCTIONS)
    host = _table_verdict((HOST_OPERATION, host_package), host_package, HOST_FUNCTIONS)
    stale = (*(kernel[1] if kernel[0] == "stale" else ()), *(host[1] if host[0] == "stale" else ()))
    return ("stale", stale) if stale else ("available",)


def status(host_package: str = "cftuv") -> str:
    """`available`, `unsupported_python` or `stale(file:definition, ...)`."""

    found = verdict(host_package)
    return f"stale({', '.join(found[1])})" if found[0] == "stale" else found[0]


def main(argv=None) -> int:
    """`python -m cftuv_native.tick_pin [host package]`: prints both tables from the live trees (the kernel `cftuv_envelope`, the add-on `cftuv`)."""

    arguments = list(sys.argv[1:] if argv is None else argv)
    package = arguments[0] if arguments else "cftuv"
    for title, source, table in (("KERNEL_FUNCTIONS", "cftuv_envelope", KERNEL_FUNCTIONS), ("HOST_FUNCTIONS", package, HOST_FUNCTIONS)):
        print(f"{title} = (")
        for file, name, _wanted in table:
            print(f'    ("{file}", "{name}", "{live_digest(source, file, name)}"),')
        print(")")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = ("HOST_FUNCTIONS", "HOST_OPERATION", "KERNEL_FUNCTIONS", "OPERATION", "live_digest", "status", "verdict")
