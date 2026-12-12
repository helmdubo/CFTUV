"""TICK_DOMAIN_PINNED_V1: the Python reference the native drag tick (`native/cftuv-tick`) mirrors, pinned at run time.

The tick answers a lean domain the way the reference's `produce_domain(lean=True)` does, and the reference still runs in the product (the cold press,
the domains the tick declines, the pool's fallback). A reference that moved while the Rust did not would mix two laws in one mesh, so the verdict of the
tick is the AND of everything its answer depends on (`verdict`, `status`):

* TICK_PIN_CLOSURE_V1 - what the crate mirrors of the trees, as CLOSURES: the roots (`KERNEL_ROOTS` of `cftuv_envelope`, `HOST_ROOTS` of the add-on) and
  every definition and module-level binding they reach BY NAME through their own tree (same-module helpers, `from` imports of the tree, attributes of a
  module of the tree, imports inside a body), read from the source TEXT (`pin.read_source`, `pin.source_bindings`: nothing is imported, nothing live is
  read). The pin is one digest per file of the closure (`KERNEL_CLOSURE`, `HOST_CLOSURE`): the texts of its members, so an edited helper, a new helper, a
  helper no longer reached or a rebound import is a moved file, named. The kernel closure starts also where the host closure leaves its tree (the kernel
  names the add-on's lean path reads). A file another linked operation pins whole is walked through but not digested here (its own pin holds it). The
  digests are a function of the text alone (the same on every interpreter and platform) and name files by their path in the tree, so the add-on's installed
  package name does not move them (TICK_PIN_PACKAGE_FREE_V1). Under the whole-reference verdict (`pin.certified`: the installed kernel IS the tree the build
  embeds and certified) the kernel closure is not walked. The host is verified separately against complete source files, falling back
  to the host closure on any difference.
* TICK_PIN_LINKED_V1 - the verdicts of every operation whose Rust the tick crate links (`LINKED_OPERATIONS`, from `native/cftuv-tick/Cargo.toml`): where
  such a verdict is not `available` the cold press runs that stage's Python while the tick would run its Rust; for the Rust-product operations the drift
  of their reference counts too (the tick mirrors more of their files than the stage's Rust does).

The verdict is computed once per process and host package (until `pin.refresh()`). Anything but `available` makes the host decline the run by name
(`envelope_tick_domain._tick_pin`: `UNSUPPORTED:TICK_PORT_STALE: <operation>: <status>`) and the reference ticks; CI fails on a moved closure
(`tests/test_architecture.py`). The tables are renewed with the port by the Rust session: `python -m cftuv_native.tick_pin` prints them from the live trees.
"""

from __future__ import annotations

import ast
import hashlib
import importlib
import sys
from pathlib import Path

from . import pin

OPERATION = "tick_domain"
HOST_OPERATION = "tick_domain.host"
#: The verdict key of the linked operations in `pin._VERDICTS`.
LINKED_OPERATION = "tick_domain.linked"

#: `(file, definition)` of `cftuv_envelope` the crate mirrors (module docs of `native/cftuv-tick/src`): the roots of the kernel closure.
KERNEL_ROOTS = (
    ("materialize/admit.py", "admit_domain"),
    ("materialize/admit.py", "_developable_refusal"),
    ("materialize/admit.py", "_lift_refusal"),
    ("materialize/domain.py", "_assemble"),
    ("materialize/domain.py", "_materialize_domain"),
    ("materialize/domain.py", "_diagnostics"),
    ("materialize/domain.py", "_lift_of"),
    ("materialize/domain.py", "_counters"),
    ("materialize/domain.py", "_chord_counters"),
    ("materialize/domain.py", "_at_host_positions"),
    ("materialize/parametric.py", "certificate_of"),
    ("materialize/parametric.py", "_certificate"),
    ("materialize/parametric.py", "_clip_slopes"),
    ("materialize/parametric.py", "_step_for"),
    ("materialize/parametric.py", "_fact_slopes"),
    ("materialize/step.py", "_step_domain"),
    ("materialize/step.py", "_Recorder"),
    ("materialize/memo.py", "MaterializeMemoV1"),
    ("reference/planar_types.py", "ExactScalar"),
    ("materialize/interval.py", "alpha_interval"),
    ("materialize/interval.py", "_interval_between"),
    ("materialize/chord_station.py", "station_chord_vertices"),
    ("materialize/frames.py", "resolve_frame"),
    ("materialize/assemble.py", "assemble_batch"),
    ("materialize/assemble.py", "settle_topology"),
    ("materialize/assemble.py", "lift_vertices"),
    ("materialize/assemble.py", "Layout"),
    ("materialize/clip.py", "cut_domain"),
    ("materialize/clip.py", "piece_triangles"),
    ("materialize/clip_cells.py", "chord_budget"),
    ("materialize/mesh.py", "exact_mesh"),
    ("materialize/mesh.py", "canonical_triangles"),
    ("materialize/offset_normal.py", "_judge_opposition"),
    ("materialize/offset_normal.py", "opposition_bound"),
    ("materialize/source_lift.py", "lift_source_vertices"),
    ("materialize/source_lift.py", "settle_emitted_faces"),
    ("materialize/source_lift.py", "rebind_offset_normals"),
    ("materialize/silhouette.py", "apply_silhouette"),
    ("materialize/audit.py", "audit_batch"),
    ("materialize/structure.py", "batch_structure"),
    ("wavefront/conveyor.py", "conveyor_coverage"),
)

#: `(file, definition)` of the add-on whose answer the tick gives (`materialized.rs`: `produce_domain`, `lean_result`, the snap notes; `view.rs`: the view
#: and its bytes): the roots of the host closure.
HOST_ROOTS = (
    ("envelope_production_task.py", "produce_domain"),
    ("envelope_production_task.py", "_source_normal"),
    ("envelope_production_task.py", "_summary_normal"),
    ("envelope_production_task.py", "_has_faces_and_vertices"),
    ("envelope_production_result.py", "lean_result"),
    ("envelope_production_view.py", "build_domain_view"),
    ("envelope_production_view.py", "structure_token"),
    ("envelope_snap_retry.py", "snap_scale_notes"),
    ("envelope_view_bytes.py", "encode_view"),
    ("envelope_view_bytes.py", "view_token"),
    ("envelope_tick_buffers.py", "encode_tick_buffers"),
    ("envelope_tick_buffers.py", "decode_tick_buffers"),
    # DRAG-FULL part 1 (`native/cftuv-python/src`, `DRAG_RUST_FILES`): the frame's answers read in one call (`tick_settle.rs`) and the tail's walks
    # (`frame_tally.rs`)
    ("envelope_tick_domain.py", "_read_answer"),
    ("envelope_frame_tally.py", "lean_counter_walk"),
    ("envelope_frame_tally.py", "backend_walk"),
    # DRAG-FULL part 2c (`frame_tally.rs`, RUN_TALLY_NATIVE_V1): the run's counters over its results in one walk
    ("envelope_frame_tally.py", "run_counter_walk"),
    # DRAG-FULL part 2b (`drag_frame.rs`, DRAG_FRAME_FAST_LANE_V1): the fields the parent writes over a ticked result in the same call
    ("envelope_production_result.py", "_placed"),
    ("envelope_kernel_backend.py", "with_preparation_record"),
    # DRAG-FULL part 2d (`sample_rows.rs`, PREVIEW_SAMPLE_ROWS_NATIVE_V1): the sample's domain rows and origins in one call; the materialized mirror of the walks
    ("envelope_width_preview_model.py", "_python_rows"),
    ("envelope_width_preview_model.py", "_has_slopes_to_move"),
    ("envelope_production_result.py", "ProductionDomainResultV1.is_materialized"),
    # DRAG-FULL part 2e (`rebase_views.rs`, REBASED_VIEW_BYTES_V1): the served views of an incremental refresh moved as bytes; the gate of the Python rebase
    ("envelope_width_rebase.py", "rebased_view"),
    ("envelope_width_rebase.py", "rebase_result"),
)

#: The files of `native/cftuv-python/src` that mirror the add-on's drag frame beyond the tick crate (DRAG-FULL): their citations are pinned as the
#: tick crate's are (`tests/test_architecture.py`, TICK_PIN_CITATIONS_V1).
DRAG_RUST_FILES = ("tick_settle.rs", "frame_tally.rs", "drag_frame.rs", "sample_rows.rs", "rebase_views.rs")

#: TICK_PIN_CITATIONS_V1: names a comment of `native/cftuv-tick/src` cites in backticks that resolve to a Python definition outside the closures, and
#: why that is right (`tests/test_architecture.py` fails on a citation that is neither in a closure nor here). `{name as cited: reason}`.
UNPINNED_CITATIONS = {
    "canonical": "a parameter of `map_straight_uv` (straight_uv.rs), not the add-on's `envelope_lazy_preparation.canonical`",
    "chord_row": "the prepared wire's writer (`envelope_prepared_wire`): carried on the wire (PREPARED_DOMAIN_WIRE_V1 schema 3), checked by the tick's decode",
    "decal_offset_text": "the writer of the request's offset text, which the reference and the tick both read (`offset_of` as `Fraction(text)`); a text the tick does not read is a decline of the run (`RUN:`)",
    "decode": "names the Rust `cftuv_prepared::decode` (domain.rs), not the add-on's `hotspot_islands.decode`",
    "lift_law": "a local of the reference's expression `lift_law if lift_law.clips else ...` (admit.rs); the run's law is an argument the tick declines by name (`UNSUPPORTED:LIFT_LAW`)",
}

#: `{file: digest}` of the kernel closure, by file (TICK_PIN_CLOSURE_V1).
KERNEL_CLOSURE: dict = {
    "_annulus_cut.py": "adebb3e51276568cfd9c461f752fa212143736ac67cadaa070a1f1b0d77b223a",
    "_authoring_intent.py": "5e754ae875379f91fc1761b43eeb07bda7f3cea8a9e9a60833008dbe2dd225f0",
    "_corner_treatment.py": "845ac184f2d256d612252448ba78740031673d7d539182dad1361764e1d8510f",
    "_lazy_sympy.py": "9c3db5e3cdd2de820f50e35df8d4a3f9bc29c47a74fd40b9f8a60a08c7022d58",
    "_stretch.py": "081f68290721b7989e4bf31c7c344fbb661a24ee02c2df7acb187b5269a33779",
    "_width_distortion.py": "f26ee66606e10ace04509f962030411637c38f01407b2dcc51f452edd0344a05",
    "backend.py": "137f048322a4a0226e47f051cff3114dba81c4354790a44c26cee92e64376bbf",
    "canonical.py": "cc3450276b2525d0c07b59990b5d27082c093146de017248e79589fb2744f853",
    "codec.py": "a3f30ec7efb6c86cca8823fa5ee53d53f08d0578a5ed4ab0df70ba0829c61a9c",
    "contracts/analysis.py": "30e8cf3d63a75cc4e5a15be4c46bc83780cd81b8a574086928fd28c8dff3fd14",
    "contracts/envelopes.py": "3ac9796b4f888b0ae33e8d9b1371d52268ba6354865395fac4bdcc10c07429f2",
    "contracts/lineage.py": "fff2c595eb23eb0b84ada2495269463839c0d4e7a631cc4482b16afa948c8a07",
    "contracts/metric.py": "741335ef61dab0efe9f06a588f8ff65f7230655b49bc4624b3244c550d6befb3",
    "contracts/plan.py": "ae1d593e3d43939289051091bb82f3e260c82ae77e8e80ae062c3c70843e54c4",
    "contracts/surface.py": "94003f789c2809b5c1f74752e8fb1a58205adcf2c2586b55e7c8e001d1ac7367",
    "domain_preparation.py": "1b5f5c97653e45d13b903f311656293ee3059f473be161224237154255a0d2ef",
    "ids.py": "1d700d06c582f355f2b40359e97846297f8284c87031a646a39c26a98ba907a7",
    "materialize/admit.py": "7633f2171b091a3d5f3ce95d65045ac86785ed577d05e151987b7924af191cfd",
    "materialize/audit.py": "853b7a82dabca689ea3b0e34b3a982852a9187f2a4845bdcec94d9301c350ff9",
    "materialize/batch_readers.py": "e4f6a5c843a0fea1452fe5d03abd1cbafb17aa77ec1d9d5dadf95fd3d2d45c0a",
    "materialize/chord_station.py": "9723aa82c20445c6325e954656ac4180507bb7504adc151714512596effda430",
    "materialize/clip_memo.py": "55b3b1543c971b9707e3355ff70dbab7e5e7eb9ce0f7619c1d11095bd2fa72c5",
    "materialize/domain.py": "cb9a2d73f92a1095d8b609de65585040ab7aa5d920267352453b2a7bf56ca06f",
    "materialize/interval.py": "d368fff63fcdef97e624eba4e58cf8618031cb2de89c8c1e87ba6a142f80d5ea",
    "materialize/memo.py": "e23388e0c1a8c241531d35ec31acec3111782b7918951630262c90e0ce0ce81d",
    "materialize/parametric.py": "96d0d99229a23de94050efa925e8e73ae8329e6cebf08da29723585cadc88712",
    "materialize/stations.py": "67c029e5aa902e08161927503ef1397f3da30a2b49db403c64b050f1f9c370ed",
    "materialize/step.py": "e3b9789d06de86e39dd31bb07e1391090059c058b61bb3a7943d22b1965702da",
    "materialize/structure.py": "96d68c40e315870d33ce861857115aafa9fc5a4e9702d769842482e8d1c22b77",
    "materialize/uv_straighten.py": "795140e8f5e592661b8408973424f2841c6285a5c7ae8bb4c1a351e3151e1f8d",
    "outcomes.py": "83d91fb5471db74b4ff4a32c5bde265169183e746dff3a02b97920c050342f9b",
    "planar_metric.py": "f723a89286ab41d768a0c45c4246b8ffd5b9e42d59c6a87c300495dcc729edf6",
    "reference/alpha_bounds.py": "11875f1adddb3de5df3c373e12d935ec6d3efd3cb79f8b1b3bf8cce9d3ebb7c8",
    "reference/boundary.py": "57838a6e717e90df9ff6fbc0c7d928165ad76402aa372079a84e7afd81954ca5",
    "reference/common.py": "9db48f24963f31ae3334215aee70abf27f0c46600c056d0cf63f827b1996f758",
    "reference/contracts.py": "1d94e4a718ba5a898fe25b62620101181e78048fc7e4066645cc575082160f69",
    "reference/density_shell_events.py": "4de521308888304bafa631ff700b2db25a0f80c4c23463fe27bf2703d932cdb8",
    "reference/domain_geometry.py": "6dcee9559a652b669165dd83710673ebf7b468b6e2e7d8a6642f1aea2625e8f0",
    "reference/planar_types.py": "f6c05b96aebd65292c9a1d54f71e33b4404945d7df41c5a97207334edd9425aa",
    "reference/provenance.py": "68a271147d66c12b9a7d47cf524df3dcf820d9047826a5f47471cd27dca62d0b",
    "reference/raw_coverage.py": "94366edaaf31edd71dc38dfb629f462063140a50d3ad81eda7b5e16471378e8e",
    "reference/strip.py": "1db0326820e7fa5e75f4aaf49018c731388a6aab7f3eb3e96adb23851125e88e",
    "reference/symbolic_backend.py": "77c27ba6c578ecf64dad07611103acdb7674fd4aa6fff9a40733b66bbe5a34c6",
    "robust/grid.py": "d8be24cbfa30c4fb88bd5a1df954f8c231ad6f9ecf1d5a2383169f72e3fb716f",
    "schema.py": "46ca51cb35d53c422af9656552ac675f801fa804287a2cb6d478911a7a517ee9",
    "source_files.py": "f7af264e26a315f967e101af75e9e85ad2c458a148b8459a6239f0e036925d3d",
    "validation.py": "399ce7ab940980c0c4c14ce98920bc3319b2da3a2dc2755f1a8c295e7944e384",
    "validation_issues.py": "869c60edb3acef8b4ed8b7d007944bfaac1421b6152fbff3e6a892cb9aa8b9d2",
    "wavefront/bridge.py": "f0214b53ff6c1c252217551e316ba6d562907d980c8f14c1e88a60e8cf0c948b",
    "wavefront/conveyor.py": "251738e438fa8f0a7217e7f2ec587e70f076bf2b31937a1cfcf962e90a0def06",
    "wavefront/coverage_template.py": "ff7f0c322e70f7abbff4a0c79430a252ccd0582cb68344955ad03f7fdf6a807e",
}

#: `{file: digest}` of the host closure, by file (TICK_PIN_CLOSURE_V1).
HOST_CLOSURE: dict = {
    "envelope_batch_pack.py": "fbbdf01d382db87748d78430fac84f1c54f5a2d83e2606722f0a19113d5d95be",
    "envelope_commit_result.py": "9f7e6c607300a06405afd7215062a642bfc17acc4b3fce2354594dbffddf796b",
    "envelope_content_store.py": "a2e30591f7b407d0b8dd2573d4c4400f6a1c9016b9954e7d5a48a5dd0a0ba45b",
    "envelope_frame_tally.py": "012530384991fab9fe7ab02bc55751e96470f220e0703f1a73e12712e5d33058",
    "envelope_host_labels.py": "c9a482d59726ed86d7351bf37fc41a4973d7a17df14adf6c0a5eff4c4d374213",
    "envelope_kernel_backend.py": "f21ad7dfb9192328bf6d68bab19fe5fde82d96b1aa3195cbc4b521270d082b62",
    "envelope_mesh_assembly.py": "28e5724733593e0d7a5bc50b20542beb2e81e5e4d70602674508859c0ba908d4",
    "envelope_production_export.py": "9d3793abe8066b3b1abc3428a3850bb494cbedb61f863973c57688a53e4a3ff2",
    "envelope_production_result.py": "1c615e97ce8a54e2bada0b6cb53d40af8d99ebd8033366fd08854b7f8f9a1ffb",
    "envelope_production_task.py": "5c41cc1fb787c7cda11daf1773428654e024c7be10ed2c7e5d2123fd7cc88edd",
    "envelope_production_view.py": "25fb7f3cac776bb15386676aa9bca6af391300e1532981165d8ef8803cd68699",
    "envelope_production_weld.py": "7fd99f0af0ca4a6150edffc5844e2709ca31cd6c996bc6bb67119a7925cbc7a4",
    "envelope_request_policy.py": "05c094751447e4d9135966021ba8fd46221308c9a8fefc8de16349525a6d3e55",
    "envelope_slots_pickle.py": "ee7af2aa752b7f45e67b0c769fb783047e6356362707b8b9d5ae51ab21ea1ba5",
    "envelope_snap_retry.py": "8a7eb90cfd1118a69324175160bf966b072ebeb889c446c5d854e6d7fbb95f47",
    "envelope_tick_buffers.py": "54af7745f0388193dde8f6c1fd94eb9b3fabcd9fb336934a30f336972e9adb22",
    "envelope_tick_domain.py": "a95779f6cfa4acda247b9552547943d193260f9777192e0537aad9682be656db",
    "envelope_view_bytes.py": "f9071e83620e5ca1134150c8a757e570c780c0c352cccb9c39bf9154f2ab7050",
    "envelope_width_preview_model.py": "71e6c04c98952f5db19faa916bc089263cbb58a9ea6319ef74ecd04e86765716",
    "envelope_width_rebase.py": "d769813c67c681c8399e9a39c01b0027f7bed488eb3881ecd12df5b9159427fd",
    "surface_ir.py": "64a8e72429aa5fe06027117156065b237af57566ced8cf2404259151f780c91b",
}

#: TICK_PIN_LINKED_V1: `{crate the tick links (transitively, `native/cftuv-tick/Cargo.toml`): the operations whose verdicts stand for it, or why none}`.
#: `tests/test_architecture.py` holds this table equal to the crate's dependencies.
LINKED_CRATES = {
    "cftuv-alpha": ("effective_alpha",),
    "cftuv-analysis": "Blender input before preparation only. A domain tick consumes no mesh analyzer functions or host graph.",
    "cftuv-angular": ("angular",),
    "cftuv-canon": ("coverage", "clip"),
    "cftuv-clip": ("clip", "materialize_hot"),
    "cftuv-core": ("coverage", "cost.template_record", "materialize_hot.event_table"),
    "cftuv-density": ("density",),
    "cftuv-domain-topology": ("cost.resolve_alphas", "effective_alpha", "skeleton", "density"),
    "cftuv-embedding": ("snap_embedding",),
    "cftuv-frame": ("frame",),
    "cftuv-mesh": ("materialize_w1", "materialize_w1.covered_regions"),
    "cftuv-prepared": "the prepared wire: written by the host's writer in the same process (its schema is the tick's input check), no reference of its own",
    "cftuv-radical": ("density",),
    "cftuv-silhouette": ("materialize_hot", "materialize_hot.shaped_tail", "materialize_hot.batch_handle"),
    "cftuv-skeleton": ("skeleton",),
    "cftuv-snapshot": ("snapshot_check",),
    "cftuv-station": ("chain_station",),
    "cftuv-unfold": ("materialize_hot",),
}

#: The operations of `LINKED_CRATES`, in the order the verdict asks them.
LINKED_OPERATIONS = (
    "materialize_hot", "materialize_hot.shaped_tail", "materialize_hot.event_table", "materialize_hot.batch_handle", "materialize_w1",
    "materialize_w1.covered_regions", "clip", "coverage", "effective_alpha", "skeleton", "density", "cost.template_record", "cost.resolve_alphas",
    "chain_station", "angular", "frame", "snap_embedding", "snapshot_check",
)

#: The Rust-product operations among them (`pin.RUST_PRODUCT_OPERATIONS`): available with drift is not available for the tick.
_PRODUCT_LINKED = ("materialize_w1", "clip", "coverage", "effective_alpha", "skeleton", "density", "snap_embedding", "snapshot_check")


# ---- TICK_PIN_CLOSURE_V1: the closure, read from the text -------------------------------------------------------------------------------------------


class _Tree:
    """One tree the closure walks: its root directory, the package names that denote it in an absolute import, and its parsed modules."""

    def __init__(self, root: Path, names: tuple) -> None:
        self.root = root
        self.names = names
        self.parsed: dict = {}

    def module(self, name: str):
        """`(file, lines, tree, bound, is package)` of the tree-relative module `name` (`""` the package itself), `None` when there is no such file."""

        if name not in self.parsed:
            found = None
            base = name.replace(".", "/")
            for file, package in ((f"{base}.py", False), (f"{base}/__init__.py" if base else "__init__.py", True)):
                if not name and not package:
                    continue
                data = pin.read_source(self.root, file)
                if data is not None:
                    text = data.decode("utf-8")
                    tree, bound, _nested = pin.source_bindings(text)
                    found = (file, text.splitlines(keepends=True), tree, bound, package)
                    break
            self.parsed[name] = found
        return self.parsed[name]

    def relative(self, absolute: str):
        """The tree-relative name of an absolute module name, `None` when it is not this tree's."""

        for prefix in self.names:
            if absolute == prefix:
                return ""
            if absolute.startswith(prefix + "."):
                return absolute[len(prefix) + 1 :]
        return None


def _segment(lines, node) -> str:
    first = min([node.lineno, *(item.lineno for item in getattr(node, "decorator_list", ()))])
    return "".join(lines[first - 1 : node.end_lineno])


def _definition(tree, qualified: str):
    body, node = tree.body, None
    for part in qualified.split("."):
        found = [item for item in body if isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) and item.name == part]
        if not found:
            return None
        node = found[-1]
        body = node.body
    return node


def _code_nodes(node):
    """The nodes of `node` but its annotations (a type named only in a hint is not a step of the law)."""

    stack = [node]
    while stack:
        item = stack.pop()
        yield item
        for field, value in ast.iter_fields(item):
            if field in ("annotation", "returns"):
                continue
            if isinstance(value, list):
                stack.extend(child for child in value if isinstance(child, ast.AST))
            elif isinstance(value, ast.AST):
                stack.append(value)


class _Walk:
    """The closure of roots in `tree`; `other` - the tree an absolute import may leave to (the kernel, from the host): such names are `crossed`."""

    def __init__(self, tree: _Tree, other: _Tree | None = None) -> None:
        self.tree = tree
        self.other = other
        self.members: dict = {}  # (module, kind, name) -> node | statements | None (missing)
        self.crossed: set = set()  # (module of `other`, name)

    def run(self, roots, entries=()) -> "_Walk":
        """Walks from the definitions `roots` (`(module, qualified name)`; a missing one is a member named missing) and from the names `entries` (`(module,
        name)` another tree reads: whatever the module binds to the name)."""

        queue = [("def", module, name) for module, name in roots]
        for module, name in entries:
            queue += self._binding(module, name)
        while queue:
            kind, module, name = queue.pop()
            key = (module, kind, name)
            if kind not in ("def", "bind") or key in self.members:
                continue
            found = self.tree.module(module)
            if found is None:
                self.members[key] = None
                continue
            if kind == "def":
                node = _definition(found[2], name)
                self.members[key] = node
                if node is not None:
                    queue += self._references(module, node)
            else:
                statements = found[3].get(name, [])
                self.members[key] = statements
                for statement in statements:
                    if not isinstance(statement, (ast.Import, ast.ImportFrom)):
                        queue += self._references(module, statement)
        return self

    def _binding(self, module: str, name: str) -> list:
        found = self.tree.module(module)
        if found is None:
            return []
        statements = found[3].get(name)
        if not statements:
            sub = f"{module}.{name}" if module else name
            return [("module", sub, "")] if self.tree.module(sub) is not None else []
        targets = []
        for statement in statements:
            if isinstance(statement, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                targets.append(("def", module, name))
            else:
                targets.append(("bind", module, name))
                if isinstance(statement, (ast.Import, ast.ImportFrom)):
                    targets += self._imported(module, statement, name)
        return targets

    def _package(self, module: str) -> list:
        found = self.tree.module(module)
        parts = module.split(".") if module else []
        return parts if found is not None and found[4] else parts[:-1]

    def _imported(self, module: str, statement, name: str) -> list:
        """What the import `statement` of `module` binds to `name`: a definition or binding of the tree, a module of the tree, a name `crossed` into the other tree."""

        if isinstance(statement, ast.Import):
            for alias in statement.names:
                if (alias.asname or alias.name.split(".")[0]) != name:
                    continue
                target = alias.name if alias.asname else alias.name.split(".")[0]
                inside = self.tree.relative(target)
                if inside is not None:
                    return [("module", inside, "")]
                outside = None if self.other is None else self.other.relative(target)
                return [] if outside is None else [("xmodule", outside, "")]
            return []
        if statement.level:
            parts = self._package(module)
            if statement.level - 1 > len(parts):
                return []
            parts = parts[: len(parts) - (statement.level - 1)] + (statement.module.split(".") if statement.module else [])
            base = ".".join(parts)
        else:
            base = self.tree.relative(statement.module or "")
            if base is None:
                outside = None if self.other is None else self.other.relative(statement.module or "")
                if outside is None:
                    return []
                for alias in statement.names:
                    if (alias.asname or alias.name) == name:
                        self.crossed.add((outside, alias.name))
                        sub = f"{outside}.{alias.name}" if outside else alias.name
                        return [("xmodule", sub, "")] if self.other.module(sub) is not None else []
                return []
        for alias in statement.names:
            if (alias.asname or alias.name) == name:
                return self._binding(base, alias.name)
        return []

    def _references(self, module: str, node) -> list:
        """What `node` (a definition or a module-level statement) reads of its module and the tree: names it loads and does not bind itself (or declares
        `global`), names bound by an import inside its body, attributes it reads of a module of the tree."""

        local_imports, stored, loads, attributes, declared = {}, set(), set(), set(), set()
        for item in _code_nodes(node):
            if isinstance(item, ast.Name):
                (loads if isinstance(item.ctx, ast.Load) else stored).add(item.id)
            elif isinstance(item, ast.arg):
                stored.add(item.arg)
            elif isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) and item is not node:
                stored.add(item.name)
            elif isinstance(item, ast.ExceptHandler) and item.name:
                stored.add(item.name)
            elif isinstance(item, (ast.Import, ast.ImportFrom)) and item is not node:
                for alias in item.names:
                    local_imports[(alias.asname or alias.name).split(".")[0]] = item
            elif isinstance(item, ast.Global):
                declared.update(item.names)
            if isinstance(item, ast.Attribute) and isinstance(item.value, ast.Name) and isinstance(item.value.ctx, ast.Load):
                attributes.add((item.value.id, item.attr))
        bound = self.tree.module(module)[3]

        def denote(name):
            if name in local_imports:
                return self._imported(module, local_imports[name], name)
            if name in stored and name not in declared:
                return []
            return self._binding(module, name) if name in bound else []

        targets = []
        for name in sorted(loads):
            targets += denote(name)
        for name, attribute in sorted(attributes):
            for kind, target, _ in denote(name):
                if kind == "module":
                    targets += self._binding(target, attribute)
                elif kind == "xmodule":
                    self.crossed.add((target, attribute))
        return targets

    def files(self, skip=frozenset()) -> dict:
        """`{file: digest}` of the closure (files in `skip` are walked, not digested); a missing root is `{file:name (missing): ""}`."""

        groups: dict = {}
        for (module, kind, name), found in self.members.items():
            parsed = self.tree.module(module)
            if parsed is None or found is None:
                groups.setdefault(f"{module.replace('.', '/') or '__init__'}.py:{name} (missing)", [])
                continue
            file, lines = parsed[0], parsed[1]
            if file in skip:
                continue
            if kind == "def":
                text = f"def {name}\0{_segment(lines, found)}"
            else:
                text = f"bind {name}\0" + "".join(_segment(lines, statement) for statement in found)
            groups.setdefault(file, []).append(text)
        return {file: hashlib.sha256("\x01".join(sorted(texts)).encode("utf-8")).hexdigest() if texts else "" for file, texts in sorted(groups.items())}

    def names(self) -> set:
        """`{(file, qualified name)}` of the definitions of the closure."""

        found = set()
        for (module, kind, name), node in self.members.items():
            parsed = self.tree.module(module)
            if kind == "def" and node is not None and parsed is not None:
                found.add((parsed[0], name))
        return found


def _root(path: str) -> tuple:
    return path[: -len(".py")].replace("/", ".").removesuffix(".__init__").removesuffix("__init__")


def _host_tree(host_package: str) -> _Tree:
    module = sys.modules.get(host_package) or importlib.import_module(host_package)
    return _Tree(Path(list(module.__path__)[0]), tuple(dict.fromkeys((host_package, "cftuv"))))


def _kernel_tree() -> _Tree:
    return _Tree(pin.kernel_root(), ("cftuv_envelope",))


def linked_files() -> frozenset:
    """The kernel files pinned whole by a linked operation (`pin.OPERATION_FILES`, the approved tables of `materialize_hot` and `chain_station`): walked
    through, not digested by the closure."""

    from .chain_station_approved_pins import APPROVED as stations
    from .materialize_hot_approved_pins import APPROVED as hot

    files = {name for operation in _PRODUCT_LINKED for name in pin.OPERATION_FILES[operation]}
    return frozenset(files | set(hot) | set(stations))


def walks(host_package: str = "cftuv", kernel: bool = True) -> tuple:
    """`(host walk, kernel walk or None)`: the closures of `HOST_ROOTS` and of `KERNEL_ROOTS` with the kernel names the host closure reads."""

    kernel_tree = _kernel_tree()
    host = _Walk(_host_tree(host_package), kernel_tree).run([(_root(file), name) for file, name in HOST_ROOTS])
    if not kernel:
        return host, None
    return host, _Walk(kernel_tree).run([(_root(file), name) for file, name in KERNEL_ROOTS], sorted(host.crossed))


def _compared(table: dict, live: dict) -> tuple:
    moved = [file for file in sorted(set(table) | set(live)) if table.get(file) != live.get(file)]
    return tuple(file if file in table and file in live else f"{file} (new)" if file in live else f"{file} (gone)" for file in moved)


def closure_digests(host_package: str = "cftuv", kernel: bool = True) -> tuple:
    """`({file: digest} of the host closure, {file: digest} of the kernel closure or None)` from the live trees."""

    host, walked = walks(host_package, kernel)
    return host.files(), None if walked is None else walked.files(linked_files())


# ---- TICK_PIN_LINKED_V1: the operations the crate links ------------------------------------------------------------------------------------------


def _text(found: tuple) -> str:
    return f"stale({', '.join(found[1])})" if found[0] == "stale" else found[0]


def _cost_moved(table) -> str:
    from . import cost

    moved = []
    for module, name, wanted in table:
        try:
            live = cost.oracle_digest(module, name)
        except (AttributeError, ImportError, OSError, SyntaxError, TypeError):
            live = None
        if live != wanted:
            moved.append(f"{module.replace('.', '/')}.py:{name}" if name else f"{module.replace('.', '/')}.py")
    return f"stale({', '.join(moved) or 'the oracle moved'})"


def _function_drift(table) -> tuple:
    """`file:name` of a `(file, name, digest)` table whose `pin.mirrored_digest` moved (the exact path; nothing under `pin.certified`)."""

    if pin.certified():
        return ()
    moved = []
    for file, name, wanted in table:
        try:
            target = importlib.import_module("cftuv_envelope." + file[: -len(".py")].replace("/", "."))
            for part in name.split("."):
                target = getattr(target, part)
            live = pin.mirrored_digest(target)
        except (AttributeError, ImportError, OSError, TypeError):
            live = None
        if live != wanted:
            moved.append(f"{file}:{name}")
    return tuple(moved)


def _linked_status(operation: str) -> str:
    """The status of one linked operation for the tick: `available`, or its verdict's text; a Rust-product operation with a drifted reference is
    `drift(names)` (its runtime stays available, the tick does not)."""

    from . import chain_station_op, cost, materialize_hot_op, materialize_w1_op

    if operation == "materialize_hot":
        return materialize_hot_op.status()
    if operation == "materialize_hot.shaped_tail":
        return _text(materialize_hot_op.tail_verdict())
    if operation == "materialize_hot.event_table":
        return _text(materialize_hot_op.event_table_verdict())
    if operation == "materialize_hot.batch_handle":
        return _text(materialize_hot_op.handle_verdict())
    if operation == "materialize_w1.covered_regions":
        return _text(materialize_w1_op.covered_regions_verdict())
    if operation == "cost.template_record":
        return "available" if cost.template_oracle_unchanged() else _cost_moved(cost.TEMPLATE_RECORD_FUNCTIONS)
    if operation == "cost.resolve_alphas":
        return "available" if cost.resolve_alphas_oracle_unchanged() else _cost_moved(cost.RESOLVE_ALPHAS_FUNCTIONS)
    if operation == "chain_station":
        return chain_station_op.status()
    found = pin.status(operation)
    if found != "available":
        return found
    shapes = {"materialize_w1": materialize_w1_op.SHAPE_FUNCTIONS}
    if operation == "effective_alpha":
        from . import effective_alpha_op

        shapes[operation] = effective_alpha_op.SHAPE_FUNCTIONS
    drift = tuple(dict.fromkeys((*pin.drift(operation), *_function_drift(shapes.get(operation, ())))))
    return f"drift({', '.join(drift)})" if drift else "available"


def linked_verdict() -> tuple:
    """`(("operation", "status"), ...)` of the linked operations that are not `available` for the tick; once per process (until `pin.refresh()`).
    Below the floor of the ports it is the floor, one row, first: a table read on an interpreter it does not belong to is not `stale`."""

    if not pin.python_supported():
        return ((LINKED_OPERATION, "unsupported_python"),)
    found = pin._VERDICTS.get(LINKED_OPERATION)
    if found is None:
        rows = []
        for operation in LINKED_OPERATIONS:
            try:
                status = _linked_status(operation)
            except Exception as error:  # noqa: BLE001 - a verdict that cannot be read is not a verdict: named
                status = f"unreadable({type(error).__name__}: {str(error)[:120]})"
            if status != "available":
                rows.append((operation, status))
        found = pin._VERDICTS[LINKED_OPERATION] = tuple(rows)
    return found


# ---- the verdict -------------------------------------------------------------------------------------------------------------------------------


# The exact walk reads these host files and no other host paths (including misses).
# The table of definitions stays authoritative for all other source versions.
HOST_SOURCE_SHA256 = "f146379a89665dd81bf2a3a2210257630db45de4636765b1fdaf545bf837cdb8"


def _host_source_digest(host_package: str) -> str:
    root = _host_tree(host_package).root
    digest = hashlib.sha256(repr((HOST_ROOTS, sorted(HOST_CLOSURE.items()))).encode())
    for name in sorted(HOST_CLOSURE):
        source = pin.read_source(root, name)
        if source is None:
            return ""
        digest.update(hashlib.sha256(source).digest())
    return digest.hexdigest()


def _closure_verdict(host_package: str) -> tuple:
    """`(("tick_domain.host", status), ("tick_domain", status))` rows of the closures that moved; once per process and host package."""

    key = (OPERATION, host_package)
    found = pin._VERDICTS.get(key)
    if found is None:
        rows = []
        try:
            certified = pin.certified()
            if certified and host_package == "cftuv" and _host_source_digest(host_package) == HOST_SOURCE_SHA256:
                host, kernel = HOST_CLOSURE, None
            else:
                host, kernel = closure_digests(host_package, kernel=not certified)
        except (ImportError, OSError, SyntaxError, UnicodeDecodeError, pin.NativePortStale) as error:
            rows.append((OPERATION, f"unreadable({type(error).__name__}: {str(error)[:120]})"))
        else:
            moved = _compared(HOST_CLOSURE, host)
            if moved:
                rows.append((HOST_OPERATION, f"stale({', '.join(moved)})"))
            moved = () if kernel is None else _compared(KERNEL_CLOSURE, kernel)
            if moved:
                rows.append((OPERATION, f"stale({', '.join(moved)})"))
        found = pin._VERDICTS[key] = tuple(rows)
    return found


def verdict(host_package: str = "cftuv") -> tuple:
    """`("available",)`, `("unsupported_python",)` or `("stale", (("operation", "status"), ...))`: the closures and the linked operations; once per process
    and host package (until `pin.refresh()`)."""

    if not pin.python_supported():
        return ("unsupported_python",)
    rows = (*_closure_verdict(host_package), *linked_verdict())
    return ("stale", rows) if rows else ("available",)


def status(host_package: str = "cftuv") -> str:
    """`available`, `unsupported_python` or `<operation>: <status>[; ...]` (the decline names which operation and why)."""

    found = verdict(host_package)
    return "; ".join(f"{operation}: {text}" for operation, text in found[1]) if found[0] == "stale" else found[0]


def _printed(title: str, table: dict) -> None:
    print(f"{title}: dict = {{")
    for file, digest in table.items():
        print(f'    "{file}": "{digest}",')
    print("}")


def main(argv=None) -> int:
    """`python -m cftuv_native.tick_pin [host package]`: prints both closure tables from the live trees (the kernel `cftuv_envelope`, the add-on `cftuv`)."""

    arguments = list(sys.argv[1:] if argv is None else argv)
    host, kernel = closure_digests(arguments[0] if arguments else "cftuv")
    _printed("KERNEL_CLOSURE", kernel)
    _printed("HOST_CLOSURE", host)
    if host == HOST_CLOSURE:
        print(f'HOST_SOURCE_SHA256 = "{_host_source_digest(arguments[0] if arguments else "cftuv")}"')
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = (
    "UNPINNED_CITATIONS",
    "HOST_CLOSURE",
    "HOST_OPERATION",
    "HOST_ROOTS",
    "KERNEL_CLOSURE",
    "KERNEL_ROOTS",
    "LINKED_CRATES",
    "LINKED_OPERATION",
    "LINKED_OPERATIONS",
    "OPERATION",
    "closure_digests",
    "linked_files",
    "linked_verdict",
    "status",
    "verdict",
    "walks",
)
