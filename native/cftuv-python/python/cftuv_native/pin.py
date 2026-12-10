"""The staleness pin: which Python oracle each native operation was ported from, and whether the tree in front of it is that oracle.

A native operation is bit-for-bit equal to ONE version of the Python kernel. The kernel keeps moving (main gets new laws, new
counters), and a port that silently answers for a kernel it was never compared with is worse than no port. So each operation
carries a pin: the sha256 of exactly the oracle source files its Rust code mirrors (line endings normalised to `\\n`, so a
Windows checkout and a Linux one agree). The shim compares the live tree with the pin BEFORE it touches any state and
refuses by name when they differ (`NativePortStale`, the differing files in the message); `native_status()` reports the same
verdict per operation. There is no fallback to Python in the shim: the caller that switches backends decides what a refusal means.

Catching up with a moved oracle is a separate, deliberate step (a delta port, a corpus re-export, a new pin: `python -m
cftuv_native.pin` prints the digests of the tree it is run against). Nothing here repairs a pin.

What is pinned is the SOURCE FILES the port mirrors, not the whole kernel: an edit elsewhere (a new host law, a new
contract) does not stale a port that does not read it. A file the port mirrors only by NAME (the enum members and slot names
of the classes the result is built from) is checked structurally when the operation binds its classes (`check_shapes`).

The verdict is computed once per process per operation (the oracle in memory is the oracle on disk at that moment; a module
reload is a new process for this purpose) and kept; `refresh()` forgets it. This module imports no extension.

PIN_REFERENCE_CERTIFIED_V1 (the product's fast path). The extension embeds the digest of the whole reference tree it was built against (`buildid.py`);
the shim registers it (`register_reference`) and ONE pass over the IMPORTED tree compares it (`certified`; the package is imported for it, its root is
`cftuv_envelope.__path__`, and every later call compares that root with the one hashed). Equal: every file pin is read from that pass,
and the exact per-function machinery is skipped - the digests of the mirrored functions (`mirrored_digest`, `cost.oracle_digest`), the density closure's
sources and its per-call probes, the angular per-call anchors - because each of those is a function of the tree's text (MIRRORED_READS_PORTABLE_V1) or a
guard against a live rebinding the product never does, and the build tree's exact verdicts are what CI proves (`CFTUV_NATIVE_PINS=exact`). What stays: the
interpreter floor, the file pins, the structural shapes at bind (`check_shapes`), the cheap live constants (`frame_op`, `cost.density_bindings_oracle_unchanged`)
and the SymPy/mpmath versions (the environment, not the tree), once per process, and the angular anchors per call (they guard host `cftuv.*` objects and
SymPy, which the reference digest does not cover). Different, refused by the rule (a link, a sourceless module: PIN_REFERENCE_TREE_REFUSED_V1), or
`CFTUV_NATIVE_PINS=exact`: every verdict is the exact one. The pass is the kernel's own (`cftuv_envelope.source_files`, SOURCE_PASS_SHARED_V1: the code
identities read the same one). A kernel edited after the pass needs a new process (or `refresh()`): nothing re-reads on an mtime (PIN_KERNEL_EDIT_NEEDS_NEW_PROCESS_V1).

CONTRACT_PARITY_V1 (NATIVE_PATH_PRODUCT_CONTRACT_V1). For the operations where Rust IS the product and Python the frozen reference
(`RUST_PRODUCT_OPERATIONS`) a moved reference is NOT a refusal at runtime: the port stays `available`, and the drift (the files, the mirrored
functions, the density closure entries that differ from the pin) is reported by `native_status()` under `REFERENCE_DRIFT_KEY` and by
`reference_drift()`. The executable guard of the pin is in CI (`tests/test_architecture.py`: a pinned file or a mirrored function that changed
without a refreshed pin fails the suite), so an edit of the reference stays deliberate but never takes the owner's product down. What still
refuses by name for those operations is a STRUCTURAL change the Rust side would build wrong objects from (`check_shapes`: slots, fields,
members; the density class shapes and enum subsets). Every other operation (Python still in the product: `frame`, `mesh_assembly`, `angular`,
`radical_v2`) keeps the named refusal `NativePortStale` exactly as before.
"""

from __future__ import annotations

import hashlib
import importlib.util
import os
import sys
from pathlib import Path

#: The interpreters the differential tests run the ports on (`tools/native_catchup.py test`): 3.11 is the product runtime (Blender 4.5), 3.13 the
#: dev venv and the external pool Python. The kernel no longer depends on the interpreter (the sort of `ClipStageV1._ordered` and the float fold of the
#: offset normal are the explicit CPython 3.11 semantics of `_cpython311.py`, which the native ports mirror), so a version is no longer a semantic
#: reason to refuse; it is a TESTING statement.
TESTED_PYTHON = ((3, 11), (3, 13))

#: The oldest interpreter the ports answer on: the floor of the extension's stable ABI (`abi3-py311`) and of the kernel. An interpreter between or
#: above the tested ones (3.12, 3.14) is served like the tested ones; nothing in the answer or the cost depends on it.
MINIMUM_PYTHON = (3, 11)

#: Source files (relative to the `cftuv_envelope` package) the exact layer and the float filters of BOTH ports mirror.
FOUNDATION = (
    "_radicand_products.py",
    "exact_sqrt_sum.py",
    "exact_sqrt_sum_fused.py",
    "float_filter.py",
    "wavefront/faces.py",
)

#: `wavefront.coverage._coverage_at` and the support line it reads.
COVERAGE_FILES = ("wavefront/coverage.py", "wavefront/event_time.py", *FOUNDATION)

#: `materialize.clip.clip_geometry` with the cells, the snap, the tessellation predicates, the lift of a clip vertex
#: (`lift_surface.BoundSurfaceLiftV1`, `lift.sqrt_sum_binary64`, `offset_normal.blend`, `numeric.LocalPoint3V1`), the node identity
#: (`coalesce.point_key`), the refusal class (`frames.MaterializationRefusal`) and the explicit CPython 3.11 sort and float fold
#: (`_cpython311.sorted_as_cpython311` for `_ordered`, `left_fold_sum` for `blend`).
CLIP_FILES = (
    "_cpython311.py",
    "materialize/clip.py",
    "materialize/clip_cells.py",
    "materialize/clip_snap.py",
    "materialize/coalesce.py",
    "materialize/frames.py",
    "materialize/lift.py",
    "materialize/lift_surface.py",
    "materialize/offset_normal.py",
    "materialize/tessellate.py",
    "numeric.py",
    *FOUNDATION,
)

#: `wavefront.skeleton.build_skeleton` whole: the builder, the event loop, the superlevel transaction (snapshot, plans, the symbolic closure, the runtime commit), the motorcycle graph, the
#: event-time layer and the exact candidate view, the result classes, and the exact layer under all of them (`FOUNDATION`, and the explicit CPython 3.11 sort of the closure's comparator sorts).
SKELETON_FILES = (
    "_cpython311.py",
    "robust/predicates.py",
    "wavefront/candidate_law.py",
    "wavefront/candidate_refusal.py",
    "wavefront/cell_grid.py",
    "wavefront/digest.py",
    "wavefront/event_time.py",
    "wavefront/events.py",
    "wavefront/exact_candidate_view.py",
    "wavefront/exact_identity.py",
    "wavefront/motorcycle.py",
    "wavefront/polygon.py",
    "wavefront/poststate_span.py",
    "wavefront/proof.py",
    "wavefront/skeleton.py",
    "wavefront/superlevel.py",
    "wavefront/superlevel_closure.py",
    "wavefront/superlevel_fixed_point.py",
    "wavefront/superlevel_germ.py",
    "wavefront/superlevel_snapshot.py",
    "wavefront/symbolic_component.py",
    "wavefront/symbolic_edge_closure.py",
    "wavefront/symbolic_edge_fixed_point.py",
    "wavefront/symbolic_f0_overlay.py",
    "wavefront/symbolic_initial_composition.py",
    "wavefront/symbolic_junction_contacts.py",
    "wavefront/symbolic_junction_fixed_point.py",
    "wavefront/symbolic_junction_normalize.py",
    "wavefront/symbolic_mixed_generation.py",
    "wavefront/symbolic_overlay.py",
    "wavefront/symbolic_runtime_commit.py",
    "wavefront/symbolic_sparse_ports.py",
    "wavefront/symbolic_split_endpoint.py",
    "wavefront/symbolic_superlevel_coordinator.py",
    *FOUNDATION,
)

#: `_embedding._compute_source_snap_embedding_certificate` and its leaf helpers (exact segment relations, the physical-edge grouping): the memo wrapper in the same file stays Python and may
#: dispatch the three calls of the leaf; the file is pinned whole, so a change anywhere in it asks for a new pin (`python -m cftuv_native.pin`).
SNAP_EMBEDDING_FILES = ("_embedding.py",)

#: `reference.boundary._native_contacts`: the binary64 prefilter and the contact leaf of the effective-alpha resolver (`reference/boundary_native.py`: `SourceContactFrame`, `contact_candidates_native`), the
#: algebra of `RadicalSumV1` and the text of a rational (`reference/native_exact.py`), the float measure and its constants (`float_filter.py`) and the CPython 3.11 sort of the contacts
#: (`_cpython311.py`). The call site that applies the counts (`reference/boundary.py::_native_contacts`) and the products of `reference/metric.py` change for other reasons, so they are NOT pinned
#: whole: `effective_alpha_op._bind` checks the digest of those three functions when the classes bind (`NativePortStale` naming the function).
EFFECTIVE_ALPHA_FILES = ("_cpython311.py", "float_filter.py", "reference/boundary_native.py", "reference/native_exact.py")

#: `materialize.mesh.exact_mesh` and `mesh.canonical_triangles` (W1 of the MATERIALIZE chain): the exact mesh (`mesh.py`, pinned whole), the partition law (`convex_partition.py`), the
#: tessellation predicates (`tessellate.py`), the node identity (`coalesce.point_key`, `lattice_node`), the refusal class (`frames.MaterializationRefusal`), the text of a station
#: (`lift.enclosure_midpoint`, read by `mesh.decimal_of`) and the exact layer under all of them. `stations.py` (the run formulas `station_of`, `transverse_of`, `transverse_root`, the join tables)
#: is shared with the table construction and is NOT pinned whole: `materialize_w1_op.bind` checks the digest of those functions.
MATERIALIZE_W1_FILES = (
    "materialize/mesh.py",
    "materialize/convex_partition.py",
    "materialize/tessellate.py",
    "materialize/coalesce.py",
    "materialize/frames.py",
    "materialize/lift.py",
    *FOUNDATION,
)

#: `validation_snapshot.validate_analysis_snapshot` (the structural pass of the snapshot validator, pinned whole), the zero-length edge check (`validation_source_edges.py`), the cheap sign path of the
#: angle certificate (`reference/angle_certificate_sign.py`) and `numeric.canonical_primitive_normal` (the plane normal the wire accepts; `numeric.py` is shared with the clip pin). The functions of the files that
#: change for other reasons (`validation_metric.py`, `reference/validation.py`, `reference/metric.py`, `robust/grid.py`, ...) are checked by the digest of their source when the classes bind
#: (`snapshot_check_op.SHAPE_FUNCTIONS`), not pinned whole.
SNAPSHOT_CHECK_FILES = ("validation_snapshot.py", "validation_source_edges.py", "reference/angle_certificate_sign.py", "numeric.py")

#: `planar_metric.build_rational_affine_planar_metric` for a patch that is exactly planar after the source snap (EXPORT: the frame admission): the builder and its ladder (`planar_metric.py`, pinned
#: whole: the Python rungs above the first are the decline road and stay the oracle), the window, the scale search and the snap (`source_grid.py`, `robust/snapping.py`: the window and the
#: admissible scales; `robust/grid.py`: `snap_value` and the grid spec), the declared authoring error and detail (`_authoring_intent.py`), the exact Newell normal and the embedding certificate
#: (`_embedding.py`, the file of the `snap_embedding` pin) and the canonical primitive normal (`numeric.py`). The contracts the result is built from (`contracts/metric.py`) and the angle certificate
#: path the count of restored right corners relies on (`reference/angle_measure.py`) change for other reasons: `frame_op._bind` checks the digest of the functions the port mirrors when the classes bind.
FRAME_FILES = ("planar_metric.py", "source_grid.py", "_authoring_intent.py", "robust/grid.py", "robust/snapping.py", "_embedding.py", "numeric.py")

#: `reference/radical_v2.py`: the ORACLE of `RadicalSumV2` (slice S2), which `native/cftuv-radical` mirrors bit for bit (prices, refusals, texts, wires). A CAPABILITY of the extension (`radical_v2_eval`, the
#: differential and bench entry), not a product stage: no host consumer reads it yet (R3 ports the density core onto it), so it is NOT in `RUST_ONLY_OPERATIONS` and the oracle may still move; a move
#: makes the mirror `stale(reference/radical_v2.py)` until the port catches up and the pin is reissued.
RADICAL_V2_FILES = ("reference/radical_v2.py",)

#: Полный Density oracle и узкие shared зависимости; glue не закрепляется целиком.
DENSITY_CLOSURE_DIGEST = "118b9bbcc124a33f25fb8c57a8d6110efd9c81d3ec6bf0c2a6d8d164c7654b08"

DENSITY_FILES = (
    "reference/adaptive_density_fan.py", "reference/adaptive_density_atlas.py", "reference/adaptive_density_band.py",
    "reference/density_residual.py", "reference/density_projective.py", "reference/density_binding_types.py", "reference/density_fan_types.py",
    "reference/density_raw_frontend_v1.py", "reference/density_raw_noise_v1.py", "reference/density_owned_laws_v1.py",
    "reference/density_construct_v1.py", "reference/density_scalar_v2.py", "reference/density_angle_v1.py",
    "reference/density_angle_value_v1.py", "reference/density_trig_v1.py", "reference/density_shell_v2.py",
    "reference/density_oracle_v1.py", "reference/density_controller_v1.py", "reference/density_result_v1.py",
    "reference/radical_v2.py", "exact_sqrt_sum.py", "_radicand_products.py", "float_filter.py",
    "reference/density_attempt_memo_v1.py",
)

#: ANGULAR: the kernel files whose objects the binding of the frozen host oracle `_build_angular_relations_reference` reads (the kernel part of the source files of
#: the offline pin candidate, `tools/native_angular_pins.py`). A file-level guard like the lists above; the function-level pins are `angular_op.APPROVED_PINS`, and
#: while that table is empty the stage stays `unavailable` whatever these digests say (`angular_op.status`).
ANGULAR_FILES = ("contracts/analysis.py", "contracts/metric.py", "ids.py", "numeric.py", "reference/angle_measure.py", "reference/metric.py", "reference/planar_types.py")

#: `mesh_checks` (MESH_ASSEMBLY_NATIVE_V1): the checks of the assembled decal mesh in the main process.
MESH_ASSEMBLY_FILES = ("_cpython311.py", "mesh_checks.py", "mesh_glue.py", "mesh_weld.py")

OPERATION_FILES = {
    "coverage": COVERAGE_FILES,
    "clip": CLIP_FILES,
    "skeleton": SKELETON_FILES,
    "snap_embedding": SNAP_EMBEDDING_FILES,
    "effective_alpha": EFFECTIVE_ALPHA_FILES,
    "materialize_w1": MATERIALIZE_W1_FILES,
    "snapshot_check": SNAPSHOT_CHECK_FILES,
    "frame": FRAME_FILES,
    "radical_v2": RADICAL_V2_FILES,
    "density": DENSITY_FILES,
    "angular": ANGULAR_FILES,
    "mesh_assembly": MESH_ASSEMBLY_FILES,
}

#: CONTRACT_PARITY_V1: the operations whose product is Rust (NATIVE by default) and whose Python files are the frozen reference. A drift of their
#: reference is reported (`reference_drift`), not refused at runtime; `tests/test_architecture.py` reads this tuple and fails CI on the drift instead.
RUST_PRODUCT_OPERATIONS = ("coverage", "clip", "skeleton", "snap_embedding", "effective_alpha", "materialize_w1", "snapshot_check", "density")

#: The key of `native_status()` that names the reference drift of the Rust-product operations (present only when there is drift).
REFERENCE_DRIFT_KEY = "reference_drift"

#: `{file: sha256 of the file with CRLF turned into LF}` of the oracle the ports were compared with (the file lists of the
#: operations above overlap, a file has one digest). Regenerate by `python cftuv_native/pin.py <cftuv_envelope dir>` after a catch-up.
PINS: dict = {
    "_authoring_intent.py": "1404ef8cffb6ee90fab12a70f40c9e299b16b127ef511125cdd378b29e19dbee",
    "_cpython311.py": "d0ce9f6eccb090f0ef1e0615830f0534ac5211615da0d04103934d017e97e034",
    "_embedding.py": "57e849ee98c454ca9702fea0cf1b894cc2f96aa303db7408bffb9ad0f7ae1725",
    "_radicand_products.py": "9d64abad54bd202442384fe79cc9c2f45582bcebf0781043c36968c4cf979f70",
    "exact_sqrt_sum.py": "80abe9927dd193609d32b53103aa6dd663a6bec963549fa90896c0c354fb1741",
    "exact_sqrt_sum_fused.py": "1f7f7d50a56159090eb5c33633221c7ff69cb5a02f4a0e373df949b887e9a9a4",
    "float_filter.py": "ab188717ec92dd5ed45425af9a9f98f7c4e663af82bf01b8ea7e3177775b6346",
    "materialize/clip.py": "9b6083348ee9167241c141db65304d0aa61e70c118b33776f05701d328b8d75c",
    "materialize/clip_cells.py": "8ffc00c1de9c637ad5bc675ba637932d87a48094c6d6dc58b1c61f74c795783b",
    "materialize/clip_snap.py": "1f8997b3dfd6df0585475b6bb6cfcbf110888e6099da8b3120d18b6dcebe1374",
    "materialize/coalesce.py": "6a3f21b7ff98750686ad4fb6c6c14aa550068c8c8d44dd216efc4cfb21669c25",
    "materialize/convex_partition.py": "ce5bb255d58c9d61e53590b44759755f81faed0d131302e04f91816a55d34e19",
    "materialize/frames.py": "99aff370cd9090bb700915d624da0ad2f17ac9bd36348d30b4c5f92c49bfd1f7",
    "materialize/lift.py": "ed91b42e5d6149d30469501922f8d7abfa65168d98043eccb3bdd2a87a78412b",
    "materialize/lift_surface.py": "2d4224e802c033de2e37aaca5c6b153107f889122824a08808f001b474a089ee",
    "materialize/mesh.py": "96e9ac5d5eae6112f2ab1a0f7be78ceffd25a38696720b9e3375d89706982d4e",
    "materialize/offset_normal.py": "c3f0618870b46e438b42c37f8fbaecf5af25fe36b7d73e14e340d952c77c0ef8",
    "materialize/tessellate.py": "f31338338e71822bcf5c0619f8cb4dabdbe7b636bdaecba03b00414cf9493c56",
    "mesh_checks.py": "099e4a3a2bf8a9b75b60a39fadc1ad8b4ebc10a2cbfaf58c622af61049140058",
    "mesh_glue.py": "02dbd9ae929160f9c4b418b790ba2acb9f1300a28b8683e6fe6deba24de40236",
    "mesh_weld.py": "11bcfb408aba930a9b02fa3da3156edb7128f52b4d06c924f78c0415e8fc487c",
    "numeric.py": "bbe162cbaab350b31928c5f2e2d8818e9c898195d1bc529c3062f4104c7de9b9",
    "planar_metric.py": "eba51fedd37424c13be6e34350fe4d9b23e044f7807a7f071f430cdc72cb0f6a",
    "reference/angle_certificate_sign.py": "3114f1d3784f7ebfbda707455fe499fa9496d8b9a340ce692b584764824191be",
    "reference/boundary_native.py": "f9d16e0fea57a9c8c1d274c798fa903bb3ebfe2c35943bdcff5f54ed5db2f9b7",
    "reference/native_exact.py": "61d97739d4d4a708e3a6d138979982ff9c4281013a9e7c1e4de0152cc6f5a3d1",
    "reference/radical_v2.py": "e77eb1091b763567599d6c6e018972f89750f632c5c8ca88a81405d7f1cdc490",
    "robust/grid.py": "3b66b682292f10c42f4d596816ec34426a835c675e0e5af76fbf77aedbb6dd9a",
    "robust/predicates.py": "913a134bb932fa6579072fa82549d086ad975c3b552e0a7d18953526ffe75ff8",
    "robust/snapping.py": "6f725ca1b4c42e8153f38d5bb41023da6655ab76c65d99dec16702a00f77f91b",
    "source_grid.py": "d22b9af8a5103387aa3b5f6e15595f028fc091465e9add04c44dc63db3a1c85b",
    "validation_snapshot.py": "1817684854415e39aae91cbce4fed2eb7bda79bf1b1496b2e0eb67d8d57df856",
    "validation_source_edges.py": "f4958c7f19b2716957531d952ed43c3917299819efb18298cb656fe9ab617f0c",
    "wavefront/candidate_law.py": "d8a84854151b170cc3543ad53d4b0db2eeafb7587cc68e45500e6e4df36fd4c0",
    "wavefront/candidate_refusal.py": "b1ca2217abbfe87286ef49ca1bb17c5121e1889b94700bcbeed9cf4e2aada787",
    "wavefront/cell_grid.py": "e2ef50ff61222345e338ca9836f4281350007039daf40292f383ecba8f60030a",
    "wavefront/coverage.py": "68ef9f695cb3b1f9dbebdee9846a8ce12d65a7cca3c8e6717c08dd256614a238",
    "wavefront/digest.py": "d0b56d73e0da58d196e72541208d7bfd3c91d5d46449573076184ec4b782432f",
    "wavefront/event_time.py": "cf17d5da99d296bc951e0dbe8980967352ccc93e13fd04e98076f07e21467867",
    "wavefront/events.py": "e69a1328c2aac9001f7d0830a6fe5d644d61195e1fb063058584717da288067f",
    "wavefront/exact_candidate_view.py": "64fdb7a4256dfe3e5d6858cb6a29bd18a3b61ab0499d84b1efedf6bf3001a579",
    "wavefront/exact_identity.py": "61479908d3973c37ff45067664b036c4d95ec0df469249074724ff6b13344fde",
    "wavefront/faces.py": "ab52d0a44599a902ec293c278b200300cc4140bc61cb33a2bcadf4c67bad700e",
    "wavefront/motorcycle.py": "4460f277c899186319b405187025b60692187a33d95b14d80d75d907e244866f",
    "wavefront/polygon.py": "d3fe537c884581844cbb62f626af79e6c085332ee53ba647100109e40c84c408",
    "wavefront/poststate_span.py": "37d4b30ccfbe41c09a7071b225148fd0f7a23593fc88637463503a8e5adb4a77",
    "wavefront/proof.py": "093e9b8de7b8e88687f0ce24d184cb434b608ebab2161b9c4e2a8721fa465de0",
    "wavefront/skeleton.py": "c3821dff47eb248adf3e09175b102a9d06c40f6cc317fcfcfd8fcdf927c984b2",
    "wavefront/superlevel.py": "10ff96083fb0b8f8f9868c395e1bec08b1a849125780681a8439002b7921960c",
    "wavefront/superlevel_closure.py": "8d4db91b5635cbb277e3cd3f31381756e395f830ed5bdfc80ae620f5c24f9352",
    "wavefront/superlevel_fixed_point.py": "cda43884788569ff63f4b44b857bd96b158b477ad9cea535486c9d3eb0b7d533",
    "wavefront/superlevel_germ.py": "7063de9c4497322fe1282b3c511a266fe9c20d361be9f35b5febd869778aee02",
    "wavefront/superlevel_snapshot.py": "8a9b948a0b91074b56b5bc780e38a22c33d9c234b21081df4b013f866ce2b38d",
    "wavefront/symbolic_component.py": "3aa84b099a7b676d992d3121410cf09be7715ff2995f6fe2acf7648243cfd84e",
    "wavefront/symbolic_edge_closure.py": "a65b1e50cf870a0f0dda4b10ed83f1b48074e5c3031a1ed36b0a00fb65db6240",
    "wavefront/symbolic_edge_fixed_point.py": "fb375a95860d997289ac57c8a8fa309a5fd45de21f20c4751f877ff17f64779a",
    "wavefront/symbolic_f0_overlay.py": "20abfc7826fa64b30a622095f1e3aa9eea9f668c89fc93c327a93cd0f36eaa87",
    "wavefront/symbolic_initial_composition.py": "725d5fe61e7bd8e1720ac3ae875f6c6966dca9fea6cd1fa0fa84522bdfd22c63",
    "wavefront/symbolic_junction_contacts.py": "94190d9ddc713a7b86db7946327e96c2b4c7790715f0fa21d495b292ec3a4380",
    "wavefront/symbolic_junction_fixed_point.py": "f71bcebe73579ef221244f9bd9b101a6785da5dacf28af7b2fc2f9f4b7059659",
    "wavefront/symbolic_junction_normalize.py": "613a044af6d235185634d4dc4c1c254495ee5905a8628d7e5e7bb185bd5a3b5a",
    "wavefront/symbolic_mixed_generation.py": "ae4e976a9c60e0cc7b39f2c1e7e60646039df05befde2a97c95a6181b3560cbe",
    "wavefront/symbolic_overlay.py": "3a61f6a67868595446504785248ea74ba43f4eb0fa044480dce1eaf2bcd8ed3f",
    "wavefront/symbolic_runtime_commit.py": "047ab115e585ef3952745ec6d710339140bf544068a54a54f804d842fdad4552",
    "wavefront/symbolic_sparse_ports.py": "c50aa17461fcf80880992c92ba8f3ba6e22a1eb32c5c2e343d05cab78874b011",
    "wavefront/symbolic_split_endpoint.py": "406d76af4cf802e5e93eb519c7f41f8fe3eeee0e4e33099f672feb20ba82643f",
    "wavefront/symbolic_superlevel_coordinator.py": "c5a724ec5c3272a6555d052341faede65332f1dc9dd5fadac0233f981ff52165",
    "reference/adaptive_density_fan.py": "2e16e7fed3add96970fbc7fa6261ca19109b152acf44f961ed83d2013ca0d82d",
    "reference/adaptive_density_atlas.py": "d7efdcc7bf906d075c7f490e0a36fa1a8bb082bdb77985fa3341108123cbcf42",
    "reference/adaptive_density_band.py": "ca991d71366fa69b81a355d9d13610001eabc8c362b551c17fbaffa5a803b745",
    "reference/density_residual.py": "932a2e3681c2f25c82aa87b7cdf66740206ddc54147f718a56a2bfcf2416a936",
    "reference/density_projective.py": "207f01523ddfa5cd8d08ebcd4fcd631f8915158e7d8ac3af09cbf17d6cdad36f",
    "reference/density_binding_types.py": "6b6a005545f53343b19f8ee89556ac2dfe6f4f008fa7689ba7f9ecdd73b63886",
    "reference/density_fan_types.py": "74bcadbd0798167175cd89848ee096342d9f8d31b2175f540058334537f8b952",
    "reference/density_raw_frontend_v1.py": "7068df4220bc674bb610c1882e2263d0cf45dff8abbdad9649c3d278c6a72453",
    "reference/density_raw_noise_v1.py": "cd89329a8ab311a2b015c69859cb4356b782096ce3ff3d4ca41c40813a54ff5a",
    "reference/density_owned_laws_v1.py": "d6234417a61c822e577e86df7610f90a5e7c8e886b8184ef332e83fc0755487b",
    "reference/density_construct_v1.py": "fb837236a259739e010dd2b1dbd9927a5cbf5c5835d897c85c8b944445bf8e7d",
    "reference/density_scalar_v2.py": "cc185181f4ad97817951f8d9ebb7e951dc5270fb50678e69eb9842671f9a4635",
    "reference/density_angle_v1.py": "33d317a93e73df6fb6d6113083804b48c6ed943d6957f07021a1682e9793d45e",
    "reference/density_angle_value_v1.py": "68b8da9c3e361c5b678551b2d1c888456eec709083866fdde41aeb75eb5f53ff",
    "reference/density_trig_v1.py": "0a54582b299163f75377df3fe98e2ed72e87ff7cc2f85bcec4118f6b190affaf",
    "reference/density_shell_v2.py": "066e0eae61b24d9ce8337339a2c477faa48f8f06c202b208deab22eb91569cdb",
    "reference/density_oracle_v1.py": "3f337f6db52f5174ae151b4f6e900c1ce4f2af1c93daa7c3da8f275c6a2e8c3b",
    "reference/density_controller_v1.py": "7798442f2e018fae4a75bf03fbecaeb324b32d2984c7f845f5c54a5a58150f24",
    "reference/density_result_v1.py": "c893b9ff34e821bb6a8d97e39a9319b57f0bb27e6bf80749cdaa5e3ce4c5849e",
    "reference/density_attempt_memo_v1.py": "1376063e8aa2e56484b6f1912c2a5f3ba06c2c3c2f1dccbe77d3d7732a6c44a1",
    "contracts/analysis.py": "d5384d422499e60ef4128ca87146edf72346f15be20793810adcb206fe070a42",
    "contracts/metric.py": "9af8de96e3b65dbae6c9b57bc98c109af589584295e10dca5d605f6a0560a5cc",
    "ids.py": "36b918673550a9b72cecfe96d0b52ef88f826347faf52a16074adc218e5a64f3",
    "reference/angle_measure.py": "dc5cbc1158fd0fc146afc9c4a7994cb563b81da0cfc1985137cdba98b0e20173",
    "reference/metric.py": "19a1349e4ea30c32e649bc57d039e167ea0d95ae5d919ce451793fb811228318",
    "reference/planar_types.py": "6c63b1b1ee3ec598062748449f17fc967375b33d9c30a235d5a73531f9911080",
}


class NativePortStale(RuntimeError):
    """The Python oracle moved past the one the native port was compared with: the operation refuses, it does not guess."""


class NativeUnsupportedPython(RuntimeError):
    """The interpreter is older than the floor of the ports (`MINIMUM_PYTHON`, the kernel's and the extension's own)."""


class NativePortUnsupported(RuntimeError):
    """The port declines this input by name (a plane without the table the offset normals are written into, ...): the oracle can do it, the port does not claim to."""


def kernel_root() -> Path:
    """The `cftuv_envelope` package directory of the oracle this process imports: the package is imported (its `__init__` is light) when it is not yet, so
    the tree the pins read is the tree the code comes from, whatever `sys.path` says later."""

    module = sys.modules.get("cftuv_envelope")
    if module is None:
        try:
            module = importlib.import_module("cftuv_envelope")
        except ImportError:
            module = None
    locations = list(getattr(module, "__path__", None) or ())
    if not locations:
        raise NativePortStale("the Python oracle `cftuv_envelope` is not importable: the native ports cannot be checked against it")
    return Path(locations[0])


def read_source(root: Path, name: str) -> bytes | None:
    """The bytes of an oracle file with `\\r\\n` turned into `\\n`; `None` when the file is gone."""

    try:
        return (root / name).read_bytes().replace(b"\r\n", b"\n")
    except FileNotFoundError:
        return None


_READ_SOURCE = read_source


def digest(root: Path, name: str) -> str | None:
    """The sha256 of an oracle file (CRLF as LF), `None` when it is gone. Under the whole-reference verdict (`certified`) a file of the certified tree is read
    from the table of that verdict's one pass over the tree (the same digest, `buildid.reference_file_digests`), not from the disk again."""

    state = _reference()
    if state[0] and str(root) == state[2]:
        return state[3].get(name)
    content = read_source(root, name)
    return None if content is None else hashlib.sha256(content).hexdigest()


#: PIN_REFERENCE_CERTIFIED_V1: the environment variable that chooses how the pins are checked: `auto` (or unset) - the whole-reference verdict (`certified`)
#: when the installed kernel tree is the one the build embeds, the exact per-function verdicts otherwise; `exact` - always the exact verdicts (CI, the dev
#: tree: `tests/conftest.py` sets it). Any other value is a named exact (`reference_status`), never a guess.
REFERENCE_ENVIRONMENT = "CFTUV_NATIVE_PINS"

#: The key of `native_status()` that names the mode of the pins: `available` (certified: the fast path), `exact(<why>)` or `unsupported_python`.
REFERENCE_KEY = "reference"

#: `[digest]` the shim registered from the extension (`_core.reference_digest()`); empty while no extension registered one (this module alone: exact).
_EMBEDDED: list = []
#: `[(certified, reason, root text or None, {file: digest})]` of this process (until `refresh()`, or until the imported kernel root is another one).
_REFERENCE: list = []


def register_reference(embedded: str) -> None:
    """The shim hands the reference digest its extension embeds (PIN_REFERENCE_CERTIFIED_V1). Nothing is hashed here: the first verdict hashes the tree the
    process imports (`kernel_root`), not whichever tree `sys.path` finds at the shim's import. Forgets the previous whole-reference verdict."""

    _EMBEDDED[:] = [str(embedded or "")]
    _REFERENCE.clear()


def _reference() -> tuple:
    """`(certified, reason, root, table)`: the whole-reference verdict of this process (PIN_REFERENCE_CERTIFIED_V1), computed once (until `refresh()`).

    Certified when the mode is `auto`, the interpreter is at the floor, the extension embeds a reference digest and ONE pass over the IMPORTED
    `cftuv_envelope` tree (`kernel_root`; the kernel's shared pass `source_files.source_pass`, or `buildid.reference_file_digests` read by a substituted
    `read_source`) gives that digest. A cached certified verdict holds only while the imported root is the root it hashed (a kernel imported from
    another tree is hashed again). A kernel that is not importable is not cached (the verdict that needs it raises its own named refusal)."""

    cached = _REFERENCE[:1]  # a local: a concurrent `refresh()` empties the list, not this copy
    if cached and cached[0][2] is None:
        return cached[0]
    if not cached:
        state = _mode_reference()
        if state is not None:
            _REFERENCE[:] = [state]
            return state
    try:
        live = str(kernel_root())
    except NativePortStale:
        return (False, "the reference `cftuv_envelope` is not importable", None, None)
    if cached and cached[0][2] == live:
        return cached[0]
    state = _tree_reference(live)
    _REFERENCE[:] = [state]
    return state


def _mode_reference():
    """The verdict that does not depend on the tree (the mode, the build, the interpreter), or `None`."""

    raw = os.environ.get(REFERENCE_ENVIRONMENT, "")
    mode = raw.strip().lower()
    if mode == "exact":
        return (False, f"forced by {REFERENCE_ENVIRONMENT}=exact", None, None)
    if mode not in ("", "auto"):
        return (False, f"unknown {REFERENCE_ENVIRONMENT}={raw!r}, the modes are auto and exact", None, None)
    if not _EMBEDDED or not _EMBEDDED[0]:
        return (False, "the build embeds no reference digest", None, None)
    if not python_supported():
        return (False, "unsupported_python", None, None)
    return None


def _tree_reference(live: str) -> tuple:
    """The verdict of the tree at `live` (the imported kernel root): one pass, compared with the embedded digest."""

    from . import buildid

    try:
        if read_source is _READ_SOURCE:
            from cftuv_envelope.source_files import source_pass

            found_pass = source_pass(live)
            if found_pass.refused:
                raise buildid.ReferenceTreeRefused(found_pass.refused)
            table = found_pass.digests
        else:  # a test reads the tree through its own `read_source`
            table = buildid.reference_file_digests(Path(live), read=read_source)
    except buildid.ReferenceTreeRefused as error:
        state = (False, f"the reference tree is refused: {error}", live, None)
    except (ImportError, OSError) as error:
        state = (False, f"the reference tree could not be read ({type(error).__name__})", live, None)
    else:
        found = buildid.reference_digest_of(table)
        if found == _EMBEDDED[0]:
            state = (True, "", live, table)
        else:
            state = (False, f"the installed reference {found[:16]} is not the one the build embeds ({_EMBEDDED[0][:16]})", live, None)
    return state


def certified() -> bool:
    """PIN_REFERENCE_CERTIFIED_V1: the installed reference IS the tree the build was made against (one digest of the whole tree, once per process), so the
    exact per-function machinery (`mirrored_digest`, the density closure's sources and per-call probes, `cost.oracle_digest`, the angular per-call anchors) is
    not run: the file pins are still checked exactly (from the same pass), and so are the interpreter floor, the structural shapes at bind and the cheap live
    constants and package versions. `False` in the exact mode (`REFERENCE_ENVIRONMENT`) and whenever the trees differ: then every verdict is exact."""

    return _reference()[0]


def reference_status() -> str:
    """`available` (certified), `exact(<why>)` or `unsupported_python` (below the floor): the mode of the pins, as `native_status()` names it."""

    if not python_supported():
        return "unsupported_python"
    state = _reference()
    return "available" if state[0] else f"exact({state[1]})"


def digests(operation: str, root: Path | None = None) -> dict:
    """`{file: sha256 or None}` of the files the operation mirrors, read from `root` (default: the importable oracle)."""

    root = kernel_root() if root is None else root
    return {name: digest(root, name) for name in OPERATION_FILES[operation]}


def fingerprint(operation: str, root: Path | None = None) -> str:
    """One sha256 over the operation's file digests, in the order of the file list (the pin of the operation as one number)."""

    lines = "".join(f"{name} {found}\n" for name, found in digests(operation, root).items())
    if operation == "density":
        lines += f"density narrow closure {DENSITY_CLOSURE_DIGEST}\n"
    return hashlib.sha256(lines.encode("ascii")).hexdigest()


def stale_files(operation: str, root: Path | None = None) -> tuple:
    """The files of the operation whose digest differs from the pin (a gone file is named `<file> (missing)`)."""

    found = digests(operation, root)
    differing = [
        f"{name} (missing)" if found[name] is None else name
        for name in OPERATION_FILES[operation]
        if found[name] is None or found[name] != PINS.get(name)
    ]
    return tuple(differing)


def python_supported() -> bool:
    return tuple(sys.version_info[:2]) >= MINIMUM_PYTHON


_VERDICTS: dict = {}
#: CONTRACT_PARITY_V1: `{operation: names}` of the reference drift of a Rust-product operation — the files (`verdict`), the live density closure
#: entries (`verdict`, per call) and the mirrored functions found at bind (`check_mirrored_functions`).
_FILE_DRIFT: dict = {}
_LIVE_DRIFT: dict = {}
_BOUND_DRIFT: dict = {}


def refresh() -> None:
    """Forgets the cached verdicts, the whole-reference verdict, the recorded drift and the bound Density classes: the next call reads the oracle again."""

    _VERDICTS.clear()
    _REFERENCE.clear()
    source_files = sys.modules.get("cftuv_envelope.source_files")
    if source_files is not None:
        source_files.forget()
    angular = sys.modules.get(f"{__package__}.angular_op")
    if angular is not None:
        angular.forget_failed_binds()
    _FILE_DRIFT.clear()
    _LIVE_DRIFT.clear()
    _BOUND_DRIFT.clear()
    # TICK_PIN_LINKED_V1: the verdicts the drag tick ANDs that a shim keeps outside `_VERDICTS` are read again too
    for child, names in (("chain_station_op", ("_VERDICT",)), ("cost", ("_TEMPLATE_ORACLE", "_RESOLVE_ALPHAS_ORACLE"))):
        loaded = sys.modules.get(f"{__package__}.{child}")
        for name in names:
            cache = getattr(loaded, name, None)
            if cache is not None:
                cache.clear()
    from .density_pin import unbind

    unbind()


def structural(entry: str) -> bool:
    """A density closure entry the Rust side builds objects from (a class shape or an enum subset): its change stays a refusal for a Rust-product operation."""

    return "(shape" in entry or "(enum subset" in entry


def verdict(operation: str) -> tuple:
    """`("available",)`, `("unsupported_python",)` or `("stale", files)`, computed once per process per operation.

    A Rust-product operation (`RUST_PRODUCT_OPERATIONS`) whose reference moved is `("available",)` with the drift recorded (`reference_drift`);
    only a structural change of the density closure (`structural`) is `stale` for it.

    Certified (`certified`, PIN_REFERENCE_CERTIFIED_V1): the files from the one pass over the tree, and for `density` the package versions once per process
    (`density_pin.VERSIONS`: the environment, not the tree) instead of the closure's sources and its per-call probes.
    """

    product = operation in RUST_PRODUCT_OPERATIONS
    cached = _VERDICTS.get(operation)
    if cached is None:
        if not python_supported():
            cached = ("unsupported_python",)
        else:
            files = stale_files(operation)
            if operation == "density":
                if certified():
                    from .density_pin import package_versions_stale
                    files += package_versions_stale()
                else:
                    from .density_pin import stale_sources
                    files += stale_sources(kernel_root())
            if product:
                _FILE_DRIFT[operation] = files
                cached = ("available",)
            else:
                cached = ("stale", files) if files else ("available",)
        _VERDICTS[operation] = cached
    if operation == "density" and cached[0] != "unsupported_python" and not certified():
        from .density_pin import runtime_stale
        live = runtime_stale()
        if product:
            refusing = tuple(entry for entry in live if structural(entry))
            _LIVE_DRIFT[operation] = tuple(entry for entry in live if not structural(entry))
            live = refusing
        if live:
            return ("stale", tuple(dict.fromkeys((*(cached[1] if cached[0] == "stale" else ()), *live))))
    return cached


def drift(operation: str) -> tuple:
    """The reference drift of a Rust-product operation (files, live closure entries, mirrored functions found at bind); `()` for any other operation."""

    if operation not in RUST_PRODUCT_OPERATIONS:
        return ()
    verdict(operation)
    return tuple(dict.fromkeys((*_FILE_DRIFT.get(operation, ()), *_LIVE_DRIFT.get(operation, ()), *_BOUND_DRIFT.get(operation, ()))))


def reference_drift() -> dict:
    """`{operation: names}` of the Rust-product operations whose frozen Python reference moved past the pin (empty: none)."""

    found = {operation: drift(operation) for operation in RUST_PRODUCT_OPERATIONS}
    return {operation: names for operation, names in found.items() if names}


def status(operation: str) -> str:
    """`available`, `unsupported_python` or `stale(file, ...)`."""

    found = verdict(operation)
    return f"stale({', '.join(found[1])})" if found[0] == "stale" else found[0]


def native_status() -> dict:
    """`{operation: status}` for every native whole operation, `REFERENCE_KEY` naming the mode of the pins (`reference_status`), and `REFERENCE_DRIFT_KEY`
    naming the reference drift of the Rust-product operations when there is one."""

    found = {operation: status(operation) for operation in OPERATION_FILES}
    found[REFERENCE_KEY] = reference_status()
    moved = reference_drift()
    if moved:
        found[REFERENCE_DRIFT_KEY] = "; ".join(f"{operation}: {', '.join(names)}" for operation, names in moved.items())
    return found


def require(operation: str) -> None:
    """Returns when the operation may run; otherwise raises its named refusal. Touches no state: call it first."""

    found = verdict(operation)
    if found[0] == "unsupported_python":
        version = ".".join(str(part) for part in sys.version_info[:3])
        raise NativeUnsupportedPython(
            f"the native `{operation}` port needs CPython {'.'.join(str(part) for part in MINIMUM_PYTHON)} or newer (tested: {' and '.join('%d.%d' % item for item in TESTED_PYTHON)}), not {version}"
        )
    if found[0] == "stale":
        raise NativePortStale(
            f"the native `{operation}` port was compared with another version of the Python oracle; changed since the pin: "
            + ", ".join(found[1])
        )


def check_shapes(checks) -> None:
    """Raises `NativePortStale` naming the file when a class the result is built from no longer has the shape the Rust side builds.

    `checks` is `((file, description, ok), ...)`: the shim evaluates each `ok` against the live classes.
    """

    broken = [f"{file} ({description})" for file, description, ok in checks if not ok]
    if broken:
        raise NativePortStale("the oracle classes the native result is built from changed: " + ", ".join(broken))


def check_mirrored_functions(operation: str, checks) -> None:
    """The source digests of the oracle functions the Rust code mirrors (`checks` as in `check_shapes`), checked when the classes bind.

    For a Rust-product operation a changed function is reference drift: recorded (`reference_drift`), not refused (CONTRACT_PARITY_V1; CI fails on it).
    For any other operation it is `NativePortStale` naming the function, as before.
    """

    broken = tuple(f"{file} ({description})" for file, description, ok in checks if not ok)
    if operation in RUST_PRODUCT_OPERATIONS:
        _BOUND_DRIFT[operation] = broken
        return
    if broken:
        raise NativePortStale("the oracle classes the native result is built from changed: " + ", ".join(broken))


#: MIRRORED_READS_V1: a mirrored function is its text AND what it reads from its module. The source digests of the mirrored functions (`SHAPE_FUNCTIONS` of
#: the shims, `cost.*_FUNCTIONS`) add `definition_reads` to the text they hash, so a module constant (`uv_straighten._ANCHORED`, `parametric._ZERO_PAIR`) or an
#: import (`hypot`, `sqrt_sum_binary64`) that moved, in the file or in the live module, is a moved function. A function or class the module defines is read by
#: its name only: its body is its own digest, and a wrapper a tool or a test puts around it (a counter, an eager projection) does not move the reference.
#: MIRRORED_READS_PORTABLE_V1: the text is a function of the source and of the values the source defines, the same on every interpreter, platform and set of
#: installed packages (3.10, 3.11, 3.13; Windows, Linux; with or without the extension; numpy 1 or 2). A value is frozen in full only when it is data
#: (numbers, strings, bytes, rationals, decimals and a decimal context, tuples and frozen sets of those) or is named by this tree (a record, an enum member, a
#: class, a function or a module of `cftuv_envelope`, `cftuv` or the reading module's own package). Anything else (a C function whose `__module__` moved
#: between versions, `decimal.localcontext`; a numpy function `numpy.core` -> `numpy._core`; an object; a mutable container) is opaque: its statement is in
#: the text, and an import of it is `imported` while the live name is the object its import statement names, `rebound` after a tool or a test rebound it.
#: A name bound under a condition (`if`, `try`, `with`) or by more than one statement (an optional import, a fallback) is read by its statements alone: its
#: live value depends on the environment. The attributes a function reads of a module are read for a module of this tree only.
_OWN_PACKAGES = frozenset(("cftuv_envelope", "cftuv"))
_READ_TREES: dict = {}
_ABSENT = object()
_OPAQUE = ["opaque"]


def _module_bindings(module) -> tuple:
    """`(source, tree, {name: [top-level statements that bind it]}, {names bound under a condition})` of a module (imports, assignments, definitions, also
    under a top-level `if`, `try` or `with`), kept while its source text is the same."""

    import inspect

    source = inspect.getsource(module).replace("\r\n", "\n")
    cached = _READ_TREES.get(module.__name__)
    if cached is not None and cached[0] == source:
        return cached
    tree, bound, nested = source_bindings(source)
    _READ_TREES[module.__name__] = (source, tree, bound, nested)
    return source, tree, bound, nested


def source_bindings(source: str) -> tuple:
    """`(tree, {name: [top-level statements that bind it]}, {names bound under a condition})` of a module's source text (the rule of `_module_bindings`,
    read from the text alone: TICK_PIN_CLOSURE_V1 walks the trees by it without importing them)."""

    import ast

    tree = ast.parse(source)
    bound: dict = {}
    nested: set = set()

    def visit(statements, conditional: bool) -> None:
        for node in statements:
            if isinstance(node, (ast.If, ast.Try, ast.With)) or type(node).__name__ == "TryStar":
                for block in (getattr(node, "body", ()), getattr(node, "orelse", ()), getattr(node, "finalbody", ())):
                    visit(block, True)
                for handler in getattr(node, "handlers", ()):
                    visit(handler.body, True)
                continue
            if isinstance(node, (ast.Import, ast.ImportFrom)):
                names = [(alias.asname or alias.name).split(".")[0] for alias in node.names if alias.name != "*"]
            elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                names = [node.name]
            elif isinstance(node, (ast.Assign, ast.AnnAssign, ast.AugAssign)):
                targets = node.targets if isinstance(node, ast.Assign) else [node.target]
                names = [item.id for target in targets for item in ast.walk(target) if isinstance(item, ast.Name)]
            else:
                names = []
            for name in names:
                bound.setdefault(name, []).append(node)
                if conditional:
                    nested.add(name)

    visit(tree.body, False)
    return tree, bound, nested


def _definition(tree, qualified: str):
    import ast

    body, node = tree.body, None
    for part in qualified.split("."):
        found = [item for item in body if isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) and item.name == part]
        if not found:
            return None
        node = found[-1]
        body = node.body
    return node


def _reads_of(node, bound: dict) -> tuple:
    """The module-level names a definition reads (a name it loads and does not bind itself, or declares `global`), and `{name: attributes}` it reads of them."""

    import ast

    loads, local, declared, attributes = set(), set(), set(), {}
    for item in ast.walk(node):
        if isinstance(item, ast.Name):
            (loads if isinstance(item.ctx, ast.Load) else local).add(item.id)
        elif isinstance(item, ast.arg):
            local.add(item.arg)
        elif isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) and item is not node:
            local.add(item.name)
        elif isinstance(item, ast.ExceptHandler) and item.name:
            local.add(item.name)
        elif isinstance(item, (ast.Import, ast.ImportFrom)):
            local.update((alias.asname or alias.name).split(".")[0] for alias in item.names)
        elif isinstance(item, ast.Global):
            declared.update(item.names)
        if isinstance(item, ast.Attribute) and isinstance(item.value, ast.Name) and isinstance(item.value.ctx, ast.Load):
            attributes.setdefault(item.value.id, set()).add(item.attr)
    return sorted(((loads - local) | declared) & bound.keys()), attributes


def _own(name, own) -> bool:
    return isinstance(name, str) and name.split(".")[0] in own


def frozen_value(value, depth: int = 0, own=_OWN_PACKAGES):
    """The canonical JSON-able form of a value a mirrored function reads (MIRRORED_READS_PORTABLE_V1): data in full (numbers, strings, bytes, rationals,
    decimals, a decimal context, tuples and frozen sets), a record, an enum member, a class, a function (unwrapped: a counter that keeps the name is the
    function it wraps) or a module named by the tree (`own`: the top-level packages) by its name and fields; a mutable container is `state` (a memory, a
    counter: never its content); anything else is opaque. Nothing in the form is read from the interpreter, the platform or a package outside the tree."""

    import dataclasses
    import decimal
    import enum
    import fractions
    import inspect
    import types

    kind = type(value)
    if depth > 24:
        return ["deep"]
    if value is _ABSENT:
        return ["absent"]
    if value is None or kind in (bool, int, str):
        return value
    if kind is float:
        return ["float", value.hex()]
    if kind is complex:
        return ["complex", value.real.hex(), value.imag.hex()]
    if kind is bytes:
        return ["bytes", value.hex()]
    if kind is fractions.Fraction:
        return ["rational", value.numerator, value.denominator]
    if kind is decimal.Decimal:
        return ["decimal", str(value)]
    if kind is decimal.Context:
        traps = sorted(signal.__name__ for signal, on in value.traps.items() if on)
        return ["decimal context", value.prec, value.rounding, value.Emin, value.Emax, value.capitals, value.clamp, traps]
    if kind is tuple:
        return ["tuple", *(frozen_value(item, depth + 1, own) for item in value)]
    if kind is frozenset:
        return ["frozenset", *sorted((frozen_value(item, depth + 1, own) for item in value), key=_packed)]
    if isinstance(value, (dict, list, set, bytearray)):
        return ["state"]
    if isinstance(value, types.ModuleType):
        return ["module", value.__name__] if _own(value.__name__, own) else list(_OPAQUE)
    if isinstance(value, type):
        return ["type", value.__module__, value.__qualname__] if _own(value.__module__, own) else list(_OPAQUE)
    if not _own(getattr(kind, "__module__", None), own):
        if callable(value):
            try:
                value = inspect.unwrap(value)
            except ValueError:
                pass
            if isinstance(value, types.FunctionType) and _own(value.__module__, own):
                return ["callable", value.__module__, value.__qualname__]
        return list(_OPAQUE)
    if isinstance(value, enum.Enum):
        return ["enum", kind.__module__, kind.__qualname__, value.name]
    if isinstance(value, tuple):
        return ["tuple", kind.__module__, kind.__qualname__, *(frozen_value(item, depth + 1, own) for item in value)]
    if dataclasses.is_dataclass(value):
        return ["record", kind.__module__, kind.__qualname__, *([field.name, frozen_value(getattr(value, field.name, _ABSENT), depth + 1, own)] for field in dataclasses.fields(value))]
    return ["object", kind.__module__, kind.__qualname__]


def _packed(value) -> str:
    import json

    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True)


def _import_target(module, statement, name: str):
    """The object the import `statement` of `module` binds to `name` (looked up in the imported module as it is now), `_ABSENT` when it is not there."""

    import ast
    import importlib
    import importlib.util

    try:
        if isinstance(statement, ast.Import):
            for alias in statement.names:
                if alias.asname == name:
                    return importlib.import_module(alias.name)
                if alias.asname is None and alias.name.split(".")[0] == name:
                    return importlib.import_module(name)
            return _ABSENT
        base = statement.module or ""
        if statement.level:
            base = importlib.util.resolve_name("." * statement.level + base, module.__package__)
        source = importlib.import_module(base)
        for alias in statement.names:
            if (alias.asname or alias.name) == name:
                found = getattr(source, alias.name, _ABSENT)
                return importlib.import_module(f"{base}.{alias.name}") if found is _ABSENT else found
    except (ImportError, ValueError):
        pass
    return _ABSENT


def _same(one, other) -> bool:
    import inspect

    if one is other:
        return True
    try:
        return inspect.unwrap(one) is inspect.unwrap(other)
    except ValueError:
        return False


def definition_reads(module, qualified: str) -> str:
    """The text a mirrored definition's digest adds to its source (MIRRORED_READS_V1, MIRRORED_READS_PORTABLE_V1): for every module-level name it reads, the
    statements of its module that bind it and its form - `definition` for a name the module only defines (a function, a class: its body is its own digest
    and its live value may be a tool's wrapper), `conditional` for a name bound under a condition or more than once, otherwise the frozen live value, and
    for an opaque import `imported` or `rebound`; for a module of the tree it reads, the frozen value of each attribute it reads of it. An empty
    `qualified` is the whole module (every name it binds). Empty when the definition reads nothing of its module or is not found by name."""

    import ast

    source, tree, bound, nested = _module_bindings(module)
    if qualified:
        node = _definition(tree, qualified)
        if node is None:
            return ""
        names, attributes = _reads_of(node, bound)
    else:
        names, attributes = sorted(bound), {}
    own = _OWN_PACKAGES | {module.__name__.split(".")[0]}
    lines = source.splitlines(keepends=True)
    namespace = vars(module)
    parts = []
    for name in names:
        statements = bound[name]
        texts = []
        for statement in statements:
            if isinstance(statement, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                texts.append(f"{type(statement).__name__} {statement.name}\n")
            else:
                texts.append("".join(lines[statement.lineno - 1 : statement.end_lineno]))
        value = namespace.get(name, _ABSENT)
        if all(isinstance(statement, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) for statement in statements):
            form = "definition"
        elif len(statements) > 1 or name in nested:
            form = "conditional"
        else:
            frozen = frozen_value(value, own=own)
            if frozen == _OPAQUE and isinstance(statements[0], (ast.Import, ast.ImportFrom)):
                frozen = "imported" if _same(value, _import_target(module, statements[0], name)) else "rebound"
            form = _packed(frozen)
        parts.append(f"# reads {name}\n{''.join(texts)}# = {form}\n")
        if form != "conditional" and type(value).__name__ == "module" and _own(value.__name__, own):
            for attribute in sorted(attributes.get(name, ())):
                parts.append(f"# reads {name}.{attribute} = {_packed(frozen_value(getattr(value, attribute, _ABSENT), own=own))}\n")
    return "".join(parts)


def mirrored_digest(function) -> str:
    """The digest of a mirrored function (a property: its getter): the sha256 of its source (CRLF as LF) and of `definition_reads` (MIRRORED_READS_V1)."""

    import inspect

    function = function.fget if isinstance(function, property) else function
    text = inspect.getsource(function).replace("\r\n", "\n")
    target = inspect.unwrap(function) if callable(function) else function
    module = sys.modules.get(getattr(target, "__module__", None) or "")
    qualified = getattr(target, "__qualname__", "")
    if module is not None and qualified and "<" not in qualified:
        text += definition_reads(module, qualified)
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def main(argv=None) -> int:
    """`python -m cftuv_native.pin [kernel/src/cftuv_envelope]`: prints the `PINS` literal of the tree and the verdict against the current pin."""

    arguments = list(sys.argv[1:] if argv is None else argv)
    root = Path(arguments[0]) if arguments else None
    found = {name: digest(kernel_root() if root is None else root, name) for name in sorted({name for names in OPERATION_FILES.values() for name in names})}
    print("PINS: dict = {")
    for name, value in found.items():
        print(f'    "{name}": "{value}",')
    print("}")
    for operation in OPERATION_FILES:
        files = stale_files(operation, root)
        print(f"# {operation}: {'matches the current pin' if not files else 'differs from the current pin: ' + ', '.join(files)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
