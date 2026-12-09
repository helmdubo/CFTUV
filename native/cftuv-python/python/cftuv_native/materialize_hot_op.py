"""The hot part of the materializer's SILHOUETTE stage as native operations: `silhouette.apply_silhouette` and `assemble.lift_vertices` on an exact plane.

The Python law stays the ORACLE (`materialize/silhouette.py`, `materialize/assemble.py`, `materialize/lift.py`); the Rust mirror (`native/cftuv-silhouette`, read by
`cftuv-python/src/materialize_hot.rs`) answers bit for bit what it carries, counters and the exact side effects included, and declines by name (`NativePortUnsupported`, nothing applied)
every input it does not carry; the dispatcher then runs the oracle on the same state.

* `apply_silhouette(mirror, source, budget)`: the pass and its check. The exact questions (orientations the binary64 filter cannot decide, signs of sums of products) are asked in the
  oracle's order on the oracle's budget: the INNER budget of the pass when the domain's budget has a cap (cap = what the domain has left, articles zero; spent replayed into the domain's
  budget after a pass that finished, nothing on an exhaustion, which is the pass's own `SKIPPED_WORK_BUDGET`), the domain's budget itself otherwise. The canonicalization memory, `SIGN_COUNTS`
  and the articles end where the oracle leaves them (`CostMirror`). A violation of the law is the oracle's `MaterializationRefusal(BATCH_DID_NOT_VALIDATE, "SILHOUETTE:...")`, raised here with
  the oracle's text. `HALF_EDGE_SHARED_IN_ONE_DIRECTION` (the chains of a mesh whose half-edge two faces own) is declined: the oracle names it with its own text.
* `source_lift(mirror, plane, positions, triangles, host_positions, step, polygons, points, budget, reverse)`: `domain._sourced` (the law `SOURCE_VERTEX_LIFTED_AT_HOST_POSITION_V1` and the
  check of the emitted faces), the triangulations exact and priced on the domain's budget.
* `lift_vertices(mirror, points, plane)`: `({key: PlaneLiftV1.lift(point)}, {key: (None, None)})` for a `PlaneLiftV1` (no budget, no memory); on a `BoundSurfaceLiftV1`
  (SURFACE_LIFT_NATIVE_V1) `locate` and `lift_known` of every point (`cost.CostMirror.surface_lift`: the signs on the plane's budget, its counters and offset normals as the
  oracle leaves them; a point in no triangle is continued by `_nearest` as the oracle continues it, a point beyond every continuation is declined); any other lift is declined.
* `surface_vertex_facts(mirror, plane, items, floats)`: `parametric._surface_vertex_facts_of` (SURFACE_LIFT_NATIVE_V1), the exact facts of the moving vertices of the drag
  certificate on a `BoundSurfaceLiftV1` (no budget, no memory).
* `key_slopes(mirror, prepared, coverage, templates, points)`: `parametric.key_slopes_of` (MATERIALIZE_CERTIFICATE_NATIVE_V1), the slopes of the points before the cut by vertex
  key; every refusal of the oracle is declined (no budget, no memory).
* `instantiate(mirror, template, partition, alpha, work_budget)`: `coverage_template.instantiate` (MATERIALIZE_INSTANTIATE_NATIVE_V1), the coverage of a width step from
  its template; the checks and the recorded price stay here (the price last, as the oracle pays it), the template is converted once per template and partition.
* `side_inputs(mirror, ...)` and `clip_slope_values(mirror, ...)`: `parametric._side_inputs` and `parametric._clip_slope_values` (SIDE_CUT_NATIVE_V1), the points, contours
  and facts of a side cut of the drag certificate and the slopes of the clip by the exact second differences of three cuts (no budget, no memory).
* `clip_memo_key(mirror, inputs, triangles, policy)`: `clip_memo.clip_key` (CLIP_MEMO_KEY_NATIVE_V1), the key of the clip memory: the same canonical record in one walk and
  its sha256; a value the record does not know is declined (the oracle raises `ClipKeyUnsupported`).
* `shaped_tail(mirror, constants, source, budget, straight, assembly, capture)`: `domain._staged_tail` under SILHOUETTE_TOPOLOGY_V1 and UV_DIRECT_STRIP_V1
  (SHAPED_TAIL_NATIVE_V1): the pass, `map_straight_uv`, the frozen pass and the records of the batch in ONE call (`shaped_tail.rs`), the tables handed from stage to
  stage in native form; the two prices are replayed (or settled) in the staged order, the batch is built here as `assemble_batch` builds it. What it mirrors past
  the pinned files and `SHAPE_FUNCTIONS` is `TAIL_FUNCTIONS`, checked by its own verdict (a moved one stales only the fused tail: the stages still answer).
* `event_table(mirror, prepared, triangles, scale)`: `interval._build_table` (EVENT_TABLE_NATIVE_V1, `event_table.rs`), the alpha events of a preparation float for
  float over the partitions `coverage_at` keeps converted; what it mirrors is `EVENT_TABLE_FUNCTIONS`, checked by its own verdict (no budget, no memory).

What the shim reads LIVE: the chord budget (`silhouette.chord_of(source)`: the request's, else `silhouette.CHORD_BUDGET`), the copy mark of a cut vertex (`audit.CUT_RIGHT_COPY_MARK`), the classes the result is built from.

PINS: gate-approved (MATERIALIZE_HOT_PINS_APPROVED_V1, PIN_APPROVAL_BY_GATES_V1, `materialize_hot_approved_pins.py`, data only). A file that differs from its pin makes the operation
`stale(<file>)` and a call refuse (`NativePortStale`); the functions of files that change for other reasons (`SHAPE_FUNCTIONS`) are checked by the verdict, by the digest
of their source and of what they read from their module (MIRRORED_READS_V1): a moved one is `stale(<file>:<function>)`.
"""

from __future__ import annotations

import dataclasses
import decimal
import importlib
import operator
import sys
from fractions import Fraction
from time import perf_counter_ns
from types import MappingProxyType

from . import codec, cost, pin
from .materialize_hot_approved_pins import APPROVED as _APPROVED

OPERATION = "materialize_hot"

#: The pins the operation answers under: exactly the gate-approved table (empty: `unavailable`).
APPROVED_PINS = MappingProxyType(_APPROVED)

#: `(module, function, digest)`: functions of files the pin does not hold whole that the Rust code mirrors; the digest is `pin.mirrored_digest` (the source and
#: what the function reads from its module, MIRRORED_READS_V1), checked by the verdict.
SHAPE_FUNCTIONS = (
    ("materialize/audit.py", "location_key", "3945a06a259d6db7e31314a06519d17a7fa55b4c06ddbaff390cc33b5399ce92"),
    # the port replaces the whole body of the oracle `domain._sourced` (lift at the host, the rebinding of the normals, the settle of the faces)
    ("materialize/domain.py", "_sourced", "74662f12e62561b57b9acf34c2ed8366b6fa6488c1f4fe2cc86a04f1d5431115"),
    ("materialize/mesh.py", "decimal_of", "8c0dc7a35b06f933ea68123d83151f0acd932fafd5d8ea2462bdaef6d51b7360"),
    ("ids.py", "OpaqueId.__post_init__", "e0f93f57af960b5533329678d2d2b0c2009e19689bd50ab4c013fe911c823bc3"),
    # `canonical_json.rs` (MATERIALIZE_DIGEST_NATIVE_V1): the canonical tree, the C encoder's settings, the canonical Decimal and the wire-default fields
    ("codec.py", "to_canonical_data", "a74710e1b29c4907c4fc8432ca7bb0fc0ad4836d5b18fa28a8f6536aaf6f96cd"),
    ("codec.py", "_canonical_decimal", "ea320b1f65c3ee4a6f0e96972bbcfca2148528237bf192ef4caabd4b8eb8a21b"),
    ("codec.py", "_build_text_encoder", "f586c69305f0a919dbd081142037302169f551c52db04e331fbc23f0e33ba687"),
    ("codec.py", "canonical_json_bytes", "e6cc7d5a9866a129e725eb0789a41aedc11f47acd2935e840c2fb3456bed088d"),
    ("codec.py", "_json_sort_key", "5b582bfcc85d303f80521105b5b7e16eb21fb2efbe28d3412cbb5dee016e911e"),
    ("schema.py", "is_wire_default_field", "e999d02f1bff5523cc1cd0650ea93f20f66d0197d0dc670e9959d6c489491e56"),
    # `materialize_hot.rs` `key_slopes` (MATERIALIZE_CERTIFICATE_NATIVE_V1): the slopes of the moving coverage points by the identity of the point, per vertex key
    ("materialize/parametric.py", "key_slopes_of", "b55afacbaa4b06c59ce7c20cf0da7f0bdb94a05bd6ce28a486143195ea0a2d60"),
    ("materialize/parametric.py", "point_slopes_of", "bfa483f35da4fb26c8c7f6eced7839ac3ea912f45833f027d1c326a5f6102623"),
    # `materialize_hot.rs` `instantiate` (MATERIALIZE_INSTANTIATE_NATIVE_V1): the coverage of a width step from its template (`faces.doubled_shoelace` is pinned whole)
    ("wavefront/coverage_template.py", "instantiate", "fa0fff1581674ab7cd6fad707434f5e04450df2f7c37ec09a4d49b200546dc6a"),
    ("wavefront/coverage_template.py", "_points_of", "6818d77a754749275d9b4ab2ccc2b84a4b7ce4895b6419a1a54f99ad0d447989"),
    ("wavefront/coverage_template.py", "CutPointV1.at", "7f155149d9596cebdfdff077f37e24b67cfecadc6de46677307fbf06f0171368"),
    ("materialize/parametric.py", "_point_identity", "8188dff341887f3c478f25367ce54b6c741f0606116a1f86de3f8ef9887a13e1"),
    # `cftuv_clip::surface::vertex_facts` (SURFACE_LIFT_NATIVE_V1): the exact facts of a moving vertex the certificate reads (`lift_surface.py` and `lift.py` are pinned whole)
    ("materialize/parametric.py", "_surface_vertex_facts", "b759a281d7bf73639fa1f068de98addfa54127e07f85841b65819b38e32f6fa9"),
    ("materialize/parametric.py", "_surface_vertex_facts_of", "0f467f3734058c26c56f8d0bedb0c2a1bce3c5d9c7ed6b67ff23bec85d246cd0"),
    ("materialize/parametric.py", "_leaves_edge", "96da3de914f797249a0dd199026b6fb3db474760cf12595d9271b9b620fb14ef"),
    ("materialize/parametric.py", "_edge_slope", "218b3b9fffa39f73e10229f57cfc7518d649b7b222558885bdbe0af9946f5ac7"),
    ("materialize/parametric.py", "_float", "1bbcfcfc0c6534fcf1424396b93443048666a25269e7cb3a37f92f6d3ce276fd"),
    # `side_cut.rs` (SIDE_CUT_NATIVE_V1): the inputs of a side cut of the drag certificate and the slopes by the second differences of three cuts
    ("materialize/parametric.py", "_side_inputs", "ff0494a1c21838910b9be90bb8c5beaeead5a238318a16ee75ce4398951fe430"),
    ("materialize/parametric.py", "_shifted", "eebb5bf373ed8a0ac55d5c78c5e578b23f6f2dd25eed58d972237f48070a04d6"),
    ("materialize/parametric.py", "_nonzero", "7276cd048b1d249ab35f51c8b67d05b38c8af2929c378c32d91cab587a555a12"),
    ("materialize/parametric.py", "_clip_slope_values", "7b31eb85009bd89698079f41b94c3f39f385bfd0a1865cf84226a32de7a2129c"),
    ("materialize/parametric.py", "_second_difference_slope", "1823891947268109fede3e5b80a72d95b13d77316a97902aebdc2393adb264a2"),
    # `certificate.rs` (CERTIFICATE_SIDE_CUTS_NATIVE_V1): the attempts of the side cuts, one side cut (`clip.py` is pinned whole by the clip pin) and the structure they are checked by
    ("materialize/parametric.py", "_clip_slopes_at", "5942b92f647fa71817344f1ff8230a786ca9d2b57d3b3f851c7bab1531888af5"),
    ("materialize/parametric.py", "_side_cut", "b9a4e4d0af33193d1eb368c02ee40e87ec3d481c7cbd3633ca5f30487ceb9627"),
    ("materialize/parametric.py", "_shape", "cb51e212669bcd803a7d685f108a49eff33ddcc80d641c1738585f3efa9fa06b"),
    # `certificate.rs` (CERTIFICATE_CORE_NATIVE_V1): the arrays of the certificate after the slopes, the slope of a lifted position, the rate of the offset normal, the floats of the facts
    ("materialize/parametric.py", "_certificate_tail", "9da0e5506a605aba8ad69d1a2a5c501ee578be502c2e2e123a9febe67f96d070"),
    ("materialize/parametric.py", "_triangle_slope", "b716bdf428dbecde5ad2376c17d052efd203365cd20b762673700378740bd8b2"),
    ("materialize/parametric.py", "_normal_rate", "ba44f5b556330e205d8da962f44ce30d3e02ae15197c547c85d1e09856ff8bce"),
    ("materialize/parametric.py", "_fact_floats", "24a2acd1582f5663c1251b0ce02cfb60f924761a4893b476a1777cb1eda71b80"),
    ("materialize/parametric.py", "_uniform_loop_slopes", "c58d3e2c25aefb207d397029607cae3b1d97a7e01b4115718f597d6b5497475e"),
    # `certificate.rs::flat` (CERTIFICATE_FLAT_NATIVE_V1): the slope of a position lifted onto the exact plane of a flat domain (`lift.py` is pinned whole)
    ("materialize/parametric.py", "_plane_slope", "e3215dfbfc726d69ca612b2b6d5f2b9cc94ee0c0384657288206c62167195f41"),
    # `materialize_w1_op._replay_positions`: the hits, misses and positions memory of the slope source the native certificate keeps as the oracle's loop would
    ("materialize/parametric.py", "_SlopeSource.position", "cf8fd095a278c9ac4928e83ea7ed0f2e81c3c4f33936107b920248651c9583fb"),
    # UNIFORM_UV_CUT_V1: the slope law of the UV forms of DIRECT moved from the deleted Uniform trim module to its one caller
    ("materialize/parametric.py", "uniform_uv_slopes", "225bb66187a4500aad5b2264d199eecc0a9a9c1f40b83e57e94970b595d6cad2"),
    # `memo_key.rs` (CLIP_MEMO_KEY_NATIVE_V1): the canonical record of the arguments of the clip stage and its sha256
    ("materialize/clip_memo.py", "_encode", "8ab812bfb1310e667330da98d4d75e9612e0079f9f2d1c2a371449678de24f10"),
    ("materialize/clip_memo.py", "clip_key", "68968e37a3ab1a01abce2894d9f669362625b849ab00ba8fa4d7e0b8dfc7c225"),
    # `straight_uv.rs` (STRAIGHT_UV_NATIVE_V1): `map_straight_uv` whole - the islands and numbers of the unfold, the chart, the interpolation, the forms, the measures and
    # the triangulation of an emitted face (`lift.py` with `sqrt_sum_binary64` is pinned whole; the unfold's constants are checked by `_check_unfold`)
    ("materialize/uv_straighten.py", "_straight_uv", "8a9318c73e56f9a724d062408c0e63962a6c6e61b7cff271d2bf5240fe089b36"),
    ("materialize/uv_straighten.py", "unfold_input", "07fa9ba50d8223e62e7febb0be49c7fdb1137d0aa23df80fd6c234d1462df049"),
    ("materialize/uv_straighten.py", "_run_station", "95ea71117816bce9d5ad81582d233b298d8d2d3a6fe61af7a974d4eed75a50cc"),
    ("materialize/uv_straighten.py", "_chart", "03aa3d6483f8f4b34b842161031c993b0e22e5754d9a6f5e03829a8d0b9fb644"),
    ("materialize/uv_straighten.py", "_located", "96a64e569b158c621772de71ce188ba7e3c1692432f29bb5df139169b877b41d"),
    ("materialize/uv_straighten.py", "_exact", "737a6d0000352c5316efd3d93280fbf5c3ec09836f6287a441ff2acbcddd950a"),
    ("materialize/uv_straighten.py", "_emitted_measures", "c006e05ed9bf432bcc157d3d419ad00b04eabde718a497bfbc854fc1e1bde42c"),
    ("materialize/uv_unfold.py", "polyfill", "e6173355efdd599d67eed71dab645def792d92ac03fe257b07b664b079449643"),
    ("materialize/uv_unfold.py", "_cross", "b7b975803f21555c697156fa20bf735df7c8939256489f84d5360c84c5cb145c"),
    ("materialize/uv_unfold.py", "_sign", "0f80227ecc3b93af1b9f11136d745c0a32edee12d865eccaed94076ccca4a9fb"),
    ("materialize/uv_unfold.py", "_doubled_area", "0850bb6fafda6d7bdd300956199963a4758aed0381b9d8b11d96fe4327ea1db6"),
    # `fact_slopes.rs` (FACT_SLOPES_NATIVE_V1): the pure part of `_fact_slopes` after its roots (`_fact_floats` and `_float` are above; `exact_sqrt_sum.py` is pinned whole)
    ("materialize/parametric.py", "_fact_slopes_of", "18a8faaa8003a2f24a80388fa1b612b9afc89bf797f9ebf55a54fbbedf3605a6"),
)

#: `(module, function, digest)`: what the fused tail (SHAPED_TAIL_NATIVE_V1, `shaped_tail.rs`) mirrors past the pinned files and `SHAPE_FUNCTIONS`: the staged
#: tail it replaces whole (the order of the stages, what each reads of the one before, the counters and the note it leaves) and the stage functions the staged tail
#: calls by name, with the dispatch the stages go through (SHAPED_TAIL_DISPATCH_PINNED_V1: `backend.silhouette_compute`, `backend.assemble_compute`,
#: `backend._attempt` - the one W1 call each stage notes - and `uv_straighten._native_straight`; `apply_silhouette` and `assemble_batch` are in files the operation
#: pins whole). The digest is `pin.mirrored_digest` (MIRRORED_READS_V1), checked by `tail_verdict`.
TAIL_FUNCTIONS = (
    ("materialize/domain.py", "_staged_tail", "c85236f909f70e91cc1c8a48bfc7bc5b4baf1d875cb554f4c537bf4f940bee4a"),
    ("materialize/domain.py", "_shaped", "c625ba41fe411584b728016b41d8bc31a32fd0db08b036a1bb9372b2727b7233"),
    ("materialize/domain.py", "_silhouette_input", "d2468711c6ff6b8e5659457e24bf7f4764ef4c4f3dddcc874c81d5ee4f5f3d1b"),
    ("materialize/domain.py", "_uniform_shaped", "bbd2b31bde6e1d775a2ce7da00e17c4bceb184e7d7b949c856373ff56ff4e2db"),
    ("materialize/uv_straighten.py", "map_straight_uv", "6c773c1e0fa257e087b107281877df3cc68bd64d9db5d42171fc78d80b2500d2"),
    ("materialize/uv_straighten.py", "_native_straight", "f5a8192840aeb9ff767f79f4e1a1486387da81cb1138b012a334618eb57d7b9e"),
    ("backend.py", "silhouette_compute", "e488d33abceda6c2725d5aafb5699f6cd82b1a643aeb44d965c2e3c271759fb9"),
    ("backend.py", "assemble_compute", "cb96050461acb79413c229d117df80cf3063beb42f5df354afa04027152c6e30"),
    ("backend.py", "_attempt", "21b24c4374e35af628da7ccbf145993e4940c3eaf4425cba6efde745e01e2cec"),
)

#: The verdict key of the fused tail in `pin._VERDICTS`.
TAIL_OPERATION = "materialize_hot.shaped_tail"

#: `(module, function, digest)`: what the batch of native rows of the fused tail (BATCH_HANDLE_NATIVE_V1, `lazy_batch`, `batch_handle.rs`) replaces of the kernel
#: or needs from it: the writer that writes it by its plain form and the registry its class is registered in (`codec`; an older kernel has neither and would
#: refuse the batch), the oracle its shape counters count (`audit.batch_shape_counters`), the order its sorted keys replay (`parametric._sorted_vertices`)
#: and the reader of its vertex views (`BoundSurfaceLiftV1.offset_normals`: `vert_key.value` and `position` only). The digest is `pin.mirrored_digest`
#: (MIRRORED_READS_V1), checked by `handle_verdict`: a moved one makes the tail answer plain batches (records by rule), the tail itself stays available.
HANDLE_FUNCTIONS = (
    ("codec.py", "ContractCodecV1.canonical_record", "220c3d2cc73593f0c26998f47614f1ce6aa68a2cfc4420a0624b0dd9a3f619da"),
    ("codec.py", "register_plain_form", "ed023d5d948559e4268f192cf356039988a11e63d7199e353b640d01c5a726ce"),
    ("materialize/audit.py", "batch_shape_counters", "419a4199265b8167c45172b2d0104aab53778efce4c70f2f99de82ce7449229f"),
    ("materialize/parametric.py", "_sorted_vertices", "143d958d78eba2cff8014663ae0619844276da100263dd5d7070411d0cf044cc"),
    ("materialize/lift_surface.py", "BoundSurfaceLiftV1.offset_normals", "07144bdaf0fdfa977624bd31b342c4375b7554daf791997fbcd113534bde8cf7"),
)

#: The verdict key of the batch handle in `pin._VERDICTS`.
HANDLE_OPERATION = "materialize_hot.batch_handle"

#: How many tails answered plain batches because the handle verdict was not available, by the verdict's text (named, never silent).
HANDLE_DECLINES: dict = {}

#: Why the fused tail declined, by the text of the refusal (a measuring aid; the staged path answered each of them).
TAIL_DECLINES: dict = {}

#: How many distinct texts `TAIL_DECLINES` keeps (the rest are counted under `(other)`).
TAIL_DECLINE_TEXTS = 32

#: `(module, function, digest)`: what the event table (EVENT_TABLE_NATIVE_V1, `cftuv_core::event_table`) mirrors past the pinned files (`float_filter.py`,
#: `_cpython311.py` and `exact_sqrt_sum.py` are pinned whole): `interval._build_table` whole and every function it calls - the outward interval arithmetic,
#: the source lines and corners, the grids and their sorted queries, the clip and band events, the sort, and the two dataclasses it builds by position
#: (`_Line`, `EventTableV1`: a class read is a `definition` in a reader's digest, so a class is its own entry), and the exception of the grid's cell
#: ceiling (`_GridCellLimit`, EVENT_GRID_CELL_LIMIT_V1: `cftuv_core::event_table::MAX_GRID_CELLS`, refusal number 4). The digest is `pin.mirrored_digest`
#: (MIRRORED_READS_V1), checked by `event_table_verdict`.
EVENT_TABLE_FUNCTIONS = (
    ("materialize/interval.py", "_sorted_arrays", "da864810bbee70b36e97a0e84f68caf54398a66a48f34b4bbf30fc2ba92598e6"),
    ("materialize/interval.py", "_build_table", "ac5b9d8224f8abbc2fb938a54eb8e82913c7c2bb191f207087d94173eebd69d2"),
    ("materialize/interval.py", "_grid_step", "8b91ede739c5d07df5f61e3f0fd1dc17091525c4c2dfbc45cb050801da105061"),
    ("materialize/interval.py", "_clip_events", "94a4f4b28a80342b08f1f72994dda1b901eae700682ba59c3db29371bf232ad9"),
    ("materialize/interval.py", "_band_events", "17249e07483237dda0e7c3b11ae549af7e9fe53f550d92801d828e05e26aefc6"),
    ("materialize/interval.py", "_arrival", "d3ccaec98af8d4b52334293bdf3a4864f8f5880e344bb72adc080d685cec841a"),
    ("materialize/interval.py", "_source_geometry", "430919a366ae8356fe229354677f8929a951ca77dcfd7b478ffdd4856768b56e"),
    ("materialize/interval.py", "_Grid.__init__", "6271323dc3e1ad398858ea22c3a38d49baf4e24b157282757e155653c20a1579"),
    ("materialize/interval.py", "_GridCellLimit", "e56e33a915e7cfb9a0c107c9e95723431b1e1d730a48a331a435e51bc0e9e617"),
    ("materialize/interval.py", "_Grid.query", "89627e8a3ba113535173779fba68e5ab7d5b5dd232d4feb79279758c3d3f5075"),
    ("materialize/interval.py", "_search_box", "3b420ff87e20c09c7ea1dbb3837a85bfc52436be5609ddeb2dbe4cd90b7580a4"),
    ("materialize/interval.py", "_down", "08eddf4b6690446b256663ef8218060664ad6abce0f0ea660b8ba4a73ae92641"),
    ("materialize/interval.py", "_up", "1ab42a49070f8afdd254772232ab5a0b0fd38c626c5da729ff30f164429d27a5"),
    ("materialize/interval.py", "_add", "63341151a075ae6810d1cf0089e2042f17b18fec8017c1d2d51f0dddf2f503cb"),
    ("materialize/interval.py", "_sub", "993b68bba333a8151b65ac0cc46032c2f9b9f88796f4a8bd63361532e2a0015f"),
    ("materialize/interval.py", "_mul", "c619ab4b3ac4e13beaaa80e73b82eb2efd1af757421e6df591889ba724aa0bb6"),
    ("materialize/interval.py", "_div", "90fa8cf3c579289956b8f0da14030fb9c873be6cd70fda517a32def781cbd407"),
    ("materialize/interval.py", "_const", "f31f97b5d1713a071c59061489e1d7c7c9b5e7cd3cf622b83bb07ef1d6796d7d"),
    ("materialize/interval.py", "_excludes_zero", "c40b729b308429ac576121a938e38b3ff7d95793a5fc5f5ff71eba688ffcc6fd"),
    ("materialize/interval.py", "_sqrt_interval", "703ca4aa183c2af21fb6257f444404f2db54d670d277e673a5809b2cd8a26cb7"),
    ("materialize/interval.py", "_coordinate", "ad4bd7aab9237b8b3df3c2dff322a6fbeed2c71525300749fb064977e90626b6"),
    ("materialize/interval.py", "_Line", "f477a1ac0931264669095af36c446ec3608d6dbdc8f5a24facf2d51ff2d2cf4c"),
    ("materialize/interval.py", "EventTableV1", "5f1f3bb9260a8d8eaa99a55a432ae60ac266765f117d49a905e70727cf4cd13a"),
)

#: The verdict key of the event table in `pin._VERDICTS`.
EVENT_TABLE_OPERATION = "materialize_hot.event_table"

#: Why the event table declined, by the text of the refusal (a measuring aid; the reference answered each of them).
EVENT_TABLE_DECLINES: dict = {}

#: The classes `assemble_batch` builds, in the order of `cftuv_tick::assemble::CLASS_NAMES` (`native/cftuv-tick/src/assemble.rs`): `(module, name)`.
ASSEMBLE_CLASSES = (
    ("ids", "SourceFaceId"), ("ids", "PhysicalEdgeId"), ("ids", "ChainUseId"), ("ids", "LineageId"), ("ids", "VertexKey"), ("ids", "SemanticLocationId"), ("ids", "GeometryFaceId"),
    ("ids", "SemanticRegionId"), ("ids", "OwnershipClaimId"), ("ids", "GeometryStationFactId"), ("ids", "SemanticBoundaryId"), ("ids", "SemanticInterfaceId"),
    ("contracts.geometry_batch", "GeometryProvenanceV1"), ("contracts.geometry_batch", "GeometryVertexV1"), ("contracts.geometry_batch", "GeometryUvFactV1"), ("numeric", "UvPoint2V1"),
    ("contracts.geometry_batch", "GeometryStationFactV1"), ("numeric", "LocalCoordinateV1"), ("contracts.geometry_batch", "GeometryFaceV1"), ("contracts.geometry_batch", "GeometrySemanticRegionV1"),
    ("contracts.geometry_batch", "GeometryBoundaryChainV1"), ("contracts.geometry_batch", "GeometryInterfaceChainV1"),
)

#: `mesh.DECIMAL_CONTEXT` as the Rust side divides (`cftuv_silhouette::assemble_law`): 28 digits, half even, exponent limits a station never reaches, the three traps.
DECIMAL_CONTEXT_SHAPE = (28, "ROUND_HALF_EVEN", -999999, 999999, 1, 0, ("DivisionByZero", "InvalidOperation", "Overflow"))

SILHOUETTE_INPUT_FIELDS = ("polygons", "cycles", "vertex_cycles", "positions", "points", "facts", "frame_faces", "layout", "lattice_alpha", "uv_slide", "reverse", "free", "uv_numerators", "freeze_geometry", "chord_budget")
SILHOUETTE_FIELDS = (
    "polygons", "cycles", "vertex_cycles", "positions", "facts", "merged_frames", "dissolved", "counters", "note", "changed", "runs", "fits", "boundary_chains", "interface_chains",
)
PLANE_FIELDS = ("origin", "basis_a", "basis_b", "scale")

_KERNEL: list = []


def refresh() -> None:
    """Forgets the verdict: the next call reads the pins again. The verdict lives in `pin`'s cache of verdicts, so `pin.refresh()` forgets it too."""

    pin._VERDICTS.pop(OPERATION, None)
    pin._VERDICTS.pop(TAIL_OPERATION, None)
    pin._VERDICTS.pop(EVENT_TABLE_OPERATION, None)
    pin._VERDICTS.pop(HANDLE_OPERATION, None)


def _functions_verdict(key: str, table) -> tuple:
    """`("available",)` or `("stale", names)` of a table of mirrored functions (`file:name` whose digest moved or that is missing); once per process under `key`
    (until `refresh()` or `pin.refresh()`)."""

    found = pin._VERDICTS.get(key)
    if found is None and not pin.python_supported():
        found = pin._VERDICTS[key] = ("unsupported_python",)
    if found is None and pin.certified():  # PIN_REFERENCE_CERTIFIED_V1: the digests of the mirrored functions are the exact path's
        found = pin._VERDICTS[key] = ("available",)
    if found is None:
        stale = []
        for file, name, wanted in table:
            try:
                live = source_digest(_function(file, name))
            except (AttributeError, ImportError, OSError, TypeError):
                live = None
            if live != wanted:
                stale.append(f"{file}:{name}")
        found = ("stale", tuple(stale)) if stale else ("available",)
        pin._VERDICTS[key] = found
    return found


def tail_verdict() -> tuple:
    """`("available",)` or `("stale", names)` of `TAIL_FUNCTIONS` (`file:name` whose digest moved); once per process (until `refresh()` or `pin.refresh()`)."""

    return _functions_verdict(TAIL_OPERATION, TAIL_FUNCTIONS)


def event_table_verdict() -> tuple:
    """`("available",)` or `("stale", names)` of `EVENT_TABLE_FUNCTIONS` (`file:name` whose digest moved); once per process (until `refresh()` or `pin.refresh()`)."""

    return _functions_verdict(EVENT_TABLE_OPERATION, EVENT_TABLE_FUNCTIONS)


def handle_verdict() -> tuple:
    """`("available",)` or `("stale", names)` of `HANDLE_FUNCTIONS` (`file:name` whose digest moved or that the kernel lacks); once per process (until `refresh()`
    or `pin.refresh()`)."""

    return _functions_verdict(HANDLE_OPERATION, HANDLE_FUNCTIONS)


def verdict() -> tuple:
    """`("unavailable",)` without approved pins, `("unsupported_python",)`, `("stale", names)` or `("available",)`; once per process (until `refresh()` or
    `pin.refresh()`). The names are the pinned files that differ and the mirrored functions (`file:name`) whose digest moved: the source and what it reads from
    its module (MIRRORED_READS_V1), so a constant or an import of the reference that moved in the file or in the live module stales the operation at the next
    verdict."""

    found = pin._VERDICTS.get(OPERATION)
    if found is None:
        if not APPROVED_PINS:
            found = ("unavailable",)
        elif not pin.python_supported():
            found = ("unsupported_python",)
        else:
            root = pin.kernel_root()
            stale = tuple(name if pin.digest(root, name) is not None else f"{name} (missing)" for name, wanted in APPROVED_PINS.items() if pin.digest(root, name) != wanted)
            if not pin.certified():  # PIN_REFERENCE_CERTIFIED_V1: the file pins above come from the one pass; the function digests are the exact path's
                live = shape_digests()
                stale += tuple(f"{file}:{name}" for file, name, wanted in SHAPE_FUNCTIONS if live[(file, name)] != wanted)
            found = ("stale", stale) if stale else ("available",)
        pin._VERDICTS[OPERATION] = found
    return found


def status() -> str:
    found = verdict()
    return f"stale({', '.join(found[1])})" if found[0] == "stale" else found[0]


def _require() -> None:
    found = verdict()
    if found[0] == "unavailable":
        raise pin.NativePortStale("MATERIALIZE_HOT_PINS_NOT_APPROVED: the native materialize_hot has no approved pins (materialize_hot_approved_pins.APPROVED is empty)")
    if found[0] == "unsupported_python":
        raise pin.NativeUnsupportedPython(f"the native `{OPERATION}` port needs CPython {'.'.join(map(str, pin.MINIMUM_PYTHON))} or newer")
    if found[0] == "stale":
        raise pin.NativePortStale(f"the native `{OPERATION}` port was compared with another version of the Python oracle; changed since the pin: " + ", ".join(found[1]))


def _kernel():
    if not _KERNEL:
        from cftuv_envelope import exact_sqrt_sum
        from cftuv_envelope.materialize import assemble, audit, lift, silhouette
        from cftuv_envelope.numeric import LocalPoint3V1

        _KERNEL.append((silhouette, assemble, audit, lift, exact_sqrt_sum, LocalPoint3V1))
    return _KERNEL[0]


def source_digest(function) -> str:
    """The digest of a mirrored function (a property is its getter): its source (CRLF as LF) and what it reads from its module (`pin.mirrored_digest`, MIRRORED_READS_V1)."""

    return pin.mirrored_digest(function)


def _function(file: str, name: str):
    """The function `name` (a dotted path inside the module) of the kernel module `file` (`materialize/audit.py` -> `cftuv_envelope.materialize.audit`)."""

    found = importlib.import_module("cftuv_envelope." + file[: -len(".py")].replace("/", "."))
    for part in name.split("."):
        found = getattr(found, part)
    return found


def shape_digests() -> dict:
    found = {}
    for file, name, _wanted in SHAPE_FUNCTIONS:
        try:
            found[(file, name)] = source_digest(_function(file, name))
        except (AttributeError, ImportError, OSError, TypeError):
            found[(file, name)] = None
    return found


def _names(cls) -> tuple:
    return tuple(item.name for item in dataclasses.fields(cls))


def bind(mirror) -> None:
    """Hands the classes to the extension after checking the shapes the Rust side reads and builds (`NativePortStale` else)."""

    silhouette, assemble, _audit, lift, exact, point = _kernel()
    # the mirrored functions (`SHAPE_FUNCTIONS`) are checked by the verdict, which `refresh()` renews
    pin.check_shapes(
        (
            ("materialize/silhouette.py", "SilhouetteInputV1 fields", _names(silhouette.SilhouetteInputV1) == SILHOUETTE_INPUT_FIELDS),
            ("materialize/silhouette.py", "SilhouetteV1 fields", _names(silhouette.SilhouetteV1) == SILHOUETTE_FIELDS),
            ("materialize/lift.py", "PlaneLiftV1 fields", _names(lift.PlaneLiftV1) == PLANE_FIELDS),
        )
    )
    import decimal
    import enum

    from cftuv_envelope import ids
    from cftuv_envelope.materialize import mesh

    context = mesh.DECIMAL_CONTEXT
    shape = (context.prec, context.rounding, context.Emin, context.Emax, context.capitals, context.clamp, tuple(sorted(name.__name__ for name, on in context.traps.items() if on)))
    pin.check_shapes((("materialize/mesh.py", "DECIMAL_CONTEXT is the context the Rust division mirrors", shape == DECIMAL_CONTEXT_SHAPE),))
    table = []
    bound = [("cftuv_envelope.exact_sqrt_sum", "SqrtSumV1", exact.SqrtSumV1), ("cftuv_envelope.numeric", "LocalPoint3V1", point), ("cftuv_envelope.ids", "OpaqueId", ids.OpaqueId)]
    for module, name in ASSEMBLE_CLASSES:
        cls = getattr(importlib.import_module("cftuv_envelope." + module), name)
        table.append((name, cls, _names(cls)))
        bound.append(("cftuv_envelope." + module, name, cls))
    bound += ((item.__name__, None, item) for item in (silhouette, assemble, _audit, lift))
    try:
        mirror._session.bind_hot(exact.SqrtSumV1, Fraction, point)
        mirror._session.bind_assemble(table, decimal.Decimal, _metric_default())
        mirror._session.bind_canonical(ids.OpaqueId, enum.Enum, decimal.Decimal, _record_plan)
        mirror._session.bind_memo_key(Fraction, enum.Enum, _field_names)
    except TypeError as error:
        if "raw slot access was forced" in str(error):
            raise
        raise pin.NativePortStale(f"the oracle classes the native materialize_hot is built from changed: {error}") from None
    mirror._hot_bound = _bound_witness(bound)


def _bound_witness(bound):
    """`(getter of the modules, the modules, ((namespace, getter of the names, the objects), ...))` of `(module, name or None, object)` rows: one
    C call reads the modules again and one per module its bound names (MATERIALIZE_HOT_REBIND_V1, `_still_bound`). A module's namespace is the
    module's own for its lifetime (`importlib.reload` runs again in it), so it is read only after the module itself is proven the same."""

    names: dict = {}
    for module, name, item in bound:
        names.setdefault(module, [])
        if name is not None:
            names[module].append((name, item))
    modules = tuple(names)
    checks = tuple(
        (sys.modules[module].__dict__, operator.itemgetter(*(name for name, _ in rows)), rows[0][1] if len(rows) == 1 else tuple(item for _, item in rows))
        for module, rows in names.items() if rows
    )
    return operator.itemgetter(*modules), tuple(sys.modules[module] for module in modules), checks


def _still_bound(bound) -> bool:
    """Every module `bind` read is still the one in `sys.modules` and every class it handed over is still the module's name for it."""

    modules_of, modules, checks = bound
    try:
        if modules_of(sys.modules) != modules:  # modules and classes compare by identity
            return False
        for namespace, names_of, items in checks:  # the namespace of a module that is still the one in `sys.modules`
            if names_of(namespace) != items:
                return False
    except KeyError:
        return False
    return True


def _record_plan(kind):
    """`((name, is wire default, default), ...)` of a record class in the order of `dataclasses.fields` (what `codec.to_canonical_data` reads of it)."""

    from cftuv_envelope.schema import is_wire_default_field

    return tuple((item.name, is_wire_default_field(item), item.default if is_wire_default_field(item) else None) for item in dataclasses.fields(kind))


def _field_names(kind):
    """The names of `dataclasses.fields(kind)` in their order (what `clip_memo._encode` reads of a dataclass)."""

    return tuple(item.name for item in dataclasses.fields(kind))


def side_inputs(mirror, points_before, cycles_before, facts_before, key_slope, fact_slope, shift):
    """`parametric._side_inputs(...)` (`side_cut.rs`, SIDE_CUT_NATIVE_V1): the points, contours and facts of a side cut of the drag certificate."""

    _begin(mirror)
    found = mirror._session.side_inputs(points_before, cycles_before, facts_before, key_slope, fact_slope, shift)
    if found is None:
        raise pin.NativePortUnsupported("side_inputs: an input the port does not carry")
    return tuple(found)


def clip_slope_values(mirror, cut, up, down, facts_before, facts_after, facts_up, facts_down, delta):
    """`parametric._clip_slope_values(...)` (`side_cut.rs`, SIDE_CUT_NATIVE_V1): the slopes of the clip nodes and of the facts the clip added; a second difference
    that is not exactly zero is the oracle's `ParametricRefusal` with its name."""

    _begin(mirror)
    found = mirror._session.clip_slope_values(cut.points, up.points, down.points, cut.snapped, up.snapped, down.snapped, facts_before, facts_after, facts_up, facts_down, delta)
    if found is None:
        raise pin.NativePortUnsupported("clip_slope_values: an input the port does not carry")
    status, point_slopes, fact_slopes = found
    if status:
        from cftuv_envelope.materialize import parametric

        raise parametric.ParametricRefusal(parametric.PARAM_CLIP_NODE if status == 1 else parametric.PARAM_CLIP_FACT)
    return point_slopes, fact_slopes


def clip_memo_key(mirror, inputs, triangles, policy):
    """`clip_memo.clip_key(inputs, triangles, policy)` (`memo_key.rs`, CLIP_MEMO_KEY_NATIVE_V1): the same hexdigest, or `NativePortUnsupported` for a value the port does not walk
    (the oracle then raises `ClipKeyUnsupported` as it does). The prefix (the schema and the code identity of the kernel) is the oracle's own."""

    _begin(mirror)
    from cftuv_envelope.materialize import clip_memo

    done, found = mirror._session.clip_memo_key(f"{clip_memo.CLIP_MEMO_SCHEMA};{clip_memo.kernel_code_identity()};", policy, tuple(triangles), inputs)
    if not done:
        raise pin.NativePortUnsupported(f"clip_memo_key: {found}")
    return found


#: The traps of the default Decimal context (`decimal.DefaultContext` as the interpreter starts).
_DEFAULT_TRAPS = frozenset((decimal.DivisionByZero, decimal.InvalidOperation, decimal.Overflow))


def canonical_json_bytes(mirror, value):
    """`codec.canonical_json_bytes(value)` (`canonical_json.rs`): the same bytes, or `NativePortUnsupported` for a value the port does not walk (the oracle then answers
    or raises as it does). The Decimal context is the caller's (`_canonical_decimal` normalizes under it): its precision goes to the Rust side, and a
    context whose exponent limits, clamp or traps are not the defaults is declined by name (`normalize` may clamp, overflow or trap there, the Rust
    side does not model it); a Decimal subclass is declined by the Rust side (CANONICAL_DECIMAL_DEFAULT_CONTEXT_V1)."""

    _begin(mirror)
    context = decimal.getcontext()
    if context.Emin != -999999 or context.Emax != 999999 or context.clamp or {kind for kind, on in context.traps.items() if on} != _DEFAULT_TRAPS:
        raise pin.NativePortUnsupported("canonical_json_bytes: DECIMAL_CONTEXT_NOT_DEFAULT (exponent limits, clamp or traps)")
    done, found = mirror._session.canonical_json(value, context.prec)
    if not done:
        raise pin.NativePortUnsupported(f"canonical_json_bytes: {found}")
    return found


def instantiate(mirror, template, partition, alpha, work_budget):
    """`coverage_template.instantiate(template, partition, alpha, work_budget)`: its checks and its price here, the contours, the areas and their sum in Rust (the
    template converted once per template and partition). The price is paid last, as the oracle pays it, when the answer is built."""

    _begin(mirror)
    from cftuv_envelope.wavefront import coverage_template as template_module
    from cftuv_envelope.wavefront.coverage import CoverageOutcome, CoverageV1, FaceCoverageV1
    from cftuv_envelope.wavefront.faces import FaceOutcome

    if partition.outcome is not FaceOutcome.EXACT or alpha < 0 or len(template.faces) != len(partition.faces):
        return None
    if template.polygon_doubled_area != partition.polygon_doubled_area:
        return None
    if any(pattern.owner != face.owner for face, pattern in zip(partition.faces, template.faces)):
        return None
    done, found = mirror._session.hot_instantiate(template, partition, alpha, template_module.KIND_BEHIND, template_module.KIND_AHEAD, template_module.KIND_CUT)
    if not done:
        raise pin.NativePortUnsupported(f"instantiate: {found}")
    faces, total = found
    if work_budget is not None and template.price is not None and not work_budget.replay(template.price):
        return None
    covered = tuple(FaceCoverageV1(face.owner, points, doubled) for face, (points, doubled) in zip(partition.faces, faces))
    return CoverageV1(CoverageOutcome.EXACT, alpha, covered, total, partition.polygon_doubled_area, work_budget=work_budget)


def key_slopes(mirror, prepared, coverage, templates, points):
    """`parametric.key_slopes_of(prepared, coverage, templates, points)`: the region loop of `point_slopes_of` here, the faces, the identities and the dict in Rust. Every refusal of
    the oracle (`ParametricRefusal`: a region without contours or template, a template and contour that disagree, a point with two slopes) is declined: the oracle then names it."""

    _begin(mirror)
    from cftuv_envelope.wavefront.coverage_template import KIND_CUT

    partitions = {item.region_id: item.partition for item in prepared.regions}
    pairs = []
    for region in coverage.regions:
        contours = getattr(region, "contours", None)
        if contours is None:
            raise pin.NativePortUnsupported("key_slopes: a region without contours (the oracle names the refusal)")
        partition = partitions.get(region.region_id)
        template = None if partition is None else templates.get(id(partition))
        if template is None or len(template.faces) != len(contours):
            raise pin.NativePortUnsupported("key_slopes: a region without its template (the oracle names the refusal)")
        pairs.append((template.faces, contours))
    done, found = mirror._session.hot_key_slopes(pairs, points, KIND_CUT)
    if not done:
        raise pin.NativePortUnsupported(f"key_slopes: {found}")
    return found


def _metric_default():
    """The default `metric_space` of `LocalCoordinateV1` (the oracle builds it with one argument)."""

    from cftuv_envelope.numeric import LocalCoordinateV1

    fields = dataclasses.fields(LocalCoordinateV1)
    if tuple(field.name for field in fields) != ("value", "metric_space") or fields[1].default is dataclasses.MISSING:
        raise pin.NativePortStale("LocalCoordinateV1 is not (value, metric_space=default) any more")
    return fields[1].default


def _begin(mirror):
    """The pins, then the binding (MATERIALIZE_HOT_REBIND_V1): `bind` keeps `(module, name, object)` of every kernel class it handed to the
    extension and of every kernel module `_kernel` holds; a call whose kernel no longer gives the same objects under those names (the kernel
    package imported again in the same process, an add-on reload) forgets the modules and binds again, so the Rust side never answers with the
    classes of a kernel that is gone."""

    _require()
    bound = getattr(mirror, "_hot_bound", None)
    if bound is not None and _still_bound(bound):
        return
    _KERNEL.clear()
    bind(mirror)


def warm(mirror) -> bool:
    """Binds ahead of the first domain. Raises what a call would raise."""

    _begin(mirror)
    return True


def _bound_surface():
    from cftuv_envelope.materialize.lift_surface import BoundSurfaceLiftV1

    return BoundSurfaceLiftV1


_UNFOLD_CHECKED: list = []


def unfold_u(mirror, data, native, constants):
    """`uv_unfold.unfold(data)` (UNFOLD_ALONG_U_V1), the `u` of the islands of Straight strips: the same `UnfoldResultV1` within `UNFOLD_NATIVE_EQUALITY_V1` (bit for bit on one
    machine by construction). `native`, `constants` are the extension's `unfold_u` and `unfold_constants`; the constants and counter names of the port are checked against the
    reference once per process (`NativePortStale` naming the file), an input the port cannot read is `NativePortUnsupported` and the reference answers."""

    _begin(mirror)
    from cftuv_envelope.materialize import uv_unfold

    _check_unfold(constants)
    if type(data) is not uv_unfold.UnfoldInputV1:
        raise pin.NativePortUnsupported(f"unfold_u: the port reads an UnfoldInputV1, not a {type(data).__name__}")
    try:
        u, slope_x, slope_y, held, counters = native(data)
    except ValueError as exc:
        if str(exc).startswith("cftuv_native: unfold declines"):
            raise pin.NativePortUnsupported(str(exc)) from exc
        raise
    return uv_unfold.UnfoldResultV1(tuple(u), tuple(slope_x), tuple(slope_y), tuple(held), tuple(counters))


def _check_unfold(constants) -> None:
    """The constants and counter names of `cftuv-unfold` against the reference's, once per process (`NativePortStale` naming the file)."""

    if not _UNFOLD_CHECKED:
        from cftuv_envelope.materialize import uv_unfold

        wanted = (uv_unfold.DEGENERATE_SINE, uv_unfold.FLAT_GRADIENT, uv_unfold.UNORIENTED_SINE, uv_unfold.GUARD_FLOOR, uv_unfold.GUARD_CEILING, uv_unfold.GUARD_FACTOR, list(uv_unfold.COUNTER_NAMES))
        pin.check_shapes((("materialize/uv_unfold.py", "the constants and the counter names are the ones the Rust code mirrors", tuple(constants()) == wanted),))
        _UNFOLD_CHECKED.append(True)


def straight_uv(mirror, constants, frame_faces, layout, canonical, rings, points, facts, final_facts, positions, scale, hold_source):
    """`uv_straighten._straight_uv(...)` whole (STRAIGHT_UV_NATIVE_V1, `straight_uv.rs`): the unknowns, the unfold (`cftuv-unfold`, the port `unfold_u` the reference
    calls), the UV numerators and forms and the measures of the emitted faces in ONE call, the same `(values, forms, counters)` bit for bit (the builtin `sum` of the
    running CPython). The functions it mirrors are in `SHAPE_FUNCTIONS`, the unfold constants are checked as for `unfold_u`; an input the port does not carry is
    `NativePortUnsupported` (nothing applied) and the reference answers."""

    _begin(mirror)
    from cftuv_envelope.materialize import uv_straighten, uv_unfold

    _check_unfold(constants)
    regions = [layout.region_of(face) for face in frame_faces]
    fans = [bool(face.is_fan) for face in frame_faces]
    runs = [face.run for face in frame_faces]
    names = (uv_straighten.INTERPOLATED, uv_straighten.INTERPOLATED_OUTSIDE, uv_straighten.EMITTED_FLIPPED, uv_straighten.EMITTED_FLIPPED_AREA, uv_straighten.CENTROID_GAP)
    done, found = mirror._session.hot_straight_uv(
        regions, fans, runs, canonical, rings, points, facts, final_facts, positions, scale, bool(hold_source), uv_unfold.ARAP_ITERATIONS, uv_unfold.GUARD_ROUNDS,
        uv_straighten.ZERO, names, sys.version_info >= (3, 12),
    )
    if not done:
        raise pin.NativePortUnsupported(f"straight_uv: {found}")
    values, forms, counters = found
    return values, forms, counters


def shaped_tail(mirror, constants, source, budget, straight, assembly, capture):
    """`domain._staged_tail(...)` under SILHOUETTE_TOPOLOGY_V1 and UV_DIRECT_STRIP_V1 (SHAPED_TAIL_NATIVE_V1, see the module note): `source` is the pass's
    `SilhouetteInputV1` (`domain._silhouette_input`), `straight` is `(canonical, lattice positions, scale)`, `assembly` is `(edge_faces, request, source_revision,
    patch_domain_id, contract_versions, diagnostics)`. Returns `(batch, counters, note, UV counters, UV values, UV forms, seconds after the pass)`; the values and
    forms are `None` unless `capture`. Anything the port does not carry - a stage that would decline, a violation of the law the staged pass raises with its effects - is
    `NativePortUnsupported` with nothing applied, and the staged path answers."""

    _begin(mirror)
    found = tail_verdict()
    if found[0] == "unsupported_python":
        raise pin.NativeUnsupportedPython(f"the native fused tail needs CPython {'.'.join(map(str, pin.MINIMUM_PYTHON))} or newer")
    if found[0] != "available":
        raise pin.NativePortStale("the native fused tail was compared with another version of the Python oracle; changed since its digests: " + ", ".join(found[1]))
    silhouette, assemble, audit, _lift, _exact, _point = _kernel()
    from cftuv_envelope.materialize import uv_straighten, uv_unfold

    _check_unfold(constants)
    if budget is None:
        raise pin.NativePortUnsupported("shaped_tail without a budget: the oracle reads `budget.cap`")
    mark = audit.CUT_RIGHT_COPY_MARK
    if not isinstance(mark, str) or not mark:
        raise pin.NativePortUnsupported("the copy mark of a cut vertex is not a non-empty str")
    if type(source) is not silhouette.SilhouetteInputV1 or source.freeze_geometry or source.uv_numerators is not None:
        raise pin.NativePortUnsupported("shaped_tail: the source is not the first pass's SilhouetteInputV1")
    layout, frame_faces = source.layout, source.frame_faces
    if type(layout) is not assemble.Layout:
        raise pin.NativePortUnsupported(f"shaped_tail: the layout is a {type(layout).__name__}, not assemble.Layout")
    canonical, lattice, scale = straight
    edge_faces, request, source_revision, patch_domain_id, contract_versions, diagnostics = assembly
    try:
        regions = [layout.region_of(item) for item in frame_faces]
        cut = [tuple(pair) for pair in layout.cut_pairs(frame_faces)]
        fans = [bool(item.is_fan) for item in frame_faces]
        runs = [item.run for item in frame_faces]
        frames = [
            (region, layout.claim[item.claim_key], (*item.run.lineage_ids, *assemble._claim_lineage(item)), tuple(item.physical_edge_ids), tuple(item.chain_use_ids),
             tuple(item.run.lineage_ids), item.station_model)
            for region, item in zip(regions, frame_faces)
        ]
        material = assemble.MaterialId(request.material_policy_id.value)
        facts = _uv_fact_payload(source.facts, None)
    except pin.NativePortUnsupported:
        raise
    except Exception as error:  # noqa: BLE001 - the staged path meets the same input and names it itself
        raise pin.NativePortUnsupported(f"shaped_tail: a frame face the port does not read ({type(error).__name__}: {error})") from None
    names = (uv_straighten.INTERPOLATED, uv_straighten.INTERPOLATED_OUTSIDE, uv_straighten.EMITTED_FLIPPED, uv_straighten.EMITTED_FLIPPED_AREA, uv_straighten.CENTROID_GAP)
    from . import BATCH_HANDLE_SCHEMA, TAIL_READERS_SCHEMA, lazy_batch, materialized_buffers

    # BATCH_HANDLE_NATIVE_V1: a wheel that keeps the records native answers a handle; an older wheel, or a kernel whose functions the handle replaces or needs
    # moved (`handle_verdict`, counted in `HANDLE_DECLINES`), the records
    handled = BATCH_HANDLE_SCHEMA == 1
    kept = handle_verdict() if handled else ("available",)
    if kept[0] != "available":
        handled = False
        text = f"stale({', '.join(kept[1])})" if kept[0] == "stale" else kept[0]
        HANDLE_DECLINES[text] = HANDLE_DECLINES.get(text, 0) + 1
    # TAIL_READERS_NATIVE_V1: the handle comes with its counts, shape counters, sorted keys and mesh (`lazy_batch`), the readers' crossings in this one
    fused = handled and TAIL_READERS_SCHEMA == 1
    exact = cost._exact()
    sync, slow = mirror._sync_in(exact)
    real = (exact._KNOWN_PRIMES, exact._KNOWN_PRIME_SET, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO)
    inner = budget.cap is not None
    state = (max(budget.remaining, 0), (0, 0, 0, 0, 0, 0)) if inner else (None, budget.spent_by_article())
    try:
        result, status, detail, counts, first, second, kinds, bits, native = mirror._session.hot_shaped_tail(
            source.polygons, source.cycles, source.vertex_cycles, source.positions, source.points, facts, regions, cut, mark, source.lattice_alpha, source.uv_slide,
            silhouette.chord_of(source), bool(source.reverse), source.free, fans, runs, canonical, lattice, scale, True, uv_unfold.ARAP_ITERATIONS, uv_unfold.GUARD_ROUNDS,
            uv_straighten.ZERO, names, sys.version_info >= (3, 12), frames, edge_faces, material, materialized_buffers.capture_enabled(), bool(capture),
            None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real, *((True, True) if fused else (True,) if handled else ()),
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status != 0:
        mirror.invalidate()
        text = str(detail[0])[:200] if detail else f"status {status}"
        # bounded: a live drag that keeps declining with ever new texts does not grow the table past its cap
        text = text if text in TAIL_DECLINES or len(TAIL_DECLINES) < TAIL_DECLINE_TEXTS else "(other)"
        TAIL_DECLINES[text] = TAIL_DECLINES.get(text, 0) + 1
        raise mirror._port_refusal(status, detail) if status not in cost.ORACLE_STATUSES else cost.NativeMirrorError(f"the native tail answered the outcome code {status}")
    mirror._settle_counts(exact, counts)
    for kind, articles in zip(kinds, (first, second)):
        if kind == 0:
            if inner:
                budget.replay(tuple(articles))
            else:
                mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    # the diagnostics are read only now, once the effects of the stages are applied: an exception from here on is the assembly's (the staged path raises it after
    # the three stages before it, SHAPED_TAIL_RAISES_AS_STAGED_V1)
    diagnosed = frozenset(diagnostics())
    records, counters, note, straight_counters, values, forms = result
    scalars = {
        "schema_version": assemble.GEOMETRY_BATCH_SCHEMA_V1,
        "source_revision": source_revision,
        "decal_request_id": request.decal_request_id,
        "patch_domain_id": patch_domain_id,
        "diagnostics": diagnosed,
        "contract_versions": frozenset(assemble.ContractVersionId(x) for x in contract_versions),
        "semantic_digest": assemble.SemanticDigestValue(assemble.PENDING_SEMANTIC_DIGEST),
    }
    if handled:
        # the records stay rows in the handle until something outside the native readers reads them (`lazy_batch`)
        batch = lazy_batch.lazy(*records, scalars) if fused else lazy_batch.lazy(records, None, scalars)
    else:
        vertices, faces, station_facts, semantic_regions, boundary, interface, operand = records
        batch = assemble.GeometryBatchV1(
            vertices=vertices, faces=faces, station_facts=station_facts, semantic_regions=semantic_regions, boundary_chains=boundary, interface_chains=interface, **scalars
        )
        materialized_buffers.remember(batch, operand)
    mirror.last_tail_timings = native
    # SHAPED_TAIL_STAGE_CLOCK_V1: the seconds of the stages after the pass (straightening, frozen pass and records in Rust, the batch here): the caller laps the
    # pass and the rest apart, as the staged path laps them
    after = (native[2] + native[3] + native[4] + perf_counter_ns() - returned) / 1e9
    return batch, counters, note, straight_counters, values, forms, after


def fact_slopes(mirror, frame_faces, cycles, layout, key_slope, rungs, roots):
    """`parametric._fact_slopes_of(...)` with `_fact_floats` of its answer (FACT_SLOPES_NATIVE_V1, `fact_slopes.rs`): the same `(found, floats)` object for object,
    or the reference's `ParametricRefusal`. The formulas are numbered here as the reference keys them: a run by its id, a line by its IDENTITY (`id(line)`: a copy
    of a line is another formula), a root by `line.q` (`roots` - `parametric._fact_roots`, computed by the caller). An input the port does not carry is
    `NativePortUnsupported` (nothing applied) and the reference answers."""

    _begin(mirror)
    from cftuv_envelope.materialize import parametric

    regions, fans, run_ids, run_objects, line_objects, root_numbers = [], [], [], [], [], []
    ids: dict = {}
    run_index: dict = {}
    line_index: dict = {}
    root_index: dict = {}
    runs, lines, root_values = [], [], []
    for frame_face in frame_faces:
        line, run = frame_face.line, frame_face.run
        regions.append(layout.region_of(frame_face))
        fans.append(bool(frame_face.is_fan))
        run_ids.append(ids.setdefault(run.run_id, len(ids)))
        number = run_index.get(id(run))
        if number is None:
            number = run_index[id(run)] = len(runs)
            runs.append((run.covector[0], run.covector[1], run.inverse_length))
        run_objects.append(number)
        number = line_index.get(id(line))
        if number is None:
            number = line_index[id(line)] = len(lines)
            lines.append((line.a, line.b))
        line_objects.append(number)
        number = root_index.get(line.q)
        if number is None:
            number = root_index[line.q] = len(root_values)
            root_values.append(roots[line.q])
        root_numbers.append(number)
    status, found = mirror._session.hot_fact_slopes(
        regions, fans, run_ids, run_objects, line_objects, root_numbers, runs, lines, root_values, cycles, key_slope, rungs, parametric._ZERO, parametric._ZERO_PAIR,
    )
    if status == 2:
        raise pin.NativePortUnsupported(f"fact_slopes: {found}")
    if status == 1:
        raise parametric._identity_refusal(*found)
    return found


def event_table(mirror, prepared, triangles, scale):
    """`interval._build_table(prepared, triangles, scale)` (EVENT_TABLE_NATIVE_V1, `event_table.rs`): the same `EventTableV1` float for float, a refusal of the
    reference by its reason. The faces are the partitions `coverage_at` keeps converted (by identity). A moved reference (`EVENT_TABLE_FUNCTIONS`) is
    `NativePortStale`; an input the port does not carry, or a place where the reference raises, is `NativePortUnsupported` (nothing applied) and the reference
    answers."""

    _begin(mirror)
    found = event_table_verdict()
    if found[0] == "unsupported_python":
        raise pin.NativeUnsupportedPython(f"the native event table needs CPython {'.'.join(map(str, pin.MINIMUM_PYTHON))} or newer")
    if found[0] == "stale":
        raise pin.NativePortStale("the native event table was compared with another version of the reference; changed since the pin: " + ", ".join(found[1]))
    if not mirror._coverage_bound:
        mirror._bind_coverage()
    from cftuv_envelope.materialize import interval

    status, answer = mirror._session.hot_event_table(prepared.regions, triangles, scale)
    if status == 2:
        text = str(answer)[:200]
        text = text if text in EVENT_TABLE_DECLINES or len(EVENT_TABLE_DECLINES) < TAIL_DECLINE_TEXTS else "(other)"
        EVENT_TABLE_DECLINES[text] = EVENT_TABLE_DECLINES.get(text, 0) + 1
        raise pin.NativePortUnsupported(f"event_table: {answer}")
    if status == 0:
        reason = (interval.REASON_PARTITION, interval.REASON_LINES, interval.REASON_FACE, interval.REASON_PAIRS, interval.REASON_GRID)[answer]
        return interval.EventTableV1((), (), (), 0, 0, reason)
    lo, hi, running, vertex_events, clip_events, arrival_lo, arrival_hi, arrival_running = answer
    return interval.EventTableV1(lo, hi, running, vertex_events, clip_events, "", arrival_lo, arrival_hi, arrival_running)


def surface_vertex_facts(mirror, plane, items, floats):
    """`[parametric._surface_vertex_facts(triangle, point, slope, floats) ...]` for `(triangle name, point, slope)` items on a `BoundSurfaceLiftV1` (SURFACE_LIFT_NATIVE_V1)."""

    _begin(mirror)
    if type(plane) is not _bound_surface():
        raise pin.NativePortUnsupported(f"surface_vertex_facts: the port reads a BoundSurfaceLiftV1, not a {type(plane).__name__}")
    return mirror.surface_vertex_facts(plane, items, floats)


def lift_vertices(mirror, points, plane):
    """`assemble.lift_vertices(points, plane)` for a `PlaneLiftV1`: `({key: position}, {key: (None, None)})`; any other lift, or an input the port does not carry, is declined."""

    _begin(mirror)
    _silhouette, _assemble, _audit, lift, _exact, _point = _kernel()
    if type(plane) is _bound_surface():
        # SURFACE_LIFT_NATIVE_V1: `locate` and `lift_known` of every point on the source triangles (`cost.CostMirror.surface_lift`)
        return mirror.surface_lift(plane, points)
    if type(plane) is not lift.PlaneLiftV1:
        raise pin.NativePortUnsupported(f"lift_vertices: the port lifts on a PlaneLiftV1 or a BoundSurfaceLiftV1, not a {type(plane).__name__}")
    positions = mirror._session.hot_plane_lift(points, plane.origin, plane.basis_a, plane.basis_b, plane.scale)
    if positions is None:
        raise pin.NativePortUnsupported("lift_vertices: an input the port does not carry (a point that is not a pair of SqrtSumV1, a coordinate that is not a finite float, a zero scale)")
    return positions, dict.fromkeys(positions, (None, None))


def apply_silhouette(mirror, source, budget):
    """`silhouette.apply_silhouette(source, budget)`, whole, with its exact side effects (see the module note)."""

    started = perf_counter_ns()
    _begin(mirror)
    silhouette, assemble, audit, _lift, _exact, _point = _kernel()
    if budget is None:
        raise pin.NativePortUnsupported("apply_silhouette without a budget: the oracle reads `budget.cap`")
    mark = audit.CUT_RIGHT_COPY_MARK
    if not isinstance(mark, str) or not mark:
        raise pin.NativePortUnsupported("the copy mark of a cut vertex is not a non-empty str")
    layout, frame_faces = source.layout, source.frame_faces
    regions = [layout.region_of(frame_face) for frame_face in frame_faces]
    cut = [tuple(pair) for pair in layout.cut_pairs(frame_faces)]
    exact = cost._exact()
    sync, slow = mirror._sync_in(exact)
    real = (exact._KNOWN_PRIMES, exact._KNOWN_PRIME_SET, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO)
    inner = budget.cap is not None
    state = (max(budget.remaining, 0), (0, 0, 0, 0, 0, 0)) if inner else (None, budget.spent_by_article())
    called = perf_counter_ns()
    try:
        result, status, detail, counts, articles, bits, native = mirror._session.hot_silhouette(
            source.polygons, source.cycles, source.positions, source.points, _uv_fact_payload(source.facts, source.uv_numerators, getattr(source, "freeze_geometry", False)), regions, cut, mark, source.lattice_alpha, source.uv_slide, silhouette.chord_of(source),
            bool(source.reverse), source.free, None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status not in cost.ORACLE_STATUSES or status != 0:
        mirror.invalidate()
        mirror.last_hot_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
        raise mirror._port_refusal(status, detail) if status not in cost.ORACLE_STATUSES else cost.NativeMirrorError(f"the native silhouette answered the outcome code {status}")
    mirror._settle_counts(exact, counts)
    kind = result[0]
    if kind == 0:
        if inner:
            budget.replay(tuple(articles))
        else:
            mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    shaped = _result(silhouette, assemble, source, result)
    mirror.last_hot_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
    problems = result[9]
    if problems:
        raise silhouette.MaterializationRefusal(silhouette.MaterializationOutcome.BATCH_DID_NOT_VALIDATE, "SILHOUETTE:" + ",".join(problems), shaped.counters)
    return shaped


def _chains(assemble, rows):
    if rows is None:
        return None, None
    boundary, interface = rows
    vertex = assemble.VertexKey
    return (
        frozenset(assemble.GeometryBoundaryChainV1(assemble.SemanticBoundaryId(text), tuple(vertex(key) for key in keys)) for text, keys in boundary),
        frozenset(assemble.GeometryInterfaceChainV1(assemble.SemanticInterfaceId(text), tuple(vertex(key) for key in keys)) for text, keys in interface),
    )


def _result(silhouette, assemble, source, result):
    """`SilhouetteV1` from the native answer, as the oracle builds it (`_Mesh.result`, `_unchanged`)."""

    kind, faces, gone, counters, note, changed, runs, fits, chains, _problems = result
    boundary, interface = _chains(assemble, chains)
    frozen = getattr(source, "freeze_geometry", False)
    if kind != 0 or frozen:
        return silhouette.SilhouetteV1(
            source.polygons, source.cycles, source.vertex_cycles, source.positions, source.facts, {}, frozenset(), counters, note if frozen else "", boundary_chains=boundary, interface_chains=interface,
        )
    polygons = [[] for _ in source.polygons]
    merged = {}
    for index, ring, others in faces:
        polygons[index].append(ring)
        if others:
            merged[(index, ring)] = others
    gone = frozenset(gone)
    return silhouette.SilhouetteV1(
        polygons,
        [[item for item in cycle if item[0] not in gone] for cycle in source.cycles],
        None if source.vertex_cycles is None else [[item for item in cycle if item[0] not in gone] for cycle in source.vertex_cycles],
        {key: value for key, value in source.positions.items() if key not in gone},
        {slot: value for slot, value in source.facts.items() if slot[1] not in gone},
        merged,
        gone,
        counters,
        note,
        changed,
        runs,
        tuple(fits),
        boundary,
        interface,
    )


def source_lift(mirror, plane, positions, triangles, host_positions, step, polygons, points, budget, reverse):
    """`materialize.domain._sourced(...)`: `lift_source_vertices`, `rebind_offset_normals` (the oracle's own function), `settle_emitted_faces`, whole, with the exact side effects of the
    triangulations. Returns `(faces, SourceLiftV1, SourceFacesV1)`; an exact outcome of the oracle in the settle (exhaustion, ...) is raised after the normals were rebound, as the oracle does."""

    started = perf_counter_ns()
    _begin(mirror)
    from cftuv_envelope.materialize import source_lift as law

    mark = law.CUT_RIGHT_COPY_MARK
    if not isinstance(mark, str) or not mark:
        raise pin.NativePortUnsupported("the copy mark of a cut vertex is not a non-empty str")
    exact = cost._exact()
    sync, slow = mirror._sync_in(exact)
    real = (exact._KNOWN_PRIMES, exact._KNOWN_PRIME_SET, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO)
    state = None if budget is None else (budget.cap, budget.spent_by_article())
    called = perf_counter_ns()
    try:
        result, status, detail, counts, articles, bits, native = mirror._session.hot_source_lift(
            positions, triangles, host_positions, step, mark, polygons, points, bool(reverse), None if sync is cost.UNCHANGED_SYNC else codec.encode_value(sync), state, real,
        )
    except BaseException:
        mirror.invalidate()
        raise
    returned = perf_counter_ns()
    if status not in cost.ORACLE_STATUSES:
        mirror.invalidate()
        mirror.last_hot_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
        raise mirror._port_refusal(status, detail)
    mirror._settle_counts(exact, counts)
    mirror._settle_articles(exact, budget, articles)
    mirror._remember(exact, bits, slow)
    (final, (lifted, moved, displaced, unavailable, kept, total), (worst, max_lifted, metres, followed, drivers, max_follow)), faces = result
    sourced = law.SourceLiftV1(
        positions=final, lifted=lifted, moved=moved, displaced=displaced, unavailable=unavailable, kept_for_orientation=kept, total=total, worst_displaced=worst,
        max_lifted_displacement=max_lifted, budget=metres, followed=followed, followed_drivers=drivers, max_follow_displacement=max_follow,
    )
    law.rebind_offset_normals(plane, positions, sourced)
    mirror.last_hot_timings = (called - started, returned - called, perf_counter_ns() - returned, perf_counter_ns() - started, *native)
    if status != 0:
        cost.OpResult(status, None, detail, counts, articles, (), None).raise_for(budget)
        raise cost.NativeMirrorError(f"the native source lift answered the outcome code {status}")
    if faces is None:
        return polygons, sourced, law.SourceFacesV1(0.0, 0, 0)
    settled, worst_plane, cut, flipped = faces
    return settled, sourced, law.SourceFacesV1(worst_plane, cut, flipped)


def _uv_fact_payload(facts, uv_numerators, freeze_geometry=False):
    """Физические станции неизменны; новая UV-таблица имеет отдельного владельца."""

    if type(facts) is not dict or (uv_numerators is not None and type(uv_numerators) is not dict):
        raise pin.NativePortUnsupported("physical/UV facts must be dictionaries")
    return facts if uv_numerators is None else ((facts, uv_numerators, True) if freeze_geometry else (facts, uv_numerators))


def assemble_batch(mirror, *, frame_faces, cycles, positions, polygons, facts, layout, scale, lattice_alpha, edge_faces, request, source_revision, patch_domain_id, contract_versions,
                   diagnostics, vertex_cycles=None, merged_frames=None, chains=None, uv_numerators=None):
    """`assemble.assemble_batch(...)`: the records natively (`assemble_hot.rs`), the diagnostics, the contract versions and the batch here, as the oracle builds them.

    The frame faces are read here (a few per domain: the region, the claim number, the lineage of the provenance, the physical edges, the chain uses, the run's
    lineage, the station model); a layout that is not the oracle's `Layout`, an attribute the frame face does not have, or anything the Rust side declines is
    `NativePortUnsupported` (the dispatcher runs the oracle on the same input; nothing was built that it keeps)."""

    started = perf_counter_ns()
    _begin(mirror)
    _silhouette, assemble, audit, _lift, _exact, _point = _kernel()
    if type(layout) is not assemble.Layout:
        raise pin.NativePortUnsupported(f"assemble_batch: the layout is a {type(layout).__name__}, not assemble.Layout")
    try:
        frames = [
            (layout.region_of(item), layout.claim[item.claim_key], (*item.run.lineage_ids, *assemble._claim_lineage(item)), tuple(item.physical_edge_ids), tuple(item.chain_use_ids),
             tuple(item.run.lineage_ids), item.station_model)
            for item in frame_faces
        ]
        cut = () if chains is not None else [tuple(pair) for pair in layout.cut_pairs(frame_faces)]
        material = assemble.MaterialId(request.material_policy_id.value)
    except Exception as error:  # noqa: BLE001 - the oracle meets the same input and names it itself
        raise pin.NativePortUnsupported(f"assemble_batch: a frame face the port does not read ({type(error).__name__}: {error})") from None
    called = perf_counter_ns()
    from . import materialized_buffers

    done, records = mirror._session.hot_assemble(
        frames, edge_faces, cycles, vertex_cycles, positions, polygons, _uv_fact_payload(facts, uv_numerators), merged_frames, chains, cut, audit.CUT_RIGHT_COPY_MARK, lattice_alpha, scale, material, materialized_buffers.capture_enabled(),
    )
    returned = perf_counter_ns()
    if not done:
        raise pin.NativePortUnsupported(f"assemble_batch: {records}")
    vertices, faces, station_facts, regions, boundary, interface, operand = records
    batch = assemble.GeometryBatchV1(
        schema_version=assemble.GEOMETRY_BATCH_SCHEMA_V1,
        source_revision=source_revision,
        decal_request_id=request.decal_request_id,
        patch_domain_id=patch_domain_id,
        vertices=vertices,
        faces=faces,
        station_facts=station_facts,
        semantic_regions=regions,
        boundary_chains=boundary,
        interface_chains=interface,
        diagnostics=frozenset(diagnostics()),
        contract_versions=frozenset(assemble.ContractVersionId(x) for x in contract_versions),
        semantic_digest=assemble.SemanticDigestValue(assemble.PENDING_SEMANTIC_DIGEST),
    )
    materialized_buffers.remember(batch, operand)
    mirror.last_assemble_timings = (called - started, returned - called, perf_counter_ns() - returned)
    return batch
