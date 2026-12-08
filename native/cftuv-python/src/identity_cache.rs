//! The counters and the limit of an identity cache of the session: the converted partitions of `coverage.rs`, the tables of `materialize_w1.rs`, the planes of
//! `clip.rs` (each entry keyed by the `id` of a Python object it keeps alive). A cache has no answer to change: the limit moves only the time of converting again
//! (CACHE_LIMITS_BY_SCENE_V1: the counters are `identity_cache_stats`; the W1 tables, one per preparation, are sized by the host by the preparations its worker
//! store holds, `set_w1_table_limit`; partitions and planes keep their constants: measured on `cover.008`, their evictions cost no hits).
//!
//! The counter itself is pyo3-free (`cftuv_tick::cache::Tally`): the native tick's caches are sized and counted by the same law.

pub use cftuv_tick::cache::Tally;
