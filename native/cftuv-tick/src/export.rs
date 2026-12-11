//! Exact preparation of a complete patch from the typed bridge produced by the source compiler.
mod region;
#[cfg(test)]
mod tests;

pub use region::{preparation_budget, prepare_region, RegionFailure, DOMAIN_WORK_CAP};
