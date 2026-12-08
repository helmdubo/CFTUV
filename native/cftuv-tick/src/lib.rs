//! TICK-1: one domain's drag tick as ONE Rust call, without Python and without the GIL inside (`tick_domain`).
//!
//! This crate is pyo3-free. The answer of a tick is `DomainTickBuffers`: what the lean result of the product path
//! (`produce_domain(lean=True)`) carries to the host, written as TICK_BUFFERS_V1 bytes (`buffers`), the same bytes the
//! Python encoder (`cftuv/envelope_tick_buffers.py`) writes for the reference. The acceptance of the tick is the product
//! projection (NATIVE_PATH_PRODUCT_CONTRACT_V1: the outcome name, the view by SEMANTIC_DECAL_EQUIVALENCE_V1, sound drag
//! certificates; `tools/native_tick_gate.py`), not mirrors of single stages. The input is the prepared wire (`domain`).

pub mod blake2b;
pub mod buffers;
pub mod cache;
pub mod checks;
pub mod coverage;
pub mod domain;
pub mod view;

pub use buffers::{AlphaInterval, Certificate, DomainTickBuffers, TICK_BUFFERS_VERSION};
pub use domain::{tick_domain, DomainMemo, PreparedDomain, TickPolicy};

/// What a core stage (`view`, `checks`, `buffers`) answers: the value, or the text of why the oracle must answer instead. A tick turns the text
/// into `Decline::Input` / `Decline::Internal`; the pyo3 readers hand it to Python as the decline string.
pub type Declined<T> = Result<T, String>;

pub(crate) fn declined<T>(reason: impl Into<String>) -> Declined<T> {
    Err(reason.into())
}

/// Why a tick hands the WHOLE domain back to the Python reference (`TICK_DOMAIN_DECLINED:<reason>`): nothing of the
/// domain is kept, the reference reruns it from a reset memory.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Decline {
    /// A law or a feature the tick does not port (`UV_UNIFORM_TRIM_FAN_V1`, ...).
    Unsupported(String),
    /// An input the tick does not read as the reference would.
    Input(String),
    /// A defect of the port (a state the reference never reaches).
    Internal(String),
}

impl Decline {
    /// The reason as the ledger names it: `<KIND>:<text>`.
    pub fn reason(&self) -> String {
        match self {
            Decline::Unsupported(text) => format!("UNSUPPORTED:{text}"),
            Decline::Input(text) => format!("INPUT:{text}"),
            Decline::Internal(text) => format!("INTERNAL:{text}"),
        }
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod domain_tests;
