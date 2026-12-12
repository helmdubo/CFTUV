//! TICK-1: one domain's drag tick as ONE Rust call, without Python and without the GIL inside (`tick_domain`).
//!
//! This crate is pyo3-free. The answer of a tick is `DomainTickBuffers`: what the lean result of the product path
//! (`produce_domain(lean=True)`) carries to the host, written as TICK_BUFFERS_V1 bytes (`buffers`), the same bytes the
//! Python encoder (`cftuv/envelope_tick_buffers.py`) writes for the reference. The acceptance of the tick is the product
//! projection (NATIVE_PATH_PRODUCT_CONTRACT_V1: the outcome name, the view by SEMANTIC_DECAL_EQUIVALENCE_V1, sound drag
//! certificates; `tools/native_tick_gate.py`), not mirrors of single stages. The input is the prepared wire (`domain`).

pub mod admit;
pub mod assemble;
pub mod blake2b;
pub mod buffers;
mod commit;
pub mod commit_store;
pub mod cache;
pub mod certificate;
pub mod certificate_surface;
pub mod checks;
pub mod chord;
pub mod coverage;
pub mod covered;
pub mod diagnostics;
pub mod domain;
pub mod engine;
pub mod export;
pub mod fact_slopes;
pub mod frames;
pub mod hot;
pub mod interval;
pub mod keys;
pub mod materialized;
pub mod opposition;
pub mod planar;
pub mod prefix;
pub mod prepare;
pub mod rim;
pub mod settle;
pub mod shaped;
pub mod source;
pub mod straight_uv;
pub mod surface;
pub mod view;

pub use buffers::{AlphaInterval, Certificate, DomainTickBuffers, TICK_BUFFERS_VERSION};
pub use domain::{COVERAGE_IS_NOT_EXACT, DECAL_OFFSET_OUT_OF_RANGE, STATIONS_PRICE_UNPAID};
pub use engine::{DomainHandle, EngineSession};
pub use domain::{full_audit, refused_answer, tick_domain, tick_opened, DomainMemo, OpenedWire, PreparedDomain, TickPolicy};

/// What a core stage (`view`, `checks`, `buffers`) answers: the value, or the text of why the oracle must answer instead. A tick turns the text
/// into `Decline::Input` / `Decline::Internal`; the pyo3 readers hand it to Python as the decline string.
pub type Declined<T> = Result<T, String>;

pub(crate) fn declined<T>(reason: impl Into<String>) -> Declined<T> {
    Err(reason.into())
}

/// Why a tick hands the WHOLE domain back to the Python reference (`TICK_DOMAIN_DECLINED:<reason>`): nothing of the
/// domain is kept, the reference reruns it from a reset memory.
///
/// Scope (TICK_DOMAIN_NATIVE_V1, after the review of B2 + B3a): `Unsupported`, `Input` and `Internal` are facts of the DOMAIN (its wire) and are
/// kept by the handle (sticky); `AtWidth` is a decline that depends on the width, kept too, but named as the ONE-WAY transition of a domain from
/// the tick to the reference (a domain never comes back to the tick); `Run` is a law or an input of the RUN (the width text, the offset text): it
/// is declined on that call only and never kept.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Decline {
    /// A law or a feature the tick does not port (`ENVELOPE_DEBUG_NO_UV_V1`, ...).
    Unsupported(String),
    /// An input the tick does not read as the reference would.
    Input(String),
    /// A defect of the port (a state the reference never reaches).
    Internal(String),
    /// A decline that depends on the width (the reason of the inner decline): the domain leaves the tick for good at this width.
    AtWidth(String),
    /// A law or an input of the run that the tick does not read (the width, the offset): this call only.
    Run(String),
}

/// The prefix of a decline that depends on the width (`Decline::AtWidth`).
pub const AT_WIDTH: &str = "AT_WIDTH:";

impl Decline {
    /// The reason as the ledger names it: `<KIND>:<text>`.
    pub fn reason(&self) -> String {
        match self {
            Decline::Unsupported(text) => format!("UNSUPPORTED:{text}"),
            Decline::Input(text) => format!("INPUT:{text}"),
            Decline::Internal(text) => format!("INTERNAL:{text}"),
            Decline::AtWidth(reason) => format!("{AT_WIDTH}{reason}"),
            Decline::Run(text) => format!("RUN:{text}"),
        }
    }

    /// The handle keeps this decline (every decline but one of the run).
    pub fn sticky(&self) -> bool {
        !matches!(self, Decline::Run(_))
    }

    /// The same decline, named as the transition at a width (`AT_WIDTH:<reason>`); a decline of the run stays what it is.
    pub fn at_width(self) -> Decline {
        match self {
            Decline::AtWidth(_) | Decline::Run(_) => self,
            other => Decline::AtWidth(other.reason()),
        }
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod domain_tests;
#[cfg(test)]
mod covered_tests;
#[cfg(test)]
mod frames_tests;
#[cfg(test)]
mod prefix_tests;
#[cfg(test)]
mod chord_tests;
