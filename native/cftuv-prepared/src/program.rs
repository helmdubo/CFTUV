//! The native coverage program rebuilt from its facts: the same calls, in the same order, the kernel made at PREPARE
//! (`prepare_domain_sources_v1`, `bind_geometry`, `prepare_supports`, `bind_topology`), with no Python in between.

use std::sync::Arc;

use cftuv_domain_topology::{BoundGeometry, DomainPreparation, PreparedSupports, SourcePreparation};

use crate::{CoverageProgram, TopologyOperand};

/// The program as resident Rust values: what `OwnedSources`, `OwnedGeometry`, `OwnedSupports` and `OwnedDomain` hold in the worker.
pub struct ReplayedProgram {
    pub sources: Arc<SourcePreparation>,
    pub geometry: Option<Arc<BoundGeometry>>,
    pub supports: Option<PreparedSupports>,
    pub domain: DomainPreparation,
}

/// A program whose facts no longer build what they built at PREPARE (`PREPARED_WIRE_PROGRAM_REFUSED`): the stage and the reason.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProgramRefusal {
    pub stage: &'static str,
    pub detail: String,
}

impl ProgramRefusal {
    pub const NAME: &'static str = "PREPARED_WIRE_PROGRAM_REFUSED";
}

impl std::fmt::Display for ProgramRefusal {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(formatter, "{}: {}: {}", Self::NAME, self.stage, self.detail)
    }
}

impl std::error::Error for ProgramRefusal {}

fn refused(stage: &'static str) -> impl FnOnce(String) -> ProgramRefusal {
    move |detail| ProgramRefusal { stage, detail }
}

impl CoverageProgram {
    /// Rebuilds the resident program. The sources refusal of the plan itself is not a replay refusal: the kernel holds such a program too
    /// (its responses name the refusal), so it is rebuilt as it was.
    pub fn replay(&self) -> Result<ReplayedProgram, ProgramRefusal> {
        let sources = Arc::new(SourcePreparation::new(&self.sources));
        let geometry = match &self.geometry {
            Some(facts) => Some(Arc::new(sources.bind_geometry(facts).map_err(|why| refused("bind_geometry")(why.to_string()))?)),
            None => None,
        };
        let supports = match (&self.supports, &geometry) {
            (Some(facts), Some(geometry)) => Some(geometry.prepare_supports(facts).map_err(refused("prepare_supports"))?),
            (Some(_), None) => return Err(refused("prepare_supports")("support facts without geometry facts".to_string())),
            (None, _) => None,
        };
        let domain = match (self.operand, &geometry, &supports) {
            (TopologyOperand::Sources, _, _) => sources.bind_topology(&self.topology),
            (TopologyOperand::Geometry, Some(geometry), _) => geometry.bind_topology(&self.topology).map_err(|why| refused("bind_topology")(why.to_string()))?,
            (TopologyOperand::Supports, _, Some(supports)) => supports.bind_topology(&self.topology).map_err(|why| refused("bind_topology")(why.to_string()))?,
            (operand, _, _) => return Err(refused("bind_topology")(format!("topology bound by {operand:?} without its facts"))),
        };
        Ok(ReplayedProgram { sources, geometry, supports, domain })
    }
}
