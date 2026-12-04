//! Value-only diagnostics for a completed native computation. The live queue uses local
//! Rc references. Preserve its shared node identities without keeping queue caches across threads.
use cftuv_core::{rat::Rat, sqrt_sum::SqrtSum};
use cftuv_skeleton::{
    proof::{EdgeKey, ProofCause, ProofDisposition, ProofObligation, ProofStatus},
    queue::EventKind,
    skeleton::{Skeleton, SkeletonNode, SkeletonOutcome},
    time::{EventPoint, EventTime},
};
use std::{collections::HashMap, rc::Rc};

type Time = (Rat, SqrtSum);
type Place = (SqrtSum, SqrtSum);
struct Node {
    kind: EventKind,
    time: usize,
    point: usize,
    participants: Vec<EdgeKey>,
    converging_vertices: i64,
    kinds: Vec<EventKind>,
    incidences: Vec<Vec<EdgeKey>>,
}
struct Obligation {
    cause: ProofCause,
    disposition: ProofDisposition,
    vertices: Vec<i64>,
    edges: Vec<EdgeKey>,
    targets: Vec<EdgeKey>,
    level: Time,
    kind: Option<EventKind>,
}
pub(crate) struct SavedSkeleton {
    times: Vec<Time>,
    points: Vec<Place>,
    nodes: Vec<Node>,
    levels: i64,
    counters: Vec<(String, i64)>,
    status: ProofStatus,
    obligations: Vec<Obligation>,
}

impl SavedSkeleton {
    pub fn new(s: Skeleton) -> Self {
        let mut times = Vec::new();
        let mut points = Vec::new();
        let mut time_ids = HashMap::new();
        let mut point_ids = HashMap::new();
        let nodes = s
            .nodes
            .into_iter()
            .map(|n| {
                let time = *time_ids
                    .entry(Rc::as_ptr(&n.time) as usize)
                    .or_insert_with(|| {
                        times.push((n.time.dividend.clone(), n.time.divisor.clone()));
                        times.len() - 1
                    });
                let point = *point_ids
                    .entry(Rc::as_ptr(&n.point) as usize)
                    .or_insert_with(|| {
                        points.push((n.point.x.clone(), n.point.y.clone()));
                        points.len() - 1
                    });
                Node {
                    kind: n.kind,
                    time,
                    point,
                    participants: n.participants,
                    converging_vertices: n.converging_vertices,
                    kinds: n.kinds,
                    incidences: n.incidences,
                }
            })
            .collect();
        let obligations = s
            .proof_obligations
            .into_iter()
            .map(|o| Obligation {
                cause: o.cause,
                disposition: o.disposition,
                vertices: o.vertex_ids,
                edges: o.participant_edge_keys,
                targets: o.target_edge_keys,
                level: (o.level.dividend, o.level.divisor),
                kind: o.event_kind,
            })
            .collect();
        Self {
            times,
            points,
            nodes,
            levels: s.levels,
            counters: s.counters,
            status: s.proof_status,
            obligations,
        }
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    pub fn restore(&self) -> Skeleton {
        let times: Vec<_> = self
            .times
            .iter()
            .map(|(d, s)| Rc::new(EventTime::new(d.clone(), s.clone())))
            .collect();
        let points: Vec<_> = self
            .points
            .iter()
            .map(|(x, y)| Rc::new(EventPoint::new(x.clone(), y.clone())))
            .collect();
        let nodes = self
            .nodes
            .iter()
            .map(|n| SkeletonNode {
                kind: n.kind,
                time: times[n.time].clone(),
                point: points[n.point].clone(),
                participants: n.participants.clone(),
                converging_vertices: n.converging_vertices,
                kinds: n.kinds.clone(),
                incidences: n.incidences.clone(),
            })
            .collect();
        let proof_obligations = self
            .obligations
            .iter()
            .map(|o| ProofObligation {
                cause: o.cause,
                disposition: o.disposition,
                vertex_ids: o.vertices.clone(),
                participant_edge_keys: o.edges.clone(),
                target_edge_keys: o.targets.clone(),
                level: EventTime::new(o.level.0.clone(), o.level.1.clone()),
                event_kind: o.kind,
            })
            .collect();
        Skeleton {
            outcome: SkeletonOutcome::Exact,
            nodes,
            levels: self.levels,
            counters: self.counters.clone(),
            proof_status: self.status,
            proof_obligations,
        }
    }
}

#[pyo3::pyclass(frozen, module = "cftuv_native._core")]
pub struct SavedRegionSkeleton {
    pub(crate) skeleton: std::sync::Arc<SavedSkeleton>,
    pub(crate) pid: u32,
}
#[pyo3::pymethods]
impl SavedRegionSkeleton {
    #[getter]
    pub fn node_count(&self) -> pyo3::PyResult<usize> {
        crate::domain_preparation::check_process(self.pid)?;
        Ok(self.skeleton.node_count())
    }
}
