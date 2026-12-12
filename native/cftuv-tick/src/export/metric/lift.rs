//! Delay the chart snap until the chain binder has chosen the coverage lattice.
use super::{exact::*, *};
use cftuv_prepared::{SurfaceFacts, SurfaceLift, SurfaceNotes, SurfaceTriangle};

pub(super) struct OwnerTriangle {
    pub name: String,
    pub face: String,
    pub corners: Tri,
}

pub(in crate::export) struct Recipe {
    pub(super) ids: Vec<String>,
    pub(super) chart: Vec<P>,
    pub(super) divisor: IBig,
    pub(super) positions: Vec<[Rat; 3]>,
    pub(super) normals: Option<Vec<[f64; 3]>>,
    pub(super) boundary: Vec<Edge>,
    pub(super) triangles: Vec<OwnerTriangle>,
    pub(super) notes: SurfaceNotes,
}

impl Recipe {
    fn boundary_failure(&self, snapped: &[P]) -> Option<SurfaceLift> {
        let mut problems = Vec::new();
        let name = |[a, b]: Edge| format!("{}->{}", self.ids[a], self.ids[b]);
        for &[a, b] in &self.boundary {
            if snapped[a] == snapped[b] && self.chart[a] != self.chart[b] {
                problems.push(format!("{} collapses to a point", name([a, b])));
            }
        }
        for (left, right) in pairs(&self.boundary) {
            if [left, right].iter().any(|&[a, b]| snapped[a] == snapped[b]) {
                continue;
            }
            if relation(snapped, left, right) != Relation::Apart
                && relation(&self.chart, left, right) == Relation::Apart
            {
                problems.push(format!("{} meets {}", name(left), name(right)));
            }
        }
        if problems.is_empty() {
            return None;
        }
        Some(SurfaceLift::Refused{outcome:"SURFACE_LIFT_CHART_SNAP_BOUNDARY_NOT_SIMPLE".into(),detail:format!("{} boundary relations are created by snapping the chart to the coverage lattice: {}",problems.len(),problems[..problems.len().min(4)].join("; "))})
    }

    pub(in crate::export) fn surface(&self, scale: i64) -> SurfaceLift {
        let mut moved = 0;
        let mut residual = UBig::ZERO;
        let scale_big = IBig::from(scale);
        let twice = &self.divisor << 1usize;
        let mut snapped = Vec::with_capacity(self.chart.len());
        for uv in &self.chart {
            let mut changed = false;
            let point = std::array::from_fn(|i| {
                let raw = &uv[i] * &scale_big;
                let n = floor(&((&raw << 1usize) + &self.divisor), &twice);
                let distance = magnitude(&(&n * &self.divisor - raw));
                changed |= distance != UBig::ZERO;
                residual = residual.clone().max(distance);
                n
            });
            if changed {
                moved += 1;
            }
            snapped.push(point);
        }
        let mut degenerate = 0;
        let mut collapsed = 0;
        let mut flipped = Vec::new();
        let mut built = Vec::with_capacity(self.triangles.len());
        for tri in &self.triangles {
            let before = orientation(&self.chart, tri.corners);
            let after = orientation(&snapped, tri.corners);
            if before * after < 0 {
                flipped.push(tri.name.as_str());
            }
            if after == 0 {
                degenerate += 1;
                if before != 0 {
                    collapsed += 1;
                }
                continue;
            }
            built.push(SurfaceTriangle {
                name: tri.name.as_str().into(),
                face: tri.face.as_str().into(),
                chart: tri.corners.map(|i| {
                    (
                        Rat::from_int(snapped[i][0].clone()),
                        Rat::from_int(snapped[i][1].clone()),
                    )
                }),
                corners: tri.corners.map(|i| self.positions[i].clone()),
                normals: self.normals.as_ref().map(|n| tri.corners.map(|i| n[i])),
            });
        }
        if !flipped.is_empty() {
            return SurfaceLift::Refused{outcome:"SURFACE_LIFT_CHART_SNAP_FLIPPED_TRIANGLE".into(),detail:format!("{} source triangle projections change orientation when the chart is snapped to the coverage lattice: {}",flipped.len(),flipped[..flipped.len().min(4)].join(", "))};
        }
        if let Some(refused) = self.boundary_failure(&snapped) {
            return refused;
        }
        SurfaceLift::Lift(SurfaceFacts {
            scale,
            triangles: built,
            degenerate,
            snapped: moved,
            residual: Rat::reduced(IBig::from(residual), magnitude(&self.divisor)),
            collapsed,
            notes: self.notes.clone(),
        })
    }
}
