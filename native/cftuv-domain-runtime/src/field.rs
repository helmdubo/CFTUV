use crate::field_output::{emit, sqrt_midpoint};
use crate::metric::integer;
use crate::wire::{require, Check, INVALID, SHAPE};
use num_rational::BigRational as Q;
use num_traits::{ToPrimitive, Zero};
use serde_json::Value;
use std::array::from_fn;

pub struct FieldEdge {
    pub use_id: String,
    pub physical_edge: String,
    pub lineage: Vec<String>,
    pub spec_id: String,
}
pub struct FieldMesh {
    pub corner_ids: [usize; 8],
    pub depth: Q,
    pub positions: [[f64; 3]; 8],
    pub lattice_positions: [[f64; 3]; 8],
    pub chart: [[f64; 2]; 8],
    pub lengths_squared: [Q; 4],
    pub length_midpoints: [Q; 4],
    pub scale: i64,
}
pub struct FieldDomain {
    pub request: String,
    pub domain: String,
    pub revision: String,
    pub material: String,
    pub face: String,
    pub edges: [FieldEdge; 4],
    pub frame: FieldFrame,
}
pub struct FieldFrame {
    pub source_scale: i64,
    pub chart: [[Q; 2]; 4],
    pub source: [[f64; 3]; 4],
    pub snapped: [[Q; 3]; 4],
    pub lengths_squared: [Q; 4],
    pub length_midpoints: [Q; 4],
    pub scale: i64,
}

pub fn array<T, const N: usize>(items: impl IntoIterator<Item = Check<T>>) -> Check<[T; N]> {
    items
        .into_iter()
        .collect::<Check<Vec<_>>>()?
        .try_into()
        .map_err(|_| SHAPE)
}
pub fn sub<const N: usize>(a: &[Q; N], b: &[Q; N]) -> [Q; N] {
    from_fn(|k| &a[k] - &b[k])
}
pub fn dot<const N: usize>(a: &[Q; N], b: &[Q; N]) -> Q {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

impl FieldFrame {
    pub fn new(
        chart: [[Q; 2]; 4],
        source: [[f64; 3]; 4],
        snapped: [[Q; 3]; 4],
        scale: i64,
        source_scale: i64,
    ) -> Check<Self> {
        let legs: [_; 4] = from_fn(|i| sub(&snapped[(i + 1) % 4], &snapped[i]));
        for i in 0..4 {
            require(
                !dot(&legs[i], &legs[i]).is_zero()
                    && dot(&legs[i], &legs[(i + 1) % 4]).is_zero()
                    && legs[i]
                        .iter()
                        .zip(&legs[(i + 2) % 4])
                        .all(|(a, b)| a == &-b),
                SHAPE,
            )?;
        }
        let a = sub(&chart[1], &chart[0]);
        let b = sub(&chart[3], &chart[0]);
        require(&a[0] * &b[1] > &a[1] * &b[0], INVALID)?;
        require(
            chart
                .iter()
                .flatten()
                .all(|x| (x * integer(scale)).is_integer()),
            SHAPE,
        )?;
        let lengths_squared = from_fn(|i| dot(&legs[i], &legs[i]));
        let length_midpoints = array(lengths_squared.iter().map(sqrt_midpoint))?;
        Ok(Self {
            source_scale,
            chart,
            source,
            snapped,
            lengths_squared,
            length_midpoints,
            scale,
        })
    }

    // The four inward fronts partition one convex rectangle by minimum arrival distance.
    // Up to the first opposite-front meeting, their four bisectors connect each source
    // corner to one common inset corner. All four owners index that same partition.
    fn inset<const N: usize>(&self, corners: &[[Q; N]; 4], width: &Q) -> Check<[[f64; N]; 4]> {
        array((0..4).map(|i| {
            let prev = (i + 3) % 4;
            let next = (i + 1) % 4;
            array((0..N).map(|k| {
                let original = &corners[i][k];
                // r/sqrt(d) = r*sqrt(d)/d; one binary64 conversion after the whole lift.
                let prev_step = (&corners[prev][k] - original) * &self.length_midpoints[prev]
                    / &self.lengths_squared[prev];
                let next_step = (&corners[next][k] - original) * &self.length_midpoints[i]
                    / &self.lengths_squared[i];
                (original + width * (prev_step + next_step))
                    .to_f64()
                    .filter(|v| v.is_finite())
                    .ok_or(SHAPE)
            }))
        }))
    }
    fn partition(&self, width: &Q) -> Check<(Q, [usize; 8])> {
        let [a, b, _, _] = &self.lengths_squared;
        let shortest = a.min(b);
        let four_width_squared = width * width * integer(4);
        if four_width_squared < *shortest {
            return Ok((width.clone(), from_fn(|i| i)));
        }
        // A single common ridge joins the tips of the narrower ends. A square
        // reaches its common point in one event. Compute the equality classes
        // from exact side lengths before projecting any vertex to binary64.
        let short_length = &self.length_midpoints[if a <= b { 0 } else { 1 }];
        require(
            short_length * short_length == *shortest,
            "IRRATIONAL_PERIMETER_CONTACT_DEPTH_UNSUPPORTED",
        )?;
        let inner = match a.cmp(b) {
            std::cmp::Ordering::Less => [4, 4, 5, 5],
            std::cmp::Ordering::Greater => [4, 5, 5, 4],
            std::cmp::Ordering::Equal => [4, 4, 4, 4],
        };
        Ok((
            short_length / integer(2),
            [0, 1, 2, 3, inner[0], inner[1], inner[2], inner[3]],
        ))
    }
    fn mesh(&self, requested: &Q) -> Check<FieldMesh> {
        let (depth, corner_ids) = self.partition(requested)?;
        let width = &depth;
        let inset = self.inset(&self.snapped, width)?;
        let inner_chart = self.inset(&self.chart, width)?;
        let mut positions = [[0.; 3]; 8];
        positions[..4].copy_from_slice(&self.source);
        positions[4..].copy_from_slice(&inset);
        let mut lattice_positions = positions;
        let mut chart = [[0.; 2]; 8];
        for i in 0..4 {
            lattice_positions[i] = array(self.snapped[i].iter().map(|q| q.to_f64().ok_or(SHAPE)))?;
            chart[i] = array(self.chart[i].iter().map(|q| q.to_f64().ok_or(SHAPE)))?;
        }
        chart[4..].copy_from_slice(&inner_chart);
        use cftuv_silhouette::source_lift::{lift_source_vertices, LiftInput, Placed};
        let mut compact = Vec::new();
        for (i, v) in corner_ids.iter().enumerate() {
            if *v == compact.len() {
                compact.push(lattice_positions[i]);
            } else {
                require(compact.get(*v) == Some(&lattice_positions[i]), SHAPE)?;
            }
        }
        let mut canonical_triangles = Vec::new();
        for i in 0..4 {
            let j = (i + 1) % 4;
            let (p, q) = (corner_ids[4 + i], corner_ids[4 + j]);
            canonical_triangles.push(vec![p, i, j]);
            if p != q {
                canonical_triangles.push(vec![j, q, p]);
            }
        }
        let count = compact.len();
        let lifted = lift_source_vertices(&LiftInput {
            positions: compact,
            source: (0..count).map(|i| i < 4).collect(),
            node: (0..count).map(|i| i >= 4).collect(),
            host: (0..count).map(|i| self.source.get(i).copied()).collect(),
            triangles: canonical_triangles,
            step: Some(
                cftuv_core::rat::Rat::new(1.into(), self.source_scale.into())
                    .map_err(|_| INVALID)?,
            ),
        })
        .ok_or(SHAPE)?;
        require(
            lifted.kept == 0 && lifted.followed == 0,
            "HOST_LIFT_REQUIRES_ORIENTATION_SETTLE",
        )?;
        for (i, vertex) in corner_ids.iter().enumerate() {
            positions[i] = match lifted.placed[*vertex] {
                Placed::Lift => lattice_positions[i],
                Placed::Host => *self.source.get(*vertex).ok_or(INVALID)?,
                Placed::Followed(point) => point,
            }
        }
        Ok(FieldMesh {
            corner_ids,
            depth,
            positions,
            lattice_positions,
            chart,
            lengths_squared: self.lengths_squared.clone(),
            length_midpoints: self.length_midpoints.clone(),
            scale: self.scale,
        })
    }
}
impl FieldDomain {
    pub fn check_width(&self, width: &Q) -> Check<()> {
        require(width > &Q::zero(), "WIDTH_REQUIRES_BOUNDARY_EVENT")
    }
    pub fn materialize(&self, width: &Q, topology: &str) -> Check<Value> {
        self.check_width(width)?;
        emit(self, &self.frame.mesh(width)?, width, topology)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{evaluate, metric, SILHOUETTE, TRI};
    use serde_json::json;

    fn wire() -> Value {
        let s: Value = serde_json::from_str(include_str!(
            "../../../kernel/fixtures/building_002_weighted_normals_v1/analysis_snapshot.json"
        ))
        .unwrap();
        let mut r: Value = serde_json::from_str(include_str!(
            "../../../kernel/fixtures/building_002_weighted_normals_v1/decal_request.json"
        ))
        .unwrap();
        r["uv_policy_id"]["value"] = json!("UV_DIRECT_STRIP_V1");
        json!({"snapshot":s,"request":r})
    }
    #[test]
    fn the_tilted_field_builds_from_one_shared_perimeter_partition() {
        let w = wire();
        let field = admit_test(&w);
        assert_eq!(field.frame.scale, 65536);
        for law in [SILHOUETTE, TRI] {
            let result = evaluate(&w, law).unwrap();
            let mesh = &result["mesh"];
            assert_eq!(result["status"], "EXACT");
            assert_eq!(mesh["positions"].as_array().unwrap().len(), 8);
            assert_eq!(
                mesh["faces"].as_array().unwrap().len(),
                if law == TRI { 8 } else { 4 }
            );
            assert_eq!(mesh["seam_edges"].as_array().unwrap().len(), 4);
        }
        let half = metric::decimal("0.5").unwrap();
        let lower = field
            .frame
            .mesh(&metric::decimal("0.499999").unwrap())
            .unwrap();
        let at = field.frame.mesh(&half).unwrap();
        let above = field.frame.mesh(&metric::decimal("0.75").unwrap()).unwrap();
        assert_eq!(lower.corner_ids, [0, 1, 2, 3, 4, 5, 6, 7]);
        assert_eq!(at.depth, half);
        assert_eq!(at.corner_ids, above.corner_ids);
        assert_eq!(at.positions, above.positions);
        assert_eq!(*at.corner_ids.iter().max().unwrap(), 5);
    }
    fn admit_test(w: &Value) -> FieldDomain {
        crate::field_admit::admit(&w["snapshot"], &w["request"]).unwrap()
    }
    #[test]
    fn the_common_ridge_saturates_geometry_but_not_uv_policy_or_width_identity() {
        let mut w = wire();
        let mut meshes = Vec::new();
        for (width, vertices, faces, seams) in
            [("0.49", 8, 8, 4), ("0.5", 6, 6, 5), ("0.75", 6, 6, 5)]
        {
            w["request"]["requested_alpha"]["value"] = json!(width);
            let a = evaluate(&w, TRI).unwrap();
            assert_eq!(a["status"], "EXACT");
            let m = &a["mesh"];
            assert_eq!(m["positions"].as_array().unwrap().len(), vertices);
            assert_eq!(m["faces"].as_array().unwrap().len(), faces);
            assert_eq!(m["seam_edges"].as_array().unwrap().len(), seams);
            meshes.push(m.clone());
        }
        assert_eq!(meshes[1]["positions"], meshes[2]["positions"]);
        assert_eq!(meshes[1]["seam_edges"], meshes[2]["seam_edges"]);
        assert_ne!(meshes[1]["uvs"], meshes[2]["uvs"]);
    }
    #[test]
    fn unordered_facts_do_not_relabel_or_move_a_perimeter_owner() {
        let mut w = wire();
        let expected = evaluate(&w, SILHOUETTE).unwrap();
        for name in [
            "physical_chains",
            "chain_uses",
            "terminal_relations",
            "source_vertices",
            "boundary_constraints",
        ] {
            w["snapshot"][name].as_array_mut().unwrap().reverse();
        }
        w["request"]["selected_chain_use_ids"]
            .as_array_mut()
            .unwrap()
            .reverse();
        assert_eq!(evaluate(&w, SILHOUETTE).unwrap(), expected);
    }
    #[test]
    fn certificate_and_topology_contradictions_cannot_produce_a_mesh() {
        for (ptr,v) in [
            ("/request/selected_chain_use_ids/0/value",json!("missing")),
            ("/snapshot/surface_ir/surface_triangles/0/physical_edge_ids/1/value",json!("missing")),
            ("/snapshot/surface_metric_descriptors/0/planarity_certificate/exact_plane_normal/y/numerator",json!(0)),
        ]{
            let mut w=wire();
            *w.pointer_mut(ptr).unwrap()=v;
            let result=evaluate(&w,SILHOUETTE).unwrap();
            assert_eq!(result["outcome"],INVALID,"{ptr}");
            assert!(result.get("mesh").is_none());
        }
    }
}
