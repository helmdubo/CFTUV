//! Exact common refinement of the two uses of every seam. Cuts from the
//! opposite patch and exact 3D kinks share source vertex identities.

use crate::{BoundaryChain, InvalidSource, Neighbor, NormalizedChain, PatchGraph};
use num_bigint::BigInt;
use std::collections::{BTreeMap, BTreeSet};

// Integer units of 2^-149. Multiplication by this common power of two
// preserves zero cross products, including subnormals and wide exponent gaps.
fn units(value: f32) -> BigInt {
    let bits = value.to_bits();
    let exp = (bits >> 23) & 0xff;
    let hidden = u32::from(exp != 0) << 23;
    let mantissa = ((bits & 0x7fffff) | hidden) as i32;
    let signed = if value.is_sign_negative() {
        -mantissa
    } else {
        mantissa
    };
    BigInt::from(signed) << exp.saturating_sub(1)
}

fn kink(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> bool {
    let [a, b, c] = [a, b, c].map(|p| p.map(units));
    let ab = [0, 1, 2].map(|i| &b[i] - &a[i]);
    let bc = [0, 1, 2].map(|i| &c[i] - &b[i]);
    [(1, 2), (2, 0), (0, 1)]
        .iter()
        .any(|&(i, j)| &ab[i] * &bc[j] != &ab[j] * &bc[i])
}

fn pair(owner: usize, neighbor: Neighbor) -> Option<(usize, usize)> {
    if let Neighbor::Patch(other) = neighbor {
        Some((owner.min(other), owner.max(other)))
    } else {
        None
    }
}

#[derive(Default)]
struct Partition {
    edges: [BTreeSet<usize>; 2],
    cuts: BTreeSet<usize>,
}

pub(crate) fn normalize(
    graph: &mut PatchGraph,
    positions: &[[f32; 3]],
) -> Result<(), InvalidSource> {
    let mut pairs = BTreeMap::<_, Partition>::new();
    for node in &graph.nodes {
        for chain in node.boundary_loops.iter().flat_map(|l| &l.chains) {
            let Some(key) = pair(node.patch_id, chain.neighbor) else {
                continue;
            };
            let partition = pairs.entry(key).or_default();
            let side = usize::from(node.patch_id == key.1);
            for &edge in &chain.edge_indices {
                if !partition.edges[side].insert(edge) {
                    return Err(InvalidSource::InvalidSeamPartition(node.patch_id));
                }
            }
            if !chain.is_closed {
                partition.cuts.insert(chain.vert_indices[0]);
                partition.cuts.insert(*chain.vert_indices.last().unwrap());
            }
        }
    }
    for (&(owner, _), partition) in &pairs {
        if partition.edges[0] != partition.edges[1] {
            return Err(InvalidSource::InvalidSeamPartition(owner));
        }
    }
    for node in &mut graph.nodes {
        for boundary in &mut node.boundary_loops {
            for (index, chain) in boundary.chains.iter().enumerate() {
                let shared = pair(node.patch_id, chain.neighbor).map(|key| &pairs[&key].cuts);
                split(
                    node.patch_id,
                    index,
                    chain,
                    positions,
                    shared,
                    &mut boundary.normalized_chains,
                )?;
            }
        }
    }
    Ok(())
}

fn split(
    owner: usize,
    index: usize,
    chain: &BoundaryChain,
    positions: &[[f32; 3]],
    shared: Option<&BTreeSet<usize>>,
    output: &mut Vec<NormalizedChain>,
) -> Result<(), InvalidSource> {
    let vertices = &chain.vert_indices;
    let edges = &chain.edge_indices;
    let n = vertices.len();
    if n < 2 || n != edges.len() + usize::from(!chain.is_closed) {
        return Err(InvalidSource::InvalidSeamPartition(owner));
    }
    let margin = usize::from(!chain.is_closed);
    let mut kinks = BTreeSet::new();
    for i in margin..n - margin {
        let [a, b, c] = [(i + n - 1) % n, i, (i + 1) % n].map(|j| positions[vertices[j]]);
        if kink(a, b, c) {
            kinks.insert(vertices[i]);
        }
    }
    let mut cuts: Vec<_> = (0..n)
        .filter(|&i| {
            (!chain.is_closed && (i == 0 || i == n - 1))
                || kinks.contains(&vertices[i])
                || shared.is_some_and(|s| s.contains(&vertices[i]))
        })
        .collect();
    if cuts.len() == 1 {
        return Err(InvalidSource::InvalidSeamPartition(owner));
    }
    let closed = cuts.is_empty();
    if closed {
        cuts.push(0);
    }
    if chain.is_closed {
        cuts.push(cuts[0] + n);
    }
    for (segment, endpoints) in cuts.windows(2).enumerate() {
        let (a, b) = (endpoints[0], endpoints[1]);
        output.push(NormalizedChain {
            source_chain_index: index,
            source_segment_index: segment,
            source_is_closed: chain.is_closed,
            neighbor: chain.neighbor,
            is_closed: closed,
            vert_indices: (a..b + usize::from(!closed))
                .map(|i| vertices[i % n])
                .collect(),
            edge_indices: (a..b).map(|i| edges[i % n]).collect(),
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn binary32_extreme_kinks_are_not_lost_in_differences() {
        let tiny = f32::from_bits(1);
        let large = f32::MAX;
        assert!(!kink(
            [-large, -large, 0.],
            [tiny, tiny, 0.],
            [large, large, 0.]
        ));
        assert!(kink(
            [-large, -large, 0.],
            [tiny, 0., 0.],
            [large, large, 0.]
        ));
        assert!(kink([0.; 3], [tiny, 0., 0.], [tiny, tiny, 0.]));
    }
}
