//! A request has one rim in its owner domain. The support is a proposal. The
//! chart proves both its reach and, on a ring, the seam and corner bounds.
use super::unfold::{self, divide, fraction, inner, minus, Banded, Chart, Mesh, Topology};
use super::*;
use crate::covered::format_g6;
use cftuv_domain_topology::{Band, BandRole, BandSide};
use std::collections::VecDeque;

mod boundary;
mod cut;
mod measure;
mod support;
#[cfg(test)]
mod tests;

const COPY: &str = "|cut:R";
type Pair<'a> = (&'a str, &'a str);

fn unordered<'a>(a: &'a str, b: &'a str) -> Pair<'a> {
    (a.min(b), a.max(b))
}
fn source(v: &str) -> &str {
    v.strip_suffix(COPY).unwrap_or(v)
}
fn right(v: &str) -> String {
    format!("{v}{COPY}")
}

fn unresolved(detail: impl Into<String>) -> MetricFailure {
    refused("DEVELOPABLE_BAND_BOUNDARY_UNRESOLVED", detail)
}
fn no_path(detail: impl Into<String>) -> MetricFailure {
    refused("PERIODIC_CUT_PATH_UNAVAILABLE", detail)
}

fn shown(x: &Rat) -> Result<String> {
    Ok(format_g6(binary64(x)?))
}
fn root(x: &Rat) -> Result<String> {
    Ok(format_g6(binary64(x)?.sqrt()))
}

struct Request<'a> {
    selected: BTreeSet<&'a str>,
    rim: Vec<Pair<'a>>,
    /// Ordered source endpoints to their directed use and edge. None means ambiguous.
    uses: BTreeMap<Pair<'a>, Option<Pair<'a>>>,
}

impl<'a> Request<'a> {
    fn read(
        identity: &Identity,
        snapshot: &'a SnapshotFacts,
        policy: &Policy,
    ) -> Result<Option<Self>> {
        let mut uses: Vec<_> = snapshot
            .uses
            .iter()
            .filter(|u| u.patch_domain_id == identity.patch_domain_id)
            .collect();
        uses.sort_by_key(|u| &u.use_id);
        let selected: BTreeSet<_> = uses
            .iter()
            .filter(|u| policy.selected_chain_use_ids.contains(&u.use_id))
            .map(|u| u.use_id.as_str())
            .collect();
        if selected.is_empty() {
            return Ok(None);
        }
        let chains: BTreeMap<_, _> = snapshot.chains.iter().map(|c| (&c.chain_id, c)).collect();
        let mut request = Self {
            selected,
            rim: Vec::new(),
            uses: BTreeMap::new(),
        };
        for u in uses {
            let chain = chains
                .get(&u.chain_id)
                .ok_or_else(|| Decline::Input(format!("missing band chain {}", u.chain_id)))?;
            let n = chain.vertices.len();
            if n < 2 || chain.edges.len() > n {
                return Err(Decline::Input(format!("invalid band chain {}", u.chain_id)).into());
            }
            let reverse = u.orientation == "B_START_TO_END";
            for j in 0..chain.edges.len() {
                let i = if reverse {
                    chain.edges.len() - 1 - j
                } else {
                    j
                };
                let a = chain.vertices[i].as_str();
                let b = chain.vertices[(i + 1) % n].as_str();
                let pair = if reverse { (b, a) } else { (a, b) };
                if request.selected.contains(u.use_id.as_str()) {
                    request.rim.push(pair);
                }
                request
                    .uses
                    .entry(pair)
                    .and_modify(|v| *v = None)
                    .or_insert(Some((&u.use_id, &chain.edges[i])));
            }
        }
        Ok(Some(request))
    }

    fn metric_id(&self, identity: &Identity, cap: &Rat, mesh: &Mesh) -> String {
        let mut hash = Sha256::new();
        hash.update(b"reference-metric-band");
        let size = format!("{}/{}", cap.numerator(), cap.denominator());
        let mut part = |name: &str| {
            hash.update([31]);
            hash.update(name.as_bytes());
        };
        part(&identity.source_revision);
        part(&identity.patch_domain_id);
        part(&size);
        for id in &self.selected {
            part(id);
        }
        // The first vertex names the origin, then the complete ordered vertex list follows.
        for id in mesh.positions.keys().take(1).chain(mesh.positions.keys()) {
            part(id);
        }
        format!(
            "reference-metric-band:{:.24}",
            format!("{:x}", hash.finalize())
        )
    }
}

fn note(chart: &mut Chart, outcome: &str, text: String) {
    chart
        .notes
        .after
        .push([outcome.into(), "domain".into(), text]);
}

pub(super) fn build(
    identity: &Identity,
    snapshot: &SnapshotFacts,
    policy: &Policy,
    whole: &Mesh,
) -> Result<Option<Banded>> {
    let Some(cap) = policy.reach_cap.as_ref() else {
        return Ok(None);
    };
    let Some(request) = Request::read(identity, snapshot, policy)? else {
        return Ok(None);
    };
    if cap.signum() <= 0 || cap > &Rat::from_i64(100) {
        let num = cap.numerator();
        let value = if cap.is_integer() {
            num.to_string()
        } else {
            format!("{num}/{}", cap.denominator())
        };
        return Err(unavailable(format!(
            "the chart reach cap {value} must lie in (0, 100] m"
        )));
    }
    let reach = Rat::one().add(&whole.budget).mul(cap);
    let (mut mesh, first_excluded) = support::select(whole, &request.rim, &reach)?;
    let excluded = whole.triangles.len() - mesh.triangles.len();
    let topology = match unfold::topology(&mesh) {
        Ok(t) => t,
        Err(MetricFailure::Refused { .. }) if excluded == 0 => return Ok(None),
        Err(error) => return Err(error),
    };
    let (path, topology) = if topology.euler == 0 && topology.loops == 2 {
        let path = cut::path(&mesh, &topology, &request.rim)?;
        cut::open(&mut mesh, &topology, &path)?;
        (path, unfold::topology(&mesh)?)
    } else if excluded == 0 {
        // The same disk or non-disk already has a named whole-patch outcome.
        return Ok(None);
    } else {
        (Vec::new(), topology)
    };
    let mut chart = unfold::build(&mesh)?;
    let sides = boundary::cycle(snapshot, &mesh, &topology, &request, &path)?;
    if let Some((asked, reason)) = &policy.tightened_after {
        note(
            &mut chart,
            "CHART_REACH_TIGHTENED_FOR_SEAM",
            format!(
                "requested_reach_cap_m={} reach_cap_m={} after={reason}",
                shown(asked)?,
                shown(cap)?
            ),
        );
    }
    if let Some(first) = first_excluded {
        let gap = boundary::margin(&chart, &sides)?;
        let value = certified_margin(gap, cap, &reach, excluded)?;
        let count = mesh.triangles.len();
        note(
            &mut chart,
            "FACE_BEYOND_CHART_REACH",
            format!(
                "excluded_triangles={excluded} first={first} support_triangles={count} \
                 reach_cap_m={} reach_margin_m={value}",
                shown(cap)?
            ),
        );
    }
    if !path.is_empty() {
        measure::certify(&mut chart, &sides, &path, (excluded > 0).then_some(cap))?;
    }
    let chart_ends = boundary::ends(snapshot, &sides);
    let chart_cycles = boundary::cycles(snapshot, &mesh);
    let source_of = path.into_iter().map(|v| (right(&v), v)).collect();
    let metric_id = request.metric_id(identity, cap, &mesh);
    let support = mesh.triangles.iter().map(|t| t.0.clone()).collect();
    Ok(Some(Banded {
        mesh,
        chart,
        metric_id,
        band: Band { support, sides },
        chart_ends,
        chart_cycles,
        band_is_reach_limited: excluded > 0,
        source_of,
    }))
}

fn certified_margin(gap: Option<Rat>, cap: &Rat, reach: &Rat, excluded: usize) -> Result<String> {
    let measured = match gap {
        Some(x) if x >= cap.mul(cap) => return root(&x),
        Some(x) => format!("{} m", root(&x)?),
        None => "none".into(),
    };
    Err(refused(
        "CHART_REACH_SHORT_OF_CAP",
        format!(
            "the chart distance from the rim to the reach wall is {measured}, shorter than the reach cap \
             {} m (support reach {} m, {excluded} triangles beyond the support): the strip is curled or \
             the support is too thin",
            shown(cap)?, shown(reach)?
        ),
    ))
}
