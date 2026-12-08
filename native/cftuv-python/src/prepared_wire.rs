//! PREPARED_DOMAIN_WIRE_V1 at the boundary: the worker encodes `PreparedDomainV1` (`cftuv-prepared`) from rows the host reads off the live
//! preparation and from the facts its resident handles were built from; the parent keeps the bytes; Rust decodes them with no Python object.
//!
//! The rows are plain tuples (strings, `int`, `Fraction`, `float`, `SqrtSumV1`, `None`), in exactly the shape [`PreparedWire::rows`] gives
//! back, so the host checks a round trip by `==`. Every refusal is named: `PREPARED_WIRE_ENCODE_REFUSED: ...` (a row the wire does not carry),
//! the container's `PREPARED_WIRE_*` names on decode, `PREPARED_WIRE_PROGRAM_REFUSED: ...` when the facts do not replay.

use std::sync::Arc;
use std::time::Instant;

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyBytes, PyFloat, PyInt, PyString, PyTuple};

use cftuv_core::codec::Value;
use cftuv_core::rat::Rat;
use cftuv_prepared as wire;

use crate::domain_preparation::{check_process, OwnedDomain, OwnedSupports, ProgramFacts};
use crate::pyobj::{self, Pool};

type Obj<'py> = Bound<'py, PyAny>;

fn refused(what: impl std::fmt::Display) -> PyErr {
    PyValueError::new_err(format!("PREPARED_WIRE_ENCODE_REFUSED: {what}"))
}

fn named(refusal: impl std::fmt::Display) -> PyErr {
    PyValueError::new_err(refusal.to_string())
}

// ---- reading the rows ------------------------------------------------------------------------------------------

fn items<'py>(obj: &Obj<'py>) -> PyResult<Vec<Obj<'py>>> {
    obj.try_iter()?.collect()
}

fn fields<'py, const N: usize>(obj: &Obj<'py>, what: &str) -> PyResult<[Obj<'py>; N]> {
    let found = items(obj)?;
    let count = found.len();
    found.try_into().map_err(|_| refused(format!("{what}: {count} fields, expected {N}")))
}

fn text(obj: &Obj<'_>) -> PyResult<String> {
    obj.extract()
}

fn texts(obj: &Obj<'_>) -> PyResult<Vec<String>> {
    items(obj)?.iter().map(text).collect()
}

fn optional<'py, T>(obj: &Obj<'py>, read: impl FnOnce(&Obj<'py>) -> PyResult<T>) -> PyResult<Option<T>> {
    if obj.is_none() {
        Ok(None)
    } else {
        read(obj).map(Some)
    }
}

fn key(obj: &Obj<'_>) -> PyResult<Vec<i64>> {
    items(obj)?.iter().map(|item| item.extract::<i64>()).collect()
}

fn keys(obj: &Obj<'_>) -> PyResult<Vec<Vec<i64>>> {
    items(obj)?.iter().map(key).collect()
}

fn lattice_point(obj: &Obj<'_>) -> PyResult<(i64, i64)> {
    let [x, y] = fields(obj, "lattice point")?;
    Ok((x.extract()?, y.extract()?))
}

fn vector(obj: &Obj<'_>) -> PyResult<[f64; 3]> {
    let [x, y, z] = fields(obj, "vector")?;
    Ok([x.extract()?, y.extract()?, z.extract()?])
}

fn rats<const N: usize>(pool: &Pool, obj: &Obj<'_>, what: &str) -> PyResult<[Rat; N]> {
    let found: [Obj<'_>; N] = fields(obj, what)?;
    let mut out = Vec::with_capacity(N);
    for item in &found {
        out.push(pyobj::rat_from_number(pool, item)?);
    }
    Ok(out.try_into().unwrap_or_else(|_| unreachable!("N rationals")))
}

fn read_identity(obj: &Obj<'_>, budget: &Obj<'_>) -> PyResult<wire::Identity> {
    let [domain, patch, revision, request, code, orders] = fields(obj, "identity")?;
    let budget = optional(budget, |budget| {
        let [mode, cap, stage, domain_id, superlevel, spent] = fields(budget, "work budget")?;
        let spent: Vec<u64> = items(&spent)?.iter().map(|item| item.extract()).collect::<PyResult<_>>()?;
        let spent: [u64; 6] = spent.try_into().map_err(|_| refused("work budget: six spent articles"))?;
        Ok(wire::WorkBudget {
            mode: text(&mode)?,
            cap: optional(&cap, |cap| cap.extract::<u64>())?,
            stage: text(&stage)?,
            domain_id: text(&domain_id)?,
            superlevel: text(&superlevel)?,
            spent,
        })
    })?;
    Ok(wire::Identity {
        patch_domain_id: text(&domain)?,
        owner_patch_id: text(&patch)?,
        source_revision: text(&revision)?,
        decal_request_id: text(&request)?,
        code_identity: text(&code)?,
        orders: texts(&orders)?,
        budget,
    })
}

fn read_face(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Face> {
    let [owner, start, end, points, area, line] = fields(obj, "face")?;
    let points = items(&points)?
        .iter()
        .map(|point| {
            let [x, y] = fields(point, "face point")?;
            Ok((pyobj::sqrt_sum_from_py(pool, &x)?, pyobj::sqrt_sum_from_py(pool, &y)?))
        })
        .collect::<PyResult<_>>()?;
    let line = optional(&line, |line| {
        let [a, b, c, q] = rats::<4>(pool, line, "support line")?;
        Ok(wire::Line { a, b, c, q })
    })?;
    Ok(wire::Face {
        owner: key(&owner)?,
        source_start: lattice_point(&start)?,
        source_end: lattice_point(&end)?,
        points,
        doubled_area: pyobj::sqrt_sum_from_py(pool, &area)?,
        line,
    })
}

fn read_partition(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Partition> {
    let [outcome, faces, area, polygon_area, detail] = fields(obj, "partition")?;
    Ok(wire::Partition {
        outcome: text(&outcome)?,
        faces: items(&faces)?.iter().map(|face| read_face(pool, face)).collect::<PyResult<_>>()?,
        doubled_area: pyobj::sqrt_sum_from_py(pool, &area)?,
        polygon_doubled_area: pyobj::ibig_from_int(&polygon_area)?,
        detail: text(&detail)?,
    })
}

fn read_region(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Region> {
    let [region_id, bridge, skeleton, faces, owners, walls, wall_count, ambiguous, corners, crowded, spec_ids, partition] = fields(obj, "region")?;
    let owner_by_edge = items(&owners)?
        .iter()
        .map(|pair| {
            let [edge, spec] = fields(pair, "owner by edge")?;
            Ok((key(&edge)?, text(&spec)?))
        })
        .collect::<PyResult<_>>()?;
    let degraded_miter_corners = items(&corners)?
        .iter()
        .map(|corner| {
            let [spec, relation, anchor, reason] = fields(corner, "degraded miter corner")?;
            let anchor = optional(&anchor, |anchor| {
                let [x, y] = rats::<2>(pool, anchor, "corner anchor")?;
                Ok((x, y))
            })?;
            Ok(wire::MiterCorner { envelope_spec_id: text(&spec)?, corner_relation_id: text(&relation)?, anchor, reason: text(&reason)? })
        })
        .collect::<PyResult<_>>()?;
    let crowded_chains = optional(&crowded, |crowded| {
        let [a, b, c, d] = fields(crowded, "crowded chains")?;
        Ok([a.extract()?, b.extract()?, c.extract()?, d.extract()?])
    })?;
    Ok(wire::Region {
        region_id: text(&region_id)?,
        bridge_outcome: text(&bridge)?,
        skeleton_outcome: optional(&skeleton, text)?,
        face_outcome: optional(&faces, text)?,
        owner_by_edge,
        wall_spans: keys(&walls)?,
        wall_edge_count: wall_count.extract()?,
        ambiguous_owner_spans: keys(&ambiguous)?,
        degraded_miter_corners,
        crowded_chains,
        face_spec_ids: optional(&spec_ids, texts)?,
        partition: optional(&partition, |partition| read_partition(pool, partition))?,
    })
}

fn read_frame(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Frame> {
    let [kind, orientation, origin, basis_a, basis_b, gram, inverse, plane_normal, source_normal, lattice_scale, coordinates] = fields(obj, "frame")?;
    let coordinates = items(&coordinates)?
        .iter()
        .map(|row| {
            let [id, x, y] = fields(row, "chart coordinate")?;
            Ok((text(&id)?, pyobj::rat_from_number(pool, &x)?, pyobj::rat_from_number(pool, &y)?))
        })
        .collect::<PyResult<_>>()?;
    Ok(wire::Frame {
        kind: text(&kind)?,
        chart_orientation: text(&orientation)?,
        origin: rats(pool, &origin, "origin")?,
        basis_a: rats(pool, &basis_a, "basis a")?,
        basis_b: rats(pool, &basis_b, "basis b")?,
        gram: rats(pool, &gram, "gram")?,
        inverse_gram: rats(pool, &inverse, "inverse gram")?,
        plane_normal: optional(&plane_normal, vector)?,
        source_normal: optional(&source_normal, vector)?,
        lattice_scale: optional(&lattice_scale, |scale| pyobj::rat_from_number(pool, scale))?,
        coordinates,
    })
}

fn read_law(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Law> {
    Ok(if obj.is_none() {
        wire::Law::Value(Value::None)
    } else if obj.is_instance_of::<PyBool>() {
        wire::Law::Value(Value::Bool(obj.extract()?))
    } else if obj.is_instance_of::<PyString>() {
        wire::Law::Str(text(obj)?)
    } else if obj.is_instance_of::<PyFloat>() {
        wire::Law::Value(Value::Float(obj.extract()?))
    } else if pyobj::is_exactly(obj, &pool.int_type) {
        wire::Law::Value(Value::Int(pyobj::ibig_from_int(obj)?))
    } else {
        wire::Law::Value(Value::Frac(pyobj::rat_from_number(pool, obj)?))
    })
}

fn read_plan(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::PlanFacts> {
    let [laws, strips, free, inert, counters, lines] = fields(obj, "plan facts")?;
    Ok(wire::PlanFacts {
        laws: items(&laws)?
            .iter()
            .map(|row| {
                let [name, value] = fields(row, "law")?;
                Ok((text(&name)?, read_law(pool, &value)?))
            })
            .collect::<PyResult<_>>()?,
        strips: items(&strips)?
            .iter()
            .map(|row| {
                let [spec, use_id, component] = fields(row, "strip")?;
                Ok((text(&spec)?, text(&use_id)?, text(&component)?))
            })
            .collect::<PyResult<_>>()?,
        free_vertices: texts(&free)?,
        inert_face_pairs: items(&inert)?
            .iter()
            .map(|row| {
                let [first, second] = fields(row, "inert face pair")?;
                Ok((text(&first)?, text(&second)?))
            })
            .collect::<PyResult<_>>()?,
        shell_counters: items(&counters)?
            .iter()
            .map(|row| {
                let [name, count] = fields(row, "shell counter")?;
                Ok((text(&name)?, count.extract()?))
            })
            .collect::<PyResult<_>>()?,
        shell_lines: texts(&lines)?,
    })
}

fn read_snapshot(obj: &Obj<'_>) -> PyResult<wire::SnapshotFacts> {
    let [vertices, edges, faces, chains, uses, loops] = fields(obj, "snapshot facts")?;
    let mut out = wire::SnapshotFacts::default();
    for row in items(&vertices)? {
        let [id, position] = fields(&row, "vertex")?;
        out.vertices.push((text(&id)?, optional(&position, vector)?));
    }
    for row in items(&edges)? {
        let [id, a, b] = fields(&row, "edge")?;
        out.edges.push((text(&id)?, text(&a)?, text(&b)?));
    }
    for row in items(&faces)? {
        let [id, patch, vertex_cycle, edge_cycle, normal] = fields(&row, "source face")?;
        let face = wire::SourceFace { face_id: text(&id)?, patch_id: text(&patch)?, vertex_cycle: texts(&vertex_cycle)?, edge_cycle: texts(&edge_cycle)? };
        out.faces.push((face, vector(&normal)?));
    }
    for row in items(&chains)? {
        let [id, closed, vertices, edges] = fields(&row, "chain")?;
        out.chains.push(wire::Chain { chain_id: text(&id)?, closed: closed.extract()?, vertices: texts(&vertices)?, edges: texts(&edges)? });
    }
    for row in items(&uses)? {
        let [id, chain, owner, domain, loop_id, orientation] = fields(&row, "chain use")?;
        out.uses.push(wire::ChainUse {
            use_id: text(&id)?,
            chain_id: text(&chain)?,
            owner_patch_id: text(&owner)?,
            patch_domain_id: text(&domain)?,
            loop_id: optional(&loop_id, text)?,
            orientation: text(&orientation)?,
        });
    }
    for row in items(&loops)? {
        let [id, domain, kind, uses] = fields(&row, "boundary loop")?;
        out.loops.push(wire::BoundaryLoop { loop_id: text(&id)?, patch_domain_id: text(&domain)?, kind: text(&kind)?, uses: texts(&uses)? });
    }
    Ok(out)
}

/// The coverage program of a resident owner, with the support facts of `supports` when the owner itself was not bound from them.
fn program(owner: &OwnedDomain, supports: Option<&OwnedSupports>) -> PyResult<wire::CoverageProgram> {
    let facts = &owner.facts;
    let Some((topology, operand)) = &facts.topology else {
        return Err(refused("the owner carries no topology facts"));
    };
    let mut support_facts = facts.supports.clone();
    if let Some(supports) = supports {
        check_process(supports.pid)?;
        let same = |left: &Option<Arc<[u8]>>, right: &Option<Arc<[u8]>>| left.as_deref() == right.as_deref();
        if supports.facts.sources != facts.sources || !same(&supports.facts.geometry, &facts.geometry) {
            return Err(refused("the supports were not prepared from the owner's geometry"));
        }
        if support_facts.is_some() && !same(&support_facts, &supports.facts.supports) {
            return Err(refused("the owner and the supports name two support facts"));
        }
        support_facts = supports.facts.supports.clone();
    }
    Ok(wire::CoverageProgram {
        sources: facts.sources.to_vec(),
        geometry: facts.geometry.as_deref().map(<[u8]>::to_vec),
        supports: support_facts.as_deref().map(<[u8]>::to_vec),
        topology: topology.to_vec(),
        operand: *operand,
    })
}

/// The wire of one prepared domain. `rows` is `(identity, budget, regions, frame, plan, snapshot, recovery)` in the shape
/// [`PreparedWire::rows`] gives back; `supports` is the resident support owner of the chart (`SupportView.owner`), if any.
#[pyfunction]
#[pyo3(signature = (owner, supports, fraction, sqrt_sum, rows))]
pub fn prepared_wire_encode_v1<'py>(
    py: Python<'py>,
    owner: PyRef<'_, OwnedDomain>,
    supports: Option<PyRef<'_, OwnedSupports>>,
    fraction: &Obj<'py>,
    sqrt_sum: &Obj<'py>,
    rows: &Obj<'py>,
) -> PyResult<Bound<'py, PyBytes>> {
    check_process(owner.pid)?;
    let pool = Pool::new(py, fraction, sqrt_sum, pyobj::process_mode())?;
    let [identity, budget, regions, frame, plan, snapshot, recovery] = fields(rows, "prepared rows")?;
    let recovery = optional(&recovery, |recovery| {
        let [snapshot, request] = fields(recovery, "recovery")?;
        Ok(wire::Recovery { snapshot: snapshot.extract()?, request: request.extract()? })
    })?;
    let value = wire::PreparedDomainV1 {
        identity: read_identity(&identity, &budget)?,
        program: program(&owner, supports.as_deref())?,
        regions: items(&regions)?.iter().map(|region| read_region(&pool, region)).collect::<PyResult<_>>()?,
        frame: read_frame(&pool, &frame)?,
        plan: read_plan(&pool, &plan)?,
        snapshot: read_snapshot(&snapshot)?,
        recovery,
    };
    let bytes = py.detach(|| wire::encode(&value)).map_err(named)?;
    Ok(PyBytes::new(py, &bytes))
}

// ---- the decoded wire ------------------------------------------------------------------------------------------

/// A decoded wire: the plain Rust value, readable as the rows it was encoded from and as the resident program it carries.
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct PreparedWire {
    value: Arc<wire::PreparedDomainV1>,
}

#[pyfunction]
pub fn prepared_wire_decode_v1(py: Python<'_>, data: &[u8]) -> PyResult<PreparedWire> {
    let value = py.detach(|| wire::decode(data)).map_err(named)?;
    Ok(PreparedWire { value: Arc::new(value) })
}

fn none(py: Python<'_>) -> Obj<'_> {
    py.None().into_bound(py)
}

fn string<'py>(py: Python<'py>, text: &str) -> Obj<'py> {
    PyString::new(py, text).into_any()
}

fn tuple<'py>(py: Python<'py>, items: impl IntoIterator<Item = Obj<'py>>) -> PyResult<Obj<'py>> {
    Ok(PyTuple::new(py, items.into_iter().collect::<Vec<_>>())?.into_any())
}

fn strings<'py>(py: Python<'py>, texts: &[String]) -> PyResult<Obj<'py>> {
    tuple(py, texts.iter().map(|item| string(py, item)))
}

fn int<'py>(py: Python<'py>, value: i64) -> Obj<'py> {
    PyInt::new(py, value).into_any()
}

fn uint<'py>(py: Python<'py>, value: u64) -> Obj<'py> {
    PyInt::new(py, value).into_any()
}

fn float3<'py>(py: Python<'py>, value: &[f64; 3]) -> PyResult<Obj<'py>> {
    tuple(py, value.iter().map(|item| PyFloat::new(py, *item).into_any()))
}

fn edge_key<'py>(py: Python<'py>, key: &[i64]) -> PyResult<Obj<'py>> {
    tuple(py, key.iter().map(|item| int(py, *item)))
}

fn fraction<'py>(py: Python<'py>, pool: &Pool, value: &Rat) -> PyResult<Obj<'py>> {
    pyobj::fraction_from_rat(py, pool, value)
}

fn fractions<'py>(py: Python<'py>, pool: &Pool, values: &[Rat]) -> PyResult<Obj<'py>> {
    tuple(py, values.iter().map(|item| fraction(py, pool, item)).collect::<PyResult<Vec<_>>>()?)
}

fn face_row<'py>(py: Python<'py>, pool: &Pool, face: &wire::Face) -> PyResult<Obj<'py>> {
    let points = face
        .points
        .iter()
        .map(|(x, y)| tuple(py, [pyobj::fresh_sqrt_sum_to_py(py, pool, x)?, pyobj::fresh_sqrt_sum_to_py(py, pool, y)?]))
        .collect::<PyResult<Vec<_>>>()?;
    let line = match &face.line {
        Some(line) => fractions(py, pool, &[line.a.clone(), line.b.clone(), line.c.clone(), line.q.clone()])?,
        None => none(py),
    };
    tuple(
        py,
        [
            edge_key(py, &face.owner)?,
            tuple(py, [int(py, face.source_start.0), int(py, face.source_start.1)])?,
            tuple(py, [int(py, face.source_end.0), int(py, face.source_end.1)])?,
            tuple(py, points)?,
            pyobj::fresh_sqrt_sum_to_py(py, pool, &face.doubled_area)?,
            line,
        ],
    )
}

fn region_row<'py>(py: Python<'py>, pool: &Pool, region: &wire::Region) -> PyResult<Obj<'py>> {
    let opt_string = |value: &Option<String>| value.as_deref().map_or_else(|| none(py), |item| string(py, item));
    let keys = |values: &[Vec<i64>]| -> PyResult<Obj<'py>> { tuple(py, values.iter().map(|key| edge_key(py, key)).collect::<PyResult<Vec<_>>>()?) };
    let owners = region.owner_by_edge.iter().map(|(key, spec)| tuple(py, [edge_key(py, key)?, string(py, spec)])).collect::<PyResult<Vec<_>>>()?;
    let corners = region
        .degraded_miter_corners
        .iter()
        .map(|corner| {
            let anchor = match &corner.anchor {
                Some((x, y)) => fractions(py, pool, &[x.clone(), y.clone()])?,
                None => none(py),
            };
            tuple(py, [string(py, &corner.envelope_spec_id), string(py, &corner.corner_relation_id), anchor, string(py, &corner.reason)])
        })
        .collect::<PyResult<Vec<_>>>()?;
    let crowded = match &region.crowded_chains {
        Some(counts) => tuple(py, counts.iter().map(|count| uint(py, *count)))?,
        None => none(py),
    };
    let spec_ids = match &region.face_spec_ids {
        Some(ids) => strings(py, ids)?,
        None => none(py),
    };
    let partition = match &region.partition {
        Some(partition) => tuple(
            py,
            [
                string(py, &partition.outcome),
                tuple(py, partition.faces.iter().map(|face| face_row(py, pool, face)).collect::<PyResult<Vec<_>>>()?)?,
                pyobj::fresh_sqrt_sum_to_py(py, pool, &partition.doubled_area)?,
                pyobj::int_of_ibig(py, &partition.polygon_doubled_area)?,
                string(py, &partition.detail),
            ],
        )?,
        None => none(py),
    };
    tuple(
        py,
        [
            string(py, &region.region_id),
            string(py, &region.bridge_outcome),
            opt_string(&region.skeleton_outcome),
            opt_string(&region.face_outcome),
            tuple(py, owners)?,
            keys(&region.wall_spans)?,
            uint(py, region.wall_edge_count),
            keys(&region.ambiguous_owner_spans)?,
            tuple(py, corners)?,
            crowded,
            spec_ids,
            partition,
        ],
    )
}

fn frame_row<'py>(py: Python<'py>, pool: &Pool, frame: &wire::Frame) -> PyResult<Obj<'py>> {
    let coordinates = frame
        .coordinates
        .iter()
        .map(|(id, x, y)| tuple(py, [string(py, id), fraction(py, pool, x)?, fraction(py, pool, y)?]))
        .collect::<PyResult<Vec<_>>>()?;
    tuple(
        py,
        [
            string(py, &frame.kind),
            string(py, &frame.chart_orientation),
            fractions(py, pool, &frame.origin)?,
            fractions(py, pool, &frame.basis_a)?,
            fractions(py, pool, &frame.basis_b)?,
            fractions(py, pool, &frame.gram)?,
            fractions(py, pool, &frame.inverse_gram)?,
            frame.plane_normal.as_ref().map_or_else(|| Ok(none(py)), |normal| float3(py, normal))?,
            frame.source_normal.as_ref().map_or_else(|| Ok(none(py)), |normal| float3(py, normal))?,
            frame.lattice_scale.as_ref().map_or_else(|| Ok(none(py)), |scale| fraction(py, pool, scale))?,
            tuple(py, coordinates)?,
        ],
    )
}

fn law_value<'py>(py: Python<'py>, pool: &Pool, law: &wire::Law) -> PyResult<Obj<'py>> {
    Ok(match law {
        wire::Law::Str(text) => string(py, text),
        wire::Law::Value(Value::None) => none(py),
        wire::Law::Value(Value::Bool(flag)) => PyBool::new(py, *flag).to_owned().into_any(),
        wire::Law::Value(Value::Int(value)) => pyobj::int_of_ibig(py, value)?,
        wire::Law::Value(Value::Frac(value)) => fraction(py, pool, value)?,
        wire::Law::Value(Value::Float(value)) => PyFloat::new(py, *value).into_any(),
        wire::Law::Value(other) => return Err(named(format!("PREPARED_WIRE_LAW_UNSUPPORTED: {other:?}"))),
    })
}

fn plan_row<'py>(py: Python<'py>, pool: &Pool, plan: &wire::PlanFacts) -> PyResult<Obj<'py>> {
    let laws = plan.laws.iter().map(|(name, law)| tuple(py, [string(py, name), law_value(py, pool, law)?])).collect::<PyResult<Vec<_>>>()?;
    let strips = plan.strips.iter().map(|(spec, use_id, component)| tuple(py, [string(py, spec), string(py, use_id), string(py, component)])).collect::<PyResult<Vec<_>>>()?;
    let inert = plan.inert_face_pairs.iter().map(|(first, second)| tuple(py, [string(py, first), string(py, second)])).collect::<PyResult<Vec<_>>>()?;
    let counters = plan.shell_counters.iter().map(|(name, count)| tuple(py, [string(py, name), int(py, *count)])).collect::<PyResult<Vec<_>>>()?;
    tuple(py, [tuple(py, laws)?, tuple(py, strips)?, strings(py, &plan.free_vertices)?, tuple(py, inert)?, tuple(py, counters)?, strings(py, &plan.shell_lines)?])
}

fn snapshot_row<'py>(py: Python<'py>, facts: &wire::SnapshotFacts) -> PyResult<Obj<'py>> {
    let vertices = facts
        .vertices
        .iter()
        .map(|(id, position)| tuple(py, [string(py, id), position.as_ref().map_or_else(|| Ok(none(py)), |position| float3(py, position))?]))
        .collect::<PyResult<Vec<_>>>()?;
    let edges = facts.edges.iter().map(|(id, a, b)| tuple(py, [string(py, id), string(py, a), string(py, b)])).collect::<PyResult<Vec<_>>>()?;
    let faces = facts
        .faces
        .iter()
        .map(|(face, normal)| tuple(py, [string(py, &face.face_id), string(py, &face.patch_id), strings(py, &face.vertex_cycle)?, strings(py, &face.edge_cycle)?, float3(py, normal)?]))
        .collect::<PyResult<Vec<_>>>()?;
    let chains = facts
        .chains
        .iter()
        .map(|chain| tuple(py, [string(py, &chain.chain_id), PyBool::new(py, chain.closed).to_owned().into_any(), strings(py, &chain.vertices)?, strings(py, &chain.edges)?]))
        .collect::<PyResult<Vec<_>>>()?;
    let uses = facts
        .uses
        .iter()
        .map(|item| {
            let loop_id = item.loop_id.as_deref().map_or_else(|| none(py), |id| string(py, id));
            tuple(py, [string(py, &item.use_id), string(py, &item.chain_id), string(py, &item.owner_patch_id), string(py, &item.patch_domain_id), loop_id, string(py, &item.orientation)])
        })
        .collect::<PyResult<Vec<_>>>()?;
    let loops = facts
        .loops
        .iter()
        .map(|item| tuple(py, [string(py, &item.loop_id), string(py, &item.patch_domain_id), string(py, &item.kind), strings(py, &item.uses)?]))
        .collect::<PyResult<Vec<_>>>()?;
    tuple(py, [tuple(py, vertices)?, tuple(py, edges)?, tuple(py, faces)?, tuple(py, chains)?, tuple(py, uses)?, tuple(py, loops)?])
}

fn program_facts(program: &wire::CoverageProgram) -> ProgramFacts {
    ProgramFacts {
        sources: Arc::from(program.sources.as_slice()),
        geometry: program.geometry.as_deref().map(Arc::from),
        supports: program.supports.as_deref().map(Arc::from),
        topology: Some((Arc::from(program.topology.as_slice()), program.operand)),
    }
}

#[pymethods]
impl PreparedWire {
    pub fn patch_domain_id(&self) -> String {
        self.value.identity.patch_domain_id.clone()
    }

    /// The rows the wire was encoded from: `(identity, budget, regions, frame, plan, snapshot, recovery)`.
    pub fn rows<'py>(&self, py: Python<'py>, fraction: &Obj<'py>, sqrt_sum: &Obj<'py>) -> PyResult<Obj<'py>> {
        let pool = Pool::new(py, fraction, sqrt_sum, pyobj::process_mode())?;
        let value = &self.value;
        let identity = &value.identity;
        let identity_row = tuple(
            py,
            [
                string(py, &identity.patch_domain_id),
                string(py, &identity.owner_patch_id),
                string(py, &identity.source_revision),
                string(py, &identity.decal_request_id),
                string(py, &identity.code_identity),
                strings(py, &identity.orders)?,
            ],
        )?;
        let budget = match &identity.budget {
            Some(budget) => tuple(
                py,
                [
                    string(py, &budget.mode),
                    budget.cap.map_or_else(|| none(py), |cap| uint(py, cap)),
                    string(py, &budget.stage),
                    string(py, &budget.domain_id),
                    string(py, &budget.superlevel),
                    tuple(py, budget.spent.iter().map(|article| uint(py, *article)))?,
                ],
            )?,
            None => none(py),
        };
        let regions = value.regions.iter().map(|region| region_row(py, &pool, region)).collect::<PyResult<Vec<_>>>()?;
        let recovery = match &value.recovery {
            Some(recovery) => tuple(py, [PyBytes::new(py, &recovery.snapshot).into_any(), PyBytes::new(py, &recovery.request).into_any()])?,
            None => none(py),
        };
        tuple(py, [identity_row, budget, tuple(py, regions)?, frame_row(py, &pool, &value.frame)?, plan_row(py, &pool, &value.plan)?, snapshot_row(py, &value.snapshot)?, recovery])
    }

    /// The coverage program replayed in Rust from the wire's facts, as resident handles of this process: `(OwnedDomain, OwnedSupports | None)`.
    pub fn program(&self, py: Python<'_>) -> PyResult<(OwnedDomain, Option<OwnedSupports>)> {
        let program = &self.value.program;
        let replayed = py.detach(|| program.replay()).map_err(named)?;
        let facts = program_facts(program);
        let pid = std::process::id();
        let supports = replayed.supports.map(|prepared| OwnedSupports { prepared, pid, facts: facts.clone() });
        let owner = OwnedDomain { faces: Default::default(), domain: Arc::new(replayed.domain), pid, facts };
        Ok((owner, supports))
    }
}

/// The measurement of a batch of wires (PREPARED_DOMAIN_WIRE_V1): every wire decoded, and replayed when `replay`, with no Python object between
/// them: `(decoded, replayed, refusals as (index, name and detail), decode nanoseconds, replay nanoseconds)`.
#[pyfunction]
#[allow(clippy::type_complexity)]
pub fn prepared_wire_decode_all_v1(py: Python<'_>, wires: Vec<Bound<'_, PyBytes>>, replay: bool) -> (usize, usize, Vec<(usize, String)>, u64, u64) {
    let slices: Vec<&[u8]> = wires.iter().map(|item| item.as_bytes()).collect();
    py.detach(|| {
        let (mut decoded, mut replayed, mut refusals, mut decode_nanos, mut replay_nanos) = (0, 0, Vec::new(), 0u64, 0u64);
        for (index, bytes) in slices.iter().enumerate() {
            let started = Instant::now();
            let value = wire::decode(bytes);
            decode_nanos += u64::try_from(started.elapsed().as_nanos()).unwrap_or(u64::MAX);
            let value = match value {
                Ok(value) => value,
                Err(refusal) => {
                    refusals.push((index, refusal.to_string()));
                    continue;
                }
            };
            decoded += 1;
            if replay {
                let started = Instant::now();
                let program = value.program.replay();
                replay_nanos += u64::try_from(started.elapsed().as_nanos()).unwrap_or(u64::MAX);
                match program {
                    Ok(_) => replayed += 1,
                    Err(refusal) => refusals.push((index, refusal.to_string())),
                }
            }
        }
        (decoded, replayed, refusals, decode_nanos, replay_nanos)
    })
}
