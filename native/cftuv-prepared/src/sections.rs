//! The payload of every section, as rows ([`crate::rows`]). One writer and one reader per section, field by field in declaration order.

use crate::rows::{Read, RowReader, RowWriter, RESERVE_AHEAD};
use crate::{
    BoundaryLoop, Chain, ChainUse, CoverageProgram, Face, Frame, Identity, Law, Line, MiterCorner, Partition, PlanFacts, PreparationRefusalV1,
    Recovery, Region, SnapshotFacts, SourceFace, TopologyOperand, WorkBudget,
};
use cftuv_core::rat::Rat;

fn rows(write: impl FnOnce(&mut RowWriter)) -> Vec<u8> {
    let mut out = RowWriter::default();
    write(&mut out);
    out.finish()
}

fn read<T>(bytes: &[u8], body: impl FnOnce(&mut RowReader<'_>) -> Read<T>) -> Read<T> {
    let mut input = RowReader::new(bytes)?;
    let value = body(&mut input)?;
    input.finish()?;
    Ok(value)
}

fn many<T>(input: &mut RowReader<'_>, mut item: impl FnMut(&mut RowReader<'_>) -> Read<T>) -> Read<Vec<T>> {
    let count = input.count()?;
    let mut out = Vec::with_capacity(count.min(RESERVE_AHEAD));
    for _ in 0..count {
        out.push(item(input)?);
    }
    Ok(out)
}

fn rat3(input: &mut RowReader<'_>) -> Read<[Rat; 3]> {
    Ok([input.rat()?, input.rat()?, input.rat()?])
}

fn rat4(input: &mut RowReader<'_>) -> Read<[Rat; 4]> {
    Ok([input.rat()?, input.rat()?, input.rat()?, input.rat()?])
}

fn f64x3(input: &mut RowReader<'_>) -> Read<[f64; 3]> {
    Ok([input.f64()?, input.f64()?, input.f64()?])
}

// ---- IDENTITY ---------------------------------------------------------------------------------------------------

pub(crate) fn identity(value: &Identity) -> Vec<u8> {
    rows(|out| {
        for text in [&value.patch_domain_id, &value.owner_patch_id, &value.source_revision, &value.decal_request_id, &value.code_identity] {
            out.str(text);
        }
        out.strs(&value.orders);
        out.bool(value.budget.is_some());
        if let Some(budget) = &value.budget {
            out.str(&budget.mode);
            out.bool(budget.cap.is_some());
            if let Some(cap) = budget.cap {
                out.uint(cap);
            }
            for text in [&budget.stage, &budget.domain_id, &budget.superlevel] {
                out.str(text);
            }
            budget.spent.iter().for_each(|article| out.uint(*article));
        }
    })
}

fn read_budget(input: &mut RowReader<'_>) -> Read<WorkBudget> {
    let mode = input.str()?;
    let cap = if input.bool()? { Some(input.uint()?) } else { None };
    let (stage, domain_id, superlevel) = (input.str()?, input.str()?, input.str()?);
    let mut spent = [0; 6];
    for article in &mut spent {
        *article = input.uint()?;
    }
    Ok(WorkBudget { mode, cap, stage, domain_id, superlevel, spent })
}

pub(crate) fn read_identity(bytes: &[u8]) -> Read<Identity> {
    read(bytes, |input| {
        Ok(Identity {
            patch_domain_id: input.str()?,
            owner_patch_id: input.str()?,
            source_revision: input.str()?,
            decal_request_id: input.str()?,
            code_identity: input.str()?,
            orders: input.strs()?,
            budget: if input.bool()? { Some(read_budget(input)?) } else { None },
        })
    })
}

// ---- COVERAGE_PROGRAM -------------------------------------------------------------------------------------------

pub(crate) fn program(value: &CoverageProgram) -> Vec<u8> {
    rows(|out| {
        out.uint(value.operand as u64);
        out.bytes(&value.sources);
        for facts in [&value.geometry, &value.supports] {
            out.bool(facts.is_some());
            if let Some(facts) = facts {
                out.bytes(facts);
            }
        }
        out.bytes(&value.topology);
    })
}

pub(crate) fn read_program(bytes: &[u8]) -> Read<CoverageProgram> {
    read(bytes, |input| {
        let operand = match input.uint()? {
            0 => TopologyOperand::Sources,
            1 => TopologyOperand::Geometry,
            2 => TopologyOperand::Supports,
            other => return Err(format!("topology operand {other}")),
        };
        let sources = input.bytes()?;
        let mut optional = || -> Read<Option<Vec<u8>>> { if input.bool()? { input.bytes().map(Some) } else { Ok(None) } };
        let geometry = optional()?;
        let supports = optional()?;
        let topology = input.bytes()?;
        Ok(CoverageProgram { sources, geometry, supports, topology, operand })
    })
}

// ---- REGIONS ----------------------------------------------------------------------------------------------------

fn keys(out: &mut RowWriter, keys: &[Vec<i64>]) {
    out.count(keys.len());
    for key in keys {
        out.key(key);
    }
}

fn face(out: &mut RowWriter, face: &Face) {
    out.key(&face.owner);
    for value in [face.source_start.0, face.source_start.1, face.source_end.0, face.source_end.1] {
        out.i64(value);
    }
    out.count(face.points.len());
    for (x, y) in &face.points {
        out.sum(x);
        out.sum(y);
    }
    out.sum(&face.doubled_area);
    out.bool(face.line.is_some());
    if let Some(line) = &face.line {
        for value in [&line.a, &line.b, &line.c, &line.q] {
            out.rat(value);
        }
    }
}

fn read_face(input: &mut RowReader<'_>) -> Read<Face> {
    let owner = input.key()?;
    let source_start = (input.i64()?, input.i64()?);
    let source_end = (input.i64()?, input.i64()?);
    let points = many(input, |input| Ok((input.sum()?, input.sum()?)))?;
    let doubled_area = input.sum()?;
    let line = if input.bool()? { Some(Line { a: input.rat()?, b: input.rat()?, c: input.rat()?, q: input.rat()? }) } else { None };
    Ok(Face { owner, source_start, source_end, points, doubled_area, line })
}

fn partition(out: &mut RowWriter, value: &Partition) {
    out.str(&value.outcome);
    out.count(value.faces.len());
    for item in &value.faces {
        face(out, item);
    }
    out.sum(&value.doubled_area);
    out.int(&value.polygon_doubled_area);
    out.str(&value.detail);
}

fn read_partition(input: &mut RowReader<'_>) -> Read<Partition> {
    Ok(Partition {
        outcome: input.str()?,
        faces: many(input, read_face)?,
        doubled_area: input.sum()?,
        polygon_doubled_area: input.int()?,
        detail: input.str()?,
    })
}

fn region(out: &mut RowWriter, value: &Region) {
    out.str(&value.region_id);
    out.str(&value.bridge_outcome);
    out.opt_str(value.skeleton_outcome.as_deref());
    out.opt_str(value.face_outcome.as_deref());
    out.count(value.owner_by_edge.len());
    for (key, owner) in &value.owner_by_edge {
        out.key(key);
        out.str(owner);
    }
    keys(out, &value.wall_spans);
    out.uint(value.wall_edge_count);
    keys(out, &value.ambiguous_owner_spans);
    out.count(value.degraded_miter_corners.len());
    for corner in &value.degraded_miter_corners {
        out.str(&corner.envelope_spec_id);
        out.str(&corner.corner_relation_id);
        out.bool(corner.anchor.is_some());
        if let Some((x, y)) = &corner.anchor {
            out.rat(x);
            out.rat(y);
        }
        out.str(&corner.reason);
    }
    out.bool(value.crowded_chains.is_some());
    for count in value.crowded_chains.iter().flatten() {
        out.uint(*count);
    }
    out.bool(value.face_spec_ids.is_some());
    if let Some(ids) = &value.face_spec_ids {
        out.strs(ids);
    }
    out.bool(value.partition.is_some());
    if let Some(value) = &value.partition {
        partition(out, value);
    }
}

fn read_region(input: &mut RowReader<'_>) -> Read<Region> {
    let region_id = input.str()?;
    let bridge_outcome = input.str()?;
    let skeleton_outcome = input.opt_str()?;
    let face_outcome = input.opt_str()?;
    let owner_by_edge = many(input, |input| Ok((input.key()?, input.str()?)))?;
    let wall_spans = many(input, |input| input.key())?;
    let wall_edge_count = input.uint()?;
    let ambiguous_owner_spans = many(input, |input| input.key())?;
    let degraded_miter_corners = many(input, |input| {
        let envelope_spec_id = input.str()?;
        let corner_relation_id = input.str()?;
        let anchor = if input.bool()? { Some((input.rat()?, input.rat()?)) } else { None };
        Ok(MiterCorner { envelope_spec_id, corner_relation_id, anchor, reason: input.str()? })
    })?;
    let crowded_chains = if input.bool()? { Some([input.uint()?, input.uint()?, input.uint()?, input.uint()?]) } else { None };
    let face_spec_ids = if input.bool()? { Some(input.strs()?) } else { None };
    let partition = if input.bool()? { Some(read_partition(input)?) } else { None };
    Ok(Region {
        region_id,
        bridge_outcome,
        skeleton_outcome,
        face_outcome,
        owner_by_edge,
        wall_spans,
        wall_edge_count,
        ambiguous_owner_spans,
        degraded_miter_corners,
        crowded_chains,
        face_spec_ids,
        partition,
    })
}

pub(crate) fn regions(value: &[Region]) -> Vec<u8> {
    rows(|out| {
        out.count(value.len());
        for item in value {
            region(out, item);
        }
    })
}

pub(crate) fn read_regions(bytes: &[u8]) -> Read<Vec<Region>> {
    read(bytes, |input| many(input, read_region))
}

// ---- FRAME ------------------------------------------------------------------------------------------------------

pub(crate) fn frame(value: &Frame) -> Vec<u8> {
    rows(|out| {
        out.str(&value.kind);
        out.str(&value.chart_orientation);
        for item in value.origin.iter().chain(&value.basis_a).chain(&value.basis_b).chain(&value.gram).chain(&value.inverse_gram) {
            out.rat(item);
        }
        out.bool(value.plane_normal.is_some());
        for item in value.plane_normal.iter().flatten() {
            out.f64(*item);
        }
        out.bool(value.source_normal.is_some());
        for item in value.source_normal.iter().flatten() {
            out.f64(*item);
        }
        out.bool(value.lattice_scale.is_some());
        if let Some(scale) = &value.lattice_scale {
            out.rat(scale);
        }
        out.count(value.coordinates.len());
        for (id, x, y) in &value.coordinates {
            out.str(id);
            out.rat(x);
            out.rat(y);
        }
    })
}

pub(crate) fn read_frame(bytes: &[u8]) -> Read<Frame> {
    read(bytes, |input| {
        Ok(Frame {
            kind: input.str()?,
            chart_orientation: input.str()?,
            origin: rat3(input)?,
            basis_a: rat3(input)?,
            basis_b: rat3(input)?,
            gram: rat4(input)?,
            inverse_gram: rat4(input)?,
            plane_normal: if input.bool()? { Some(f64x3(input)?) } else { None },
            source_normal: if input.bool()? { Some(f64x3(input)?) } else { None },
            lattice_scale: if input.bool()? { Some(input.rat()?) } else { None },
            coordinates: many(input, |input| Ok((input.str()?, input.rat()?, input.rat()?)))?,
        })
    })
}

// ---- PLAN_FACTS -------------------------------------------------------------------------------------------------

pub(crate) fn plan(value: &PlanFacts) -> Vec<u8> {
    rows(|out| {
        out.count(value.laws.len());
        for (name, law) in &value.laws {
            out.str(name);
            match law {
                Law::Value(item) => {
                    out.uint(0);
                    out.value(item);
                }
                Law::Str(text) => {
                    out.uint(1);
                    out.str(text);
                }
            }
        }
        out.count(value.strips.len());
        for (spec, use_id, component) in &value.strips {
            out.str(spec);
            out.str(use_id);
            out.str(component);
        }
        out.strs(&value.free_vertices);
        out.count(value.inert_face_pairs.len());
        for (first, second) in &value.inert_face_pairs {
            out.str(first);
            out.str(second);
        }
        out.count(value.shell_counters.len());
        for (name, count) in &value.shell_counters {
            out.str(name);
            out.i64(*count);
        }
        out.strs(&value.shell_lines);
    })
}

pub(crate) fn read_plan(bytes: &[u8]) -> Read<PlanFacts> {
    read(bytes, |input| {
        let laws = many(input, |input| {
            let name = input.str()?;
            let law = match input.uint()? {
                0 => Law::Value(input.value()?),
                1 => Law::Str(input.str()?),
                other => return Err(format!("law kind {other}")),
            };
            Ok((name, law))
        })?;
        Ok(PlanFacts {
            laws,
            strips: many(input, |input| Ok((input.str()?, input.str()?, input.str()?)))?,
            free_vertices: input.strs()?,
            inert_face_pairs: many(input, |input| Ok((input.str()?, input.str()?)))?,
            shell_counters: many(input, |input| Ok((input.str()?, input.i64()?)))?,
            shell_lines: input.strs()?,
        })
    })
}

// ---- SNAPSHOT_FACTS ---------------------------------------------------------------------------------------------

pub(crate) fn snapshot(value: &SnapshotFacts) -> Vec<u8> {
    rows(|out| {
        out.count(value.vertices.len());
        for (id, position) in &value.vertices {
            out.str(id);
            out.bool(position.is_some());
            position.iter().flatten().for_each(|item| out.f64(*item));
        }
        out.count(value.edges.len());
        for (id, a, b) in &value.edges {
            out.str(id);
            out.str(a);
            out.str(b);
        }
        out.count(value.faces.len());
        for (face, normal) in &value.faces {
            out.str(&face.face_id);
            out.str(&face.patch_id);
            out.strs(&face.vertex_cycle);
            out.strs(&face.edge_cycle);
            normal.iter().for_each(|item| out.f64(*item));
        }
        out.count(value.chains.len());
        for chain in &value.chains {
            out.str(&chain.chain_id);
            out.bool(chain.closed);
            out.strs(&chain.vertices);
            out.strs(&chain.edges);
        }
        out.count(value.uses.len());
        for item in &value.uses {
            out.str(&item.use_id);
            out.str(&item.chain_id);
            out.str(&item.owner_patch_id);
            out.str(&item.patch_domain_id);
            out.opt_str(item.loop_id.as_deref());
            out.str(&item.orientation);
        }
        out.count(value.loops.len());
        for item in &value.loops {
            out.str(&item.loop_id);
            out.str(&item.patch_domain_id);
            out.str(&item.kind);
            out.strs(&item.uses);
        }
    })
}

pub(crate) fn read_snapshot(bytes: &[u8]) -> Read<SnapshotFacts> {
    read(bytes, |input| {
        Ok(SnapshotFacts {
            vertices: many(input, |input| Ok((input.str()?, if input.bool()? { Some(f64x3(input)?) } else { None })))?,
            edges: many(input, |input| Ok((input.str()?, input.str()?, input.str()?)))?,
            faces: many(input, |input| {
                let face = SourceFace { face_id: input.str()?, patch_id: input.str()?, vertex_cycle: input.strs()?, edge_cycle: input.strs()? };
                Ok((face, f64x3(input)?))
            })?,
            chains: many(input, |input| Ok(Chain { chain_id: input.str()?, closed: input.bool()?, vertices: input.strs()?, edges: input.strs()? }))?,
            uses: many(input, |input| {
                Ok(ChainUse {
                    use_id: input.str()?,
                    chain_id: input.str()?,
                    owner_patch_id: input.str()?,
                    patch_domain_id: input.str()?,
                    loop_id: input.opt_str()?,
                    orientation: input.str()?,
                })
            })?,
            loops: many(input, |input| Ok(BoundaryLoop { loop_id: input.str()?, patch_domain_id: input.str()?, kind: input.str()?, uses: input.strs()? }))?,
        })
    })
}

// ---- RECOVERY ---------------------------------------------------------------------------------------------------

pub(crate) fn recovery(value: &Recovery) -> Vec<u8> {
    rows(|out| {
        out.bytes(&value.snapshot);
        out.bytes(&value.request);
    })
}

pub(crate) fn read_recovery(bytes: &[u8]) -> Read<Recovery> {
    read(bytes, |input| Ok(Recovery { snapshot: input.bytes()?, request: input.bytes()? }))
}

// ---- PREPARATION_REFUSED ----------------------------------------------------------------------------------------

pub(crate) fn refusal(value: &PreparationRefusalV1) -> Vec<u8> {
    rows(|out| {
        out.str(&value.outcome);
        out.str(&value.detail);
    })
}

pub(crate) fn read_refusal(bytes: &[u8]) -> Read<PreparationRefusalV1> {
    read(bytes, |input| Ok(PreparationRefusalV1 { outcome: input.str()?, detail: input.str()? }))
}
