//! Portable geometry records for a full COMMIT. The view and these records share
//! the assembled rows, frame ownership and offset normals of one materialization.
use std::borrow::Cow;
use std::collections::BTreeSet;

use cftuv_prepared::Name;
use serde::Serialize;

use crate::assemble::{union, BatchRows, ChainRecords, Frame};
use crate::frames::{STATION_MODEL_FAN, STATION_MODEL_STRIP};
use crate::Decline;

mod data;
pub use data::CommitData;

pub(crate) struct Source<'a> {
    pub identity: [&'a str; 8],
    pub models: Vec<&'static str>,
    pub cuts: &'a [[Name; 4]],
}

fn unsupported(reason: &str) -> Decline {
    Decline::Run(format!("COMMIT_RECORDS_UNSUPPORTED: {reason}"))
}

fn length(size: usize) -> Result<[u8; 4], Decline> {
    Ok(u32::try_from(size).map_err(|_| unsupported("payload length exceeds u32"))?.to_le_bytes())
}

type Provenance = [BTreeSet<String>; 4];

fn provenance<'a>(frames: &'a [Frame], members: &[usize]) -> Cow<'a, Provenance> {
    match members {
        [index] => Cow::Borrowed(&frames[*index].sets),
        _ => Cow::Owned(union(frames, members)),
    }
}

/// Write each row directly to the owned bytes. Only the current projected row is temporary.
fn section<T: Serialize>(out: &mut Vec<u8>, rows: impl IntoIterator<Item = Result<T, Decline>>) -> Result<(), Decline> {
    out.push(b'[');
    for (index, row) in rows.into_iter().enumerate() {
        if index != 0 {
            out.push(b',');
        }
        serde_json::to_writer(&mut *out, &row?).map_err(|_| unsupported("JSON encoding failed"))?;
    }
    out.push(b']');
    Ok(())
}

fn finite<const N: usize>(value: [f64; N]) -> Result<[f64; N], Decline> {
    if value.iter().all(|n| n.is_finite()) { Ok(value) } else { Err(unsupported("nonfinite geometry coordinate")) }
}

impl Source<'_> {
    fn encode_diagnostic<'a>(&'a self, id: &'a str) -> Result<(&'a str, &'static str, &'a str, Vec<&'a str>), Decline> {
        let (outcome, token) = id.strip_prefix("diagnostic:").and_then(|rest| rest.split_once(':')).ok_or_else(|| unsupported("invalid diagnostic ID"))?;
        let (severity, lineage) = match outcome {
            "U_RESTARTS_AT_DOMAIN_BORDER" | "DEGRADED_MITER_CORNER_IN_GEOMETRY" => ("WARNING", vec![token]),
            "U_RESTARTS_AT_CLOSED_FLOW_OPENING" => {
                let mut cuts = self.cuts.iter().filter(|cut| &*cut[0] == token);
                let cut = cuts.next().ok_or_else(|| unsupported("missing closed-flow lineage"))?;
                if cuts.any(|other| other[3] != cut[3]) {
                    return Err(unsupported("ambiguous closed-flow lineage"));
                }
                ("INFO", vec![&*cut[3]])
            }
            "SOURCE_VERTEX_CHORD_STATION_SKIPPED" | "SOURCE_VERTEX_DISPLACED_BY_LATTICE" |
            "SOURCE_VERTEX_LIFT_REFUSED_BY_FACE_ORIENTATION" if token == "domain" => ("WARNING", vec![]),
            "NEAR_PLANAR_LIFT_ONTO_SOURCE_TRIANGLES" | "NEAR_PLANAR_LIFT_ON_CERTIFIED_PLANE" |
            "DEVELOPABLE_LIFT_ONTO_UNFOLDED_SOURCE_TRIANGLES" | "DEVELOPABLE_OFFSET_MIN_GAP_COSINE" |
            "SURFACE_OFFSET_OPPOSITION_TOLERATED" | "CHART_REACH_TIGHTENED_FOR_SEAM" |
            "FACE_BEYOND_CHART_REACH" | "PERIODIC_CUT_SEAM_RESIDUAL" | "PERIODIC_CUT_BISECTOR_DEVIATION" |
            "SOURCE_EDGES_LIFTED_ONTO_SURFACE" | "SOURCE_VERTEX_STATIONED_ON_CHORD_V1" |
            "SOURCE_VERTEX_LIFTED_AT_HOST_POSITION_V1" | "SOURCE_VERTEX_LIFT_NODES_FOLLOWED" |
            "CORNER_JOIN_SAME_PCHAIN_V1" | "CORNER_MITER_ON_FOLD_V1" | "CORNER_MITER_AT_DENSITY_ZERO_V1"
                if token == "domain" => ("INFO", vec![]),
            _ => return Err(unsupported(&format!("unknown diagnostic {id:.180}"))),
        };
        Ok((id, severity, outcome, lineage))
    }

    pub fn encode(&self, rows: &BatchRows, diagnostics: &[String], normals: &[(String, [f64; 3])]) -> Result<Vec<u8>, Decline> {
        let mut out = b"CFCB\x01".to_vec();
        for field in self.identity {
            out.extend_from_slice(&length(field.len())?);
            out.extend_from_slice(field.as_bytes());
        }
        let size_at = out.len();
        out.extend_from_slice(&[0; 4]);
        out.push(b'[');
        section(&mut out, rows.vertices.iter().map(|vertex| {
            let xyz = finite(vertex.xyz.ok_or_else(|| unsupported("missing vertex position"))?)?;
            Ok((rows.text(vertex.key)?, xyz, &vertex.location, provenance(&rows.frames, &vertex.members)))
        }))?;
        out.push(b',');
        section(&mut out, rows.faces.iter().enumerate().map(|(number, face)| {
            let frame = &rows.frames[face.frame];
            if face.ring.len() != face.uvs.len() {
                return Err(unsupported("face UV count differs from its corner count"));
            }
            let mut keys = Vec::with_capacity(face.ring.len());
            let mut uvs = Vec::with_capacity(face.ring.len());
            for (&key, &slot) in face.ring.iter().zip(&face.uvs) {
                let uv = rows.uvs.get(slot).filter(|uv| uv.key == key).ok_or_else(|| unsupported("missing UV fact for face corner"))?;
                keys.push(rows.text(key)?);
                uvs.push(finite(uv.uv)?);
            }
            let sets = face.merged.as_ref().map_or(Cow::Borrowed(&frame.sets), |members| provenance(&rows.frames, members));
            Ok((format!("face:{number}"), keys, uvs, format!("region:{}", frame.region), format!("claim:{}", frame.claim), sets))
        }))?;
        out.push(b',');
        section(&mut out, rows.stations.iter().map(|station| {
            let frame = &rows.frames[station.last];
            let model = self.models.get(station.last).copied().filter(|m| matches!(*m, STATION_MODEL_STRIP | STATION_MODEL_FAN))
                .ok_or_else(|| unsupported("unrepresented station model"))?;
            let key = rows.text(station.key)?;
            let [s, r] = &station.coordinates;
            Ok((format!("station:{}:{key}", station.region), key, format!("region:{}", station.region), format!("claim:{}", frame.claim), s, r, model, &frame.run_lineage))
        }))?;
        out.push(b',');
        section(&mut out, rows.regions().iter().map(|(number, members)| {
            let last = rows.region_last(*number).ok_or_else(|| unsupported("region without a last frame"))?;
            Ok((format!("region:{number}"), format!("claim:{}", rows.frames[last].claim), provenance(&rows.frames, members)))
        }))?;
        let ChainRecords::Rows(boundary, interface) = &rows.chains else {
            return Err(unsupported("chain records missing"));
        };
        for chains in [boundary, interface] {
            out.push(b',');
            section(&mut out, rows.chain_texts(chains)?.into_iter().map(Ok))?;
        }
        out.push(b',');
        section(&mut out, diagnostics.iter().map(|id| self.encode_diagnostic(id)))?;
        out.push(b',');
        section(&mut out, normals.iter().map(|(key, xyz)| Ok((key, finite(*xyz)?))))?;
        out.push(b']');
        let size = length(out.len() - size_at - 4)?;
        out[size_at..size_at + 4].copy_from_slice(&size);
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shaped::tests::shaped_triangle;
    use serde_json::{json, Value};

    fn source(cuts: &[[Name; 4]]) -> Source<'_> {
        Source {
            identity: ["revision", "request:1", "domain:1", "0.025", "UV_DIRECT_STRIP_V1", "topology", "lift", ""],
            models: vec![STATION_MODEL_STRIP],
            cuts,
        }
    }

    #[test]
    fn full_rows_preserve_geometry_provenance_decimal_stations_and_closed_flow_lineage() {
        let shaped = shaped_triangle();
        let rows = &shaped.rows;
        let cuts = [["flow:closed", "closing", "opening", "chain:actual"].map(Name::from)];
        let commit = source(&cuts);
        let diagnostics = ["diagnostic:U_RESTARTS_AT_CLOSED_FLOW_OPENING:flow:closed".into()];
        let normal = ("v:a".into(), [0.0, -0.0, 1.0]);
        let bytes = commit.encode(rows, &diagnostics, std::slice::from_ref(&normal)).unwrap();
        let mut pending = source(&cuts).prepare(rows.clone(), diagnostics.to_vec(), vec![normal.clone()]).unwrap();
        assert!(!pending.already_encoded());
        assert_eq!(pending.encode().unwrap(), bytes);
        pending.make_portable().unwrap();
        assert!(pending.already_encoded());
        assert_eq!(pending.into_bytes().unwrap(), bytes);
        assert_eq!(&bytes[..5], b"CFCB\x01");
        let mut input = &bytes[5..];
        let mut field = || {
            let size = u32::from_le_bytes(input[..4].try_into().unwrap()) as usize;
            let (value, rest) = input[4..].split_at(size);
            input = rest;
            value
        };
        for expected in commit.identity {
            assert_eq!(field(), expected.as_bytes());
        }
        let body: Value = serde_json::from_slice(field()).unwrap();
        assert!(input.is_empty());
        let sets = json!([["src:0"], ["edge:0"], ["use:0"], ["lineage:0"]]);
        assert_eq!(body.as_array().unwrap().len(), 8);
        for (number, vertex) in rows.vertices.iter().enumerate() {
            assert_eq!(body[0][number], json!([rows.text(vertex.key).unwrap(), vertex.xyz.unwrap(), vertex.location, sets]));
        }
        assert_eq!(body[1][0][0], "face:0");
        assert_eq!(body[1][0][3], "region:0");
        assert_eq!(body[1][0][4], "claim:4");
        assert_eq!(body[1][0][5], sets);
        let face = &rows.faces[0];
        for (i, (&key, &slot)) in face.ring.iter().zip(&face.uvs).enumerate() {
            assert_eq!(body[1][0][1][i], rows.text(key).unwrap());
            assert_eq!(body[1][0][2][i], json!(rows.uvs[slot].uv));
        }
        for (i, station) in rows.stations.iter().enumerate() {
            let key = rows.text(station.key).unwrap();
            assert_eq!(body[2][i], json!([format!("station:0:{key}"), key, "region:0", "claim:4",
                station.coordinates[0], station.coordinates[1], STATION_MODEL_STRIP, ["lineage:run"]]));
        }
        assert_eq!(body[3], json!([["region:0", "claim:4", sets]]));
        let ChainRecords::Rows(boundary, interface) = &rows.chains else { panic!("expected chains"); };
        assert_eq!(body[4], json!(rows.chain_texts(boundary).unwrap()));
        assert_eq!(body[5], json!(rows.chain_texts(interface).unwrap()));
        assert_eq!(body[6], json!([[diagnostics[0], "INFO", "U_RESTARTS_AT_CLOSED_FLOW_OPENING", ["chain:actual"]]]));
        assert_eq!(body[7], json!([normal]));
        assert!(body[7][0][1][1].as_f64().unwrap().is_sign_negative());
    }

    #[test]
    fn unrepresented_commit_data_declines_before_publication_without_disabling_drag() {
        let mut shaped = shaped_triangle();
        let commit = source(&[]);
        for (id, name) in [
            ("diagnostic:UNPORTED_DIAGNOSTIC:domain", "unknown diagnostic"),
            ("diagnostic:U_RESTARTS_AT_CLOSED_FLOW_OPENING:flow", "missing closed-flow lineage"),
        ] {
            let declined = commit.encode(&shaped.rows, &[id.into()], &[]).unwrap_err();
            assert_eq!(source(&[]).prepare(shaped.rows.clone(), vec![id.into()], vec![]).unwrap_err(), declined);
            assert!(!declined.sticky());
            assert!(declined.reason().contains(name));
        }
        shaped.rows.vertices[0].xyz = Some([0.0, f64::NAN, 0.0]);
        let declined = commit.encode(&shaped.rows, &[], &[]).unwrap_err();
        assert_eq!(source(&[]).prepare(shaped.rows, vec![], vec![]).unwrap_err(), declined);
        assert!(!declined.sticky());
        assert!(declined.reason().contains("nonfinite geometry coordinate"));
    }

    #[test]
    fn deferred_commit_preflights_every_fallible_projection() {
        let rows = shaped_triangle().rows;
        let mut no_uv = rows.clone();
        no_uv.faces[0].uvs[0] = usize::MAX;
        let mut no_position = rows.clone();
        no_position.vertices[0].xyz = None;
        let mut no_model = rows.clone();
        no_model.stations[0].last = usize::MAX;
        let mut no_chains = rows.clone();
        no_chains.chains = ChainRecords::Given;
        for (rows, reason) in [
            (no_uv, "missing UV fact for face corner"),
            (no_position, "missing vertex position"),
            (no_model, "missing provenance frame"),
            (no_chains, "chain records missing"),
        ] {
            assert!(source(&[]).prepare(rows, vec![], vec![]).unwrap_err().reason().contains(reason));
        }
        let mut unknown = source(&[]);
        unknown.models.clear();
        let failure = unknown.prepare(rows.clone(), vec![], vec![]).unwrap_err();
        assert!(failure.reason().contains("unrepresented station model"));
        let bad = vec![("normal".to_owned(), [0.0, f64::INFINITY, 0.0])];
        let failure = source(&[]).prepare(rows, vec![], bad).unwrap_err();
        assert!(failure.reason().contains("nonfinite geometry coordinate"));
    }
}
