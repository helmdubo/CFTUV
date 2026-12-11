//! The materializer transfers its own checked rows. No JSON, union of provenance
//! sets, or duplicate graph is constructed while a result stays resident.
use std::mem::size_of;

use super::{finite, length, unsupported, BatchRows, ChainRecords, Decline, Name, Source, STATION_MODEL_FAN, STATION_MODEL_STRIP};

#[derive(Clone, Debug, PartialEq)]
struct Geometry {
    rows: BatchRows,
    models: Vec<&'static str>,
    cuts: Vec<[Name; 4]>,
    diagnostics: Vec<String>,
    normals: Vec<(String, [f64; 3])>,
}

#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)] // Checked already lives in one Box. The small variant is exceptional.
enum Format {
    Rows(Geometry),
    Portable(Vec<u8>),
}

#[derive(Clone, Debug, PartialEq)]
struct Checked {
    identity: [String; 8],
    bytes: usize,
    format: Format,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CommitData(Box<Checked>);

fn capacity<T>(items: &Vec<T>) -> usize {
    items.capacity() * size_of::<T>()
}

// Each string in a nonempty tree may own a separate eleven-key B-tree node.
// Count shared keys and cuts in full so dropping a preparation never raises the charge.
fn tree_bytes(strings: &std::collections::BTreeSet<String>) -> usize {
    strings
        .iter()
        .map(|s| s.capacity() + 12 * (size_of::<String>() + size_of::<usize>()))
        .sum()
}

impl Source<'_> {
    pub(crate) fn prepare(
        self,
        rows: BatchRows,
        diagnostics: Vec<String>,
        normals: Vec<(String, [f64; 3])>,
    ) -> Result<CommitData, Decline> {
        let mut bytes = size_of::<Checked>() + size_of::<CommitData>() + rows.index_bytes();
        for field in self.identity {
            length(field.len())?;
            bytes += field.len();
        }
        bytes += capacity(&self.models) + capacity(&diagnostics) + capacity(&normals) + std::mem::size_of_val(self.cuts);
        bytes += self
            .cuts
            .iter()
            .flatten()
            .map(|name| name.len() + 2 * size_of::<usize>())
            .sum::<usize>();
        bytes += capacity(&rows.frames) + capacity(&rows.vertices) + capacity(&rows.uvs) + capacity(&rows.faces) + capacity(&rows.stations);
        let mut largest = 0;
        for frame in &rows.frames {
            let strings = frame.sets.iter().map(tree_bytes).sum::<usize>() + tree_bytes(&frame.run_lineage);
            largest = largest.max(strings);
            bytes += strings;
        }
        let check_frames = |members: &[usize]| {
            if members.iter().any(|&index| index >= rows.frames.len()) {
                Err(unsupported("missing provenance frame"))
            } else {
                Ok(())
            }
        };
        // A UTF-8 byte expands to at most six JSON bytes. The fixed allowances
        // include brackets, generated identifiers and 32 bytes per finite f64.
        let mut bound = 32u64;
        let mut add = |fixed: u64, strings: usize, origins: usize| {
            bound = bound
                .saturating_add(fixed)
                .saturating_add(6u64.saturating_mul(strings as u64))
                .saturating_add(6u64.saturating_mul(largest as u64).saturating_mul(origins as u64));
        };
        for vertex in &rows.vertices {
            finite(vertex.xyz.ok_or_else(|| unsupported("missing vertex position"))?)?;
            let key = rows.text(vertex.key)?;
            check_frames(&vertex.members)?;
            add(160, key.len() + vertex.location.len(), vertex.members.len());
            bytes += vertex.location.capacity() + capacity(&vertex.members);
        }
        for face in &rows.faces {
            check_frames(std::slice::from_ref(&face.frame))?;
            if let Some(members) = &face.merged {
                check_frames(members)?;
            }
            if face.ring.len() != face.uvs.len() {
                return Err(unsupported("face UV count differs from its corner count"));
            }
            add(128, 0, face.merged.as_ref().map_or(1, Vec::len));
            bytes += capacity(&face.ring) + capacity(&face.uvs) + face.merged.as_ref().map_or(0, capacity);
            for (&key, &slot) in face.ring.iter().zip(&face.uvs) {
                let uv = rows
                    .uvs
                    .get(slot)
                    .filter(|uv| uv.key == key)
                    .ok_or_else(|| unsupported("missing UV fact for face corner"))?;
                add(80, rows.text(key)?.len(), 0);
                finite(uv.uv)?;
            }
        }
        for station in &rows.stations {
            check_frames(std::slice::from_ref(&station.last))?;
            let model = self
                .models
                .get(station.last)
                .copied()
                .filter(|m| matches!(*m, STATION_MODEL_STRIP | STATION_MODEL_FAN))
                .ok_or_else(|| unsupported("unrepresented station model"))?;
            let [s, r] = &station.coordinates;
            add(128, 2 * rows.text(station.key)?.len() + s.len() + r.len() + model.len(), 1);
            bytes += s.capacity() + r.capacity();
        }
        for (region, members) in rows.regions() {
            rows.region_last(*region)
                .filter(|last| *last < rows.frames.len())
                .ok_or_else(|| unsupported("region without a last frame"))?;
            check_frames(members)?;
            add(96, 0, members.len());
        }
        let ChainRecords::Rows(boundary, interface) = &rows.chains else {
            return Err(unsupported("chain records missing"));
        };
        for chains in [boundary, interface] {
            bytes += capacity(chains);
            for (id, path) in chains {
                add(16, id.len(), 0);
                bytes += id.capacity() + capacity(path);
                for &key in path {
                    add(4, rows.text(key)?.len(), 0);
                }
            }
        }
        for id in &diagnostics {
            let (_, severity, outcome, ids) = self.encode_diagnostic(id)?;
            add(
                32,
                id.len() + severity.len() + outcome.len() + ids.iter().map(|id| id.len()).sum::<usize>(),
                0,
            );
            bytes += id.capacity();
        }
        for (key, xyz) in &normals {
            finite(*xyz)?;
            add(128, key.len(), 0);
            bytes += key.capacity();
        }
        let identity = self.identity.map(str::to_owned);
        // In the exceptional case of a potentially >4 GiB record, take the exact
        // path now to preserve the named length refusal before publication.
        let format = if bound > u32::MAX as u64 {
            let portable = self.encode(&rows, &diagnostics, &normals)?;
            bytes = size_of::<Checked>() + capacity(&portable) + identity.iter().map(String::capacity).sum::<usize>();
            Format::Portable(portable)
        } else {
            Format::Rows(Geometry {
                rows,
                models: self.models,
                cuts: self.cuts.to_vec(),
                diagnostics,
                normals,
            })
        };
        Ok(CommitData(Box::new(Checked { identity, bytes, format })))
    }
}

impl CommitData {
    pub fn identity(&self) -> [&str; 8] {
        self.0.identity.each_ref().map(String::as_str)
    }

    pub fn resident_bytes(&self) -> usize {
        self.0.bytes
    }

    pub(crate) fn already_encoded(&self) -> bool {
        matches!(self.0.format, Format::Portable(_))
    }

    /// The eager control runs the same CFCB encoder on its batch worker.
    pub fn make_portable(&mut self) -> Result<(), Decline> {
        if !self.already_encoded() {
            let bytes = self.encode()?;
            self.0.bytes = size_of::<Checked>() + bytes.capacity() + self.0.identity.iter().map(String::capacity).sum::<usize>();
            self.0.format = Format::Portable(bytes);
        }
        Ok(())
    }

    pub fn into_bytes(self) -> Result<Vec<u8>, Decline> {
        match self.0.format {
            Format::Portable(bytes) => Ok(bytes),
            Format::Rows(_) => self.encode(),
        }
    }

    pub fn encode(&self) -> Result<Vec<u8>, Decline> {
        match &self.0.format {
            Format::Portable(bytes) => Ok(bytes.clone()),
            Format::Rows(rows) => {
                let source = Source {
                    identity: self.identity(),
                    models: rows.models.clone(),
                    cuts: &rows.cuts,
                };
                source.encode(&rows.rows, &rows.diagnostics, &rows.normals)
            }
        }
    }
}
