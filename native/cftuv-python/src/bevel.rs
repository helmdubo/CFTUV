//! One read-only crossing for Select, Grow, Seam and selected-face builds.
use cftuv_analysis::bevel::{analyze, Input, Report};
use pyo3::{
    exceptions::{PyRuntimeError, PyValueError},
    prelude::*,
};
use std::panic::{catch_unwind, AssertUnwindSafe};

type Columns<'a> = (
    &'a [u8],
    &'a [u8],
    &'a [u8],
    &'a [u8],
    &'a [u8],
    &'a [u8],
    &'a [u8],
);
type Groups = (
    Vec<Vec<usize>>,
    Vec<Vec<usize>>,
    Vec<(usize, usize, Vec<usize>)>,
    Vec<usize>,
    Vec<(String, Vec<usize>, Vec<usize>, Vec<usize>, Vec<usize>)>,
    Vec<usize>,
    Vec<cftuv_analysis::strip_surface::Section>,
);
type Revision<'a> = (&'a str, &'a [u8], &'a [u8], &'a [u8]);
#[derive(IntoPyObject)]
pub(crate) enum Digests {
    Base(String),
    Borders((String, String)),
}
type ResultRows = (
    Vec<usize>,
    Vec<usize>,
    Vec<usize>,
    Vec<usize>,
    Vec<usize>,
    Vec<(&'static str, usize)>,
    bool,
    Groups,
    Option<Digests>,
    Vec<usize>,
);

fn read<const N: usize, T>(bytes: &[u8], decode: fn([u8; N]) -> T) -> Result<Vec<T>, &'static str> {
    let (chunks, rest) = bytes.as_chunks::<N>();
    if !rest.is_empty() {
        return Err("BEVEL_TRUNCATED_COLUMN");
    }
    Ok(chunks.iter().copied().map(decode).collect())
}
fn run(
    data: Columns<'_>,
    mode: &str,
    max_width: f64,
    revision: Option<Revision<'_>>,
    seams: &[u8],
) -> Result<(Report, Option<Digests>), &'static str> {
    let (xyz, edges, loops, sizes, flags, strength, overrides) = data;
    let edges = read(edges, i32::from_ne_bytes)?;
    let loops = read(loops, i32::from_ne_bytes)?;
    let sizes = read(sizes, i32::from_ne_bytes)?;
    let report = analyze(
        Input {
            xyz: &read(xyz, f64::from_ne_bytes)?,
            edge_vertices: &edges,
            loops: &loops,
            sizes: &sizes,
            flags,
            seams,
            strength: &read(strength, i32::from_ne_bytes)?,
            overrides: &read(overrides, i32::from_ne_bytes)?,
        },
        mode,
        max_width,
    )?;
    let digest = if let Some((name, positions, seams, starts)) = revision {
        let source = cftuv_analysis::SourceBuffers {
            positions: &read(positions, f32::from_ne_bytes)?,
            edge_vertices: &edges,
            edge_seams: seams,
            loop_vertices: &loops,
            face_starts: &read(starts, i32::from_ne_bytes)?,
            face_sizes: &sizes,
        };
        let revision = |mesh: cftuv_analysis::SourceBuffers<'_>| {
            mesh.source_revision(name, None)
                .map(|r| r.digest)
                .map_err(|_| "BEVEL_SOURCE_INVALID")
        };
        let base = revision(source)?;
        if mode == "STRIP_BOUNDARIES" {
            let mut cuts = report.boundary.clone();
            cuts.extend_from_slice(&report.cuts);
            cuts.sort_unstable();
            cuts.dedup();
            let surface = cftuv_analysis::strip_surface::StripSurface::new(
                source,
                &cuts,
                &report.opened,
                &report.bisected,
            )?;
            let effective = revision(surface.source())?;
            Some(Digests::Borders((base, effective)))
        } else {
            Some(Digests::Base(base))
        }
    } else {
        None
    };
    Ok((report, digest))
}

#[pyfunction(signature = (data, mode, max_width, revision, seams=None))]
pub(crate) fn bevel_faces_v1(
    py: Python<'_>,
    data: Columns<'_>,
    mode: &str,
    max_width: f64,
    revision: Option<Revision<'_>>,
    seams: Option<&[u8]>,
) -> PyResult<ResultRows> {
    let result = py.detach(|| {
        catch_unwind(AssertUnwindSafe(|| {
            run(data, mode, max_width, revision, seams.unwrap_or_default())
        }))
    });
    match result {
        Ok(Ok((r, digest))) => Ok((
            r.strips,
            r.junctions,
            r.unresolved,
            r.boundary,
            r.cuts,
            r.events.into_iter().collect(),
            r.strength,
            (
                r.topology.chains,
                r.topology.junctions,
                r.topology.contacts,
                r.topology.interrupted,
                r.topology.rails,
                r.opened,
                r.bisected,
            ),
            digest,
            r.trusted,
        )),
        Ok(Err(e)) => Err(PyValueError::new_err(e)),
        Err(p) => Err(PyRuntimeError::new_err(format!(
            "bevel_faces_v1: {}",
            crate::panic_message(&p)
        ))),
    }
}
