//! REBASED_VIEW_BYTES_V1 (DRAG-FULL part 2e): the served domains of an incremental refresh tick, moved by their certificates, as VIEW_BYTES_V1 bytes
//! in one call, so the native assembly and the native sample rows read them as bytes instead of declining on a view object.
//!
//! The oracle is `rebased_view` as `rebase_result` calls it (`cftuv/envelope_width_rebase.py`): positions `p + s * dt`, uvs `uv + (l - uv) * (dt / alpha)`,
//! `dt = alpha - certificate alpha`, the same binary64 operations in the same order (Rust never contracts to FMA). A zero `dt` leaves the view as it is:
//! the same bytes (`-0.0` and every bit kept). Every other byte of the view is copied: normals, faces, owners, seams, refs, walls, chains, texts and the
//! structure token do not move (`rebased_view` keeps the same objects), so the copy decodes to the tuples `rebased_view` builds.
//!
//! An item the port would not repeat exactly is `None`, and the host rebases that one item the Python way (which names its own reasons): an entry that
//! is neither bytes nor a kept tick answer with a view, bytes that are not VIEW_BYTES_V1, a failed view, vertex or loop counts that are not the
//! certificate's, slopes that are not one per vertex or loop, a view shorter than its counts. A kept tick answer is read in place, as the Python path
//! copies it (no width check: the rebase reads the view the result carries); its copy is always plain bytes.

use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyTuple};

use crate::frame_mesh::Entry;
use crate::mesh_assembly::{check_view_header, declined, exact_float, items, Decline, VIEW_HEADER_BYTES};

/// Version of `rebase_view_bytes` (`cftuv_native.REBASE_VIEWS_SCHEMA`; 0 - an older wheel: the host rebases in Python, by name).
pub(crate) const REBASE_VIEWS_SCHEMA: u32 = 1;

const VIEW_FAILED: u16 = 1;

/// One served domain's rebase: its certificate's slopes (float64 little-endian), the width they were taken at and the counts it certifies.
struct Step<'a> {
    positions: &'a [u8],
    loops: &'a [u8],
    alpha: f64,
    vertices: usize,
    uv_loops: usize,
}

/// What became of one view: moved (new bytes), kept as it is (a zero `dt`), or left to the host.
enum Moved {
    Bytes(Vec<u8>),
    Same,
    Host,
}

fn count(data: &[u8], at: usize) -> usize {
    u32::from_le_bytes(data[16 + 4 * at..20 + 4 * at].try_into().unwrap()) as usize
}

fn f64_at(data: &[u8], at: usize) -> f64 {
    f64::from_le_bytes(data[at..at + 8].try_into().unwrap())
}

/// The view moved to `alpha` by one step, or `Host` where the port would not repeat the Python path exactly.
fn moved(view: &[u8], step: &Step<'_>, alpha: f64) -> Moved {
    if check_view_header(view).is_err() || u16::from_le_bytes([view[6], view[7]]) & VIEW_FAILED != 0 {
        return Moved::Host;
    }
    let (vertices, uv_loops) = (count(view, 0), count(view, 3));
    if vertices != step.vertices || uv_loops != step.uv_loops || step.positions.len() != 24 * vertices || step.loops.len() != 16 * uv_loops {
        return Moved::Host;
    }
    let uv_start = VIEW_HEADER_BYTES + 48 * vertices;
    if view.len() < uv_start + 16 * uv_loops {
        return Moved::Host;
    }
    let dt = alpha - step.alpha;
    if dt == 0.0 {
        return Moved::Same;
    }
    let mut data = view.to_vec();
    for item in 0..3 * vertices {
        let at = VIEW_HEADER_BYTES + 8 * item;
        let value = f64_at(view, at) + f64_at(step.positions, 8 * item) * dt;
        data[at..at + 8].copy_from_slice(&value.to_le_bytes());
    }
    let share = dt / alpha;
    for item in 0..2 * uv_loops {
        let at = uv_start + 8 * item;
        let uv = f64_at(view, at);
        let value = uv + (f64_at(step.loops, 8 * item) - uv) * share;
        data[at..at + 8].copy_from_slice(&value.to_le_bytes());
    }
    Moved::Bytes(data)
}

/// The steps from the host: `(position slopes, loop slopes, certificate alpha, vertex count, loop count)` per view.
fn read_steps<'py>(rebases: &Bound<'py, PyAny>) -> Result<Vec<(Bound<'py, PyBytes>, Bound<'py, PyBytes>, f64, usize, usize)>, Decline> {
    let mut steps = Vec::new();
    for item in items(rebases, "rebases")? {
        let parts = items(&item, "a rebase")?;
        if parts.len() != 5 {
            return Err("a rebase is not (position slopes, loop slopes, alpha, vertex count, loop count)".to_string());
        }
        let slopes = |at: usize| parts[at].clone().cast_into::<PyBytes>().map_err(|_| "the slopes of a rebase are not bytes".to_string());
        let number = |at: usize| parts[at].extract::<usize>().map_err(|_| "a count of a rebase is not a non-negative int".to_string());
        steps.push((slopes(0)?, slopes(1)?, exact_float(&parts[2], "the alpha of a certificate")?, number(3)?, number(4)?));
    }
    Ok(steps)
}

/// `rebase_result`'s views as bytes: one item per view - the moved VIEW_BYTES_V1, the view's own bytes (a zero `dt`), or `None` (the host rebases it
/// the Python way); a text declines the call (arguments the host never sends).
#[pyfunction]
pub fn rebase_view_bytes<'py>(py: Python<'py>, views: &Bound<'py, PyAny>, rebases: &Bound<'py, PyAny>, alpha: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyAny>> {
    let read = || -> Result<_, Decline> {
        let entries: Vec<Option<Entry<'py>>> = items(views, "views")?.into_iter().map(|item| Entry::read(item, true).ok()).collect();
        let steps = read_steps(rebases)?;
        if steps.len() != entries.len() {
            return Err("one rebase per view is expected".to_string());
        }
        let alpha = exact_float(alpha, "the alpha of the tick")?;
        if alpha <= 0.0 {
            return Err("the alpha of the tick is not positive".to_string());
        }
        Ok((entries, steps, alpha))
    };
    let (entries, steps, alpha) = match read() {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    let slices: Vec<Option<&[u8]>> = entries.iter().map(|entry| entry.as_ref().and_then(|entry| entry.view().ok())).collect();
    let borrowed: Vec<Step<'_>> = steps
        .iter()
        .map(|(positions, loops, at, vertices, uv_loops)| Step { positions: positions.as_bytes(), loops: loops.as_bytes(), alpha: *at, vertices: *vertices, uv_loops: *uv_loops })
        .collect();
    let answers: Vec<Moved> = py.detach(|| slices.iter().zip(&borrowed).map(|(view, step)| view.map_or(Moved::Host, |view| moved(view, step, alpha))).collect());
    let mut found = Vec::with_capacity(answers.len());
    for ((answer, entry), view) in answers.into_iter().zip(&entries).zip(&slices) {
        found.push(match (answer, entry) {
            (Moved::Bytes(data), _) => PyBytes::new(py, &data).into_any(),
            (Moved::Same, Some(Entry::Bytes(bytes))) => bytes.clone().into_any(),
            (Moved::Same, _) => PyBytes::new(py, view.expect("a kept view was read")).into_any(),
            (Moved::Host, _) => py.None().into_bound(py),
        });
    }
    Ok(PyTuple::new(py, found)?.into_any())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn view(positions: &[f64], uvs: &[f64]) -> Vec<u8> {
        let vertices = positions.len() / 3;
        let loops = uvs.len() / 2;
        let mut data = vec![0u8; VIEW_HEADER_BYTES];
        data[0..4].copy_from_slice(b"CFVB");
        data[4..6].copy_from_slice(&1u16.to_le_bytes());
        data[16..20].copy_from_slice(&(vertices as u32).to_le_bytes());
        data[28..32].copy_from_slice(&(loops as u32).to_le_bytes());
        for value in positions.iter().chain(std::iter::repeat(&0.5).take(3 * vertices)).chain(uvs) {
            data.extend_from_slice(&value.to_le_bytes());
        }
        data.extend_from_slice(b"tail-bytes-kept");
        data
    }

    fn bytes(values: &[f64]) -> Vec<u8> {
        values.iter().flat_map(|value| value.to_le_bytes()).collect()
    }

    #[test]
    fn a_view_moves_by_the_python_law_and_keeps_every_other_byte() {
        let positions = [1.0, -0.0, 0.1, 2.0, 3.0, 1e-300];
        let uvs = [0.25, 0.75];
        let data = view(&positions, &uvs);
        let (slopes, loops) = (bytes(&[0.5, -0.25, 0.3, 1e300, 0.0, -2.0]), bytes(&[0.125, 3.0]));
        let step = Step { positions: &slopes, loops: &loops, alpha: 0.2, vertices: 2, uv_loops: 1 };
        let Moved::Bytes(found) = moved(&data, &step, 0.27) else { panic!("moved") };
        let dt = 0.27 - 0.2;
        let slope_values = [0.5, -0.25, 0.3, 1e300, 0.0, -2.0];
        for (at, (p, s)) in positions.iter().zip(slope_values).enumerate() {
            assert_eq!(f64_at(&found, VIEW_HEADER_BYTES + 8 * at).to_bits(), (p + s * dt).to_bits());
        }
        let uv_start = VIEW_HEADER_BYTES + 48 * 2;
        for (at, (u, l)) in uvs.iter().zip([0.125, 3.0]).enumerate() {
            assert_eq!(f64_at(&found, uv_start + 8 * at).to_bits(), (u + (l - u) * (dt / 0.27)).to_bits());
        }
        assert_eq!(&found[VIEW_HEADER_BYTES + 48..uv_start], &data[VIEW_HEADER_BYTES + 48..uv_start]); // normals
        assert_eq!(&found[uv_start + 16..], &data[uv_start + 16..]); // everything after the uvs
        assert_eq!(&found[..VIEW_HEADER_BYTES], &data[..VIEW_HEADER_BYTES]);
    }

    #[test]
    fn a_zero_step_keeps_the_view_and_a_foreign_shape_goes_to_the_host() {
        let data = view(&[1.0, -0.0, 0.1], &[0.25, 0.75]);
        let (slopes, loops) = (bytes(&[-1.0, -1.0, -1.0]), bytes(&[0.0, 0.0]));
        let same = Step { positions: &slopes, loops: &loops, alpha: 0.27, vertices: 1, uv_loops: 1 };
        assert!(matches!(moved(&data, &same, 0.27), Moved::Same));
        for (vertices, uv_loops) in [(2, 1), (1, 0)] {
            assert!(matches!(moved(&data, &Step { vertices, uv_loops, ..same }, 0.3), Moved::Host));
        }
        let short = Step { positions: &slopes[..16], ..same };
        assert!(matches!(moved(&data, &short, 0.3), Moved::Host));
        let mut failed = data.clone();
        failed[6] = 1;
        assert!(matches!(moved(&failed, &same, 0.3), Moved::Host));
        assert!(matches!(moved(&data[..VIEW_HEADER_BYTES + 8], &same, 0.3), Moved::Host));
        assert!(matches!(moved(b"not a view", &same, 0.3), Moved::Host));
    }
}
