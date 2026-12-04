//! A bounded LZ4 block and a checksum of the uncompressed worker reply.
use pyo3::{exceptions::PyValueError, prelude::*, types::PyBytes};
use twox_hash::XxHash32;

const LIMIT: usize = 32 * 1024 * 1024;

#[pyfunction]
pub fn pack_cold_reply_v1<'py>(
    py: Python<'py>,
    data: &[u8],
) -> PyResult<(u32, Bound<'py, PyBytes>)> {
    if data.len() > LIMIT {
        return Err(PyValueError::new_err("COLD_REPLY_DECODE_SIZE"));
    }
    let (checksum, block) =
        py.detach(|| (XxHash32::oneshot(0, data), lz4_flex::block::compress(data)));
    Ok((checksum, PyBytes::new(py, &block)))
}

#[pyfunction]
pub fn unpack_cold_reply_v1<'py>(
    py: Python<'py>,
    size: usize,
    checksum: u32,
    block: &[u8],
) -> PyResult<Bound<'py, PyBytes>> {
    if size > LIMIT || block.len() > lz4_flex::block::get_maximum_output_size(size) {
        return Err(PyValueError::new_err("COLD_REPLY_DECODE_SIZE"));
    }
    let bytes = py.detach(|| {
        let mut bytes = vec![0; size];
        if lz4_flex::block::decompress_into(block, &mut bytes).ok() != Some(size)
            || XxHash32::oneshot(0, &bytes) != checksum
        {
            return Err(PyValueError::new_err("COLD_REPLY_DECODE_INVALID"));
        }
        Ok(bytes)
    })?;
    Ok(PyBytes::new(py, &bytes))
}
