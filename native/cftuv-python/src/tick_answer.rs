//! TICK_BUFFERS_V1 read in place (THREAD-1b, FRAME_MESH_V1): the borrowed answer of one domain's tick.
//!
//! The writer is the tick crate's (`cftuv_tick::buffers::DomainTickBuffers::to_bytes`, the same bytes as `cftuv/envelope_tick_buffers.py`); this
//! reader mirrors it field by field and refuses, by name, what `decode_tick_buffers` refuses (short bytes, another magic or version, unknown
//! flags, a text that is not UTF-8, a view flag that disagrees with the outcome, a presence byte that is not 0 or 1, a width that is not a decimal
//! fraction with a positive denominator, a tail). Nothing is copied: texts are `&str`, the slopes stay binary64 bytes (`Reals`), the view is the
//! VIEW_BYTES_V1 slice itself. The round trip in `tick_answer_tests.rs` pins this reader to the writer; a format change there breaks it by name.
//!
//! The frame entry reads the view; a kept answer (`tick_frame::TickAnswerV1`, TICK_ANSWERS_KEPT_V1) is read once where it is kept (the view
//! located and its header checked) and its head once more by `take_fields` for the host's lean result (`read_tick_head`).

use crate::mesh_assembly::Decline;

pub(crate) const TICK_MAGIC: &[u8; 4] = b"CFTK";
const VERSION: u16 = 1;
const HEAD: usize = 8;
const MATERIALIZED: u16 = 1;
const CERTIFICATE: u16 = 2;
const INTERVAL: u16 = 4;
const NORMAL: u16 = 8;
const SOURCE_NORMAL: u16 = 16;
const KNOWN: u16 = MATERIALIZED | CERTIFICATE | INTERVAL | NORMAL | SOURCE_NORMAL;
/// The outcome whose answer carries a view.
const MATERIALIZED_OUTCOME: &str = "MATERIALIZED";

/// binary64 numbers as they lie in the bytes (little-endian), read on demand.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Reals<'a>(pub &'a [u8]);

/// Read back by the tests (the host takes the bytes as they are).
#[cfg(test)]
impl Reals<'_> {
    pub(crate) fn len(&self) -> usize {
        self.0.len() / 8
    }

    pub(crate) fn values(&self) -> impl Iterator<Item = f64> + '_ {
        self.0.chunks_exact(8).map(|chunk| f64::from_le_bytes(chunk.try_into().expect("eight bytes")))
    }
}

/// `AlphaIntervalV1` as the tick wrote it.
#[derive(Debug)]
pub(crate) struct Interval<'a> {
    pub status: &'a str,
    pub reason: &'a str,
    pub alpha: f64,
    pub low: f64,
    pub high: Option<f64>,
    pub events: i64,
    pub clip_events: i64,
}

/// The drag certificate as the tick wrote it (the width as its decimal numerator and denominator).
#[derive(Debug)]
pub(crate) struct Certificate<'a> {
    pub law: &'a str,
    pub alpha_numerator: &'a str,
    pub alpha_denominator: &'a str,
    pub scale: &'a str,
    pub markers: Vec<&'a str>,
    pub detail: &'a str,
    pub vertex_count: i64,
    pub loop_count: i64,
    pub position_slopes: Reals<'a>,
    pub loop_slopes: Reals<'a>,
    pub counters: Vec<(&'a str, i64)>,
    pub approximate: Vec<&'a str>,
    pub approximate_rate: f64,
    pub memo: &'a str,
    pub vertex_limit_widths: Reals<'a>,
    pub vertex_floor_widths: Reals<'a>,
}

/// One domain's tick answer, borrowed from its TICK_BUFFERS_V1 bytes.
#[derive(Debug)]
pub(crate) struct TickAnswer<'a> {
    /// outcome, detail, step_path, clip_memo, chart_orientation, offset_normal_law, offset_normals_digest, decal_topology_law, structure_digest,
    /// uv_policy_id (the order of `TEXT_FIELDS`).
    pub texts: [&'a str; 10],
    pub normal: Option<[f64; 3]>,
    pub source_normal: Option<[f64; 3]>,
    pub counters: Vec<(&'a str, i64)>,
    pub diagnostics: Vec<&'a str>,
    pub interval: Option<Interval<'a>>,
    pub certificate: Option<Certificate<'a>>,
    /// The VIEW_BYTES_V1 slice of a materialized domain.
    pub view: Option<&'a [u8]>,
}

struct Cursor<'a> {
    data: &'a [u8],
    at: usize,
}

impl<'a> Cursor<'a> {
    fn take(&mut self, size: usize) -> Result<&'a [u8], Decline> {
        let end = self.at.checked_add(size).filter(|end| *end <= self.data.len()).ok_or_else(|| "the tick bytes end early".to_string())?;
        let part = &self.data[self.at..end];
        self.at = end;
        Ok(part)
    }

    fn count(&mut self) -> Result<usize, Decline> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().expect("four bytes")) as usize)
    }

    fn text(&mut self) -> Result<&'a str, Decline> {
        let size = self.count()?;
        std::str::from_utf8(self.take(size)?).map_err(|_| "a text of the tick bytes is not UTF-8".to_string())
    }

    fn texts(&mut self) -> Result<Vec<&'a str>, Decline> {
        let size = self.count()?;
        (0..size).map(|_| self.text()).collect()
    }

    fn real(&mut self) -> Result<f64, Decline> {
        Ok(f64::from_le_bytes(self.take(8)?.try_into().expect("eight bytes")))
    }

    fn integer(&mut self) -> Result<i64, Decline> {
        Ok(i64::from_le_bytes(self.take(8)?.try_into().expect("eight bytes")))
    }

    fn counters(&mut self) -> Result<Vec<(&'a str, i64)>, Decline> {
        let size = self.count()?;
        (0..size).map(|_| Ok((self.text()?, self.integer()?))).collect()
    }

    fn flag(&mut self) -> Result<bool, Decline> {
        match self.take(1)?[0] {
            0 => Ok(false),
            1 => Ok(true),
            value => Err(format!("a presence byte is {value}, not 0 or 1")),
        }
    }

    /// A decimal integer as `decode_tick_buffers` reads it (ASCII digits, a leading `-` allowed).
    fn decimal(&mut self) -> Result<&'a str, Decline> {
        let text = self.text()?;
        let digits = text.strip_prefix('-').unwrap_or(text);
        if digits.is_empty() || !digits.bytes().all(|byte| byte.is_ascii_digit()) {
            return Err(format!("{:?} is not a decimal integer", text.chars().take(40).collect::<String>()));
        }
        Ok(text)
    }

    fn reals(&mut self) -> Result<Reals<'a>, Decline> {
        let size = self.count()?;
        Ok(Reals(self.take(size.checked_mul(8).ok_or_else(|| "the tick bytes end early".to_string())?)?))
    }

    fn normal(&mut self) -> Result<[f64; 3], Decline> {
        Ok([self.real()?, self.real()?, self.real()?])
    }
}

/// The tick answer of TICK_BUFFERS_V1 bytes, or the named reason they do not read as such.
pub(crate) fn read_tick_buffers(data: &[u8]) -> Result<TickAnswer<'_>, Decline> {
    read(data, true)
}

/// The head of a kept answer (TICK_ANSWERS_KEPT_V1): TICK_BUFFERS_V1 bytes cut before the view section (its length prefix and the view), which
/// the kept answer holds apart; everything but the view reads as `read_tick_buffers` reads it, and `view` is `None`.
pub(crate) fn read_tick_head(head: &[u8]) -> Result<TickAnswer<'_>, Decline> {
    read(head, false)
}

fn read(data: &[u8], with_view: bool) -> Result<TickAnswer<'_>, Decline> {
    if data.len() < HEAD {
        return Err(format!("{} bytes are shorter than the TICK_BUFFERS_V1 header", data.len()));
    }
    if &data[0..4] != TICK_MAGIC || u16::from_le_bytes([data[4], data[5]]) != VERSION {
        return Err("not TICK_BUFFERS_V1 bytes".to_string());
    }
    let flags = u16::from_le_bytes([data[6], data[7]]);
    if flags & !KNOWN != 0 {
        return Err(format!("unknown flags {flags:#x}"));
    }
    let mut read = Cursor { data, at: HEAD };
    let mut texts = [""; 10];
    for text in &mut texts {
        *text = read.text()?;
    }
    if (flags & MATERIALIZED != 0) != (texts[0] == MATERIALIZED_OUTCOME) {
        return Err(format!("the view flag disagrees with the outcome {:?}", texts[0].chars().take(60).collect::<String>()));
    }
    let normal = if flags & NORMAL != 0 { Some(read.normal()?) } else { None };
    let source_normal = if flags & SOURCE_NORMAL != 0 { Some(read.normal()?) } else { None };
    let counters = read.counters()?;
    let diagnostics = read.texts()?;
    let interval = if flags & INTERVAL != 0 {
        let (status, reason, alpha, low) = (read.text()?, read.text()?, read.real()?, read.real()?);
        let has_high = read.flag()?;
        let high = read.real()?;
        Some(Interval { status, reason, alpha, low, high: has_high.then_some(high), events: read.integer()?, clip_events: read.integer()? })
    } else {
        None
    };
    let certificate = if flags & CERTIFICATE != 0 {
        let law = read.text()?;
        let (alpha_numerator, alpha_denominator) = (read.decimal()?, read.decimal()?);
        if alpha_denominator.starts_with('-') || alpha_denominator.bytes().all(|byte| byte == b'0') {
            return Err(format!("the certificate width has the denominator {alpha_denominator}"));
        }
        let scale = read.decimal()?;
        let (markers, detail) = (read.texts()?, read.text()?);
        let (vertex_count, loop_count) = (read.integer()?, read.integer()?);
        let (position_slopes, loop_slopes) = (read.reals()?, read.reals()?);
        let (counters, approximate, approximate_rate, memo) = (read.counters()?, read.texts()?, read.real()?, read.text()?);
        let (vertex_limit_widths, vertex_floor_widths) = (read.reals()?, read.reals()?);
        Some(Certificate {
            law,
            alpha_numerator,
            alpha_denominator,
            scale,
            markers,
            detail,
            vertex_count,
            loop_count,
            position_slopes,
            loop_slopes,
            counters,
            approximate,
            approximate_rate,
            memo,
            vertex_limit_widths,
            vertex_floor_widths,
        })
    } else {
        None
    };
    let view = if flags & MATERIALIZED != 0 && with_view {
        let size = read.count()?;
        Some(read.take(size)?)
    } else {
        None
    };
    if read.at != data.len() {
        return Err("the tick bytes carry a tail".to_string());
    }
    Ok(TickAnswer { texts, normal, source_normal, counters, diagnostics, interval, certificate, view })
}

#[cfg(test)]
#[path = "tick_answer_tests.rs"]
mod tests;
