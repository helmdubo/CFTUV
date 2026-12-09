//! The container of the wire: a header, then sections, each with its own length, flags and checksum.
//!
//! ```text
//! header   8 bytes magic "CFTUVPDW" | u16 version | u16 flags (0) | u32 section count
//!          | u64 xxh64(the section headers in wire order, seed 0)                                    (little-endian)
//! section  u16 tag | u16 flags (bit 0 REQUIRED, bit 1 LZ4) | u32 stored length | u32 raw length | u64 xxh64(raw payload, seed 0)
//!          then `stored length` bytes: the raw payload, or its LZ4 block when bit 1 is set
//! ```
//!
//! The encoder writes the sections in tag order and nothing after the last one. The decoder takes them in any order, refuses a duplicate,
//! skips an unknown OPTIONAL tag (a later minor addition) and refuses an unknown REQUIRED one; every refusal is named ([`Refusal`]). The
//! table checksum covers what the payload checksums cannot: a flipped tag must not turn a known optional section into a skipped one. It is
//! proven FIRST, before any payload is allocated or decompressed; then the raw lengths are capped per section and in total.

use std::hash::Hasher;

use twox_hash::XxHash64;

use crate::sections;
use crate::{PreparationRefusalV1, PreparedDomainV1, Wire};

pub const MAGIC: [u8; 8] = *b"CFTUVPDW";
pub const VERSION: u16 = 1;

const HEADER: usize = 24;
const SECTION_HEADER: usize = 20;
const FLAG_REQUIRED: u16 = 1;
const FLAG_LZ4: u16 = 2;
const KNOWN_FLAGS: u16 = FLAG_REQUIRED | FLAG_LZ4;
/// No section decompresses past this, and no wire past [`MAX_TOTAL_RAW`] (a lying raw length must not allocate gigabytes). The largest wire of
/// the field corpora (cover008, with RECOVERY) is about 1 MiB raw: the caps leave a wide margin and still bound what a wire can claim.
const MAX_RAW: u32 = 16 * 1024 * 1024;
const MAX_TOTAL_RAW: u64 = 32 * 1024 * 1024;
/// An LZ4 block cannot expand one stored byte to more than 255 raw bytes (plus a short tail).
const LZ4_MAX_RATIO: usize = 255;
/// Sections at least this long are compressed when that saves at least an eighth.
const COMPRESS_FROM: usize = 1024;

/// The sections of version 1 (MATERIALIZE is an optional later addition: an older reader skips it). PREPARATION_REFUSED
/// (PREPARED_WIRE_REFUSAL_V1) is the one section of a refusal wire: REQUIRED, so a reader older than it refuses the wire by name.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SectionTag {
    Identity = 1,
    CoverageProgram = 2,
    Regions = 3,
    Frame = 4,
    PlanFacts = 5,
    SnapshotFacts = 6,
    Recovery = 7,
    Materialize = 8,
    PreparationRefused = 9,
}

/// How many section tags this reader knows.
const TAGS: usize = 9;

impl SectionTag {
    pub const ALL: [SectionTag; TAGS] = [
        SectionTag::Identity,
        SectionTag::CoverageProgram,
        SectionTag::Regions,
        SectionTag::Frame,
        SectionTag::PlanFacts,
        SectionTag::SnapshotFacts,
        SectionTag::Recovery,
        SectionTag::Materialize,
        SectionTag::PreparationRefused,
    ];

    pub fn from_u16(tag: u16) -> Option<SectionTag> {
        SectionTag::ALL.iter().copied().find(|item| *item as u16 == tag)
    }

    pub fn name(self) -> &'static str {
        match self {
            SectionTag::Identity => "IDENTITY",
            SectionTag::CoverageProgram => "COVERAGE_PROGRAM",
            SectionTag::Regions => "REGIONS",
            SectionTag::Frame => "FRAME",
            SectionTag::PlanFacts => "PLAN_FACTS",
            SectionTag::SnapshotFacts => "SNAPSHOT_FACTS",
            SectionTag::Recovery => "RECOVERY",
            SectionTag::Materialize => "MATERIALIZE",
            SectionTag::PreparationRefused => "PREPARATION_REFUSED",
        }
    }

    pub fn required(self) -> bool {
        !matches!(self, SectionTag::Recovery | SectionTag::Materialize)
    }
}

/// Why a wire was not decoded (or not encoded). [`Refusal::name`] is the outcome name; [`Refusal::detail`] says where.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Refusal {
    Truncated(&'static str),
    BadMagic,
    VersionUnsupported(u16),
    FlagsUnsupported(u16),
    SectionMissing(SectionTag),
    SectionDuplicate(u16),
    SectionUnknown(u16),
    SectionCorrupt(SectionTag, &'static str),
    SectionMalformed(SectionTag, String),
    TableCorrupt,
    TooLarge(&'static str),
    TrailingBytes(usize),
    /// [`decode`] of a refusal wire (PREPARED_WIRE_REFUSAL_V1): the preparation's outcome, no prepared domain.
    PreparationRefused(String),
}

impl Refusal {
    pub fn name(&self) -> &'static str {
        match self {
            Refusal::Truncated(_) => "PREPARED_WIRE_TRUNCATED",
            Refusal::BadMagic => "PREPARED_WIRE_BAD_MAGIC",
            Refusal::VersionUnsupported(_) => "PREPARED_WIRE_VERSION_UNSUPPORTED",
            Refusal::FlagsUnsupported(_) => "PREPARED_WIRE_FLAGS_UNSUPPORTED",
            Refusal::SectionMissing(_) => "PREPARED_WIRE_SECTION_MISSING",
            Refusal::SectionDuplicate(_) => "PREPARED_WIRE_SECTION_DUPLICATE",
            Refusal::SectionUnknown(_) => "PREPARED_WIRE_SECTION_UNKNOWN",
            Refusal::SectionCorrupt(..) => "PREPARED_WIRE_SECTION_CORRUPT",
            Refusal::SectionMalformed(..) => "PREPARED_WIRE_SECTION_MALFORMED",
            Refusal::TableCorrupt => "PREPARED_WIRE_TABLE_CORRUPT",
            Refusal::TooLarge(_) => "PREPARED_WIRE_TOO_LARGE",
            Refusal::TrailingBytes(_) => "PREPARED_WIRE_TRAILING_BYTES",
            Refusal::PreparationRefused(_) => "PREPARED_WIRE_PREPARATION_REFUSED",
        }
    }

    pub fn detail(&self) -> String {
        match self {
            Refusal::Truncated(at) | Refusal::TooLarge(at) => (*at).to_string(),
            Refusal::BadMagic => "the first 8 bytes are not CFTUVPDW".to_string(),
            Refusal::VersionUnsupported(version) => format!("version {version}, this reader knows {VERSION}"),
            Refusal::FlagsUnsupported(flags) => format!("flags {flags:#06x}"),
            Refusal::SectionMissing(tag) => tag.name().to_string(),
            Refusal::SectionDuplicate(tag) | Refusal::SectionUnknown(tag) => format!("tag {tag}"),
            Refusal::SectionCorrupt(tag, why) => format!("{}: {why}", tag.name()),
            Refusal::SectionMalformed(tag, why) => format!("{}: {why}", tag.name()),
            Refusal::TableCorrupt => "the section headers do not match the table checksum".to_string(),
            Refusal::TrailingBytes(count) => format!("{count} bytes after the last section"),
            Refusal::PreparationRefused(outcome) => format!("the wire carries the refusal {outcome:.80} of its preparation, not a prepared domain"),
        }
    }
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(formatter, "{}: {}", self.name(), self.detail())
    }
}

impl std::error::Error for Refusal {}

fn u32_of(length: usize, at: &'static str) -> Result<u32, Refusal> {
    u32::try_from(length).ok().filter(|value| *value <= MAX_RAW).ok_or(Refusal::TooLarge(at))
}

fn put_section(out: &mut Vec<u8>, table: &mut XxHash64, tag: SectionTag, raw: &[u8]) -> Result<(), Refusal> {
    let checksum = XxHash64::oneshot(0, raw);
    let compressed = (raw.len() >= COMPRESS_FROM).then(|| lz4_flex::block::compress(raw)).filter(|block| block.len() + raw.len() / 8 < raw.len());
    let flags = if tag.required() { FLAG_REQUIRED } else { 0 } | if compressed.is_some() { FLAG_LZ4 } else { 0 };
    let stored = compressed.as_deref().unwrap_or(raw);
    let start = out.len();
    out.extend_from_slice(&(tag as u16).to_le_bytes());
    out.extend_from_slice(&flags.to_le_bytes());
    out.extend_from_slice(&u32_of(stored.len(), tag.name())?.to_le_bytes());
    out.extend_from_slice(&u32_of(raw.len(), tag.name())?.to_le_bytes());
    out.extend_from_slice(&checksum.to_le_bytes());
    table.write(&out[start..]);
    out.extend_from_slice(stored);
    Ok(())
}

/// The wire of a prepared domain. Deterministic: the same value gives the same bytes. MATERIALIZE facts its reader would refuse are refused
/// here, by the same name (`PREPARED_WIRE_SECTION_MALFORMED`).
pub fn encode(prepared: &PreparedDomainV1) -> Result<Vec<u8>, Refusal> {
    if let Some(facts) = &prepared.materialize {
        crate::materialize::check(facts).map_err(|why| Refusal::SectionMalformed(SectionTag::Materialize, why))?;
    }
    let mut payloads = vec![
        (SectionTag::Identity, sections::identity(&prepared.identity)),
        (SectionTag::CoverageProgram, sections::program(&prepared.program)),
        (SectionTag::Regions, sections::regions(&prepared.regions)),
        (SectionTag::Frame, sections::frame(&prepared.frame)),
        (SectionTag::PlanFacts, sections::plan(&prepared.plan)),
        (SectionTag::SnapshotFacts, sections::snapshot(&prepared.snapshot)),
    ];
    if let Some(recovery) = &prepared.recovery {
        payloads.push((SectionTag::Recovery, sections::recovery(recovery)));
    }
    if let Some(facts) = &prepared.materialize {
        payloads.push((SectionTag::Materialize, crate::materialize::materialize(facts)));
    }
    container(&payloads)
}

/// The refusal wire of a preparation PREPARE refused (PREPARED_WIRE_REFUSAL_V1): the one section `PREPARATION_REFUSED`. A refusal its reader
/// would refuse is refused here, by the same name.
pub fn encode_refusal(refusal: &PreparationRefusalV1) -> Result<Vec<u8>, Refusal> {
    check_refusal(refusal).map_err(|why| Refusal::SectionMalformed(SectionTag::PreparationRefused, why))?;
    container(&[(SectionTag::PreparationRefused, sections::refusal(refusal))])
}

/// `ConveyorOutcome.EXACT`: the outcome of a preparation that has a prepared domain.
const EXACT: &str = "EXACT";

/// What both ends prove of a refusal: it names an outcome, and not the one of a prepared domain.
fn check_refusal(refusal: &PreparationRefusalV1) -> Result<(), String> {
    match refusal.outcome.as_str() {
        "" => Err("the refused preparation names no outcome".to_owned()),
        EXACT => Err(format!("the refused preparation's outcome is {EXACT}")),
        _ => Ok(()),
    }
}

/// The header and the sections, in the order given (tag order).
fn container(payloads: &[(SectionTag, Vec<u8>)]) -> Result<Vec<u8>, Refusal> {
    let mut out = Vec::with_capacity(HEADER + payloads.iter().map(|(_, raw)| SECTION_HEADER + raw.len()).sum::<usize>());
    out.extend_from_slice(&MAGIC);
    out.extend_from_slice(&VERSION.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&(payloads.len() as u32).to_le_bytes());
    out.extend_from_slice(&[0; 8]);
    let mut table = XxHash64::with_seed(0);
    for (tag, raw) in payloads {
        put_section(&mut out, &mut table, *tag, raw)?;
    }
    out[HEADER - 8..HEADER].copy_from_slice(&table.finish().to_le_bytes());
    Ok(out)
}

struct Cursor<'a> {
    bytes: &'a [u8],
    at: usize,
}

impl<'a> Cursor<'a> {
    fn take(&mut self, count: usize, what: &'static str) -> Result<&'a [u8], Refusal> {
        let end = self.at.checked_add(count).filter(|end| *end <= self.bytes.len()).ok_or(Refusal::Truncated(what))?;
        let slice = &self.bytes[self.at..end];
        self.at = end;
        Ok(slice)
    }

    fn u16(&mut self, what: &'static str) -> Result<u16, Refusal> {
        Ok(u16::from_le_bytes(self.take(2, what)?.try_into().expect("two bytes")))
    }

    fn u32(&mut self, what: &'static str) -> Result<u32, Refusal> {
        Ok(u32::from_le_bytes(self.take(4, what)?.try_into().expect("four bytes")))
    }

    fn u64(&mut self, what: &'static str) -> Result<u64, Refusal> {
        Ok(u64::from_le_bytes(self.take(8, what)?.try_into().expect("eight bytes")))
    }
}

/// The raw payload of one section, checked against its checksum.
fn raw_payload(tag: SectionTag, flags: u16, stored: &[u8], raw_length: u32, checksum: u64) -> Result<Vec<u8>, Refusal> {
    if raw_length > MAX_RAW {
        return Err(Refusal::TooLarge(tag.name()));
    }
    let raw = if flags & FLAG_LZ4 != 0 {
        let size = raw_length as usize;
        if stored.len() > lz4_flex::block::get_maximum_output_size(size) {
            return Err(Refusal::SectionCorrupt(tag, "the LZ4 block is longer than its raw length allows"));
        }
        if size > stored.len().saturating_mul(LZ4_MAX_RATIO).saturating_add(64) {
            return Err(Refusal::SectionCorrupt(tag, "the raw length is more than an LZ4 block of this length can hold"));
        }
        let mut raw = vec![0; size];
        if lz4_flex::block::decompress_into(stored, &mut raw).ok() != Some(size) {
            return Err(Refusal::SectionCorrupt(tag, "the LZ4 block does not decompress to its raw length"));
        }
        raw
    } else {
        if stored.len() != raw_length as usize {
            return Err(Refusal::SectionCorrupt(tag, "the stored length of an uncompressed section differs from its raw length"));
        }
        stored.to_vec()
    };
    if XxHash64::oneshot(0, &raw) != checksum {
        return Err(Refusal::SectionCorrupt(tag, "checksum mismatch"));
    }
    Ok(raw)
}

/// The prepared domain of a wire, or the named reason it is not one (a refusal wire is `PREPARED_WIRE_PREPARATION_REFUSED`).
pub fn decode(bytes: &[u8]) -> Result<PreparedDomainV1, Refusal> {
    match decode_wire(bytes)? {
        Wire::Prepared(prepared) => Ok(*prepared),
        Wire::Refused(refusal) => Err(Refusal::PreparationRefused(refusal.outcome)),
    }
}

/// What a wire carries, the prepared domain or the refusal of its preparation (PREPARED_WIRE_REFUSAL_V1), or the named reason it is neither.
/// A refusal wire carries its one section and no other known one.
pub fn decode_wire(bytes: &[u8]) -> Result<Wire, Refusal> {
    let mut found = sections_of(bytes)?;
    let malformed = |tag: SectionTag| move |why: String| Refusal::SectionMalformed(tag, why);
    if let Some(raw) = found[SectionTag::PreparationRefused as usize - 1].take() {
        if let Some(other) = SectionTag::ALL.into_iter().find(|tag| found[*tag as usize - 1].is_some()) {
            return Err(Refusal::SectionMalformed(SectionTag::PreparationRefused, format!("a refusal wire carries the section {}", other.name())));
        }
        let refusal = sections::read_refusal(&raw).map_err(malformed(SectionTag::PreparationRefused))?;
        check_refusal(&refusal).map_err(malformed(SectionTag::PreparationRefused))?;
        return Ok(Wire::Refused(refusal));
    }
    let mut take = |tag: SectionTag| found[tag as usize - 1].take().ok_or(Refusal::SectionMissing(tag));
    let identity = take(SectionTag::Identity)?;
    let program = take(SectionTag::CoverageProgram)?;
    let regions = take(SectionTag::Regions)?;
    let frame = take(SectionTag::Frame)?;
    let plan = take(SectionTag::PlanFacts)?;
    let snapshot = take(SectionTag::SnapshotFacts)?;
    let recovery = take(SectionTag::Recovery).ok();
    let materialize = take(SectionTag::Materialize).ok();
    Ok(Wire::Prepared(Box::new(PreparedDomainV1 {
        identity: sections::read_identity(&identity).map_err(malformed(SectionTag::Identity))?,
        program: sections::read_program(&program).map_err(malformed(SectionTag::CoverageProgram))?,
        regions: sections::read_regions(&regions).map_err(malformed(SectionTag::Regions))?,
        frame: sections::read_frame(&frame).map_err(malformed(SectionTag::Frame))?,
        plan: sections::read_plan(&plan).map_err(malformed(SectionTag::PlanFacts))?,
        snapshot: sections::read_snapshot(&snapshot).map_err(malformed(SectionTag::SnapshotFacts))?,
        recovery: recovery.map(|raw| sections::read_recovery(&raw).map_err(malformed(SectionTag::Recovery))).transpose()?,
        materialize: materialize
            .map(|raw| crate::materialize::read_materialize(&raw).map_err(malformed(SectionTag::Materialize)))
            .transpose()?,
    })))
}

/// The raw payload of every known section of a wire, by tag, each proven against its checksum (an unknown optional section is skipped).
fn sections_of(bytes: &[u8]) -> Result<[Option<Vec<u8>>; TAGS], Refusal> {
    let mut cursor = Cursor { bytes, at: 0 };
    if cursor.take(8, "header")? != MAGIC {
        return Err(Refusal::BadMagic);
    }
    let version = cursor.u16("header")?;
    if version != VERSION {
        return Err(Refusal::VersionUnsupported(version));
    }
    let flags = cursor.u16("header")?;
    if flags != 0 {
        return Err(Refusal::FlagsUnsupported(flags));
    }
    let count = cursor.u32("header")?;
    let table_checksum = cursor.u64("header")?;
    // First pass: walk the section headers and prove the table BEFORE anything is allocated or decompressed for a section (a flipped
    // header byte is TABLE_CORRUPT, not a 256 MiB allocation followed by a refusal). Every section takes at least 20 bytes of the input,
    // so the list grows with the bytes walked, not with the claimed count.
    let mut table = XxHash64::with_seed(0);
    let mut walked = Vec::new();
    for _ in 0..count {
        let header = cursor.take(SECTION_HEADER, "section header")?;
        table.write(header);
        let mut fields = Cursor { bytes: header, at: 0 };
        let tag = fields.u16("section header")?;
        let flags = fields.u16("section header")?;
        let stored_length = fields.u32("section header")?;
        let raw_length = fields.u32("section header")?;
        let checksum = fields.u64("section header")?;
        let stored = cursor.take(stored_length as usize, "section payload")?;
        walked.push((tag, flags, stored, raw_length, checksum));
    }
    if table.finish() != table_checksum {
        return Err(Refusal::TableCorrupt);
    }
    if cursor.at != bytes.len() {
        return Err(Refusal::TrailingBytes(bytes.len() - cursor.at));
    }
    // Second pass: the sections the table vouches for (flags, tags, duplicates) and the total raw cap, all before the first decompression.
    let mut vouched: [Option<(u16, &[u8], u32, u64)>; TAGS] = Default::default();
    let mut total_raw = 0u64;
    for (tag, flags, stored, raw_length, checksum) in walked {
        if flags & !KNOWN_FLAGS != 0 {
            return Err(Refusal::FlagsUnsupported(flags));
        }
        let Some(known) = SectionTag::from_u16(tag) else {
            if flags & FLAG_REQUIRED != 0 {
                return Err(Refusal::SectionUnknown(tag));
            }
            continue;
        };
        if (flags & FLAG_REQUIRED != 0) != known.required() {
            return Err(Refusal::FlagsUnsupported(flags));
        }
        let slot = &mut vouched[known as usize - 1];
        if slot.is_some() {
            return Err(Refusal::SectionDuplicate(tag));
        }
        total_raw += u64::from(raw_length);
        *slot = Some((flags, stored, raw_length, checksum));
    }
    if total_raw > MAX_TOTAL_RAW {
        return Err(Refusal::TooLarge("the raw sections together"));
    }
    // Third pass: each section decompressed (within its own cap) and checked against its checksum, in tag order.
    let mut found: [Option<Vec<u8>>; TAGS] = Default::default();
    for known in SectionTag::ALL {
        if let Some((flags, stored, raw_length, checksum)) = vouched[known as usize - 1] {
            found[known as usize - 1] = Some(raw_payload(known, flags, stored, raw_length, checksum)?);
        }
    }
    Ok(found)
}
