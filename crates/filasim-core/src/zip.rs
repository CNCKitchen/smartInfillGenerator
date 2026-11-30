// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Minimal ZIP container support for 3MF: stored-entry writer (3MF readers
//! accept uncompressed archives) and a reader that handles stored + deflate.

use miniz_oxide::deflate::compress_to_vec;
use miniz_oxide::inflate::decompress_to_vec_with_limit;

// Untrusted-input guards (read_zip is the entry point for user 3MF uploads,
// decompressed inside a browser worker where a few hundred MB risks an OOM).
/// Per-entry decompressed ceiling. A 3MF's largest member is the model XML
/// (verbose vertex lists) — tens of MB even for dense meshes; 256 MiB is
/// generous headroom while still bounding a single-entry inflation bomb.
const MAX_ENTRY: usize = 256 * 1024 * 1024;
/// Aggregate decompressed budget across ALL entries — the many-entry zip-bomb
/// guard the per-entry cap misses.
const MAX_TOTAL: usize = 768 * 1024 * 1024;
/// Hard ceiling on entry count (a real 3MF has a handful of parts).
const MAX_ENTRIES: usize = 4096;

struct ZipEntry {
    name: String,
    crc: u32,
    csize: u32, // compressed (== usize for stored)
    usize_: u32, // uncompressed
    offset: u32,
    method: u16, // 0 = stored, 8 = deflate
}

pub struct ZipWriter {
    data: Vec<u8>,
    entries: Vec<ZipEntry>,
}

impl Default for ZipWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl ZipWriter {
    pub fn new() -> Self {
        Self { data: Vec::new(), entries: Vec::new() }
    }

    /// Add a STORED (uncompressed) entry. Byte layout is unchanged from the
    /// original writer — the golden 3MF tests depend on it.
    pub fn add(&mut self, name: &str, bytes: &[u8]) {
        let crc = crc32(bytes);
        let size = bytes.len() as u32;
        self.write_entry(name, crc, size, size, 0, bytes);
    }

    /// Add a DEFLATE-compressed entry. The verbose model/config XML compresses
    /// ~10×, which matters once iso-cut + refinement push the part to hundreds of
    /// thousands of triangles. The reader (`read_zip`) already handles method 8,
    /// as do Bambu/Orca/Prusa.
    pub fn add_deflated(&mut self, name: &str, bytes: &[u8]) {
        let crc = crc32(bytes);
        let usize_ = bytes.len() as u32;
        let comp = compress_to_vec(bytes, 8);
        // Fall back to stored if deflate somehow didn't help (tiny inputs).
        if comp.len() as u32 >= usize_ {
            self.write_entry(name, crc, usize_, usize_, 0, bytes);
        } else {
            self.write_entry(name, crc, comp.len() as u32, usize_, 8, &comp);
        }
    }

    fn write_entry(&mut self, name: &str, crc: u32, csize: u32, usize_: u32, method: u16, payload: &[u8]) {
        let offset = self.data.len() as u32;
        // Local file header.
        self.data.extend_from_slice(&[0x50, 0x4b, 0x03, 0x04]);
        self.data.extend_from_slice(&20u16.to_le_bytes()); // version needed
        self.data.extend_from_slice(&0u16.to_le_bytes()); // flags
        self.data.extend_from_slice(&method.to_le_bytes()); // method
        self.data.extend_from_slice(&0u16.to_le_bytes()); // mod time
        self.data.extend_from_slice(&0x21u16.to_le_bytes()); // mod date (1980-01-01)
        self.data.extend_from_slice(&crc.to_le_bytes());
        self.data.extend_from_slice(&csize.to_le_bytes()); // compressed
        self.data.extend_from_slice(&usize_.to_le_bytes()); // uncompressed
        self.data.extend_from_slice(&(name.len() as u16).to_le_bytes());
        self.data.extend_from_slice(&0u16.to_le_bytes()); // extra len
        self.data.extend_from_slice(name.as_bytes());
        self.data.extend_from_slice(payload);
        self.entries.push(ZipEntry {
            name: name.to_string(),
            crc,
            csize,
            usize_,
            offset,
            method,
        });
    }

    pub fn finish(mut self) -> Vec<u8> {
        let cd_start = self.data.len() as u32;
        for e in &self.entries {
            self.data.extend_from_slice(&[0x50, 0x4b, 0x01, 0x02]);
            self.data.extend_from_slice(&20u16.to_le_bytes()); // version made by
            self.data.extend_from_slice(&20u16.to_le_bytes()); // version needed
            self.data.extend_from_slice(&0u16.to_le_bytes()); // flags
            self.data.extend_from_slice(&e.method.to_le_bytes()); // method
            self.data.extend_from_slice(&0u16.to_le_bytes()); // time
            self.data.extend_from_slice(&0x21u16.to_le_bytes()); // date
            self.data.extend_from_slice(&e.crc.to_le_bytes());
            self.data.extend_from_slice(&e.csize.to_le_bytes());
            self.data.extend_from_slice(&e.usize_.to_le_bytes());
            self.data.extend_from_slice(&(e.name.len() as u16).to_le_bytes());
            self.data.extend_from_slice(&0u16.to_le_bytes()); // extra
            self.data.extend_from_slice(&0u16.to_le_bytes()); // comment
            self.data.extend_from_slice(&0u16.to_le_bytes()); // disk
            self.data.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
            self.data.extend_from_slice(&0u32.to_le_bytes()); // external attrs
            self.data.extend_from_slice(&e.offset.to_le_bytes());
            self.data.extend_from_slice(e.name.as_bytes());
        }
        let cd_size = self.data.len() as u32 - cd_start;
        let n = self.entries.len() as u16;
        self.data.extend_from_slice(&[0x50, 0x4b, 0x05, 0x06]);
        self.data.extend_from_slice(&0u16.to_le_bytes()); // disk
        self.data.extend_from_slice(&0u16.to_le_bytes()); // cd disk
        self.data.extend_from_slice(&n.to_le_bytes());
        self.data.extend_from_slice(&n.to_le_bytes());
        self.data.extend_from_slice(&cd_size.to_le_bytes());
        self.data.extend_from_slice(&cd_start.to_le_bytes());
        self.data.extend_from_slice(&0u16.to_le_bytes()); // comment len
        self.data
    }
}

#[derive(Debug)]
pub enum ZipError {
    NotAZip,
    Corrupt(&'static str),
    Unsupported(&'static str),
    /// An entry, the entry count, or the aggregate decompressed size exceeds
    /// the safety caps for untrusted input — likely a zip bomb.
    TooLarge(&'static str),
}

impl std::fmt::Display for ZipError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ZipError::NotAZip => write!(f, "not a zip archive"),
            ZipError::Corrupt(s) => write!(f, "corrupt zip: {s}"),
            ZipError::Unsupported(s) => write!(f, "unsupported zip feature: {s}"),
            ZipError::TooLarge(s) => write!(f, "zip exceeds safe size limit: {s}"),
        }
    }
}

impl std::error::Error for ZipError {}

/// Bounds-checked `bytes[at..at + len]`. Offsets come from the file; on wasm32
/// an unchecked `at + len` wraps past a bounds test and panics (`unreachable`).
fn field(bytes: &[u8], at: usize, len: usize) -> Result<&[u8], ZipError> {
    at.checked_add(len)
        .and_then(|end| bytes.get(at..end))
        .ok_or(ZipError::Corrupt("truncated record"))
}

/// Little-endian unsigned integer of `n` ≤ 8 bytes at `at`.
fn le(bytes: &[u8], at: usize, n: usize) -> Result<u64, ZipError> {
    Ok(field(bytes, at, n)?.iter().rev().fold(0u64, |a, &b| a << 8 | b as u64))
}

/// A file-supplied offset as an in-bounds index (so small constant additions
/// to it cannot overflow).
fn pos(bytes: &[u8], off: u64, what: &'static str) -> Result<usize, ZipError> {
    usize::try_from(off)
        .ok()
        .filter(|&p| p < bytes.len())
        .ok_or(ZipError::Corrupt(what))
}

/// Read all entries (directories skipped). Handles stored and deflate, Zip64.
pub fn read_zip(bytes: &[u8]) -> Result<Vec<(String, Vec<u8>)>, ZipError> {
    if bytes.len() < 22 {
        return Err(ZipError::NotAZip);
    }
    // Find EOCD.
    let scan_start = bytes.len().saturating_sub(22 + 65536);
    let mut eocd = None;
    let mut i = bytes.len() - 22;
    loop {
        if &bytes[i..i + 4] == b"PK\x05\x06" {
            eocd = Some(i);
            break;
        }
        if i == scan_start {
            break;
        }
        i -= 1;
    }
    let eocd = eocd.ok_or(ZipError::NotAZip)?;
    let mut count = le(bytes, eocd + 10, 2)?;
    let mut cd_offset = le(bytes, eocd + 16, 4)?;
    // Zip64 (Windows/.NET writers emit it even for tiny 3MFs): the classic
    // fields hold 0xFFFF/0xFFFFFFFF and the real values live in the Zip64
    // EOCD record, found via the locator 20 bytes before the classic EOCD.
    if count == 0xFFFF || cd_offset == 0xFFFF_FFFF {
        let loc = eocd.checked_sub(20).ok_or(ZipError::Corrupt("zip64 locator"))?;
        if field(bytes, loc, 4)? != b"PK\x06\x07" {
            return Err(ZipError::Corrupt("zip64 locator"));
        }
        let rec = pos(bytes, le(bytes, loc + 8, 8)?, "zip64 record")?;
        if field(bytes, rec, 4)? != b"PK\x06\x06" {
            return Err(ZipError::Corrupt("zip64 record"));
        }
        count = le(bytes, rec + 32, 8)?;
        cd_offset = le(bytes, rec + 48, 8)?;
    }
    if count > MAX_ENTRIES as u64 {
        return Err(ZipError::TooLarge("entry count"));
    }

    let mut out = Vec::with_capacity(count as usize);
    let mut total = 0usize;
    let mut p = pos(bytes, cd_offset, "central directory")?;
    for _ in 0..count {
        if field(bytes, p, 46).map_err(|_| ZipError::Corrupt("central directory"))?[..4]
            != *b"PK\x01\x02"
        {
            return Err(ZipError::Corrupt("central directory"));
        }
        let method = le(bytes, p + 10, 2)?;
        let mut csize = le(bytes, p + 20, 4)?;
        let mut usize_ = le(bytes, p + 24, 4)?;
        let name_len = le(bytes, p + 28, 2)? as usize;
        let extra_len = le(bytes, p + 30, 2)? as usize;
        let comment_len = le(bytes, p + 32, 2)? as usize;
        let mut local_off = le(bytes, p + 42, 4)?;
        let name = String::from_utf8_lossy(field(bytes, p + 46, name_len)?).into_owned();
        let extra = field(bytes, p + 46 + name_len, extra_len)?;
        p += 46 + name_len + extra_len + comment_len;
        // Zip64 extended info (tag 0x0001): an 8-byte value for each of these
        // fields that overflowed to 0xFFFFFFFF, in this order.
        let mut x = 0;
        while x + 4 <= extra.len() {
            let (tag, sz) = (le(extra, x, 2)?, le(extra, x + 2, 2)? as usize);
            if tag == 1 {
                let mut q = x + 4;
                for v in [&mut usize_, &mut csize, &mut local_off] {
                    if *v == 0xFFFF_FFFF {
                        *v = le(extra, q, 8)?;
                        q += 8;
                    }
                }
            }
            x += 4 + sz;
        }

        if name.ends_with('/') {
            continue; // directory
        }
        // Local header: re-read name/extra lengths (extra often differs).
        let local_off = pos(bytes, local_off, "local header")?;
        if field(bytes, local_off, 30).map_err(|_| ZipError::Corrupt("local header"))?[..4]
            != *b"PK\x03\x04"
        {
            return Err(ZipError::Corrupt("local header"));
        }
        let lname = le(bytes, local_off + 26, 2)? as usize;
        let lextra = le(bytes, local_off + 28, 2)? as usize;
        let data_start = local_off + 30 + lname + lextra;
        let raw = usize::try_from(csize)
            .ok()
            .and_then(|c| field(bytes, data_start, c).ok())
            .ok_or(ZipError::Corrupt("entry data"))?;
        let usize_ = usize::try_from(usize_).unwrap_or(usize::MAX);
        let data = match method {
            0 => raw.to_vec(),
            8 => decompress_to_vec_with_limit(raw, MAX_ENTRY.min(usize_.max(1024)))
                .map_err(|_| ZipError::Corrupt("deflate stream"))?,
            _ => return Err(ZipError::Unsupported("compression method")),
        };
        total = total.saturating_add(data.len());
        if total > MAX_TOTAL {
            return Err(ZipError::TooLarge("total decompressed size"));
        }
        out.push((name, data));
    }
    Ok(out)
}

pub fn crc32(data: &[u8]) -> u32 {
    let mut table = [0u32; 256];
    for (i, t) in table.iter_mut().enumerate() {
        let mut c = i as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 { 0xEDB88320 ^ (c >> 1) } else { c >> 1 };
        }
        *t = c;
    }
    let mut crc = 0xFFFFFFFFu32;
    for &b in data {
        crc = table[((crc ^ b as u32) & 0xFF) as usize] ^ (crc >> 8);
    }
    crc ^ 0xFFFFFFFF
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One stored entry, Zip64-style as Windows/.NET writes it: classic CD
    /// sizes/offset = 0xFFFFFFFF with a 0x0001 extra, classic EOCD offset =
    /// 0xFFFFFFFF, real values in the Zip64 EOCD record + locator.
    fn zip64(name: &str, data: &[u8]) -> Vec<u8> {
        let mut z = Vec::new();
        let (u16le, u32le, u64le) = (
            |v: &mut Vec<u8>, x: u16| v.extend_from_slice(&x.to_le_bytes()),
            |v: &mut Vec<u8>, x: u32| v.extend_from_slice(&x.to_le_bytes()),
            |v: &mut Vec<u8>, x: u64| v.extend_from_slice(&x.to_le_bytes()),
        );
        z.extend_from_slice(b"PK\x03\x04");
        z.extend_from_slice(&[45, 0, 0, 0, 0, 0, 0, 0, 0, 0]); // ver, flags, method 0, time, date
        u32le(&mut z, crc32(data));
        u32le(&mut z, data.len() as u32);
        u32le(&mut z, data.len() as u32);
        u16le(&mut z, name.len() as u16);
        u16le(&mut z, 0);
        z.extend_from_slice(name.as_bytes());
        z.extend_from_slice(data);
        let cd = z.len();
        z.extend_from_slice(b"PK\x01\x02");
        z.extend_from_slice(&[45, 0, 45, 0, 0, 0, 0, 0, 0, 0, 0, 0]); // made/need ver, flags, method, time, date
        u32le(&mut z, crc32(data));
        u32le(&mut z, 0xFFFF_FFFF);
        u32le(&mut z, 0xFFFF_FFFF);
        u16le(&mut z, name.len() as u16);
        u16le(&mut z, 28); // extra
        z.extend_from_slice(&[0; 10]); // comment len, disk, int attr, ext attr
        u32le(&mut z, 0xFFFF_FFFF); // local header offset
        z.extend_from_slice(name.as_bytes());
        u16le(&mut z, 1);
        u16le(&mut z, 24);
        u64le(&mut z, data.len() as u64);
        u64le(&mut z, data.len() as u64);
        u64le(&mut z, 0);
        let cd_size = (z.len() - cd) as u64;
        let rec = z.len();
        z.extend_from_slice(b"PK\x06\x06");
        u64le(&mut z, 44);
        z.extend_from_slice(&[45, 0, 45, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        u64le(&mut z, 1);
        u64le(&mut z, 1);
        u64le(&mut z, cd_size);
        u64le(&mut z, cd as u64);
        z.extend_from_slice(b"PK\x06\x07");
        u32le(&mut z, 0);
        u64le(&mut z, rec as u64);
        u32le(&mut z, 1);
        z.extend_from_slice(b"PK\x05\x06");
        z.extend_from_slice(&[0, 0, 0, 0, 1, 0, 1, 0]);
        u32le(&mut z, cd_size as u32);
        u32le(&mut z, 0xFFFF_FFFF);
        u16le(&mut z, 0);
        z
    }

    #[test]
    fn reads_zip64_archive() {
        let z = zip64("3D/3dmodel.model", b"<model/>");
        let e = read_zip(&z).unwrap();
        assert_eq!(e.len(), 1);
        assert_eq!(e[0].0, "3D/3dmodel.model");
        assert_eq!(e[0].1, b"<model/>");
    }

    #[test]
    fn bogus_offsets_error_instead_of_panic() {
        let mut z = zip64("a", b"x");
        let n = z.len();
        z[n - 22 - 20..n - 22].fill(0); // wipe the Zip64 locator
        assert!(read_zip(&z).is_err());
    }
}
