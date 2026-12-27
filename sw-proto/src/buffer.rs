//! Wire primitives.
//!
//! The original serializes through one bidirectional buffer object
//! `{ cursor @+8, remaining: u32 @+16, is_writing: u8 @+20 }`; every message
//! has a single virtual `serialize(msg, buf)` that reads or writes depending on
//! `is_writing`. All integers are little-endian and unaligned.
//!
//! Reading in the original is *lenient*: a field is consumed only when enough
//! bytes remain, otherwise the destination keeps its default and parsing goes
//! on. [`Reader`] reproduces that and additionally raises [`Reader::truncated`]
//! so callers can reject short packets instead of acting on defaults.

/// Longest string the original reader accepts (`(u16)(len - 1) <= 0x1FFF` in
/// `sub_1400DA960`). Longer or empty lengths leave the string empty and consume
/// nothing after the length prefix.
pub const MAX_STRING_LEN: usize = 0x2000;

/// Largest element count accepted by the original's counted lists
/// (`(u16)(count - 1) <= 0x7FFF`).
pub const MAX_LIST_LEN: usize = 0x8000;

#[derive(Debug, Clone)]
pub struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
    truncated: bool,
}

impl<'a> Reader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Reader { data, pos: 0, truncated: false }
    }

    #[inline]
    pub fn remaining(&self) -> usize {
        self.data.len() - self.pos
    }

    /// True once any field could not be read in full.
    #[inline]
    pub fn truncated(&self) -> bool {
        self.truncated
    }

    /// Bytes consumed so far.
    #[inline]
    pub fn position(&self) -> usize {
        self.pos
    }

    /// The bytes between two positions of this reader.
    pub fn slice(&self, from: usize, to: usize) -> &'a [u8] {
        &self.data[from..to]
    }

    /// Everything not consumed yet; marks the reader as fully consumed.
    pub fn take_rest(&mut self) -> &'a [u8] {
        let rest = &self.data[self.pos..];
        self.pos = self.data.len();
        rest
    }

    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        if self.remaining() >= n {
            let s = &self.data[self.pos..self.pos + n];
            self.pos += n;
            Some(s)
        } else {
            self.truncated = true;
            None
        }
    }

    fn array<const N: usize>(&mut self) -> Option<[u8; N]> {
        self.take(N).map(|s| {
            let mut a = [0u8; N];
            a.copy_from_slice(s);
            a
        })
    }

    /// Steps over `n` bytes. Like any other read, it consumes nothing and
    /// flags the reader when they are not all there.
    pub fn skip(&mut self, n: usize) {
        let _ = self.take(n);
    }

    pub fn u8(&mut self) -> Option<u8> {
        self.array::<1>().map(|a| a[0])
    }

    pub fn u16(&mut self) -> Option<u16> {
        self.array().map(u16::from_le_bytes)
    }

    pub fn u32(&mut self) -> Option<u32> {
        self.array().map(u32::from_le_bytes)
    }

    pub fn u64(&mut self) -> Option<u64> {
        self.array().map(u64::from_le_bytes)
    }

    pub fn i32(&mut self) -> Option<i32> {
        self.array().map(i32::from_le_bytes)
    }

    pub fn f32(&mut self) -> Option<f32> {
        self.array().map(f32::from_le_bytes)
    }

    pub fn f64(&mut self) -> Option<f64> {
        self.array().map(f64::from_le_bytes)
    }

    /// Two `i32`s the original copies as one 8-byte block.
    pub fn i32_pair(&mut self) -> Option<[i32; 2]> {
        self.array::<8>().map(|b| {
            [i32::from_le_bytes(b[..4].try_into().unwrap()), i32::from_le_bytes(b[4..].try_into().unwrap())]
        })
    }

    /// Two `f32`s the original copies as one 8-byte block.
    pub fn f32_pair(&mut self) -> Option<[f32; 2]> {
        self.array::<8>().map(|b| {
            [f32::from_le_bytes(b[..4].try_into().unwrap()), f32::from_le_bytes(b[4..].try_into().unwrap())]
        })
    }

    /// Three `f32`s copied as one 12-byte block.
    pub fn vec3f(&mut self) -> Option<[f32; 3]> {
        self.array::<12>().map(|b| std::array::from_fn(|i| f32::from_le_bytes(b[i * 4..i * 4 + 4].try_into().unwrap())))
    }

    /// Four `f32`s copied as one 16-byte block: a quaternion x, y, z, w.
    pub fn quat(&mut self) -> Option<[f32; 4]> {
        self.array::<16>().map(|b| std::array::from_fn(|i| f32::from_le_bytes(b[i * 4..i * 4 + 4].try_into().unwrap())))
    }

    /// Three `f64`s copied as one 24-byte block.
    pub fn vec3d(&mut self) -> Option<[f64; 3]> {
        self.array::<24>().map(|b| std::array::from_fn(|i| f64::from_le_bytes(b[i * 8..i * 8 + 8].try_into().unwrap())))
    }

    /// Bools travel as one byte; the original stores `byte == 1`.
    pub fn bool(&mut self) -> Option<bool> {
        self.u8().map(|b| b == 1)
    }

    pub fn bytes<const N: usize>(&mut self) -> Option<[u8; N]> {
        self.array()
    }

    /// `u16 len` + `len` raw bytes, no terminator (`sub_1400DA960`).
    ///
    /// Deviation from the original: when the payload is cut short the original
    /// repeats the last byte it managed to read; here the string is cut and the
    /// reader is flagged truncated.
    pub fn string(&mut self) -> Vec<u8> {
        let Some(len) = self.u16() else { return Vec::new() };
        let len = len as usize;
        if len == 0 || len > MAX_STRING_LEN {
            return Vec::new();
        }
        let avail = len.min(self.remaining());
        if avail < len {
            self.truncated = true;
        }
        let s = self.data[self.pos..self.pos + avail].to_vec();
        self.pos += avail;
        s
    }

    /// `u32 len` + `len` raw bytes (`sub_1400DAEE0`).
    ///
    /// Deviation from the original: it allocates `len` bytes before checking
    /// that the payload is present. Here an oversized length yields an empty
    /// blob and flags the reader, so a peer cannot make us allocate from a
    /// length field alone.
    pub fn blob(&mut self) -> Vec<u8> {
        let Some(len) = self.u32() else { return Vec::new() };
        let len = len as usize;
        match self.take(len) {
            Some(s) => s.to_vec(),
            None => Vec::new(),
        }
    }

    /// `u16 count` header of a counted list; out-of-range counts read as empty.
    pub fn list_len(&mut self) -> usize {
        match self.u16() {
            Some(n) if (1..=MAX_LIST_LEN).contains(&(n as usize)) => n as usize,
            _ => 0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EncodeError {
    /// A string longer than the peer's reader accepts ([`MAX_STRING_LEN`]);
    /// sending it would desynchronize the rest of the packet.
    StringTooLong(usize),
    /// A counted list longer than [`MAX_LIST_LEN`].
    ListTooLong(usize),
    /// A blob or pool whose size does not fit its `u32` prefix.
    TooLarge(usize),
}

impl std::fmt::Display for EncodeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            EncodeError::StringTooLong(n) => write!(f, "string of {n} bytes exceeds {MAX_STRING_LEN}"),
            EncodeError::ListTooLong(n) => write!(f, "list of {n} items exceeds {MAX_LIST_LEN}"),
            EncodeError::TooLarge(n) => write!(f, "{n} bytes/items does not fit a u32 prefix"),
        }
    }
}

impl std::error::Error for EncodeError {}

/// Growable write buffer. The original writes into a fixed buffer and silently
/// skips fields that do not fit; a `Vec` never runs out, so nothing is skipped.
#[derive(Debug, Default)]
pub struct Writer {
    out: Vec<u8>,
}

impl Writer {
    pub fn new() -> Self {
        Writer::default()
    }

    pub fn into_bytes(self) -> Vec<u8> {
        self.out
    }

    pub fn len(&self) -> usize {
        self.out.len()
    }

    pub fn is_empty(&self) -> bool {
        self.out.is_empty()
    }

    pub fn u8(&mut self, v: u8) {
        self.out.push(v);
    }

    pub fn u16(&mut self, v: u16) {
        self.out.extend_from_slice(&v.to_le_bytes());
    }

    pub fn u32(&mut self, v: u32) {
        self.out.extend_from_slice(&v.to_le_bytes());
    }

    pub fn u64(&mut self, v: u64) {
        self.out.extend_from_slice(&v.to_le_bytes());
    }

    pub fn i32(&mut self, v: i32) {
        self.out.extend_from_slice(&v.to_le_bytes());
    }

    pub fn f32(&mut self, v: f32) {
        self.out.extend_from_slice(&v.to_le_bytes());
    }

    pub fn f64(&mut self, v: f64) {
        self.out.extend_from_slice(&v.to_le_bytes());
    }

    pub fn vec3f(&mut self, v: [f32; 3]) {
        v.into_iter().for_each(|c| self.f32(c));
    }

    pub fn vec3d(&mut self, v: [f64; 3]) {
        v.into_iter().for_each(|c| self.f64(c));
    }

    pub fn quat(&mut self, v: [f32; 4]) {
        v.into_iter().for_each(|c| self.f32(c));
    }

    pub fn bool(&mut self, v: bool) {
        self.out.push(v as u8);
    }

    pub fn raw(&mut self, v: &[u8]) {
        self.out.extend_from_slice(v);
    }

    pub fn string(&mut self, s: &[u8]) -> Result<(), EncodeError> {
        if s.len() > MAX_STRING_LEN {
            return Err(EncodeError::StringTooLong(s.len()));
        }
        self.u16(s.len() as u16);
        self.raw(s);
        Ok(())
    }

    pub fn blob(&mut self, b: &[u8]) -> Result<(), EncodeError> {
        let len = u32::try_from(b.len()).map_err(|_| EncodeError::TooLarge(b.len()))?;
        self.u32(len);
        self.raw(b);
        Ok(())
    }

    pub fn list_len(&mut self, n: usize) -> Result<(), EncodeError> {
        if n > MAX_LIST_LEN {
            return Err(EncodeError::ListTooLong(n));
        }
        self.u16(n as u16);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn primitives_are_little_endian() {
        let mut w = Writer::new();
        w.u16(0x1234);
        w.u32(0xAABBCCDD);
        w.bool(true);
        assert_eq!(w.into_bytes(), [0x34, 0x12, 0xDD, 0xCC, 0xBB, 0xAA, 0x01]);
    }

    #[test]
    fn short_read_keeps_default_and_flags() {
        let mut r = Reader::new(&[1, 2, 3]);
        assert_eq!(r.u32(), None);
        assert!(r.truncated());
        // Nothing was consumed by the failed read, as in the original.
        assert_eq!(r.remaining(), 3);
        assert_eq!(r.u16(), Some(0x0201));
    }

    #[test]
    fn string_has_u16_prefix_and_no_terminator() {
        let mut w = Writer::new();
        w.string(b"abc").unwrap();
        let bytes = w.into_bytes();
        assert_eq!(bytes, [3, 0, b'a', b'b', b'c']);
        let mut r = Reader::new(&bytes);
        assert_eq!(r.string(), b"abc");
        assert_eq!(r.remaining(), 0);
        assert!(!r.truncated());
    }

    #[test]
    fn oversized_string_length_consumes_only_the_prefix() {
        // len = 0x2001: rejected by the reader, payload left in the stream.
        let bytes = [0x01, 0x20, 0xAA, 0xBB];
        let mut r = Reader::new(&bytes);
        assert!(r.string().is_empty());
        assert_eq!(r.remaining(), 2);
        assert!(Writer::new().string(&vec![0; MAX_STRING_LEN + 1]).is_err());
        assert!(Writer::new().string(&vec![0; MAX_STRING_LEN]).is_ok());
    }

    #[test]
    fn blob_with_lying_length_does_not_allocate() {
        let bytes = [0xFF, 0xFF, 0xFF, 0xFF, 1, 2];
        let mut r = Reader::new(&bytes);
        assert!(r.blob().is_empty());
        assert!(r.truncated());
    }

    #[test]
    fn bool_is_true_only_for_one() {
        let mut r = Reader::new(&[0, 1, 2]);
        assert_eq!(r.bool(), Some(false));
        assert_eq!(r.bool(), Some(true));
        assert_eq!(r.bool(), Some(false));
    }
}
