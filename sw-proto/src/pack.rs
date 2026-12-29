//! The container bulky data travels in.
//!
//! A vehicle's definition, the files of its component mods and its physics
//! state are packed before they go into a message or an event
//! (`sub_14014E2D0`, unpacked by `sub_14014E400`):
//!
//! ```text
//! u32  raw_len      length of the data when unpacked
//! ...  zlib stream  RFC 1950: two bytes of header, deflate data, Adler-32
//! ```
//!
//! The original uses miniz for both directions and accepts a stream of any
//! compression level; it packs with the compressor flags 0x7080 (zlib
//! header, Adler-32, greedy parsing, 128 probes: `sub_1400D06B0` ->
//! `tdefl_init`, `sub_1400D4FE0(.., 28800)`), and its streams start with
//! `78 01`. `raw_len` has to be exact:
//! the original allocates that much before it looks at the stream, drops the
//! result if the stream yields more, and keeps an uninitialised tail if it
//! yields less.

use miniz_oxide::deflate::core::deflate_flags::{TDEFL_COMPUTE_ADLER32, TDEFL_GREEDY_PARSING_FLAG, TDEFL_WRITE_ZLIB_HEADER};
use miniz_oxide::deflate::core::{compress_to_output, CompressorOxide, TDEFLFlush, TDEFLStatus};
use miniz_oxide::inflate::decompress_to_vec_zlib_with_limit;

/// The largest unpacked size taken from a peer. The original has no limit;
/// the largest vehicle that comes with the game, an oil rig of ten thousand
/// components, is 1.4 MB as text.
pub const MAX_UNPACKED: usize = 16 << 20;

/// The original's compressor flags, 0x7080: 128 probes, greedy parsing, a
/// zlib header and its Adler-32 (`sub_1400D06B0`). A vehicle's text packs
/// to some two thirds of what the fastest setting (one probe) makes of it:
/// 7.27 MB of a recorded ferry's definition went out as 359 KB, where one
/// probe makes 488 KB - on a link of 256 KB/s half a second more of
/// everything else waiting behind it.
const FLAGS: u32 = TDEFL_WRITE_ZLIB_HEADER | TDEFL_COMPUTE_ADLER32 | TDEFL_GREEDY_PARSING_FLAG | 128;

/// Packs `data`.
pub fn pack(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(4 + data.len() / 8 + 64);
    out.extend((data.len() as u32).to_le_bytes());
    let mut compressor = CompressorOxide::new(FLAGS);
    let (status, _) = compress_to_output(&mut compressor, data, TDEFLFlush::Finish, |chunk| {
        out.extend_from_slice(chunk);
        true
    });
    assert_eq!(status, TDEFLStatus::Done, "the compressor takes all of its input at once");
    // The original's miniz writes `78 01` whatever its settings; this one
    // tells its level in the header's second byte (`78 5E`), which nobody
    // reads. Both are valid headers.
    out[5] = 0x01;
    out
}

/// Unpacks what [`pack`] or the original made. `None` when the block is too
/// short to hold a length, the stream is damaged, or what it yields is not
/// exactly as long as the block says - or longer than [`MAX_UNPACKED`].
pub fn unpack(block: &[u8]) -> Option<Vec<u8>> {
    unpack_up_to(block, MAX_UNPACKED)
}

/// The same of a block this server made itself, as those of its save:
/// [`pack`] has no limit either.
pub fn unpack_own(block: &[u8]) -> Option<Vec<u8>> {
    unpack_up_to(block, u32::MAX as usize)
}

fn unpack_up_to(block: &[u8], most: usize) -> Option<Vec<u8>> {
    let (len, stream) = block.split_first_chunk::<4>()?;
    let len = u32::from_le_bytes(*len) as usize;
    if len > most {
        return None;
    }
    let data = decompress_to_vec_zlib_with_limit(stream, len).ok()?;
    (data.len() == len).then_some(data)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_is_packed_unpacks_to_the_same() {
        let text = b"<?xml version=\"1.0\" encoding=\"UTF-8\"?><vehicle data_version=\"3\"><bodies/></vehicle>".repeat(40);
        let block = pack(&text);
        assert_eq!(block[..4], (text.len() as u32).to_le_bytes());
        assert_eq!(block[4..6], [0x78, 0x01], "a zlib header as the original's follows the length");
        assert!(block.len() < text.len() / 4, "and the text is compressed: {} of {}", block.len(), text.len());
        assert_eq!(unpack(&block).as_deref(), Some(&text[..]));
        // Nothing packs to a length and an empty stream.
        assert_eq!(unpack(&pack(b"")).as_deref(), Some(&b""[..]));
    }

    /// The original's setting (128 probes, greedy) against the fastest
    /// (one probe) on text like a vehicle's: clearly smaller.
    #[test]
    fn it_packs_as_tightly_as_the_original() {
        let mut text = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>
<vehicle data_version=\"3\">
	<bodies>
		<body unique_id=\"1\">
			<components>
");
        for i in 0..20_000u32 {
            let colour = ["AFAFAF", "948A87", "CED4AF", "FF7F27"][(i * 7 % 4) as usize];
            text += &format!("				<c d=\"{}\">
					<o r=\"1,0,0,0,1,0,0,0,1\" bc=\"{colour}\" sc=\"6,{colour},AFAFAF\">
						<vp x=\"{}\" y=\"{}\" z=\"{}\"/>
					</o>
				</c>
", ["01_block", "02_slope", "pipe_fluid"][(i % 3) as usize], i % 17, i / 17 % 9, i as i32 / 153 - 60);
        }
        let ours = pack(text.as_bytes());
        let fastest = miniz_oxide::deflate::compress_to_vec_zlib(text.as_bytes(), 1).len() + 4;
        assert!(ours.len() * 10 < fastest * 9, "{} against {fastest}", ours.len());
        assert_eq!(unpack(&ours).as_deref(), Some(text.as_bytes()));
    }

    #[test]
    fn a_stream_as_the_original_writes_it_unpacks() {
        // "hello hello hello" from another zlib at its fastest level, which
        // writes the header the original's streams have.
        let stream = [0x78, 0x01, 0xcb, 0x48, 0xcd, 0xc9, 0xc9, 0x57, 0xc8, 0x40, 0x90, 0x00, 0x3a, 0x2e, 0x06, 0x7d];
        let block = [&17u32.to_le_bytes()[..], &stream].concat();
        assert_eq!(unpack(&block).as_deref(), Some(&b"hello hello hello"[..]));
    }

    #[test]
    fn blocks_that_do_not_keep_their_word_are_refused() {
        let block = pack(b"twelve bytes");
        // Too short for a length; a damaged stream; a cut one.
        assert_eq!(unpack(&block[..3]), None);
        let mut damaged = block.clone();
        *damaged.last_mut().unwrap() ^= 0xFF;
        assert_eq!(unpack(&damaged), None);
        assert_eq!(unpack(&block[..block.len() - 3]), None);
        // The length says more, or less, than the stream yields.
        let mut longer = block.clone();
        longer[0] += 1;
        assert_eq!(unpack(&longer), None);
        let mut shorter = block.clone();
        shorter[0] -= 1;
        assert_eq!(unpack(&shorter), None);
        // A length nobody should be made to allocate.
        let mut huge = block;
        huge[..4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert_eq!(unpack(&huge), None);
    }
}
