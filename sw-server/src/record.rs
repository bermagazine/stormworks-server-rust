//! Recording what clients send.
//!
//! The layouts of most client requests are known only from reading the
//! original's code. A recording of what a real game client sends while it is
//! in the world is the evidence to check them against, the way a recording of
//! the original server was for the events.
//!
//! One JSON object per line, in the format of `tools/capture_original.py`:
//! `n`, `t` (seconds since the server started), `dir` (always `"c2s"`),
//! `peer`, `len`, `hex`.
//!
//! Two kinds of packet are not written out:
//! * handshakes, because they carry the player's Steam auth ticket: only
//!   their length is noted;
//! * packets holding nothing but an empty request list, which a client sends
//!   every frame: they are counted, and the count goes into the next line as
//!   `idle`.

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

pub struct Recorder {
    out: BufWriter<File>,
    lines: u64,
    /// Empty-request packets seen since the last line.
    idle: u64,
}

/// `{count 1, id 3, peer, 0 requests}`: what a client with nothing to say
/// sends every frame.
fn is_idle(data: &[u8]) -> bool {
    data.len() == 14 && data[..8] == [1, 0, 0, 0, 3, 0, 0, 0] && data[10..] == [0, 0, 0, 0]
}

/// A packet with a `c2s_handshake` anywhere in it.
fn is_handshake(data: &[u8]) -> bool {
    sw_proto::decode(data).messages.iter().any(|m| matches!(m, sw_proto::Message::Handshake(_)))
}

impl Recorder {
    pub fn create(path: &Path) -> io::Result<Recorder> {
        Ok(Recorder { out: BufWriter::new(File::create(path)?), lines: 0, idle: 0 })
    }

    /// Lines written so far.
    pub fn lines(&self) -> u64 {
        self.lines
    }

    /// Notes one packet received from `peer`. Errors are returned once and
    /// leave the recorder usable; the caller decides whether to go on.
    pub fn client_packet(&mut self, now_ms: u64, peer: u16, data: &[u8]) -> io::Result<()> {
        if is_idle(data) {
            self.idle += 1;
            return Ok(());
        }
        let (hex, note) = if is_handshake(data) {
            (String::new(), ", \"note\": \"handshake, content not recorded\"")
        } else {
            (data.iter().map(|b| format!("{b:02x}")).collect(), "")
        };
        writeln!(
            self.out,
            "{{\"n\": {}, \"t\": {:.3}, \"dir\": \"c2s\", \"peer\": {peer}, \"idle\": {}, \"len\": {}, \"hex\": \"{hex}\"{note}}}",
            self.lines,
            now_ms as f64 / 1000.0,
            self.idle,
            data.len(),
        )?;
        self.lines += 1;
        self.idle = 0;
        Ok(())
    }

    /// Hands what is buffered to the file. Called once a tick, so a recording
    /// is complete up to the last tick even if the server is killed.
    pub fn flush(&mut self) -> io::Result<()> {
        self.out.flush()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packets_are_written_as_lines_without_tickets_or_idle_frames() {
        let path = std::env::temp_dir().join(format!("sw-record-test-{}.jsonl", std::process::id()));
        let mut r = Recorder::create(&path).unwrap();
        let idle = [1, 0, 0, 0, 3, 0, 0, 0, 7, 0, 0, 0, 0, 0];
        // "Loaded", then a handshake whose first field starts with these bytes.
        let handshake = [2, 0, 0, 0, 2, 0, 0, 0, 1, 0, 0, 0, 0xDE, 0xAD, 0xBE, 0xEF];
        let asks = [1, 0, 0, 0, 3, 0, 0, 0, 7, 0, 1, 0, 0, 0, 46, 0, 0, 0];
        r.client_packet(1_000, 7, &handshake).unwrap();
        r.client_packet(2_000, 7, &idle).unwrap();
        r.client_packet(2_016, 7, &idle).unwrap();
        r.client_packet(2_032, 7, &asks).unwrap();
        r.flush().unwrap();
        assert_eq!(r.lines(), 2);
        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert_eq!(
            text.lines().collect::<Vec<_>>(),
            [
                "{\"n\": 0, \"t\": 1.000, \"dir\": \"c2s\", \"peer\": 7, \"idle\": 0, \"len\": 16, \"hex\": \"\", \
                 \"note\": \"handshake, content not recorded\"}",
                "{\"n\": 1, \"t\": 2.032, \"dir\": \"c2s\", \"peer\": 7, \"idle\": 2, \"len\": 18, \
                 \"hex\": \"01000000030000000700010000002e000000\"}",
            ]
        );
        assert!(!text.contains("deadbeef"), "the handshake's content stays out of the file");
    }
}
