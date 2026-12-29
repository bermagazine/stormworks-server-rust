//! Log lines: `2026-11-16 11:52:25.123Z INFO  message`.
//!
//! Timestamps are UTC so a log reads the same wherever the server runs. The
//! library parts of the server do not print; they return [`Entry`] values and
//! the binary writes them out, which keeps them testable.

use std::collections::HashMap;
use std::fmt;
use std::io::Write as _;
use std::sync::atomic::{AtomicU8, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    /// Something is wrong and needs attention.
    Error = 0,
    /// Unexpected but handled: refused clients, malformed packets.
    Warn = 1,
    /// Normal operation: start-up, players joining and leaving, status.
    Info = 2,
    /// Protocol detail: what each non-routine packet contained.
    Debug = 3,
}

impl fmt::Display for Level {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.pad(match self {
            Level::Error => "ERROR",
            Level::Warn => "WARN",
            Level::Info => "INFO",
            Level::Debug => "DEBUG",
        })
    }
}

/// One log line produced by the server's library code.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    pub level: Level,
    pub text: String,
}

/// Bytes of a line that are kept; of one of the protocol's detail, more.
const LONGEST: usize = 4000;
const LONGEST_DEBUG: usize = 32_000;

impl Entry {
    pub fn new(level: Level, text: impl Into<String>) -> Self {
        let mut text = text.into();
        let most = if level == Level::Debug { LONGEST_DEBUG } else { LONGEST };
        if text.len() > most {
            let whole = text.len();
            let end = (0..=most).rev().find(|&at| text.is_char_boundary(at)).unwrap_or(0);
            text.truncate(end);
            text.shrink_to_fit();
            text.push_str(&format!("... ({whole} bytes)"));
        }
        Entry { level, text }
    }
}

/// The beginning of a text a client chose, in quotes: at most `most`
/// characters of it, with nothing in it that could end the line.
pub fn brief(text: &[u8], most: usize) -> String {
    // No character is longer than four bytes.
    let head = &text[..text.len().min(most * 4)];
    let head = String::from_utf8_lossy(head);
    let end = head.char_indices().nth(most).map_or(head.len(), |(at, _)| at);
    if end == head.len() && head.len() >= text.len() {
        return format!("{head:?}");
    }
    format!("{:?}... ({} bytes)", &head[..end], text.len())
}

/// What a client may have written at once, and in a second: 200 ordinary
/// lines, then five a second. A line of the protocol's detail counts a tenth.
const AT_ONCE: u64 = 200 * LINE;
const A_SECOND: u64 = 5 * LINE;
const LINE: u64 = 1000;
/// How often a client whose lines are left out is told of, in milliseconds.
const TOLD_EVERY: u64 = 10_000;

/// Who speaks when the scripts of vehicles are what a line is about; no
/// account has this number.
pub const SCRIPTS: u64 = 0;

/// What one account's packets still may have written.
#[derive(Debug, Clone, Copy)]
struct Allowance {
    left: u64,
    at_ms: u64,
    /// Lines left out since the last time that was told, and when it was.
    withheld: u64,
    told_ms: u64,
}

impl Allowance {
    fn refill(&mut self, now_ms: u64) {
        let gained = now_ms.saturating_sub(self.at_ms).saturating_mul(A_SECOND / 1000);
        self.left = self.left.saturating_add(gained).min(AT_ONCE);
        self.at_ms = now_ms;
    }
}

/// The lines waiting to be written. Those written because of what a client
/// sent are limited, by account: a request costs a client a few bytes, and
/// a line costs the server memory and disk.
#[derive(Debug, Clone, Default)]
pub struct Lines {
    entries: Vec<Entry>,
    /// Whose packet is being handled.
    speaker: Option<u64>,
    allowances: HashMap<u64, Allowance>,
    now_ms: u64,
}

impl Lines {
    pub fn push(&mut self, entry: Entry) {
        if let Some(account) = self.speaker {
            let now_ms = self.now_ms;
            let new = Allowance { left: AT_ONCE, at_ms: now_ms, withheld: 0, told_ms: now_ms };
            let allowance = self.allowances.entry(account).or_insert(new);
            allowance.refill(now_ms);
            // By its length too: 200 bytes are a line.
            let cost = LINE + entry.text.len() as u64 * LINE / 200;
            let cost = if entry.level == Level::Debug { cost / 10 } else { cost };
            if allowance.left < cost {
                allowance.withheld += 1;
                return;
            }
            allowance.left -= cost;
        }
        self.entries.push(entry);
    }

    /// What follows is written because of a packet from `account`.
    pub fn speaks(&mut self, account: u64) {
        self.speaker = Some(account);
    }

    pub fn silent(&mut self) {
        self.speaker = None;
    }

    /// The time goes on: how many lines were left out is told, and who has
    /// all of its allowance back is forgotten.
    pub fn at(&mut self, now_ms: u64) {
        self.now_ms = now_ms;
        let entries = &mut self.entries;
        self.allowances.retain(|account, a| {
            a.refill(now_ms);
            if a.withheld > 0 && now_ms.saturating_sub(a.told_ms) >= TOLD_EVERY {
                let whose = if *account == SCRIPTS { "scripts".to_owned() } else { format!("account {account}") };
                let text = format!("{whose}: {} more line(s) left out", a.withheld);
                entries.push(Entry::new(Level::Warn, text));
                (a.withheld, a.told_ms) = (0, now_ms);
            }
            a.withheld > 0 || a.left < AT_ONCE
        });
    }

    pub fn extend(&mut self, entries: impl IntoIterator<Item = Entry>) {
        entries.into_iter().for_each(|entry| self.push(entry));
    }

    pub fn take(&mut self) -> Vec<Entry> {
        std::mem::take(&mut self.entries)
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.entries.len()
    }
}

static MAX_LEVEL: AtomicU8 = AtomicU8::new(Level::Info as u8);

/// Sets the most detailed level that is written.
pub fn set_max_level(level: Level) {
    MAX_LEVEL.store(level as u8, Ordering::Relaxed);
}

pub fn enabled(level: Level) -> bool {
    level as u8 <= MAX_LEVEL.load(Ordering::Relaxed)
}

/// Writes one line to stdout if `level` is enabled.
pub fn write(level: Level, text: fmt::Arguments<'_>) {
    if enabled(level) {
        // A full disk or a closed pipe costs the line, not the server
        // (`println!` panics).
        let _ = writeln!(std::io::stdout().lock(), "{} {level:<5} {text}", timestamp(SystemTime::now()));
    }
}

pub fn entry(e: &Entry) {
    write(e.level, format_args!("{}", e.text));
}

#[macro_export]
macro_rules! log_error { ($($t:tt)*) => { $crate::log::write($crate::log::Level::Error, format_args!($($t)*)) } }
#[macro_export]
macro_rules! log_warn { ($($t:tt)*) => { $crate::log::write($crate::log::Level::Warn, format_args!($($t)*)) } }
#[macro_export]
macro_rules! log_info { ($($t:tt)*) => { $crate::log::write($crate::log::Level::Info, format_args!($($t)*)) } }
#[macro_export]
macro_rules! log_debug { ($($t:tt)*) => { $crate::log::write($crate::log::Level::Debug, format_args!($($t)*)) } }

/// `YYYY-MM-DD HH:MM:SS.mmmZ` in UTC.
pub fn timestamp(t: SystemTime) -> String {
    let since_epoch = t.duration_since(UNIX_EPOCH).unwrap_or_default();
    let secs = since_epoch.as_secs();
    let (year, month, day) = civil_from_days((secs / 86_400) as i64);
    let rem = secs % 86_400;
    format!(
        "{year:04}-{month:02}-{day:02} {:02}:{:02}:{:02}.{:03}Z",
        rem / 3600,
        rem % 3600 / 60,
        rem % 60,
        since_epoch.subsec_millis()
    )
}

/// Days since 1970-01-01 to a proleptic Gregorian date (Howard Hinnant's
/// `civil_from_days`).
pub(crate) fn civil_from_days(days: i64) -> (i64, u32, u32) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let month = (if mp < 10 { mp + 3 } else { mp - 9 }) as u32;
    let year = yoe + era * 400 + i64::from(month <= 2);
    (year, month, day)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn at(secs: u64, millis: u32) -> String {
        timestamp(UNIX_EPOCH + Duration::new(secs, millis * 1_000_000))
    }

    #[test]
    fn timestamps_are_utc_calendar_dates() {
        assert_eq!(at(0, 0), "1970-01-01 00:00:00.000Z");
        assert_eq!(at(951_782_400, 5), "2000-02-29 00:00:00.005Z");
        assert_eq!(at(1_794_829_945, 123), "2026-11-16 11:52:25.123Z");
        assert_eq!(at(1_798_761_599, 999), "2026-12-31 23:59:59.999Z");
        assert_eq!(at(4_107_542_400, 0), "2100-03-01 00:00:00.000Z");
    }

    #[test]
    fn a_line_and_a_name_in_it_have_a_longest_length() {
        assert_eq!(brief(b"bob", 32), "\"bob\"");
        assert_eq!(brief("\u{416}".repeat(32).as_bytes(), 32), format!("\"{}\"", "\u{416}".repeat(32)));
        assert_eq!(brief(&[b'a'; 33], 32), format!("\"{}\"... (33 bytes)", "a".repeat(32)));
        assert_eq!(brief(b"a\nb", 32), "\"a\\nb\"");
        assert!(brief(&[0x7f; 8191], 32).len() < 300);
        assert!(brief(&[0xff; 8191], 32).ends_with("... (8191 bytes)"));
        assert_eq!(brief("\u{1f600}".repeat(33).as_bytes(), 32), format!("\"{}\"... (132 bytes)", "\u{1f600}".repeat(32)));
        let long = Entry::new(Level::Info, "\u{416}".repeat(100_000));
        assert!(long.text.len() < LONGEST + 40 && long.text.ends_with("... (200000 bytes)"), "{}", long.text.len());
        assert_eq!(Entry::new(Level::Info, "x".repeat(LONGEST)).text.len(), LONGEST);
    }

    #[test]
    fn what_a_client_can_have_written_is_limited_by_account() {
        let mut lines = Lines::default();
        let line = || Entry::new(Level::Info, "x");
        lines.at(1000);
        // The server's own lines are not.
        (0..1000).for_each(|_| lines.push(line()));
        assert_eq!(lines.take().len(), 1000);
        lines.speaks(1);
        (0..1000).for_each(|_| lines.push(line()));
        assert_eq!(lines.take().len(), 199);
        // Another client has its own allowance, spent faster by long lines.
        lines.speaks(2);
        (0..1000).for_each(|_| lines.push(Entry::new(Level::Info, "y".repeat(100_000))));
        assert_eq!(lines.take().len(), 9);
        lines.silent();
        // It comes back with time, and what was left out is told now and
        // then.
        for second in 2..=11 {
            lines.at(second * 1000);
            lines.speaks(1);
            (0..1000).for_each(|_| lines.push(line()));
            lines.silent();
        }
        let texts: Vec<String> = lines.take().into_iter().map(|e| e.text).collect();
        assert_eq!(texts.iter().filter(|t| *t == "x").count(), 49, "{texts:?}");
        let told: Vec<&String> = texts.iter().filter(|t| *t != "x").collect();
        assert_eq!(told.len(), 2, "{told:?}");
        assert!(told.iter().any(|t| *t == "account 2: 991 more line(s) left out"), "{told:?}");
        // Who sends nothing more is forgotten.
        lines.at(100_000);
        assert!(lines.allowances.is_empty());
        assert_eq!(lines.take().len(), 1);
    }

    #[test]
    fn levels_order_and_pad() {
        assert!(Level::Error < Level::Warn && Level::Info < Level::Debug);
        assert_eq!(format!("{:<5}|", Level::Info), "INFO |");
        assert_eq!(format!("{:<5}|", Level::Debug), "DEBUG|");
    }
}
