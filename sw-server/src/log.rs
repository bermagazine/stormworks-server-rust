//! Log lines: `2026-11-16 11:52:25.123Z INFO  message`.
//!
//! Timestamps are UTC so a log reads the same wherever the server runs. The
//! library parts of the server do not print; they return [`Entry`] values and
//! the binary writes them out, which keeps them testable.

use std::fmt;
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

impl Entry {
    pub fn new(level: Level, text: impl Into<String>) -> Self {
        Entry { level, text: text.into() }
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
        println!("{} {level:<5} {text}", timestamp(SystemTime::now()));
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
    fn levels_order_and_pad() {
        assert!(Level::Error < Level::Warn && Level::Info < Level::Debug);
        assert_eq!(format!("{:<5}|", Level::Info), "INFO |");
        assert_eq!(format!("{:<5}|", Level::Debug), "DEBUG|");
    }
}
