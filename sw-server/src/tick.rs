//! The original's tick pacing and the tick rate it reports.
//!
//! The original's logic thread (`c_application_state_game::update_thread`,
//! vtable 0x1409394D8) calls `sub_1406912A0` in a loop with no other wait
//! (`sub_1400CFC50`). One iteration, the same in 1.15.26 and 1.15.27:
//!
//! ```text
//! start = clock_ms()                                   // sub_1400C8020, u32 ms
//! sub_140692E80:
//!     now    = clock_ms()
//!     period = 1000 / max(1, dword game+840168)        // 60 on the server: 16
//!     last   = max(dword game+840336, now - 2 * period) // unsigned compare (0x1406930D6)
//!     if now - last > period:                          // unsigned, strict (0x1406930E6)
//!         sub_1406AC6E0()                              // the net tick
//!         last += period
//!         dword game+840548 = tick rate (see TickRate)
//! while clock_ms() - start < 16: spin                  // literal 0x10 (0x140691388)
//! ```
//!
//! So a tick starts at most once per iteration and never less than 16 ms after
//! the previous iteration began: 62.5 ticks a second while ticks are short.
//! `last` trails the clock by at most two periods, so a long tick or a stall
//! is made up by one tick at most and the rest of the lost time is dropped.
//! The recordings of the original agree: 16 ticks take 256 ms whenever no
//! hitch falls into them, 15 / 16 / 17 ms between ticks, a hitch of ~57 ms is
//! followed by one tick 1 ms later, and nothing faster.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

/// `dword game+840168`: the tick rate the server is set to (60). Only a
/// client overwrites it, from event 5 (case 5 of `sub_1406A1D40`).
pub const RATE: u32 = 60;

/// `1000 / RATE` in integer arithmetic (0x140693089).
pub const PERIOD_MS: u32 = 1000 / RATE;

/// How long one iteration of the logic thread lasts at least: the literal
/// 0x10 of `sub_1406912A0`'s wait, independent of the rate.
pub const ITERATION_MS: u32 = 16;

/// The gate of `sub_140692E80`.
#[derive(Debug, Default, Clone)]
pub struct Pace {
    /// `dword game+840336`, 0 at start (constructor `sub_1406B1AC0`).
    last: u32,
}

impl Pace {
    pub fn new() -> Self {
        Pace::default()
    }

    /// Whether a tick runs in the iteration that read the clock as `now`.
    /// When it does, call [`Pace::ticked`] after it.
    pub fn due(&mut self, now: u32) -> bool {
        let floor = now.wrapping_sub(2 * PERIOD_MS);
        self.last = if self.last > floor { self.last } else { floor };
        now.wrapping_sub(self.last) > PERIOD_MS
    }

    /// After the tick: `last += period` (0x1406930FF).
    pub fn ticked(&mut self) {
        self.last = self.last.wrapping_add(PERIOD_MS);
    }
}

/// `sub_1400C8020`: whole milliseconds on a monotonic clock, as a wrapping
/// u32 (the original truncates `QueryPerformanceCounter` nanoseconds / 10^6
/// to 32 bits and subtracts its first reading).
#[derive(Debug, Clone, Copy)]
pub struct MsClock {
    base: Instant,
}

impl MsClock {
    pub fn new(base: Instant) -> Self {
        MsClock { base }
    }

    pub fn now(&self) -> u32 {
        self.base.elapsed().as_millis() as u32
    }

    /// The end of an iteration: returns once [`MsClock::now`] reads at least
    /// `start + ms`. The original spins; this sleeps to that millisecond's
    /// boundary, which the clock then reads as the same value.
    pub fn wait_from(&self, start: u32, ms: u32) {
        loop {
            let elapsed = self.base.elapsed();
            let passed = (elapsed.as_millis() as u32).wrapping_sub(start);
            if passed >= ms {
                return;
            }
            let target = Duration::from_millis(elapsed.as_millis() as u64 + u64::from(ms - passed));
            std::thread::sleep(target.saturating_sub(elapsed));
        }
    }
}

/// The TPS the server list shows: how many passes the main loop made in the
/// last full second (`sub_14070A520` of v1.15.33: a count, kept and begun
/// anew once 1000 ms have gone by). 0 for the first second.
#[derive(Debug, Clone, Default)]
pub struct Passes {
    since: Option<u32>,
    count: u32,
    last: u32,
}

impl Passes {
    /// One pass of the loop, at `now` milliseconds.
    pub fn pass(&mut self, now: u32) {
        self.count += 1;
        let since = *self.since.get_or_insert(now);
        if now.wrapping_sub(since) >= 1000 {
            (self.last, self.count, self.since) = (self.count, 0, Some(now));
        }
    }

    pub fn last_second(&self) -> u32 {
        self.last
    }
}

/// How many tick times the tick rate is measured over: the ring is cut back
/// to this many entries (`> 0xB4`, `sub_1406A1D40`).
const RATE_STAMPS: usize = 180;

/// The tick rate the original reports in event 5 (`dword game+840548`).
///
/// Every net tick the server's own peer receives its looped-back update
/// (`sub_1406A1D40`, called from the net tick at 0x1406ACCE9) and appends the
/// clock to a ring of 16-byte entries at `game+840096` (time +0, tick +8),
/// keeping the last 180. After each net tick `sub_140692E80` sets the rate to
/// `cvttss2si(1000.0f / ((f32)(newest - oldest) / (f32)(count - 1)))`
/// (0x140693106..0x1406931E1); it starts at 60. Checked against the
/// recordings: estimated from the captures' own arrival times over 176 ticks,
/// it equals the recorded value in 85..90 % of the events and is off by one
/// in the rest (capture timing), where a 16-tick window misses by up to 6.
/// Starts at 60 (`sub_1406B1AC0`).
#[derive(Debug, Clone)]
pub struct TickRate {
    stamps: VecDeque<u32>,
    rate: u32,
}

impl Default for TickRate {
    fn default() -> Self {
        TickRate { stamps: VecDeque::with_capacity(RATE_STAMPS + 1), rate: RATE }
    }
}

impl TickRate {
    /// The clock at this tick's update.
    pub fn stamp(&mut self, now: u32) {
        self.stamps.push_back(now);
        while self.stamps.len() > RATE_STAMPS {
            self.stamps.pop_front();
        }
    }

    /// After the tick: the rate the next ticks report.
    pub fn update(&mut self) {
        let n = self.stamps.len();
        if n <= 1 {
            return;
        }
        let span = self.stamps[n - 1].wrapping_sub(self.stamps[0]);
        let mean = span as f32 / (n - 1) as f32;
        let rate = 1000.0f32 / mean;
        // cvttss2si into a 64-bit register, of which the low dword is kept:
        // out of range (a span of 0 gives infinity) reads as 0.
        self.rate = if rate.is_finite() && rate.abs() < 9.2e18 { rate as i64 as u32 } else { 0 };
    }

    pub fn rate(&self) -> u32 {
        self.rate
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The logic thread of `sub_1406912A0` against a clock in microseconds:
    /// `work[k]` is how long tick `k` takes, `stall[k]` how long the
    /// iteration that runs it waits between reading the clock and the tick
    /// (the original's lock at `game+840176`; 0 in the port). Returns when
    /// each tick began, in microseconds.
    fn run(work: &[u64], stall: &[u64]) -> Vec<u64> {
        let mut pace = Pace::new();
        // The clock starts a few seconds in and between two milliseconds.
        let mut t: u64 = 5_000_300;
        let mut starts = Vec::new();
        while starts.len() < work.len() {
            let start = (t / 1000) as u32;
            if pace.due(start) {
                let k = starts.len();
                t += stall.get(k).copied().unwrap_or(0);
                starts.push(t);
                t += work[k];
                pace.ticked();
            }
            // Wait until the clock reads start + 16; the next iteration reads
            // it a few microseconds later.
            if ((t / 1000) as u32).wrapping_sub(start) < ITERATION_MS {
                t = u64::from(start + ITERATION_MS) * 1000 + 5;
            }
        }
        starts
    }

    /// `delta_ms` of each tick's update, as the net tick measures it.
    fn deltas(starts: &[u64]) -> Vec<u32> {
        starts.windows(2).map(|w| ((w[1] / 1000) as u32 - (w[0] / 1000) as u32).min(100)).collect()
    }

    #[test]
    fn the_server_list_is_told_the_passes_of_the_last_second() {
        let mut passes = Passes::default();
        (0..62).for_each(|k| passes.pass(k * 16));
        assert_eq!(passes.last_second(), 0, "not a second yet");
        (62..200).for_each(|k| passes.pass(k * 16));
        assert_eq!(passes.last_second(), 63, "every 16 ms: the 63rd is the first past 1000 ms");
        // A server that needs 50 ms a pass.
        (0..60).for_each(|k| passes.pass(3200 + k * 50));
        assert_eq!(passes.last_second(), 20);
    }

    #[test]
    fn six_hundred_short_ticks_come_every_16_ms() {
        let starts = run(&[2_000; 600], &[]);
        assert_eq!(deltas(&starts), vec![16; 599]);
        // 62.5 ticks a second: 600 ticks in 9.6 s, as the original's
        // recordings show between hitches (16 ticks in 256 ms).
        assert_eq!(starts[599] / 1000 - starts[0] / 1000, 599 * 16);
        let mut rate = TickRate::default();
        assert_eq!(rate.rate(), 60);
        for &s in &starts {
            rate.stamp((s / 1000) as u32);
            rate.update();
        }
        assert_eq!(rate.rate(), 62);
    }

    #[test]
    fn a_long_tick_is_not_made_up_by_a_burst() {
        let mut work = vec![2_000; 600];
        work[100] = 57_000;
        work[300] = 500_000;
        let starts = run(&work, &[]);
        let d = deltas(&starts);
        assert_eq!(d[100], 57);
        assert_eq!(d[300], 100, "capped at 100 in the header");
        assert_eq!((starts[301] - starts[300]) / 1000, 500);
        // The next tick follows at once, and then the 16 ms cadence again:
        // no tick ever comes sooner than 16 ms after the one before.
        assert!(d.iter().enumerate().all(|(k, &v)| v == 16 || k == 100 || k == 300), "{d:?}");
    }

    #[test]
    fn a_stall_before_the_tick_gives_the_recorded_57_then_1() {
        // The recordings of the original: a ~57 ms gap followed by one tick
        // 1 ms later. That is a wait between the clock read and the tick.
        let mut stall = vec![0; 600];
        stall[200] = 41_000;
        let starts = run(&[1_000; 600], &stall);
        let d = deltas(&starts);
        assert_eq!(&d[198..202], &[16, 57, 1, 16]);
    }

    #[test]
    fn overload_runs_ticks_back_to_back_and_drops_the_lost_time() {
        // Ticks of 20 ms: one a tick, 50 a second, never two at once.
        let starts = run(&[20_000; 600], &[]);
        assert!(deltas(&starts).iter().all(|&v| v == 20));
    }

    #[test]
    fn the_gate_is_strict_and_trails_by_two_periods_at_most() {
        let mut pace = Pace { last: 100 };
        assert!(!pace.due(116), "16 is not more than the period");
        assert!(pace.due(117));
        assert_eq!(pace.last, 100);
        // Far behind: `last` is pulled up to now - 32.
        assert!(pace.due(1000));
        assert_eq!(pace.last, 968);
        pace.ticked();
        assert_eq!(pace.last, 984);
        // The first iteration, whatever the clock reads (unsigned compare).
        assert!(Pace::new().due(0));
        assert!(Pace::new().due(5));
        assert!(Pace::new().due(90_000));
    }

    #[test]
    fn tick_rate_is_1000_over_the_mean_of_the_last_180() {
        let mut rate = TickRate::default();
        rate.stamp(1000);
        rate.update();
        assert_eq!(rate.rate(), 60, "one stamp keeps the start value");
        rate.stamp(1000);
        rate.update();
        assert_eq!(rate.rate(), 0, "a span of 0 ms is infinity, read as 0");
        // 179 intervals of 16 ms and one hitch of 57 ms in the ring: 60.
        let mut rate = TickRate::default();
        let mut t = 0u32;
        for k in 0..400 {
            rate.stamp(t);
            t += if k % 60 == 0 { 57 } else { 16 };
        }
        rate.update();
        assert_eq!(rate.stamps.len(), 180);
        let span = rate.stamps[179] - rate.stamps[0];
        assert_eq!(span, 176 * 16 + 3 * 57);
        assert_eq!(rate.rate(), (1000.0f32 / (span as f32 / 179.0)) as u32);
        assert_eq!(rate.rate(), 59);
    }

    #[test]
    fn real_clock_never_ticks_faster_than_the_original() {
        let clock = MsClock::new(Instant::now());
        let mut pace = Pace::new();
        let mut ticks = Vec::new();
        while ticks.len() < 40 {
            let start = clock.now();
            if pace.due(start) {
                ticks.push(start);
                pace.ticked();
            }
            clock.wait_from(start, ITERATION_MS);
        }
        assert!(ticks.windows(2).all(|w| w[1] - w[0] >= 16), "{ticks:?}");
    }
}
