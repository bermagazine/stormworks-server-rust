//! What the fuzzers and the long run share (`session/tests/fuzz.rs`,
//! `session/tests/builds.rs`, `session/long_run.rs`): the heap counted, the
//! dice, the settings from the environment, the watch over what hangs.
//!
//! Each has a test that runs it for some seconds with fixed seeds; with
//! `SW_SOAK=n` they go on for n times some minutes, with other seeds. A
//! single run is an ignored test, its settings in the environment, listed
//! at the head of its file.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicIsize, AtomicU64, Ordering::Relaxed};
use std::sync::Mutex;
use std::time::{Duration, Instant};

/// The heap of the tests. It counts only when told to: the other tests, the
/// tick bench among them, pay a load for it.
struct Counting;
#[global_allocator]
static HEAP: Counting = Counting;
static ON: AtomicBool = AtomicBool::new(false);
static LIVE: AtomicIsize = AtomicIsize::new(0);
static BLOCKS: AtomicIsize = AtomicIsize::new(0);
static PEAK: AtomicIsize = AtomicIsize::new(0);
static MOST: AtomicIsize = AtomicIsize::new(isize::MAX);

fn took(bytes: usize, blocks: isize) {
    if !ON.load(Relaxed) {
        return;
    }
    BLOCKS.fetch_add(blocks, Relaxed);
    let now = LIVE.fetch_add(bytes as isize, Relaxed) + bytes as isize;
    if now > PEAK.load(Relaxed) {
        PEAK.fetch_max(now, Relaxed);
        if now > MOST.load(Relaxed) {
            MOST.store(isize::MAX, Relaxed);
            eprintln!("ENDS memory {} MB, the last piece {} MB; {}", now >> 20, bytes >> 20, std::backtrace::Backtrace::force_capture());
            std::process::exit(77);
        }
    }
}

fn gave(bytes: usize, blocks: isize) {
    if ON.load(Relaxed) {
        BLOCKS.fetch_sub(blocks, Relaxed);
        LIVE.fetch_sub(bytes as isize, Relaxed);
    }
}

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        took(l.size(), 1);
        System.alloc(l)
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        took(l.size(), 1);
        System.alloc_zeroed(l)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        gave(l.size(), 1);
        System.dealloc(p, l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, new: usize) -> *mut u8 {
        if new > l.size() {
            took(new - l.size(), 0);
        } else {
            gave(l.size() - new, 0);
        }
        System.realloc(p, l, new)
    }
}

/// Counts from here on; what there is already is not known.
pub(crate) fn count() {
    ON.store(true, Relaxed);
}

/// Bytes and pieces taken since [`count`] and not given back.
pub(crate) fn live() -> (usize, usize) {
    (LIVE.load(Relaxed).max(0) as usize, BLOCKS.load(Relaxed).max(0) as usize)
}

/// From now on the peak is taken anew; past `more` bytes above what lives
/// now the process ends and says where.
pub(crate) fn watch_peak(more: Option<usize>) {
    let now = LIVE.load(Relaxed);
    PEAK.store(now, Relaxed);
    MOST.store(more.map_or(isize::MAX, |m| now + m as isize), Relaxed);
}

/// The most that lived since [`watch_peak`].
pub(crate) fn peak() -> usize {
    PEAK.load(Relaxed).max(0) as usize
}

pub(crate) fn var(name: &str) -> Option<String> {
    std::env::var(name).ok().filter(|v| !v.is_empty())
}

pub(crate) fn number<T: std::str::FromStr>(name: &str, or: T) -> T {
    var(name).and_then(|v| v.parse().ok()).unwrap_or(or)
}

/// The processor time of the whole process so far, ms, in steps of 15.6: a
/// machine has other work, and what waits for it is not slow.
#[cfg(windows)]
pub(crate) fn worked() -> u64 {
    extern "system" {
        fn GetCurrentProcess() -> isize;
        fn GetProcessTimes(process: isize, made: *mut u64, ended: *mut u64, kernel: *mut u64, user: *mut u64) -> i32;
    }
    let mut t = [0u64; 4];
    let [a, b, c, d] = &mut t;
    unsafe { GetProcessTimes(GetCurrentProcess(), a, b, c, d) };
    (t[2] + t[3]) / 10_000
}
#[cfg(not(windows))]
pub(crate) fn worked() -> u64 {
    static ZERO: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    ZERO.get_or_init(std::time::Instant::now).elapsed().as_millis() as u64 + 1
}

/// Dice: the same seed throws the same.
pub(crate) struct Rng(pub u64);

impl Rng {
    pub(crate) fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    pub(crate) fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }
    pub(crate) fn unit(&mut self) -> f64 {
        ((self.next() >> 11) as f64) / ((1u64 << 53) as f64)
    }
    pub(crate) fn between(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.unit()
    }
    pub(crate) fn chance(&mut self, p: f64) -> bool {
        self.unit() < p
    }
    pub(crate) fn one_in(&mut self, n: usize) -> bool {
        self.below(n) == 0
    }
    pub(crate) fn around(&mut self, n: i32) -> i32 {
        self.below(2 * n as usize + 1) as i32 - n
    }
    pub(crate) fn of<'a, T>(&mut self, list: &'a [T]) -> Option<&'a T> {
        if list.is_empty() { None } else { Some(&list[self.below(list.len())]) }
    }
    pub(crate) fn pick<'a, T>(&mut self, of: &'a [T]) -> &'a T {
        &of[self.below(of.len())]
    }
}

#[cfg(windows)]
pub(crate) mod os {
    #[repr(C)]
    #[derive(Default)]
    struct Counters {
        cb: u32,
        faults: u32,
        peak: usize,
        working: usize,
        q: [usize; 4],
        pagefile: usize,
        peak_pagefile: usize,
        private: usize,
    }
    extern "system" {
        fn GetCurrentProcess() -> isize;
        fn K32GetProcessMemoryInfo(p: isize, c: *mut Counters, n: u32) -> i32;
        fn GetProcessHandleCount(p: isize, n: *mut u32) -> i32;
        fn GetProcessHeap() -> isize;
        fn HeapSummary(heap: isize, flags: u32, of: *mut [usize; 5]) -> i32;
    }
    /// Of the process's heap, which Rust and C++ share: the bytes given
    /// out, and those the heap holds.
    pub fn heap() -> (usize, usize) {
        let mut of = [0usize; 5];
        of[0] = std::mem::size_of_val(&of);
        unsafe { HeapSummary(GetProcessHeap(), 0, &mut of) };
        (of[1], of[2])
    }
    /// The process's working set, private bytes and handles.
    pub fn now() -> (usize, usize, u32) {
        let mut c = Counters { cb: std::mem::size_of::<Counters>() as u32, ..Counters::default() };
        let mut handles = 0;
        unsafe {
            K32GetProcessMemoryInfo(GetCurrentProcess(), &mut c, c.cb);
            GetProcessHandleCount(GetCurrentProcess(), &mut handles);
        }
        (c.working, c.private, handles)
    }
}
#[cfg(not(windows))]
pub(crate) mod os {
    pub fn heap() -> (usize, usize) {
        (0, 0)
    }
    pub fn now() -> (usize, usize, u32) {
        let field = |name: &str| {
            let text = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
            text.lines().find(|l| l.starts_with(name)).and_then(|l| l.split_whitespace().nth(1)?.parse::<usize>().ok()).unwrap_or(0) * 1024
        };
        (field("VmRSS:"), field("VmData:"), std::fs::read_dir("/proc/self/fd").map_or(0, |d| d.count() as u32))
    }
}

/// What is being done, for who has to say where the program hung or broke.
static DOING: Mutex<(String, Option<(Instant, u64)>)> = Mutex::new((String::new(), None));

/// Where in the step: the request that is handled, the document's seed.
pub(crate) static AT: AtomicU64 = AtomicU64::new(0);

/// A step begins; [`idle`] when none is under way.
pub(crate) fn doing(what: &str) {
    let mut now = DOING.lock().unwrap_or_else(|e| e.into_inner());
    now.0.replace_range(.., what);
    now.1 = Some((Instant::now(), worked()));
}

pub(crate) fn idle() {
    DOING.lock().unwrap_or_else(|e| e.into_inner()).1 = None;
}

pub(crate) fn is_idle() -> bool {
    DOING.lock().unwrap_or_else(|e| e.into_inner()).1.is_none()
}

pub(crate) fn what() -> String {
    format!("{} ({})", DOING.lock().unwrap_or_else(|e| e.into_inner()).0, AT.load(Relaxed))
}

/// Ends the process when a step takes more than `limit` of the processor's
/// time (or six times that by the clock), and says at an access violation
/// where it was: C++ has no other word for it.
pub(crate) fn watch(limit: Duration) {
    std::thread::spawn(move || loop {
        std::thread::sleep(Duration::from_millis(250));
        let now = DOING.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let Some((since, work)) = now.1 else { continue };
        let (clock, work) = (since.elapsed(), Duration::from_millis(worked() - work));
        if work > limit && clock > limit || clock > 6 * limit {
            println!("ENDS hang in {:?} for {clock:.1?}, {work:.1?} of work", what());
            std::process::exit(78);
        }
    });
    #[cfg(windows)]
    {
        extern "system" fn broken(info: *const [*const u32; 2]) -> i32 {
            // SAFETY: the system's record of the fault, whose first word is its kind.
            let code = unsafe { *(*info)[0] };
            if matches!(code, 0xC000_0005 | 0xC000_001D | 0xC000_0094) {
                println!("ENDS fault {code:#x} in {:?}\n{}", what(), std::backtrace::Backtrace::force_capture());
                std::process::exit(79);
            }
            0
        }
        extern "system" {
            fn AddVectoredExceptionHandler(first: u32, f: extern "system" fn(*const [*const u32; 2]) -> i32) -> *mut u8;
        }
        // SAFETY: a handler that only prints and ends the process.
        unsafe { AddVectoredExceptionHandler(1, broken) };
    }
}

/// How much longer than some seconds the fuzzers and the long run go on:
/// `SW_SOAK`, 0 when nobody asks.
pub(crate) fn longer() -> u64 {
    number("SW_SOAK", 0)
}

/// Runs the ignored test `name` with these settings in a process of its
/// own, for it sets what holds for the whole process and may end it. Returns
/// what it printed; panics when it did not end well. `None` without the game.
pub(crate) fn alone(name: &str, settings: &[(&str, String)]) -> Option<String> {
    var("SW_GAME_ROM")?;
    let mut run = std::process::Command::new(std::env::current_exe().unwrap());
    run.args([name, "--exact", "--ignored", "--nocapture", "--test-threads=1"]).envs(settings.iter().map(|(k, v)| (k, v)));
    let out = run.output().unwrap();
    let said = String::from_utf8_lossy(&out.stdout).into_owned();
    if longer() > 0 {
        println!("{name} {settings:?}\n{said}");
    }
    let tail = |text: &str| text.lines().rev().take(60).collect::<Vec<_>>().into_iter().rev().collect::<Vec<_>>().join("\n");
    assert!(out.status.success(), "{name} with {settings:?} ended with {}\n{}\n{}", out.status, tail(&said), tail(&String::from_utf8_lossy(&out.stderr)));
    Some(said)
}
