//! What a microprocessor's script may cost with `--lua-guard`: scripts made
//! to take time or memory, and calls of everything a script sees with
//! anything. `SW_SOAK=n` tries n times 20 000 more of the latter
//! (`SW_LUA_FROM=seed` begins elsewhere); `--nocapture` prints what each of
//! the former took.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::time::{Duration, Instant};
use sw_script::{Composite, Script};

struct Counting;
static NOW: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);

fn took(n: usize) {
    let now = NOW.fetch_add(n, Relaxed) + n;
    PEAK.fetch_max(now, Relaxed);
}

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        took(l.size());
        System.alloc(l)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        NOW.fetch_sub(l.size(), Relaxed);
        System.dealloc(p, l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        if n > l.size() {
            took(n - l.size());
        } else {
            NOW.fetch_sub(l.size() - n, Relaxed);
        }
        System.realloc(p, l, n)
    }
}

#[global_allocator]
static COUNTING: Counting = Counting;

/// The guard's limit is 50 ms; the rest is for a machine that is busy.
const TICK_MOST: Duration = Duration::from_millis(1500);
/// A script may hold 128 MB; a text that is made anew is there twice.
const HELD_MOST: usize = 300 << 20;

const SCRIPTS: &[(&str, &str, usize)] = &[
    ("an endless loop", "function onTick() while true do end end", 3),
    ("pattern over 50", "s=string.rep('a',50) function onTick() string.find(s,'.-.-.-.-b') end", 2),
    ("pattern over 1000", "s=string.rep('a',1000) function onTick() string.find(s,'.-.-.-.-b') end", 2),
    ("gsub over 1000", "s=string.rep('a',1000) function onTick() string.gsub(s,'a-a-b','') end", 2),
    ("one text of 1 GB", "function onTick() x=string.rep('x',1000000000) end", 2),
    ("10 MB more each tick", "t={} function onTick() t[#t+1]=string.rep('x',10000000) end", 100),
    ("a text doubled each tick", "s='x' function onTick() if #s<500000000 then s=s..s end end", 32),
    ("a table that grows", "t={} n=0 function onTick() for i=1,20000 do n=n+1 t[n]=n+0.5 end end", 500),
    ("sort of a million", "t={} function onTick() if #t<1000000 then for i=1,50000 do t[#t+1]=-#t end else table.sort(t) end end", 40),
    ("concat of many", "t={} for i=1,200000 do t[i]='xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx' end function onTick() s=table.concat(t,t[1]) end", 5),
    ("move of 1e9", "t={} function onTick() table.move(t,1,1e9,2) end", 1),
    ("unpack of many", "t={} function onTick() local a=table.unpack(t,1,900000) end", 3),
    ("deep recursion", "function f(n) return 1+f(n+1) end function onTick() f(1) end", 2),
    ("depth 150000", "function f(n) if n==0 then return 0 end return 1+f(n-1) end function onTick() f(150000) end", 5),
    ("depth 150000, then an error", "function f(n) if n==0 then return nil+1 end return 1+f(n-1) end function onTick() f(150000) end", 1),
    ("1 MB more each tick", "t={} function onTick() t[#t+1]=string.rep('x',1000000) end", 500),
    ("recursion through gsub", "function f(s) return (string.gsub(s,'.',f)) end function onTick() f('a') end", 2),
    ("a long format", "function onTick() for i=1,1e9 do string.format('%99.99f',1e308) end end", 2),
    ("a request each tick", "function onTick() for i=1,1000 do async.httpGet(1,'x') end end", 20),
    ("an error that is no text", "function onTick() error({}) end", 2),
    ("upper of 100 MB", "s=string.rep('x',100000000) function onTick() s=string.upper(s) end", 2),
    ("an endless text", "while true do end", 1),
    ("a text that takes memory", "t={} while true do t[#t+1]=string.rep('x',1000000) end", 1),
];

/// Runs a script; its longest step and the most it held.
fn play(text: &str, ticks: usize, draw: bool) -> (Duration, usize, Script) {
    let before = NOW.load(Relaxed);
    PEAK.store(before, Relaxed);
    let since = Instant::now();
    let mut script = Script::new(text.as_bytes(), Vec::new());
    let mut worst = since.elapsed();
    let mut out = Composite::default();
    for _ in 0..ticks {
        let since = Instant::now();
        script.tick(&Composite::default(), &mut out);
        if draw {
            script.draw(96, 64);
        }
        worst = worst.max(since.elapsed());
    }
    (worst, PEAK.load(Relaxed).saturating_sub(before), script)
}

const WILD: &[&str] = &[
    "0", "1", "-1", "3", "0.5", "255", "1e9", "-1e9", "2^31", "-2^31", "2^53", "1e308", "-1e308", "0/0", "1/0", "-1/0", "math.mininteger", "math.maxinteger", "0x7fffffff", "nil", "true", "false",
    "''", "'a'", "'%'", "'1e5'", "'0x10p4'", "'\\0\\255\\0'", "('x'):rep(5000)", "('ab'):rep(2^20)", "('%s'):rep(300)", "'%99.99f%q%s%d%c%a'", "'.-.-.-.-b'", "'%b()'", "'[^%z'", "'%f[%w]'", "('('):rep(40)", "('(.)'):rep(32)", "'%1'",
    "{}", "T", "{1,2,3}", "{3,'a',{},nil,5}", "{n=2^40}", "F", "function() return end", "function(a,b) return a end", "function(...) return ... end", "function() while true do end end", "string", "math.huge", "R(1)", "screen", "input",
];

/// Lines that call what a script sees, the functions by their place in
/// the sorted list of all.
fn calls(seed: u64) -> String {
    let mut state = seed;
    let mut below = |n: usize| {
        state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) % n as u64) as usize
    };
    let mut lines = |n: usize| {
        let mut out = String::new();
        for _ in 0..n {
            // Of one table more often than not, or nothing gets past the
            // first check of its arguments.
            let table = ["string", "string", "table", "math", "screen", "map", "input", "output", "property", "async", "debug", "_ENV"][below(12)];
            let arguments: Vec<&str> = (0..below(6)).map(|_| WILD[below(WILD.len())]).collect();
            out += &format!("K=C('{table}',{},{}) T[#T%50+1]=K ", below(40), if arguments.is_empty() { "nil".to_owned() } else { arguments.join(",") });
        }
        out
    };
    // An error ends a script: one call or a few each.
    let (first, then, drawn) = (lines(1), lines(2), lines(2));
    format!(
        "T={{}} function F(x) return x end function R(n) return n end\n\
         N={{}} for t,v in pairs(_ENV) do N[t]={{}} if type(v)=='table' then for k,f in pairs(v) do if type(f)=='function' then N[t][#N[t]+1]=k end end table.sort(N[t]) end end\n\
         N._ENV={{'ipairs','next','pairs','tonumber','tostring','type'}}\n\
         function C(t,i,...) local n=N[t] if not n or #n==0 then return end local s=t=='_ENV' and _ENV or _ENV[t] return s[n[i%#n+1]](...) end\n\
         n=0 function onTick() n=n+1 if n==1 then {first} elseif n==2 then {then} end end\n\
         function onDraw() {drawn} end"
    )
}

#[test]
fn no_script_holds_a_tick_or_the_memory_for_long() {
    sw_script::TIME_LIMIT_MS.store(50, Relaxed);
    // One at a time: the bounds are the process's.
    for (name, text, ticks) in SCRIPTS {
        let (worst, held, script) = play(text, *ticks, false);
        println!("{name}: {worst:.1?} at most, {} MB; {:?}", held >> 20, script.error());
        assert!(worst < TICK_MOST && held < HELD_MOST, "{name}: {worst:?}, {} MB", held >> 20);
    }
    let number = |name: &str, or: u64| std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(or);
    let (from, count) = (number("SW_LUA_FROM", 1), 1000 + 20_000 * number("SW_SOAK", 0));
    let (mut ended, mut slowest) = (0, (Duration::ZERO, 0));
    for seed in from..from + count {
        let text = calls(seed);
        let (worst, held, script) = play(&text, 4, true);
        assert!(!script.error().is_some_and(|e| e.contains("syntax") || e.contains("expected near")), "{seed}: {:?}\n{text}", script.error());
        ended += u64::from(script.error().is_some());
        slowest = slowest.max((worst, seed));
        assert!(worst < TICK_MOST && held < HELD_MOST, "seed {seed}: {worst:?}, {} MB\n{text}", held >> 20);
    }
    println!("{count} scripts of calls: {ended} stopped with an error, the slowest {slowest:?}");
    assert!(NOW.load(Relaxed) < 50 << 20, "{} MB kept", NOW.load(Relaxed) >> 20);
}
