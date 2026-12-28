//! What a tick costs, phase by phase ([`sw_core::prof`]), for the vehicles
//! of the recordings of `SW_TRUTH`: each recording's vehicles alone, then
//! all of them in the world at once, each where its recording spawned it,
//! run as the comparisons run them (waves, skin forces, the recorded
//! inputs) and timed as the server would spend the time. Prints; checks
//! nothing.
//!
//! ```text
//! SW_TRUTH=<folder> SW_GAME_ROM=<rom> SW_PHYSICS=bullet SW_BENCH=1 cargo test --release -p sw-server tick_cost_by_phase -- --nocapture
//! ```
//!
//! `SW_BENCH_TICKS` (default 900) ticks per run, `SW_BENCH_REPEAT` (3)
//! runs, of which each phase's least is told (other programs share the
//! machine); `SW_BENCH_ONLY` keeps the recordings whose name holds it;
//! `SW_BENCH_ALONE=0` runs only all of them together; `SW_BENCH_GUARD=1`
//! with `--lua-guard`, as a live server runs.

use super::*;
use std::time::{Duration, Instant};
use sw_core::prof;

/// The vehicles of one recording in a world, and its inputs.
struct Group {
    first: usize,
    seat: Option<u32>,
    block: InputBlock,
    inputs: Vec<(u32, Input)>,
    next: usize,
}

/// One run: (whole tick each tick, timed zones) over `ticks` ticks.
struct Run {
    ticks: Vec<Duration>,
    zones: Vec<(&'static str, Duration, u64)>,
    /// The zones of the first tick alone, and Bullet's own profile.
    first: Vec<(&'static str, Duration, u64)>,
    bullet: String,
    vehicles: usize,
    bodies: usize,
    motion_bytes: usize,
    motion_events: usize,
}

fn run(truths: &[&Truth], rom: &Path, beside: &Path, ticks: u32, timed: bool) -> Result<Run, String> {
    let first = truths[0];
    let mut physics = Physics::new(Some(rom.to_path_buf()), world_tiles(first));
    // As the server does as it starts.
    physics.prepare();
    if let Some(infinite) = first.infinite_fuel {
        physics.board_mut().rules.infinite_fuel = infinite;
    }
    let anchor = first.clock;
    if anchor.is_some() {
        let noise = Noise::load(rom)?;
        physics.board_mut().weather = Weather::new(Some(Arc::new(noise)));
    }
    let base = first.load_tick.unwrap_or(first.spawn_tick);
    physics.set_sea(WAVE_SEED, LEAST_BREEZE);
    physics.set_skin_forces(true);
    if let Some(clock) = clock_at(anchor, base) {
        physics.board_mut().weather.tick(clock);
        physics.board_mut().clock = sensor_clock(clock);
    }
    let mut vehicles: Vec<Vehicle> = Vec::new();
    let mut groups = Vec::new();
    for (k, truth) in truths.iter().enumerate() {
        let definitions = vehicle_file(&truth.file, rom, beside)?;
        let infinite_batteries = definitions.first().map_or(truth.infinite_batteries, |d| ran_on_infinite_batteries(truth, d));
        let group_id = truth.vehicle + 10_000 * k as u32;
        let at = vehicles.len();
        for (n, definition) in definitions.into_iter().enumerate() {
            let mut vehicle = placed(definition, &truth.spawn, group_id + n as u32, infinite_batteries);
            vehicle.group_id = group_id;
            armed(&mut vehicle, truth);
            vehicle.state = vehicle.definition.state.clone().map(|layout| crate::vehicle::VehicleState::new(layout, vehicle.logic.as_ref()));
            if !physics.add(&mut vehicle) && n == 0 {
                return Err(format!("{}: our physics did not take the vehicle", truth.name));
            }
            vehicles.push(vehicle);
        }
        let own_base = truth.load_tick.unwrap_or(truth.spawn_tick);
        let mut inputs: Vec<(u32, Input)> = truth.inputs.iter().map(|(t, i)| ((i64::from(*t) - i64::from(own_base)).max(0) as u32, i.clone())).collect();
        inputs.sort_by_key(|(t, _)| *t);
        groups.push(Group { first: at, seat: None, block: InputBlock::default(), inputs, next: 0 });
    }
    let bodies: usize = vehicles.iter().map(|v| v.definition.bodies.len()).sum();
    let count = vehicles.len();
    prof::take();
    // Bullet's own zones only when they are to be told: they cost the step.
    prof::set_bullet_on(timed && std::env::var("SW_BENCH_BULLET").is_ok());
    prof::take_bullet();
    prof::set_on(timed);
    let mut first = Vec::new();
    let mut spent = Vec::with_capacity(ticks as usize);
    let (mut motion_bytes, mut motion_events) = (0, 0);
    for tick in 1..=ticks {
        let started = Instant::now();
        for g in &mut groups {
            while g.next < g.inputs.len() && g.inputs[g.next].0 <= tick {
                if let Some(logic) = vehicles[g.first].logic.as_mut() {
                    match &g.inputs[g.next].1 {
                        Input::Seat { body, voxel } => {
                            g.seat = logic.seat_at(*body, *voxel);
                            if let Some(s) = g.seat {
                                logic.occupy(s, true);
                            }
                        }
                        Input::Unseat => {
                            if let Some(s) = g.seat.take() {
                                logic.occupy(s, false);
                            }
                        }
                        Input::Press { voxel, pressed } => {
                            logic.press(*voxel, [0.0; 3], *pressed, false);
                        }
                        Input::Buttons { words, .. } => g.block.buttons = *words,
                        Input::Away(_) | Input::Weather(_) | Input::Axes { .. } => {}
                    }
                }
                g.next += 1;
            }
            if let (Some(seat), Some(logic)) = (g.seat, vehicles[g.first].logic.as_mut()) {
                if let Some(input) = logic.seat_input(seat) {
                    feed(&g.block, false, input);
                }
            }
        }
        let network_tick = base + tick;
        let clock = clock_at(anchor, network_tick);
        if let Some(clock) = clock {
            physics.board_mut().weather.tick(clock);
            physics.board_mut().clock = sensor_clock(clock);
        }
        physics.sea_step(LEAST_BREEZE, network_tick);
        physics.set_wind([LEAST_BREEZE[0] * 100.0, LEAST_BREEZE[1] * 100.0]);
        recorded_wind_for_parts(&mut physics, [LEAST_BREEZE[0], LEAST_BREEZE[1]]);
        physics.tick_logic(&mut vehicles, clock.map_or(network_tick, |c| c.elapsed));
        let moved = physics.step(&mut vehicles, network_tick);
        {
            let _z = prof::zone(prof::Zone::Motion);
            for event in &moved {
                if let Ok(item) = event.to_item() {
                    motion_bytes += item.body.len();
                    motion_events += 1;
                }
            }
        }
        {
            let _z = prof::zone(prof::Zone::State);
            for vehicle in &mut vehicles {
                vehicle.write_state();
            }
        }
        spent.push(started.elapsed());
        if tick == 1 {
            first = prof::take();
        }
    }
    prof::set_on(false);
    let bullet = prof::take_bullet();
    prof::set_bullet_on(false);
    Ok(Run { ticks: spent, zones: prof::take(), first, bullet, vehicles: count, bodies, motion_bytes, motion_events })
}

fn ms(d: Duration) -> f64 {
    d.as_secs_f64() * 1e3
}

/// Runs `truths` together `repeat` times untimed and as often timed, and
/// prints the least of each.
fn bench(label: &str, truths: &[&Truth], rom: &Path, beside: &Path, ticks: u32, repeat: u32) {
    let mut whole: Option<(f64, f64, f64, f64)> = None;
    let mut info = (0, 0, 0, 0);
    for _ in 0..repeat {
        match run(truths, rom, beside, ticks, false) {
            Ok(r) => {
                let mut sorted = r.ticks.clone();
                sorted.sort();
                let mean = ms(r.ticks.iter().sum::<Duration>()) / f64::from(ticks);
                // From the second second on, when the spawn's work is done.
                let steady = ms(r.ticks[60.min(r.ticks.len())..].iter().sum::<Duration>()) / (r.ticks.len().saturating_sub(60).max(1)) as f64;
                let p99 = ms(sorted[sorted.len() * 99 / 100]);
                let max = ms(*sorted.last().unwrap());
                let worst = r.ticks.iter().enumerate().max_by_key(|(_, d)| **d).map_or(0, |(t, _)| t + 1);
                if max > 50.0 {
                    eprintln!("physics: perf: {label}: tick {worst} took {max:.1} ms");
                }
                let w = whole.get_or_insert((mean, steady, p99, max));
                *w = (w.0.min(mean), w.1.min(steady), w.2.min(p99), w.3.min(max));
                info = (r.vehicles, r.bodies, r.motion_events, r.motion_bytes);
            }
            Err(e) => {
                eprintln!("physics: perf: {label}: {e}");
                return;
            }
        }
    }
    let Some((mean, steady, p99, max)) = whole else { return };
    eprintln!(
        "physics: perf: {label}: {} vehicle(s), {} bodies; {ticks} ticks: mean {mean:.3} ms, from 1 s {steady:.3} ms, p99 {p99:.3} ms, max {max:.3} ms ({:.0}% of 16.7 ms); {} motion events {} bytes",
        info.0,
        info.1,
        steady / (1000.0 / 60.0) * 100.0,
        info.2,
        info.3
    );
    let mut least: Vec<(&'static str, Duration, u64)> = Vec::new();
    for k in 0..repeat {
        let Ok(r) = run(truths, rom, beside, ticks, true) else { return };
        if k == 0 {
            for (name, d, _) in r.first.iter().filter(|(_, d, _)| ms(*d) > 5.0) {
                eprintln!("physics: perf: {label}: first tick: {name} {:.1} ms", ms(*d));
            }
            if std::env::var("SW_BENCH_BULLET").is_ok() {
                for line in r.bullet.lines() {
                    eprintln!("physics: perf: {label}: bullet ({ticks} ticks): {line}");
                }
            }
        }
        if least.is_empty() {
            least = r.zones;
        } else {
            for (l, z) in least.iter_mut().zip(r.zones) {
                l.1 = l.1.min(z.1);
            }
        }
    }
    for (name, d, n) in least {
        if n > 0 {
            eprintln!("physics: perf: {label}:   {name:<70} {:8.3} ms/tick ({n} calls)", ms(d) / f64::from(ticks));
        }
    }
}

#[test]
fn tick_cost_by_phase() {
    if std::env::var("SW_BENCH").is_err() {
        return;
    }
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else {
        eprintln!("SW_TRUTH and SW_GAME_ROM are not both set: nothing timed");
        return;
    };
    let number = |name: &str, default: u32| std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(default);
    let (ticks, repeat) = (number("SW_BENCH_TICKS", 900), number("SW_BENCH_REPEAT", 3));
    let only = std::env::var("SW_BENCH_ONLY").unwrap_or_default();
    if number("SW_BENCH_GUARD", 0) == 1 {
        sw_script::TIME_LIMIT_MS.store(50, std::sync::atomic::Ordering::Relaxed);
        sw_core::chip::LUA_GUARD.store(true, std::sync::atomic::Ordering::Relaxed);
    }
    let truths: Vec<Truth> = truth_files(&folder)
        .iter()
        .filter_map(|file| parse(&std::fs::read_to_string(file).ok()?).ok())
        .filter(|t| t.name.contains(&only))
        .collect();
    let (rom, beside) = (Path::new(&rom), Path::new(&folder));
    eprintln!("physics: perf: backend {:?}, {} recording(s), {ticks} ticks, best of {repeat}", sw_core::space::backend::backend(), truths.len());
    // What reading a tile's ground costs the tick a vehicle comes to it in
    // (`Physics::want_ground`): its meshes, and those that hang on things.
    if let Some(first) = truths.first() {
        let tiles: Vec<(i32, i32, String)> =
            world_tiles(first).into_iter().filter(|(_, _, name)| !name.contains("ocean")).take(number("SW_BENCH_TILES", 60) as usize).collect();
        // The files read once first, so that both ways find them in the
        // system's cache; then each way, timed.
        let ways: [(&str, &dyn Fn(&str, i32, i32)); 3] = [
            ("warming the cache", &|name, x, y| drop(sw_core::ground::tile_objects(rom, name, x, y))),
            ("meshes and pieces apart", &|name, x, y| {
                drop(sw_core::ground::tile_objects(rom, name, x, y));
                drop(sw_core::ground::tile_pieces(rom, name, x, y));
            }),
            ("both from one reading", &|name, x, y| drop(sw_core::ground::tile_ground(rom, name, x, y))),
        ];
        for (way, read) in ways {
            let mut took: Vec<(f64, &str)> = tiles
                .iter()
                .map(|(x, y, name)| {
                    let started = Instant::now();
                    read(name, *x, *y);
                    (ms(started.elapsed()), name.as_str())
                })
                .collect();
            took.sort_by(|a, b| b.0.total_cmp(&a.0));
            let mean = took.iter().map(|t| t.0).sum::<f64>() / took.len().max(1) as f64;
            let worst: Vec<String> = took.iter().take(3).map(|(t, n)| format!("{n} {t:.2} ms")).collect();
            eprintln!("physics: perf: a tile's ground, {way}: {} tiles, mean {mean:.2} ms, the slowest {}", took.len(), worst.join(", "));
        }
    }
    // `SW_BENCH_FAST=0.25`: with the fast contacts (not the original's,
    // `--fast-contacts`) at that threshold.
    let fast: f64 = std::env::var("SW_BENCH_FAST").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    if fast > 0.0 {
        eprintln!("physics: perf: fast contacts at {fast} m a sub-step (not the original's)");
    }
    // `SW_BENCH_RATES=60,120,180`: each run at each of Bullet's rates (the
    // original's automatic sub-steps: 1, 2 or 3 a tick); unset, the
    // default rate.
    let rates: Vec<Option<u32>> = match std::env::var("SW_BENCH_RATES") {
        Ok(list) => list.split(',').filter_map(|r| r.trim().parse().ok()).map(Some).collect(),
        Err(_) => vec![None],
    };
    for rate in rates {
        let at = |label: &str| rate.map_or_else(|| label.to_owned(), |r| format!("{label} @{r}"));
        let run_all = || {
            sw_core::space::backend::with_fast_contacts(fast, || {
                if std::env::var("SW_BENCH_ALONE").map_or(true, |v| v != "0") {
                    for truth in &truths {
                        bench(&at(&truth.name), &[truth], rom, beside, ticks, repeat);
                    }
                }
                if truths.len() > 1 {
                    let all: Vec<&Truth> = truths.iter().collect();
                    bench(&at("all together"), &all, rom, beside, ticks, repeat);
                }
            })
        };
        match rate {
            Some(r) => sw_core::space::backend::with_bullet_settings(r, sw_core::space::backend::joined_collide(), sw_core::space::backend::bullet_oriented_ground(), run_all),
            None => run_all(),
        }
    }
}
