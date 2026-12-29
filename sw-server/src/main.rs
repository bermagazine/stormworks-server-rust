use std::io::BufRead;
use std::net::Ipv4Addr;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::mpsc;
use std::time::{Duration, Instant};

use sw_core::definition::Catalog;
use sw_net::Link;
use sw_server::config::{ServerConfig, CONFIG_FILE_NAME};
use sw_server::generate;
use sw_server::handshake::TicketVerifier;
use sw_server::log::{self, Level};
use sw_server::platform;
use sw_server::record::Recorder;
use sw_server::replay::Replay;
use sw_server::save::SavedMap;
use sw_proto::Transform;
use sw_server::server::Server;
use sw_server::tick::{MsClock, Pace, ITERATION_MS, PERIOD_MS};
use sw_server::vehicle::Library;
use sw_server::world::World;
use sw_server::{log_error, log_info, log_warn};

const USAGE: &str = "\
Usage: sw-server [+server_dir <dir>] [+bind_ip <ipv4>] [--unlisted] [--debug]
                 [--rom <dir>] [--world <capture.jsonl> | --replay <capture.jsonl>]
                 [--record <file>] [--answer-spawn <ms>] [--ticks <n>]

  +server_dir <dir>  directory holding server_config.xml (default: current
                     directory); the file is created with defaults if missing
  +bind_ip <ipv4>    local address to bind (default: all interfaces)
  --unlisted         do not advertise the server in the public server browser
  --debug            also log what every non-routine packet contained (player
                     names and versions, never passwords or tickets)
  --world <file>     the world players are in: what the original server
                     described in <file>, a recording made by
                     tools/capture_original.py. What stands in the recording
                     stays as recorded; the vehicles players spawn are
                     simulated. Without it a new world is made from the
                     configuration's seed and the game's files (--rom), the
                     same the original makes of them
  --skip-character-editor
                     for unattended tests: mark new characters
                     as having had their looks chosen, which the original
                     does not do for a new player
  --ghost            for tests with one game: a player that is
                     not a client joins and leaves by turns, walks a circle
                     around the spawn point and says hello, carries and
                     throws a loose object it comes by, so that what a
                     client makes of another player can be watched
  --ghost-at <x,y,z> the same, around that place
  --spawn <name[:dx,dy,dz]>
                     put the vehicle file
                     <server_dir>/vehicles/<name>.xml into the world at the
                     start, that many metres from where players spawn (by
                     default 6 m along x, on the level they stand on). May
                     be given more than once. In the game, an admin spawns from the same
                     folder with the chat command ?vehicle <name>
  --rom <dir>        the `rom` folder of a game installation (default:
                     <server_dir>/rom). From its data/definitions the server
                     learns what vehicles are built from: without it a
                     vehicle cannot be spawned from a workbench, and other
                     vehicles are shown off their place. From its data/tiles
                     and the rest of data the world is made
  --spawn-at <x,y,z> players appear at this place in the world and not at the
                     start tile's (or where the recorded player did), every time they
                     join (their looks and things are kept, their place not)
  --addons           run the script.lua of the playlists of server_config.xml
                     (each folder taken from server_dir), with the game's
                     server.* functions as far as this server has them
  --stiff-groups     hold groups of bodies that nothing joins to the rest of
                     their vehicle stiffly to it, instead of letting them go
  --physics NAME     the library that moves the world: bullet (the original's
                     Bullet 2.87; the default where the program was built
                     with it) or rapier
  --fast-contacts <m> NOT the original's (off by default): under Bullet, two
                     vehicles closing by more than <m> metres in one physics
                     sub-step (0.25: one voxel) are swept against each other,
                     so that fast missiles hit each other instead of passing
                     through; the original's damage and warhead code follow
  --read-threads <n> threads one spawned vehicle is read with (default: one
                     fewer than the cores, at most 4); the result is the same
  --physics-threads <n> threads the water and the air on the bodies, and
                     Bullet's narrow phase (the pairs' collisions), are worked
                     out with (default: one fewer than the cores, at most 7);
                     the result is the same
  --logic-threads <n> threads the vehicles' logic is ticked with (default 1):
                     the vehicles are ticked side by side, each group of
                     vehicles joined by connectors, docks or reactor grips
                     on one thread in its order, with the same results as
                     one after another
  --free-power       not the original's: parts get electricity whether or not a
                     wire reaches them, whatever the menu's infinite batteries
                     say; the players' games still work it out by the wires
                     and the setting, so the two disagree
  --live-video       not the original's: every moving vehicle is sent to
                     every player every 5 ticks, not by its distance, so far
                     vehicles and camera pictures from them do not lag
  --scripts-near <m> not the original's: a vehicle's Lua goes only to the
                     players within <m> metres of it, so that far vehicles
                     cost a player's game nothing
  --draw-scripts <m> not the original's: the server calls the onDraw of the
                     scripts behind a monitor while a player is within <m>
                     metres of it (15 unless said), wherever the picture
                     comes from, so that what a player picks on a screen
                     counts on the server too; one vehicle's get 4 ms a tick
                     on average, over it they take turns; 0 is the
                     original dedicated server, which never calls onDraw
  --lua-guard        not the original's: a microcontroller's script gets
                     50 ms a call and is stopped after that, inside a long
                     call of Lua's own functions too; all scripts of one
                     vehicle get 8 ms a tick on average and those of all of
                     one player's vehicles 24 ms, over it they take turns;
                     and those of one document 20 s to load. (With or
                     without it a script may hold 128 MB, a vehicle's scripts
                     256 MB, one player's 512 MB, all of them 2 GB, and is
                     stopped past that; a player's first 64 MB are his
                     whatever the others hold)
  --no-script-http   not the original's: async.httpGet of a microcontroller's
                     script does nothing. As in the original it otherwise
                     reaches any port of this machine (127.0.0.1, GET only),
                     whoever built the vehicle
  --no-persist       do not keep the world. Without it what players change -
                     the time of day, the menu's settings, the islands they
                     own, the vehicles they put in - is kept in
                     <server_dir>/saves/<save_name>/world.bin (every 10
                     minutes, on ?save and when stopping), and the server
                     starts from it. --persist, once needed for that, is
                     still taken
  --no-physics       do not simulate the spawned vehicles; they
                     stay where they are put
  --move-spawned     for tests: the vehicles of --spawn fly a circle around
                     where they were put, to see what a client makes of a
                     vehicle the server moves
  --replay <file>    EXPERIMENTAL: send every client the recorded session
                     as it is (handshake reply, world, updates). Each client
                     is the recorded player, alone in the recorded world
  --record <file>    write what clients send to <file>, one packet a line, for
                     checking request layouts against a real game client.
                     Handshakes are left out (they carry the auth ticket);
                     the file does hold what players do and type
  --answer-spawn <ms> EXPERIMENTAL: tell a client it may spawn, this long
                     after it asks. Off by default because, with no world
                     sent yet, it makes real clients crash
  --ticks <n>        run n ticks, then exit (for smoke tests)

Stop with `quit` on stdin, Ctrl+C or SIGTERM; clients are notified first.
Log lines carry a UTC timestamp and a level (ERROR, WARN, INFO, DEBUG).";

/// How often the status line is written while nothing else happens.
const STATUS_INTERVAL: Duration = Duration::from_secs(300);
/// Threads that read the vehicles players spawn from workbenches
/// (`sw_server::prepare`): one large vehicle is read while another player's
/// small one is not kept waiting behind it.
const SPAWN_THREADS: usize = 2;

/// How often the players' characters are written down while the server
/// runs. The original saves about as often (every 36000 passes of its loop).
const SAVE_INTERVAL: Duration = Duration::from_secs(600);

struct Args {
    server_dir: PathBuf,
    bind_ip: Ipv4Addr,
    unlisted: bool,
    debug: bool,
    world: Option<PathBuf>,
    skip_character_editor: bool,
    ghost: bool,
    ghost_at: Option<[f64; 3]>,
    /// Vehicles to put into the world at the start: name and offset from
    /// the players' spawn point.
    spawn: Vec<(String, [f64; 3])>,
    rom: Option<PathBuf>,
    spawn_at: Option<[f64; 3]>,
    no_physics: bool,
    addons: bool,
    persist: bool,
    script_http: bool,
    move_spawned: bool,
    replay: Option<PathBuf>,
    record: Option<PathBuf>,
    spawn_after_ms: Option<u64>,
    ticks: Option<u64>,
}

/// `name` or `name:dx,dy,dz` of `--spawn`.
fn parse_spawn(v: &str) -> Result<(String, [f64; 3]), String> {
    let Some((name, offset)) = v.split_once(':') else { return Ok((v.to_owned(), [6.0, -0.35, 0.0])) };
    let parts: Vec<f64> = offset.split(',').filter_map(|p| p.trim().parse().ok()).collect();
    match parts[..] {
        [dx, dy, dz] if offset.split(',').count() == 3 => Ok((name.to_owned(), [dx, dy, dz])),
        _ => Err(format!("bad offset {offset:?} in --spawn: three numbers, dx,dy,dz")),
    }
}

fn parse_args() -> Result<Args, String> {
    sw_core::logic::screens::DRAW_NEAR.store(sw_core::logic::screens::NEAR, std::sync::atomic::Ordering::Relaxed);
    let mut args = Args {
        server_dir: PathBuf::from("."),
        bind_ip: Ipv4Addr::UNSPECIFIED,
        unlisted: false,
        debug: false,
        world: None,
        skip_character_editor: false,
        ghost: false,
        ghost_at: None,
        spawn: Vec::new(),
        rom: None,
        spawn_at: None,
        no_physics: false,
        addons: false,
        persist: true,
        script_http: true,
        move_spawned: false,
        replay: None,
        record: None,
        spawn_after_ms: None,
        ticks: None,
    };
    let mut physics = None;
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        match a.as_str() {
            "+server_dir" => {
                args.server_dir = it.next().ok_or("+server_dir needs a directory")?.into();
            }
            "+bind_ip" => {
                let v = it.next().ok_or("+bind_ip needs an address")?;
                args.bind_ip = v.parse().map_err(|_| format!("bad IPv4 address {v:?}"))?;
            }
            "--unlisted" => args.unlisted = true,
            "--debug" | "--trace" => args.debug = true,
            "--world" => {
                args.world = Some(it.next().ok_or("--world needs a capture file")?.into());
            }
            "--skip-character-editor" => args.skip_character_editor = true,
            "--ghost" => args.ghost = true,
            "--ghost-at" => {
                let v = it.next().ok_or("--ghost-at needs x,y,z")?;
                let numbers: Vec<f64> = v.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                args.ghost_at = Some(<[f64; 3]>::try_from(numbers).map_err(|_| format!("--ghost-at {v}: not three numbers"))?);
                args.ghost = true;
            }
            "--spawn" => {
                let v = it.next().ok_or("--spawn needs a vehicle name")?;
                args.spawn.push(parse_spawn(&v)?);
            }
            "--rom" => args.rom = Some(it.next().ok_or("--rom needs a folder")?.into()),
            "--spawn-at" => {
                let v = it.next().ok_or("--spawn-at needs x,y,z")?;
                let numbers: Vec<f64> = v.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                args.spawn_at = Some(<[f64; 3]>::try_from(numbers).map_err(|_| format!("--spawn-at {v}: not three numbers"))?);
            }
            "--no-physics" => args.no_physics = true,
            "--physics" => {
                let v = it.next().ok_or("--physics needs bullet or rapier")?;
                physics = Some(match v.as_str() {
                    "bullet" if sw_core::space::backend::BULLET_BUILT => sw_core::space::Backend::Bullet,
                    "bullet" => return Err("--physics bullet: this program was built without Bullet (the feature `bullet`)".into()),
                    "rapier" => sw_core::space::Backend::Rapier,
                    _ => return Err(format!("--physics {v}: bullet or rapier")),
                });
            }
            "--addons" => args.addons = true,
            "--persist" => args.persist = true,
            "--no-persist" => args.persist = false,
            "--stiff-groups" => sw_core::joint::LOOSE_GROUPS.store(false, std::sync::atomic::Ordering::Relaxed),
            "--free-power" => sw_core::drive::power::FREE_POWER.store(true, std::sync::atomic::Ordering::Relaxed),
            "--live-video" => sw_server::motion::LIVE_VIDEO.store(true, std::sync::atomic::Ordering::Relaxed),
            "--client-no-scripts" => sw_server::vehicle::CLIENT_NO_SCRIPTS.store(true, std::sync::atomic::Ordering::Relaxed),
            // Not the original's, on unless told 0: `sw_core::logic::screens`.
            "--draw-scripts" => {
                let v = it.next().ok_or("--draw-scripts needs metres, e.g. 15, or 0")?;
                let m: u32 = v.parse().map_err(|_| format!("bad --draw-scripts {v:?}"))?;
                sw_core::logic::screens::DRAW_NEAR.store(m, std::sync::atomic::Ordering::Relaxed);
            }
            // Not the original's: microcontroller Lua gets 50 ms a call, not
            // 1000, and one script over it stops its whole microcontroller.
            "--lua-guard" => {
                sw_script::TIME_LIMIT_MS.store(50, std::sync::atomic::Ordering::Relaxed);
                sw_core::chip::LUA_GUARD.store(true, std::sync::atomic::Ordering::Relaxed);
            }
            // Not the original's: `async.httpGet` of microcontroller Lua
            // asks nobody.
            "--no-script-http" => args.script_http = false,
            "--move-spawned" => args.move_spawned = true,
            // Not the original's (it lets fast missiles pass through each
            // other): `reference/notes/fast_crossing.md`.
            // Not the original's: Lua scripts only to players this near
            // (`sw_server::sparse::SCRIPTS_NEAR`).
            "--scripts-near" => {
                let v = it.next().ok_or("--scripts-near needs metres, e.g. 100")?;
                let m: u32 = v.parse().map_err(|_| format!("bad --scripts-near {v:?}"))?;
                sw_server::sparse::SCRIPTS_NEAR.store(m, std::sync::atomic::Ordering::Relaxed);
            }
            "--fast-contacts" => {
                let v = it.next().ok_or("--fast-contacts needs metres per sub-step, e.g. 0.25")?;
                let m: f64 = v.parse().map_err(|_| format!("bad --fast-contacts {v:?}"))?;
                if !(m > 0.0 && m.is_finite()) {
                    return Err(format!("--fast-contacts {v}: a length above 0 (m)"));
                }
                sw_core::space::backend::FAST_CONTACTS.store(m.to_bits(), std::sync::atomic::Ordering::Relaxed);
            }
            // How many threads one spawned vehicle is read with (the tick
            // is not one of them): `sw_server::vehicle::READ_THREADS`.
            "--read-threads" => {
                let v = it.next().ok_or("--read-threads needs a number, e.g. 2")?;
                let n: usize = v.parse().map_err(|_| format!("bad --read-threads {v:?}"))?;
                if !(1..=16).contains(&n) {
                    return Err(format!("--read-threads {v}: 1 to 16"));
                }
                sw_server::vehicle::READ_THREADS.store(n, std::sync::atomic::Ordering::Relaxed);
                // Its microprocessors' scripts are loaded with as many.
                sw_core::logic::SCRIPT_THREADS.store(n, std::sync::atomic::Ordering::Relaxed);
            }
            // `sw_core::workers::THREADS`: the water and air on the bodies.
            "--physics-threads" => {
                let v = it.next().ok_or("--physics-threads needs a number, e.g. 2")?;
                let n: usize = v.parse().map_err(|_| format!("bad --physics-threads {v:?}"))?;
                if !(1..=16).contains(&n) {
                    return Err(format!("--physics-threads {v}: 1 to 16"));
                }
                sw_core::workers::THREADS.store(n, std::sync::atomic::Ordering::Relaxed);
            }
            // `sw_server::physics::LOGIC_THREADS`.
            "--logic-threads" => {
                let v = it.next().ok_or("--logic-threads needs a number, e.g. 2")?;
                let n: usize = v.parse().map_err(|_| format!("bad --logic-threads {v:?}"))?;
                if !(1..=16).contains(&n) {
                    return Err(format!("--logic-threads {v}: 1 to 16"));
                }
                sw_server::physics::LOGIC_THREADS.store(n, std::sync::atomic::Ordering::Relaxed);
            }
            "--replay" => {
                args.replay = Some(it.next().ok_or("--replay needs a capture file")?.into());
            }
            "--record" => {
                args.record = Some(it.next().ok_or("--record needs a file to write")?.into());
            }
            "--answer-spawn" => {
                let v = it.next().ok_or("--answer-spawn needs a delay in milliseconds")?;
                args.spawn_after_ms = Some(v.parse().map_err(|_| format!("bad delay {v:?}"))?);
            }
            "--ticks" => {
                let v = it.next().ok_or("--ticks needs a number")?;
                args.ticks = Some(v.parse().map_err(|_| format!("bad tick count {v:?}"))?);
            }
            "-h" | "--help" => return Err(String::new()),
            other => return Err(format!("unknown argument {other:?}")),
        }
    }
    // The original's own library wherever the program has it.
    let built = if sw_core::space::backend::BULLET_BUILT { sw_core::space::Backend::Bullet } else { sw_core::space::Backend::Rapier };
    sw_core::space::set_backend(physics.unwrap_or(built));
    if args.world.is_some() && args.replay.is_some() {
        return Err("--world and --replay cannot be used together".into());
    }
    if args.replay.is_some() && (args.ghost || args.skip_character_editor || !args.spawn.is_empty()) {
        return Err("--ghost, --skip-character-editor and --spawn need a world: they cannot be used with --replay".into());
    }
    Ok(args)
}

/// Watches stdin for a stop command. End of input (no console, service
/// manager) just ends the watcher; it does not stop the server.
fn spawn_stdin_watcher() -> mpsc::Receiver<()> {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        for line in std::io::stdin().lock().lines() {
            let Ok(line) = line else { break };
            if matches!(line.trim(), "quit" | "exit" | "stop") {
                let _ = tx.send(());
                break;
            }
        }
    });
    rx
}

/// SIGINT / SIGTERM handling, so Ctrl+C and service managers get the same
/// orderly shutdown as `quit` (clients are told before the process exits).
#[cfg(unix)]
mod signals {
    use std::sync::atomic::{AtomicBool, Ordering};

    static STOP: AtomicBool = AtomicBool::new(false);

    const SIGINT: i32 = 2;
    const SIGTERM: i32 = 15;

    extern "C" {
        /// `signal(2)` from the C library std already links against.
        fn signal(signum: i32, handler: extern "C" fn(i32)) -> usize;
    }

    extern "C" fn on_signal(_signum: i32) {
        // Only an atomic store: the one thing that is safe in a handler.
        STOP.store(true, Ordering::SeqCst);
    }

    pub fn install() {
        // SAFETY: `signal` is the libc function with this signature; the
        // handler is async-signal-safe and lives for the whole program.
        unsafe {
            signal(SIGINT, on_signal);
            signal(SIGTERM, on_signal);
        }
    }

    pub fn requested() -> bool {
        STOP.load(Ordering::SeqCst)
    }
}

#[cfg(not(unix))]
mod signals {
    pub fn install() {}

    pub fn requested() -> bool {
        false
    }
}

/// Runs one tick and writes out what it logged.
fn tick<L: Link, V: TicketVerifier>(
    server: &mut Server<L, V>,
    now_ms: u64,
    before_tick: &mut impl FnMut(&mut Server<L, V>, u64),
) {
    before_tick(server, now_ms);
    server.tick(now_ms);
    for entry in server.take_log() {
        log::entry(&entry);
    }
}

/// Runs the tick loop until stopped. `before_tick` is called at the start of
/// every tick (platform callbacks, server-browser refresh).
fn run<L: Link, V: TicketVerifier>(
    server: &mut Server<L, V>,
    ticks: Option<u64>,
    players_file: Option<&Path>,
    mut persist: Option<Persist>,
    mut before_tick: impl FnMut(&mut Server<L, V>, u64),
) {
    let stop = spawn_stdin_watcher();
    // Installed here, after any platform SDK has set itself up.
    signals::install();
    let period = Duration::from_millis(u64::from(PERIOD_MS));
    // How long the ticks since the last status took: all together, how
    // many, and the longest.
    let (mut busy, mut ran, mut worst) = (Duration::ZERO, 0u32, Duration::ZERO);
    let mut saved: Option<Vec<(u64, sw_proto::Object)>> = None;
    // Writes the players' characters down when they have changed, where no
    // world is saved with them.
    let with_world = persist.is_some();
    let mut save = |server: &Server<L, V>, why: &str| {
        let Some(path) = players_file.filter(|_| !with_world) else { return };
        let characters = server.characters_to_keep();
        if saved.as_ref() == Some(&characters) || (saved.is_none() && characters.is_empty()) {
            return;
        }
        match sw_server::save::store(path, &characters) {
            Ok(()) => {
                log_info!("save: {} character(s) of players written to {} ({why})", characters.len(), path.display());
                saved = Some(characters);
            }
            Err(e) => log_error!("save: {}: {e}", path.display()),
        }
    };

    log_info!("running, paced as the original: a tick at most every {ITERATION_MS} ms, at most one to make up after a long one");
    let started = Instant::now();
    // The original's logic thread (`sub_1406912A0` / `sub_140692E80`): one
    // iteration reads the clock, runs a tick if the gate lets it, and lasts
    // until the clock reads 16 ms more.
    let clock = MsClock::new(started);
    let mut pace = Pace::new();
    let mut last_status = started;
    let mut last_save = started;
    // Not the original's: a tick slower than `SW_SLOW_TICK_MS` (30; 0 is
    // off) is logged with where its time went, at most once a second.
    let slow_ms: u64 = std::env::var("SW_SLOW_TICK_MS").ok().and_then(|v| v.parse().ok()).unwrap_or(30);
    if slow_ms > 0 {
        sw_core::prof::set_on(true);
        sw_core::prof::take();
    }
    let mut last_slow = started;
    loop {
        let start = clock.now();
        if pace.due(start) {
            let began = Instant::now();
            tick(server, started.elapsed().as_millis() as u64, &mut before_tick);
            pace.ticked();
            let took = began.elapsed();
            server.paced(took.saturating_sub(period));
            busy += took;
            ran += 1;
            worst = worst.max(took);
            if slow_ms > 0 {
                let zones = sw_core::prof::take();
                if took.as_millis() as u64 >= slow_ms && last_slow.elapsed() >= Duration::from_secs(1) {
                    last_slow = Instant::now();
                    let mut zones: Vec<_> = zones.into_iter().filter(|z| z.1 >= Duration::from_micros(300)).collect();
                    zones.sort_by_key(|z| std::cmp::Reverse(z.1));
                    let parts: Vec<String> = zones.iter().take(10).map(|(name, d, n)| format!("{:.1} ms {} x{n}", d.as_secs_f64() * 1000.0, name.trim())).collect();
                    log_info!("slow tick {}: {:.1} ms: {}", server.tick, took.as_secs_f64() * 1000.0, parts.join("; "));
                }
            }
            if ticks.is_some_and(|n| server.tick >= n) {
                break;
            }
        }
        if stop.try_recv().is_ok() || signals::requested() {
            log_info!("stop requested");
            break;
        }
        let now = Instant::now();
        if now.duration_since(last_status) >= STATUS_INTERVAL {
            last_status = now;
            let mean = if ran == 0 { 0.0 } else { busy.as_secs_f64() * 1000.0 / f64::from(ran) };
            let scripted = if sw_server::vehicle::CLIENT_NO_SCRIPTS.load(std::sync::atomic::Ordering::Relaxed) {
                let (blocks, bytes) = sw_server::sparse::take_script_state_sent();
                format!("; script-stripped vehicles' state: {blocks} block(s), {} KB", bytes / 1024)
            } else {
                String::new()
            };
            let met = sw_server::physics::take_logic_met_balls();
            let met = if met > 0 { format!("; logic side by side: {met} ray(s) met a ball moved before them") } else { String::new() };
            let events = sw_server::alias::take_event_counts_line();
            log_info!(
                "status: {}; {ran} tick(s) since the last status, {mean:.2} ms each on average, the longest {:.1} ms{scripted}{met}{events}",
                server.status(),
                worst.as_secs_f64() * 1000.0
            );
            (busy, ran, worst) = (Duration::ZERO, 0, Duration::ZERO);
        }
        if now.duration_since(last_save) >= SAVE_INTERVAL {
            last_save = now;
            save(server, "autosave");
            if let Some(p) = persist.as_mut() {
                save_world(server, p, "autosave", false);
            }
        }
        // Not while the last one is being written: what is asked for then
        // waits, and a later name takes its place (one name, game+843096,
        // `sub_140613750`).
        if !persist.as_ref().is_some_and(Persist::is_writing) {
            if let Some(name) = server.take_save_request() {
                save(server, "asked for");
                match persist.as_mut() {
                    Some(p) => {
                        // Whatever the name, the server's own first, as the
                        // original its saves/autosave_server.
                        save_world(server, p, "asked for", false);
                        if let Some(name) = name.filter(|name| !p.is_own(name)) {
                            save_world_as(server, p, &name);
                        }
                    }
                    None => log_warn!("save: asked for, but the world is not kept (--no-persist, or no save_name): the players' characters only"),
                }
            }
        }
        if let Some(p) = persist.as_mut() {
            report(p.saver.finished(), p.saver.path());
            if let Some(other) = p.other.as_mut() {
                report(other.finished(), other.path());
            }
        }
        clock.wait_from(start, ITERATION_MS);
    }

    // Tell clients we are leaving and give the notice a moment to go out.
    if server.connection_count() > 0 {
        log_info!("disconnecting {} connection(s)", server.connection_count());
        server.shutdown(started.elapsed().as_millis() as u64);
        for _ in 0..10 {
            std::thread::sleep(period);
            tick(server, started.elapsed().as_millis() as u64, &mut before_tick);
        }
    }
    server.finish_access_lists();
    for entry in server.take_log() {
        log::entry(&entry);
    }
    save(server, "shutting down");
    if let Some(p) = persist.as_mut() {
        save_world(server, p, "shutting down", true);
        p.wait_for_other();
        // One asked for and not taken up yet.
        if let Some(name) = server.take_save_request().flatten().filter(|name| !p.is_own(name)) {
            save_world_as(server, p, &name);
            p.wait_for_other();
        }
    }

    let elapsed = started.elapsed().as_secs_f64();
    log_info!(
        "stopped after {} ticks in {:.2} s ({:.1} per second); {}",
        server.tick,
        elapsed,
        server.tick as f64 / elapsed.max(1e-9),
        server.status()
    );
}

/// What is kept of the world, and where (not with `--no-persist`).
struct Persist {
    saver: sw_server::save::Saver,
    /// The last save of another name (`?save <name>`).
    other: Option<sw_server::save::Saver>,
    /// The map all of them are of.
    map: SavedMap,
    /// The custom menu's settings as the configuration makes them.
    config_menu: Option<Vec<u8>>,
    /// The vehicles put in at every start (`--spawn`): not kept.
    leave_out: Vec<u32>,
    /// Whether the players' characters are written with it.
    players: bool,
}

impl Persist {
    /// Whether `name` is the folder this server's own save is in.
    fn is_own(&self, name: &str) -> bool {
        let folder = self.saver.path().parent().and_then(Path::file_name);
        folder.is_some_and(|f| f.eq_ignore_ascii_case(name))
    }

    /// Whether a save is still being written.
    fn is_writing(&self) -> bool {
        self.saver.is_running() || self.other.as_ref().is_some_and(sw_server::save::Saver::is_running)
    }

    /// Waits for the save of another name, if one is being written.
    fn wait_for_other(&mut self) {
        if let Some(other) = self.other.as_mut() {
            report(other.wait(), other.path());
        }
    }
}

/// `?save <name>`: the whole save under another name, beside the server's
/// own, to be started from by naming it in the configuration.
fn save_world_as<L: Link, V: TicketVerifier>(server: &mut Server<L, V>, p: &mut Persist, name: &str) {
    let Some(saves) = p.saver.path().parent().and_then(Path::parent) else { return };
    let dir = saves.join(name);
    let lock = match sw_server::save::FolderLock::take(&dir, Duration::ZERO) {
        Ok(Some((lock, _))) => lock,
        Ok(None) => {
            log_error!("save: {} is in use by another server; nothing is written there", dir.display());
            return;
        }
        Err(e) => {
            log_error!("save: {}: {e}", dir.display());
            return;
        }
    };
    if let Err(e) = p.map.store(&dir) {
        log_error!("save: {}: {e}", dir.display());
        return;
    }
    let Some(save) = server.world_to_keep(p.config_menu.as_deref(), &p.leave_out) else { return };
    let mut saver = sw_server::save::Saver::new(dir.join("world.bin"));
    let beside = sw_server::save::Beside { addons: addon_savedata(server), players: Some(server.characters_to_keep()), lock: Some(lock) };
    saver.start(save, p.saver.path(), beside);
    log_info!("save: the world copied for writing to {} (asked for)", dir.display());
    p.other = Some(saver);
}

/// Takes a copy of the world and of the players' characters on this thread
/// and has it written on the saver's; `at_the_end`, waits for any writing
/// still going on and writes on this thread, before the process ends.
fn save_world<L: Link, V: TicketVerifier>(server: &mut Server<L, V>, p: &mut Persist, why: &str, at_the_end: bool) {
    if at_the_end {
        report(p.saver.wait(), p.saver.path());
    } else if p.saver.is_running() {
        log_warn!("save: the world is still being written from the last time; this one ({why}) is left out");
        return;
    }
    let started = Instant::now();
    let Some(save) = server.world_to_keep(p.config_menu.as_deref(), &p.leave_out) else { return };
    let beside = sw_server::save::Beside { addons: addon_savedata(server), players: p.players.then(|| server.characters_to_keep()), lock: None };
    let copied = started.elapsed().as_secs_f64() * 1000.0;
    let vehicles = save.vehicles.len();
    let own = p.saver.path().to_owned();
    if at_the_end {
        report(Some(sw_server::save::write_save(&own, &save, &own, &beside)), &own);
    } else if p.saver.start(save, &own, beside) {
        log_info!("save: the world copied in {copied:.2} ms for writing ({why}): {vehicles} vehicle(s)");
    }
}

/// The addons' `g_savedata` as it goes beside the world (`addons.bin`): the
/// original keeps it in the save (`sub_1404A5FF0`).
fn addon_savedata<L: Link, V: TicketVerifier>(server: &Server<L, V>) -> sw_server::save::AddonSavedata {
    server.sessions().addons().map(|_| server.addon_savedata())
}

/// The addons' `g_savedata` saved beside the world, for a world that was
/// saved: none written is none kept (the addons are still told
/// `onCreate(false)`).
fn read_addon_savedata(world: &Path) -> Vec<(String, sw_script::savedata::Saved)> {
    let path = world.with_file_name("addons.bin");
    let opened = sw_server::save::open_addons(&path);
    for note in &opened.notes {
        log_error!("save: {note}");
    }
    if !opened.entries.is_empty() {
        log_info!("save: the g_savedata of {} addon(s) as saved in {}", opened.entries.len(), path.display());
    }
    opened.entries
}

/// Says how a writing of the world went, once it is done.
fn report(result: Option<Result<sw_server::save::Written, String>>, path: &Path) {
    match result {
        Some(Ok(w)) => {
            if w.unwritten > 0 {
                log_warn!("save: {} object(s) of the world have no written form and are not in the save", w.unwritten);
            }
            log_info!(
                "save: the world written to {}: {} vehicle(s), {} character(s) of players, {} byte(s), in {:.1} + {:.1} ms",
                path.display(),
                w.vehicles,
                w.players,
                w.bytes,
                w.encode_ms,
                w.write_ms
            );
        }
        Some(Err(e)) => log_error!("save: the world could not be written: {e}"),
        None => {}
    }
}

/// The map a world is made of or was recorded in, given what the save's
/// folder is of ([`SavedMap::for_save`]).
fn map_for(save_dir: Option<&Path>, wanted: SavedMap, recorded: bool) -> Result<SavedMap, String> {
    save_dir.map_or(Ok(wanted.clone()), |dir| SavedMap::for_save(dir, wanted, recorded))
}

/// Puts the world as it was saved into the new or recorded one.
/// Returns whether the time of day stood and the weather's clock, and
/// whether the save may be written to (not when a damaged one could not be
/// put aside).
/// The drill rods it kept go to `rods`, to be put back once there is a
/// physics (`Server::restore_rods`), the ropes to `ropes`
/// (`Server::keep_ropes`), the addons' part of it to `addons`.
fn restore_world(world: &mut World, path: &Path, catalog: Option<&mut Catalog>, menu_now: Option<&[u8]>, rods: &mut Vec<sw_server::save::SavedRod>, ropes: &mut Option<sw_server::save::KeptRopes>, addons: &mut Option<sw_server::save::AddonWorld>) -> (Option<(bool, Option<u32>)>, bool) {
    // No tick waits yet: the vehicles are read with helpers.
    let _reading = sw_core::par::reading();
    match sw_server::save::load_world(path) {
        Ok(None) => {
            log_info!("save: there is no {} yet: the world starts as it is made or recorded", path.display());
            (None, true)
        }
        Ok(Some((saved, unreadable))) => {
            if unreadable > 0 {
                log_warn!("save: {unreadable} vehicle(s) of {} could not be read and are left out", path.display());
            }
            let done = saved.restore(world, catalog, menu_now);
            rods.clone_from(&saved.rods);
            *ropes = saved.scene.as_ref().and_then(|s| s.ropes.clone());
            // A save of before the addons' part was kept (`SWF5`) has none:
            // without an `addons.bin` no addon ever ran in it, and the first
            // ones make no environment locations, as in the original.
            let ran = path.with_file_name("addons.bin").exists();
            *addons = done.addon_world.or_else(|| (!ran).then(Default::default));
            for note in &done.notes {
                log_warn!("save: {note}");
            }
            log_info!(
                "save: the world as saved in {}: {} vehicle(s) back, {} tile(s) owned, time of day {}{}",
                path.display(),
                done.vehicles.len(),
                saved.owned.len(),
                saved.time_of_day,
                if saved.time_stands { ", standing" } else { "" }
            );
            (Some((saved.time_stands, saved.weather_clock)), true)
        }
        Err(e) => {
            log_error!("save: {}: {e}; the world starts as it is made or recorded", path.display());
            match sw_server::save::put_aside(path) {
                Ok(aside) => {
                    log_error!("save: the file was moved to {}, and a new one is written from now on", aside.display());
                    // What the addons kept is that world's.
                    let addons = path.with_file_name("addons.bin");
                    match sw_server::save::put_aside(&addons) {
                        Ok(aside) => log_error!("save: with it, what the addons kept of that world was moved to {}", aside.display()),
                        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                        Err(e) => log_error!("save: {} is of that world, and could not be moved aside: {e}", addons.display()),
                    }
                    (None, true)
                }
                Err(e) => {
                    log_error!("save: it could not be moved aside ({e}): the world is not saved in this run");
                    (None, false)
                }
            }
        }
    }
}

#[cfg(not(feature = "steam"))]
mod offline {
    //! Stand-ins for a build without a platform backend.
    use sw_net::{Incoming, Link, SendOutcome, SessionState};

    /// A link nothing ever arrives on.
    pub struct NoLink;

    impl Link for NoLink {
        fn send(&mut self, _: u64, _: u32, _: bool, _: &[u8]) -> SendOutcome {
            SendOutcome::Failed
        }
        fn receive(&mut self, _: u32, _: &mut Vec<Incoming>) {}
        fn close(&mut self, _: u64) {}
        fn session_state(&mut self, _: u64) -> SessionState {
            SessionState::Dead
        }
    }
}

/// The server runs on a thread with the stack the addons' callbacks may
/// need, called one from inside another (`sw_script::addon::STACK`).
fn main() -> ExitCode {
    let server = std::thread::Builder::new().name("server".to_owned()).stack_size(sw_script::addon::STACK).spawn(serve);
    match server.map(std::thread::JoinHandle::join) {
        Ok(Ok(code)) => code,
        _ => ExitCode::FAILURE,
    }
}

fn serve() -> ExitCode {
    let args = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            if !e.is_empty() {
                eprintln!("error: {e}\n");
            }
            eprintln!("{USAGE}");
            return if e.is_empty() { ExitCode::SUCCESS } else { ExitCode::from(2) };
        }
    };
    if args.debug {
        log::set_max_level(Level::Debug);
    }
    sw_core::caught::end_with_any_other();
    if args.script_http {
        sw_server::http::serve_scripts();
    }

    let config_path = args.server_dir.join(CONFIG_FILE_NAME);
    let (mut cfg, created) = match ServerConfig::load_or_create(&args.server_dir) {
        Ok(v) => v,
        Err(e) => {
            log_error!("{}: {e}", config_path.display());
            return ExitCode::FAILURE;
        }
    };
    log_info!("{} {}", if created { "created" } else { "loaded" }, config_path.display());
    log_info!(
        "server \"{}\": game port {}, query port {}, max players {}, password {}, seed {}, save \"{}\"",
        cfg.name,
        cfg.port,
        platform::query_port(&cfg),
        cfg.max_players,
        if cfg.password.is_empty() { "off" } else { "on" },
        cfg.seed,
        cfg.save_name
    );
    log_info!(
        "access: {} admin(s), {} authorized, whitelist {}, {} banned",
        cfg.admins.len(),
        cfg.authorized.len(),
        if cfg.whitelist.is_empty() { "off".to_owned() } else { format!("on ({} account(s))", cfg.whitelist.len()) },
        cfg.blacklist.len()
    );
    let replay = match &args.replay {
        Some(path) => match Replay::load(path) {
            Ok(replay) => {
                log_info!("replay: loaded {}: {}", path.display(), replay.summary());
                Some(replay)
            }
            Err(e) => {
                log_error!("replay: {}: {e}", path.display());
                return ExitCode::FAILURE;
            }
        },
        None => None,
    };
    let event_flags = sw_server::config::event_flags(std::time::SystemTime::now());
    // Vehicle files an admin can spawn with ?vehicle, and --spawn at the start.
    let vehicles = Library::new(args.server_dir.join("vehicles"));
    if args.replay.is_none() {
        let names = vehicles.names();
        log_info!(
            "vehicles: {} file(s) to spawn from in {}{}",
            names.len(),
            vehicles.dir().display(),
            if names.is_empty() { String::new() } else { format!(": {}", names.join(", ")) }
        );
    }
    // What vehicles are built from: the game's component definitions.
    let rom = args.rom.clone().unwrap_or_else(|| args.server_dir.join("rom"));
    let definitions = rom.join("data").join("definitions");
    let mut catalog = match std::fs::read_dir(&definitions) {
        Ok(files) => {
            let count = files.flatten().filter(|f| f.path().extension().is_some_and(|e| e == "xml")).count();
            log_info!("definitions: {count} kind(s) of component in {}", definitions.display());
            Some(Catalog::new(&definitions))
        }
        Err(e) => {
            log_warn!(
                "definitions: {}: {e}; without the game's component definitions vehicles cannot be spawned from a workbench, and others are shown off their place (see --rom)",
                definitions.display()
            );
            None
        }
    };
    // The save: under saves/<save_name>/ of the server directory.
    let save_dir = (!cfg.save_name.is_empty()).then(|| args.server_dir.join("saves").join(&cfg.save_name));
    // One server at a time uses it, from here to the end of the process.
    // One that is only just stopping is waited for.
    let mut _lock = None;
    if let Some(dir) = &save_dir {
        match sw_server::save::FolderLock::take(dir, Duration::from_secs(10)) {
            Ok(Some((lock, trouble))) => {
                if let Some(e) = trouble {
                    log_warn!("save: {} cannot be locked ({e}): that no other server uses it is not checked", dir.display());
                }
                _lock = Some(lock);
            }
            Ok(None) => {
                log_error!(
                    "save: {} is in use by another server that is running: two of them would write over each other's world. Stop that one, or give this one another save_name in its configuration",
                    dir.display()
                );
                return ExitCode::FAILURE;
            }
            // Said again where it is written to.
            Err(e) => log_warn!("save: {}: {e}: that no other server uses it is not checked", dir.display()),
        }
    }
    // The parts of mods: the server's own, then those that vehicles of the
    // save brought, whose folder is kept up from then on.
    let packs_dir = save_dir.as_ref().filter(|_| args.persist && cfg.component_mods).map(|dir| dir.join("components"));
    let mods: Vec<PathBuf> = cfg.mods.iter().map(|path| args.server_dir.join(path)).collect();
    for dir in mods.iter().filter(|dir| !dir.is_dir()) {
        log_warn!("mods: there is no folder {}", dir.display());
    }
    sw_core::mods::set_folders(mods.clone());
    // Before anything of the world is made, as the original (0x1406E77CC).
    match sw_core::constants::load(&rom) {
        Ok(changed) if changed.is_empty() => {}
        Ok(changed) => log_info!("physics: data/game_constants.xml changes {}", changed.join(", ")),
        Err(e) => log_warn!("physics: {e}: the game's own constants are used"),
    }
    let mut mod_parts = Vec::new();
    if let Some(catalog) = catalog.as_mut() {
        let (taken, errors) = sw_core::mods::load(catalog, &mods, &rom, packs_dir.as_deref(), cfg.component_mods);
        if !taken.is_empty() {
            log_info!("definitions: {} part(s) of mods", taken.len());
        }
        mod_parts = taken;
        for error in errors {
            log_warn!("definitions: {error}");
        }
    }
    let mut persist = None;
    let mut kept_clock = None;
    let mut kept_rods = Vec::new();
    let mut kept_ropes = None;
    let mut addon_saved = None;
    let mut addon_world = None;
    let mut map = SavedMap::of(&cfg);
    let mut recorded = false;
    // The world: a recorded one when it is given, else a new one, as the
    // original makes it of the seed and the game's files.
    let made = match &args.world {
        Some(path) => match Replay::load(path).and_then(|recording| World::from_replay(&recording)) {
            Ok(world) => {
                log_info!("world: taken from {}: {}", path.display(), world.summary());
                map = match map_for(save_dir.as_deref(), SavedMap::of_recording(&world, &cfg), true) {
                    Ok(map) => map,
                    Err(e) => {
                        log_error!("save: {e}");
                        return ExitCode::FAILURE;
                    }
                };
                recorded = true;
                Some(world)
            }
            Err(e) => {
                log_error!("world: {}: {e}", path.display());
                return ExitCode::FAILURE;
            }
        },
        None if replay.is_none() && generate::possible(&rom) => {
            // A save's map is the save's, as in the original.
            let asked = map;
            map = match map_for(save_dir.as_deref(), asked.clone(), false) {
                Ok(map) => map,
                Err(e) => {
                    log_error!("save: {e}");
                    return ExitCode::FAILURE;
                }
            };
            if map != asked {
                let line = |map: &SavedMap| map.to_string().replace('\n', ", ");
                log_warn!(
                    "save: \"{}\" is of another map than the configuration's, and is made again: {}; the configuration's ({}) is for a new world, under another save_name",
                    cfg.save_name,
                    line(&map),
                    line(&asked)
                );
                map.put_into(&mut cfg);
            }
            let began = Instant::now();
            match generate::generate(&rom, &generate::Plan { mod_parts, ..generate::Plan::of(&cfg, event_flags) }) {
                Ok(world) => {
                    log_info!("world: made in {:.1} s: {}", began.elapsed().as_secs_f64(), world.summary());
                    Some(world)
                }
                Err(e) => {
                    log_error!("world: {e}");
                    return ExitCode::FAILURE;
                }
            }
        }
        None => None,
    };
    if made.is_none() && (args.ghost || args.skip_character_editor || !args.spawn.is_empty()) {
        log_error!(
            "--ghost, --skip-character-editor and --spawn need a world: give the game's files with --rom (there is no data/tiles in {}), or a recorded world with --world",
            rom.display()
        );
        return ExitCode::FAILURE;
    }
    if args.persist && made.is_some() && save_dir.is_none() {
        log_warn!("save: save_name is empty in the configuration: the world is not kept");
    }
    let world = match made {
        Some(mut world) => {
            // A recording has the settings of the server it was made on; this
            // server's are in its own configuration.
            if let Err(e) = world.set_settings(&cfg.game_settings(event_flags)) {
                log_error!("world: the game settings of the configuration cannot be sent: {e}");
                return ExitCode::FAILURE;
            }
            // So is the money a new career starts with.
            world.set_starting_currency(cfg.starting_currency);
            // So is whether the world has wildlife (event 164).
            if let Err(e) = world.set_wildlife_enabled(cfg.wildlife_enabled) {
                log_error!("world: the configuration's wildlife_enabled cannot be sent: {e}");
                return ExitCode::FAILURE;
            }
            if !cfg.wildlife_enabled {
                log_info!("world: no wildlife (no fish): wildlife_enabled is off in the configuration");
            }
            if let Some(at) = args.spawn_at {
                world.set_spawn_position(at);
                log_info!("world: players spawn at ({:.1}, {:.1}, {:.1}) instead", at[0], at[1], at[2]);
            }
            if args.skip_character_editor {
                world.set_characters_generated(true);
                log_info!("world: new characters are marked as having had their looks chosen");
            }
            // Beside the save, and before anything is kept in it: which map
            // it is of.
            if let Some(Err(e)) = save_dir.as_ref().map(|dir| map.store(dir)) {
                log_error!("save: which map this is could not be written down: {e}");
            }
            let config_menu = world.recorded(135).map(<[u8]>::to_vec);
            if let Some(dir) = save_dir.as_ref().filter(|_| args.persist) {
                let path = dir.join("world.bin");
                let (clock, writable) = match std::fs::create_dir_all(dir) {
                    Ok(()) => restore_world(&mut world, &path, catalog.as_mut(), config_menu.as_deref(), &mut kept_rods, &mut kept_ropes, &mut addon_world),
                    Err(e) => {
                        log_error!("save: {}: {e}; the world is not kept in this run", dir.display());
                        (None, false)
                    }
                };
                kept_clock = clock;
                if clock.is_some() {
                    addon_saved = Some(read_addon_savedata(&path));
                }
                if writable {
                    persist = Some(Persist { saver: sw_server::save::Saver::new(path), other: None, map: map.clone(), config_menu, leave_out: Vec::new(), players: false });
                }
            }
            // A recording's vehicles become this server's, unless the save
            // has them already (then none is left of those it can read).
            if let Some(catalog) = catalog.as_mut().filter(|_| recorded) {
                let (adopted, notes) = world.adopt_recorded(catalog);
                for note in notes {
                    log_warn!("world: {note}");
                }
                if adopted > 0 {
                    log_info!("world: {adopted} recorded vehicle(s) are vehicles of this server now");
                }
            }
            for (name, offset) in &args.spawn {
                let definitions = match vehicles.load(name, catalog.as_mut()) {
                    Ok(definitions) => definitions,
                    Err(e) => {
                        log_error!("--spawn {name}: {e}");
                        return ExitCode::FAILURE;
                    }
                };
                if let Some(reason) = definitions.iter().find_map(|d| d.unweighed.as_ref()).filter(|_| catalog.is_some()) {
                    log_warn!("--spawn {name}: its centre of mass is not known ({reason}); clients will show it off its place");
                }
                let [x, y, z] = world.spawn_position();
                let pos = [x + offset[0], y + offset[1], z + offset[2]];
                let ids = world.spawn_group(name, definitions, Transform { pos, ..Transform::default() });
                if let Some(p) = persist.as_mut() {
                    p.leave_out.extend(&ids);
                }
                for vehicle in world.spawned().iter().filter(|v| ids.contains(&v.id)) {
                    log_info!(
                        "world: vehicle {} spawned from {name:?} at ({:.1}, {:.1}, {:.1}): {} body(ies), {} component(s)",
                        vehicle.id,
                        pos[0],
                        pos[1],
                        pos[2],
                        vehicle.definition.bodies.len(),
                        vehicle.definition.components
                    );
                }
            }
            if args.move_spawned {
                world.circle_spawned();
                log_info!("world: the spawned vehicles fly a circle around where they were put");
            }
            Some(world)
        }
        None => None,
    };
    let recorder = match &args.record {
        Some(path) => match Recorder::create(path) {
            Ok(recorder) => {
                log_info!("recording what clients send to {} (handshakes left out)", path.display());
                Some(recorder)
            }
            Err(e) => {
                log_error!("record: {}: {e}", path.display());
                return ExitCode::FAILURE;
            }
        },
        None => None,
    };
    // The players' characters are kept between runs, as the original keeps
    // them in its save: under saves/<save_name>/ of the server directory.
    let mut players_file = None;
    let mut kept_characters = Vec::new();
    if let Some(dir) = save_dir.filter(|_| world.is_some()) {
        let path = dir.join("players.bin");
        let opened = sw_server::save::open_players(&path);
        for note in &opened.notes {
            log_error!("save: {note}");
        }
        kept_characters = opened.entries;
        if kept_clock.is_none() {
            sw_server::save::without_seats(&mut kept_characters);
        }
        players_file = Some(path).filter(|_| opened.writable);
    }
    if let Some(p) = persist.as_mut() {
        p.players = players_file.is_some();
    }
    if args.world.is_some() {
        log_warn!(
            "the world is a recorded one: what stands in it stays as recorded; the vehicles players spawn are simulated"
        );
    } else if world.is_some() {
        log_info!("the world is a new one: its creatures and people are left out");
    } else if replay.is_some() {
        log_warn!(
            "replay mode: every client is sent the recorded session of the original server and is alone in it; \
             the world is not simulated and nothing a client does is acted on"
        );
    } else {
        log_warn!(
            "there is no world: players can join but stay on the loading screen. A world is made from the game's files (--rom: there is no data/tiles in {}) or taken from a recording (--world)",
            rom.display()
        );
        if args.spawn_after_ms.is_some() {
            log_warn!("--answer-spawn is on: clients will be told to spawn without a world and are expected to crash");
        }
    }

    #[cfg(feature = "steam")]
    {
        let mut steam = match sw_server::steam::Steam::init(&cfg, args.bind_ip, !args.unlisted) {
            Ok(s) => s,
            Err(e) => {
                log_error!("Steam game server init failed: {e}");
                return ExitCode::FAILURE;
            }
        };
        log_info!(
            "steam: game server started ({}), tags \"{}\"",
            if args.unlisted { "unlisted" } else { "listed in the server browser" },
            platform::game_tags(&cfg, 0)
        );
        let mut server = Server::new(cfg, steam.link(), steam.verifier());
        server.set_trace(args.debug);
        server.set_config_file(config_path);
        server.set_ready_to_spawn_after(args.spawn_after_ms);
        server.set_event_flags(event_flags);
        server.set_mods(&args.server_dir);
        server.set_vehicle_library(vehicles);
        if let Some(catalog) = catalog {
            server.set_definitions(catalog);
        }
        server.prepare_off_tick(SPAWN_THREADS);
        if let Some(replay) = replay {
            server.set_replay(replay);
        }
        if let Some(world) = world {
            server.set_world(world);
            server.spawn_everyone_at_spawn(args.spawn_at.is_some());
            server.set_game(Some(rom.as_path()).filter(|r| r.join("data").join("tiles").is_dir()));
            if let Some((stands, weather_clock)) = kept_clock {
                server.set_time_stands(stands);
                if let Some(elapsed) = weather_clock {
                    server.set_weather_clock(elapsed);
                }
            }
            server.keep_ropes(kept_ropes);
            if !args.no_physics {
                server.set_physics(Some(rom.clone()).filter(|r| r.join("data").join("tiles").is_dir()));
                let rods = server.restore_rods(&kept_rods);
                if rods > 0 {
                    log_info!("save: {rods} drill rod(s) from earlier runs lie in the world");
                }
            }
            let kept = server.restore_characters(kept_characters);
            if kept > 0 {
                log_info!("save: {kept} character(s) of players from earlier runs stand in the world");
            }
            if args.ghost {
                server.add_ghost(args.ghost_at);
                log_info!("world: a ghost player takes turns being in the game");
            }
        }
        if let Some(saved) = addon_world.take() {
            server.set_addon_world(saved);
        }
        if args.addons {
            if let Some(saved) = addon_saved.take() {
                server.set_addon_savedata(saved);
            }
            server.load_addons(&args.server_dir);
        }
        if let Some(recorder) = recorder {
            server.set_recorder(recorder);
        }
        let mut announced = false;
        run(&mut server, args.ticks, players_file.as_deref(), persist, |s, now_ms| {
            if !announced && steam.logged_on() {
                announced = true;
                log_info!("steam: logged on, server SteamID {}", steam.server_steam_id());
            }
            for (account, why) in steam.frame(&s.config, s.player_count(), now_ms as u32) {
                // Steam reports this when the player's game exits as well
                // as for real authentication problems.
                log_warn!("steam: auth session of account {account} ended ({why}), disconnecting it");
                s.kick_account(account, now_ms);
            }
        });
    }

    #[cfg(not(feature = "steam"))]
    {
        let _ = (args.bind_ip, args.unlisted);
        log_warn!("built without the `steam` feature: no network transport, clients cannot connect");
        let mut server = Server::new(cfg, offline::NoLink, sw_server::handshake::RejectAll);
        server.set_trace(args.debug);
        server.set_config_file(config_path);
        server.set_ready_to_spawn_after(args.spawn_after_ms);
        server.set_event_flags(event_flags);
        server.set_mods(&args.server_dir);
        server.set_vehicle_library(vehicles);
        if let Some(catalog) = catalog {
            server.set_definitions(catalog);
        }
        server.prepare_off_tick(SPAWN_THREADS);
        if let Some(replay) = replay {
            server.set_replay(replay);
        }
        if let Some(world) = world {
            server.set_world(world);
            server.spawn_everyone_at_spawn(args.spawn_at.is_some());
            server.set_game(Some(rom.as_path()).filter(|r| r.join("data").join("tiles").is_dir()));
            if let Some((stands, weather_clock)) = kept_clock {
                server.set_time_stands(stands);
                if let Some(elapsed) = weather_clock {
                    server.set_weather_clock(elapsed);
                }
            }
            server.keep_ropes(kept_ropes);
            if !args.no_physics {
                server.set_physics(Some(rom.clone()).filter(|r| r.join("data").join("tiles").is_dir()));
                let rods = server.restore_rods(&kept_rods);
                if rods > 0 {
                    log_info!("save: {rods} drill rod(s) from earlier runs lie in the world");
                }
            }
            let kept = server.restore_characters(kept_characters);
            if kept > 0 {
                log_info!("save: {kept} character(s) of players from earlier runs stand in the world");
            }
            if args.ghost {
                server.add_ghost(args.ghost_at);
                log_info!("world: a ghost player takes turns being in the game");
            }
        }
        if let Some(saved) = addon_world.take() {
            server.set_addon_world(saved);
        }
        if args.addons {
            if let Some(saved) = addon_saved.take() {
                server.set_addon_savedata(saved);
            }
            server.load_addons(&args.server_dir);
        }
        if let Some(recorder) = recorder {
            server.set_recorder(recorder);
        }
        run(&mut server, args.ticks, players_file.as_deref(), persist, |_, _| {});
    }

    ExitCode::SUCCESS
}
