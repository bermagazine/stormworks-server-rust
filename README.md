# stormworks-rs

A dedicated server for **Stormworks: Build and Rescue**, rewritten in Rust.

**Discord:** <https://discord.gg/ckNkzAQEfn>

**Players do not need a modified client.** They join with the regular game from
Steam, with no mods or patches: they find the server in the list and play as on
any other. Physics, logic, microcontrollers and Lua follow the rules of the
original, so existing builds work without changes. Where the behaviour still
differs, it is listed under [Known bugs](#known-bugs).

| | |
|---|---|
| Game version | **v1.15.33** |
| Physics | Bullet 2.87 in double precision, the same library as the original |
| Platform | Linux (primary, tested on Ubuntu 24.04); also builds on Windows |
| Status | playable, with all main mechanics of the game; see [Known bugs](#known-bugs) and [Not implemented yet](#not-implemented-yet) |

The goal is the original's mechanics and physics, including the quirks that
builds rely on, on an architecture of its own: multithreaded and made for large
builds.

> This is an unofficial project, not affiliated with the game's developers. It
> contains no game files: the server needs the data of your own installed copy.

**Contents:** [Features](#features) · [Advantages](#advantages-over-the-original) ·
[Physics accuracy](#physics-accuracy) · [Known bugs](#known-bugs) ·
[Not implemented yet](#not-implemented-yet) · [Building](#building) ·
[Running](#running) · [Options](#options) · [Code layout](#code-layout)

## Features

- **Connection:** Steam registration, server browser, password, whitelist,
  admins, bans, Steam ticket and DLC checks.
- **Players:** characters, inventory, seats, chat, voice. Crates and other loose
  objects are picked up, carried and thrown, and handles pull their vehicle. A
  character is kept between visits.
- **Vehicles:** spawning from a workbench or a file, returning to the editor,
  wheels, tracks, skis, engines (modular ones included), propellers, rotors,
  wings, rocket and jet engines, pistons, hinges, doors, friction pads, winches,
  ropes, nets, sails, connectors, trains, steam, reactors, fluids and gases,
  electricity, oil rigs and pump jacks. Mods work, those that change the physics
  constants included, and players download them on joining as from the original.
- **Flooding:** water, air and gas pass through open doors, hatches, docked doors
  and breaches; a hull gets heavier, settles and sinks, and a boat floats in a
  flooded hold.
- **Logic:** logic gates, microcontrollers and their Lua, Lua blocks of mods,
  radios, radars, sonar, cameras, the handheld remote control, and sensors that feel
  distance, people, heat and radiation. Microphones, speakers and radios carry the
  players' voices.
- **Weapons:** guns, missiles with radar and laser seekers, warheads, bombs that
  hold on to what they are placed on, flares, fire, EMP.
- **Damage:** a damaged part works as a damaged one: hinges go loose, doors open,
  sensors and lamps flicker, engines and batteries catch fire, an overspeeding jet
  blows up. `vehicle_damage` in the config turns it on.
- **Firefighting:** extinguishers, hoses, nozzles and water cannons put fires out;
  forests burn, rain slows the fire down and water stops it.
- **World:** the map is made from the `seed` as the original makes it, with the
  arid and space DLC lands; terrain and collisions from the game's data, waves,
  weather, wind, time of day, tornadoes, volcanoes, buying islands. Trees stop vehicles and
  fall when hit hard or blown up.
- **Saves:** the world is saved every 10 minutes, on `?save` and at the end, and the next
  start goes on from it. Vehicles come back in the state they were left in: damage, fuel,
  charge, open doors, buttons, ammunition, ropes and what hangs on them. Every file has a
  checksum: a damaged one is put aside and the rest of the world is loaded.
- **NPCs and AI vehicles:** people sit, follow a player, are carried, burn, freeze,
  drown and shoot; AI drivers steer cars, boats, planes and helicopters along paths.
- **Animals:** fish swim and are caught with a rod or a net, sharks and whales live
  in the sea, a megalodon and a kraken attack ships; bears and wolves hunt, dogs
  fetch what is thrown.
- **Career:** money, buying islands, paying for and refunding vehicles,
  ammunition prices, fuel stocks, loot, research.
- **Addons:** `script.lua` of playlists, all 179 `server.*` functions,
  `server.httpGet`. The game's own addons run: rescue missions, cargo, fuel storage
  and trade, vendors, AI traffic.
- **Admin chat commands:** `?kick`, `?ban`, `?add_admin`, `?remove_admin`,
  `?add_auth`, `?remove_auth`, `?save`, `?reload_scripts`.

## Advantages over the original

- **Many threads.** Vehicle logic, water and air forces, collision checks, the
  physics solver and reading a build at spawn run on several cores, with the same
  results as on one.
- **Spawning does not stall the server.** A build is read on separate threads
  while the world keeps running. Data reaches players faster thanks to a
  configurable Steam send rate.
- **Terrain is prepared ahead** of moving vehicles.
- **Made to stand on the open internet.** One player's vehicles, scripts or requests are not
  to stop the server for the others: see [Limits](#limits). The checks that attack it are part
  of the tests: on the repaired code more than ten million random requests, 43,000 damaged
  vehicle files and 81,000 scripts written to take time and memory did not stop it.
- **Runs natively on Linux,** without Wine. An empty server spends about 0.2 ms
  of each 16 ms tick.
- **60, 120 or 180 physics steps per second,** as set in `server_config.xml`.
- **Touch screens that work on a dedicated server.** Many scripts pick a target or
  handle a button inside `onDraw`, which the original dedicated server never calls:
  a targeting system then works in single player and stays blind on a server. Here
  the server runs `onDraw` for monitors with a player nearby (`--draw-scripts`).
- **Extras the original does not have,** off by default: fast missiles no
  longer pass through each other, distant vehicles move smoothly, the Lua of
  distant vehicles does not load the client, a hung microcontroller script is
  stopped after 50 ms, and a build packed with heavy Lua slows only itself down.
- **Old recordings and saves still work:** data from versions up to v1.15.27 is
  converted to the new protocol automatically.

There has been no side-by-side speed measurement against the original server, so
no "N times faster" figure is given here.

## Physics accuracy

Measured against recordings of the original server: the same build and the same
key presses, compared tick by tick. Most of the recordings are of v1.15.26 and
v1.15.27, the newest of v1.15.33.

**The original does not repeat itself either.** The same scenario with the same
key presses, recorded twice on the original server, gives two different results:
commands arrive at slightly different ticks, and from there the motion is chaotic.
So no exact match is possible, and the fair question is whether this server is
further from the original than the original is from itself.

| Original against itself, two identical runs | Difference |
|---|---|
| A vehicle that came to rest | millimetres, but metres on the way there |
| Afloat, 30 seconds | 0.3–7 m and several degrees |
| A tractor drive, at the end | 45 m |
| An AI truck, at the end | 217 m |
| A helicopter flight, at the end | 292 m |
| State of parts and logic | 0.67 % of bytes |

This server against the original, 257 scenes, December 2026. The figure of a scene
is the distance between the two vehicles, averaged over the whole scene:

| Scenes | Median distance |
|---|---|
| Drops | 0.004 m |
| Afloat | 0.05 m |
| Short flights | 0.10 m |
| Drives | 0.18 m |
| Take-offs, towing, storms, sinking bodies | 0.52 m |
| Long flights of aircraft | 16.4 m |
| **All** | **0.10 m** (0.26 m before the fixes of December 2026, measured the same way) |

Half of the scenes stay within 10 cm of the original for at least 6.7 seconds and
within a metre for at least 20.6 seconds. The *average* over all scenes is 9.6 m: a few
scenes end hundreds of metres apart, mostly after a crash, a touch of the ground or
the sea floor, or a start inside the ground. There the outcome is chance: where it was
tried, this server's own runs scattered as far when moved by a few millimetres at the
start.

| What | Original | This server |
|---|---|---|
| Drop of a wheeled vehicle, every tick | — | within 0.04 mm |
| Turn rate of a car | −47.0 and 50.7 °/s | −45.8 and 50.6 °/s |
| Towing a trailer over 320–360 m, difference | — | 0.3–0.75 m |
| Speed of a very large ship | — | within 1 % |
| Rolling of ships, correlation | 1 | 0.98–1.00 |
| Sailing boat in a storm, correlation | 1 | 0.99 |
| Planes until the first touch of the ground | — | tenths of a metre |
| Landing gear at rest | — | within 0.1 mm |
| Fluids of a standing vehicle | — | bit-exact in all 19 snapshots |
| State of parts and logic | differs from itself in 0.67 % of bytes | about 0.4 % |

The rows on towing and on the very large ship are of December 2026, the others of
November 2026.

In short: boats, ships, cars, towing and logic are close to the original. Aircraft
match in free flight and drift apart after touching something.

## Known bugs

- After a hard crash, or when a vehicle appears inside the ground, it may end up tens
  of metres from where the original would have left it.
- Aircraft drift from the original after first touching the ground. A helicopter that
  hits a building with its blades may be turned the other way.
- Both servers lower their physics rate by themselves under load, and ropes under
  water then float instead of sinking. They do so at different moments, so a ship with
  vehicles tied down by ropes may sit up to half a degree and 7 cm differently.
- A fallen tree is solid ground for wheels: it is not pushed aside. Trunks thrown by
  an explosion spin a little differently.
- A vehicle placed by the map or by an addon cannot be taken into a workbench: it
  stays where it stands and the editor opens empty.
- A vehicle that an addon spawns is built within one tick: a very large ship stops
  the server for about a second, as on the original.
- A loose drill does not fall.
- Streams of water do not carry people and loose objects along.
- A thousand loose bodies on the ground take 150–200 ms of a tick, much as on the original.
- After a restart, people and AI vehicles placed by an addon have forgotten the state, target
  and team the addon gave them, until it gives them again.
- In long test runs an animal now and then, and once an item and a vehicle, were thrown far away
  for no reason found yet.

**Kept on purpose**

Builds and scripts rely on the original's quirks, so its bugs and exploits are
reproduced. One that surprises: on a dedicated server land predators bite only who is
right under them, because the original takes the place of their mouth from code that
only runs when the game is drawn.

**Deliberate differences**

- Parts of one vehicle that are stuck in each other stop colliding instead of
  being thrown apart.
- The impulse of an explosion is shared over the whole vehicle.
- Builds that make the original's loader hang are loaded.
- Everybody has one fishing lure.

### Limits

The original has none of these; there one player can freeze or end the server. They are far
above what builds are known to need (the largest one tried has 65,738 components, the one
with the most bodies 59).

| What | Limit |
|---|---|
| One vehicle file | 1000 separate bodies, 8 million blocks and faces |
| Vehicles loaded in one tick | 256, the rest follow in the next ticks |
| Heaps of bodies stuck in each other | above 8000 contacts at once they pass through each other until they are apart, those of the player with the most first; they still lie on the ground |
| Memory of scripts | 128 MB a script, 256 MB a vehicle, 512 MB a player, 2 GB in all; a player's first 64 MB are always there |
| Time of scripts, with `--lua-guard` | 50 ms a call; 8 ms a tick on average for one vehicle, 24 ms for all vehicles of a player who has more than three with scripts; loading one vehicle file 20 s |
| Places and speeds in requests | what is no number, or more than a million kilometres away, is refused; a body placed beyond 1000 km in a vehicle file is put at the vehicle's origin |
| Parts of a player's own mod | a part heavier than a million tonnes is left out |

One of them an honest player can meet: with `--lua-guard`, whoever has four or more
vehicles full of heavy scripts sees those scripts miss some ticks. The limits count for one
account, so several hostile accounts add up.

## Not implemented yet

- Animals do not hear vehicles and hand tools. They do hear shots, explosions and steps.
- The "Buoyancy Generation Failed" notice after a spawn is not shown.

Made after the original's code, but not yet compared with a running original: trains,
some fluid equipment, land animals, armed NPCs and fishing. The stock missions were
played from start to end by scripted players on both servers with the same results.

In a real v1.15.33 client these were looked at: joining, spawning vehicles and taking
seats, people, AI drivers, land animals, sharks and whales, a rescue mission, a volcano,
oil rigs, a new world with all 28 playlists of the game, and a saved world after a restart:
people, a driver in the seat, loose things and a rope between two vehicles were where they
had been. There has been no long session with several players on this version yet.

## Building

You need Rust and a C++ compiler (`g++` or Visual Studio). Steam support needs
Linux with glibc, or Windows.

```bash
cargo build --release -p sw-server --features steam,bullet
```

Without `bullet` the physics runs on rapier, a fallback that is less like the
original. Without `steam` the server builds, but nobody can connect to it.

Tests:

```bash
cargo test --workspace
```

The tests of `sw-server` build Bullet as well and so need the C++ compiler; with
`SW_PHYSICS=bullet` they run on it, otherwise on rapier. Some tests need the game's
files: set `SW_GAME_ROM` to the `rom` folder, or they check nothing. The tests that attack
the server take seconds; `SW_SOAK=1` and more lets them go on for minutes with other numbers.

## Running

Ready-made scripts for Linux (install into one folder, systemd service, watchdog)
are described in [deploy/README.md](deploy/README.md). By hand you need two
things.

### 1. Game data

The `rom` folder of an installed game, in `<server_dir>/rom` or given with
`--rom`. The server reads component definitions, terrain and the pieces of the map
from it: `data` as a whole and the `.phys` and `.anim` files of `meshes`.

### 2. The server

```bash
sw-server +server_dir FOLDER
```

The world is made from the `seed`, `base_island` and DLC switches of
`server_config.xml`, in a third of a second. As in the original, they count for a new
world only: a saved world keeps its map, and another `save_name` starts a new one.

`FOLDER` holds an ordinary `server_config.xml`; if there is none, it is created with
default values. To appear in the server list, open the query port, one above the
game port (25565/udp by default).

Stop it with `quit`, Ctrl+C or SIGTERM; players are notified.

### A world from a recording (optional)

The server can also take over the world of an original server from a recording of it,
made on Windows with the game (v1.15.33) installed and Steam running:

```bash
python tools/capture_original.py --game-dir "GAME_FOLDER" --server-exe "GAME_FOLDER/server64.exe"
python tools/strip_capture.py RECORDING.jsonl world.jsonl
sw-server +server_dir FOLDER --world world.jsonl
```

The first script starts the original server with settings of its own, joins it under
your Steam account and writes down what it sends. The second removes the client's side
of the recording, which holds the authentication ticket. The recording still contains
the player's name, so do not publish it. Recordings of v1.15.33, v1.15.27 and v1.15.26
work.

## Options

`sw-server --help` lists all of them.

| Option | What it does |
|---|---|
| `--world FILE` | the world from a recording of the original instead of one made from the seed |
| `--spawn-at x,y,z` | where players appear |
| `--rom FOLDER` | the game's data |
| `--addons` | run the addons of the playlists in the config |
| `--no-persist` | do not save the world and start a new one each time; by default everything is kept |
| `--no-script-http` | `async.httpGet` of microcontrollers does nothing. As in the original it otherwise reaches any port of the server's own machine (`127.0.0.1`, GET only), whoever built the vehicle |
| `--logic-threads N` | threads for vehicle logic (1 by default) |
| `--physics-threads N` | threads for physics |
| `--physics bullet\|rapier` | the physics library |

Improvements the original does not have:

| Option | What it does |
|---|---|
| `--draw-scripts 15` | run `onDraw` of monitors with a player within 15 m; on by default, `0` turns it off |
| `--fast-contacts 0.25` | fast missiles hit each other instead of passing through |
| `--live-video` | every moving vehicle is sent to everyone every 5 ticks, whatever the distance |
| `--scripts-near 100` | only players within 100 m receive a vehicle's Lua |
| `--lua-guard` | limits the time of microcontroller scripts, see [Limits](#limits); past it they take turns |

## Code layout

| Folder | What is in it |
|---|---|
| `sw-proto` | the protocol: packets, client requests, server events |
| `sw-net` | connections over Steam Networking Messages |
| `sw-core` | vehicles: parts, logic, engines, aerodynamics, fluids, waves, damage |
| `sw-bullet` | Bullet 2.87 and its bindings |
| `sw-script` | Lua of addons and microcontrollers |
| `sw-server` | the server itself: sessions, world, physics, sending, saves |
| `deploy` | installation and service for Linux |
| `tools` | recording the world of the original server |

The behaviour was recovered by studying the original `server64.exe` and checked
against recordings of it. Addresses such as `sub_140…` in comments name the place in
the original (v1.15.26 and v1.15.27) that a piece of code follows. The working notes
that some comments refer to (`reference/…`) are not part of this repository.

## License

[MIT](LICENSE). Bullet is under the zlib license and Lua under MIT; their licenses
are next to their sources.
