# Installing on Linux

The scripts put everything into one folder (`/opt/stormworks-rs`, changed with
`SW_ROOT`) and touch nothing else in the system: no packages are installed, no
shell profiles are edited, no services are created. Deleting the folder removes the
whole installation.

Building and running happen under an unprivileged account (`nobody`, changed with
`SW_USER` / `SW_GROUP`). Root is needed only for `prepare.sh`.

## What the machine needs

- x86-64 Linux with glibc (tested on Ubuntu 24.04);
- `gcc`, `g++`, `curl`, `tar` and the libc headers (`libc6-dev`) for building;
- the 32-bit `libc6-i386` and `lib32gcc-s1`, which SteamCMD requires.

## Steps

Copy the sources (`.cargo`, `Cargo.toml`, `Cargo.lock`, `sw-*`, `deploy`) to
`$SW_ROOT/src`, then as root:

```bash
bash /opt/stormworks-rs/src/deploy/prepare.sh
```

```bash
bash /opt/stormworks-rs/src/deploy/install-rust.sh
```

```bash
bash /opt/stormworks-rs/src/deploy/build.sh
```

```bash
bash /opt/stormworks-rs/src/deploy/install-steamcmd.sh
```

Run in the current terminal (stop with `quit` or Ctrl+C):

```bash
bash /opt/stormworks-rs/src/deploy/run.sh
```

Run in the background (log in `server/server.log`, process id in
`server/server.pid`) and stop:

```bash
bash /opt/stormworks-rs/src/deploy/start.sh --trace
```

```bash
bash /opt/stormworks-rs/src/deploy/stop.sh
```

When stopping, the server first tells its clients that it is closing. A server
started this way does not come back after a reboot or a crash: it is meant for
trying things by hand.

## A live server: the service

A live server is the `stormworks-rs` service (`deploy/stormworks-rs.service`, placed
in `/etc/systemd/system/`). It starts at boot and again whenever the process ends (a
crash, the 16 GB memory limit, its own exit). `deploy/live.sh` launches it.

- **The server's arguments live only in `/opt/stormworks-rs/server/live.conf`**
  (sample: `deploy/live.conf.example`), and nowhere else: not in commands typed by
  hand, not in deployment scripts.
- After editing `live.conf` or making a new build, when nobody is on the server:

```bash
systemctl restart stormworks-rs
```

- To stop it (it stays stopped until started):

```bash
systemctl stop stormworks-rs
```

- The log of the current run is `server/server.log`; earlier ones are in
  `server/logs/` (the last two as they are, the rest compressed, `SW_KEEP_LOGS` in
  all).
- Recordings of what clients sent are `server/client-*.jsonl`: the last
  `SW_KEEP_RECORDS` as they are, older ones compressed, and compressed ones older
  than `SW_RECORD_DAYS` days are deleted. They hold players' data: never commit or
  publish them.
- The watchdog `stormworks-rs-watchdog.timer` looks at the log every two minutes. A
  status line is written every five minutes; if the log has been silent for 12
  minutes (a tick that never ends), the service is restarted and a note goes to
  `server/watchdog.log`.

Useful options of the server:

| Option | What it does |
|---|---|
| `--unlisted` | stay out of the public server list |
| `--trace` | a short line for every packet received |
| `--ticks N` | run N ticks and exit |
| `--world FILE` | give players the world from a recording of the original server; without it a new world is made from the configuration's seed and the game's data (`rom`) |
| `--replay FILE` | send a recording to clients word for word |
| `--record FILE` | write down everything clients send, except handshakes with tickets |
| `--draw-scripts M` | call `onDraw` of the scripts behind a monitor with a player within M metres (15 unless said), also when the picture comes over a radio, a connector or a cable, and for a worn headset or a scope in use; 0 is the original's behaviour |
| `--lua-guard` | a microcontroller's script gets 50 ms a call, all scripts of one vehicle 8 ms a tick on average, those of all vehicles of one player 24 ms (up to three vehicles nothing changes, more take turns), those of one document 20 s to load. With or without it a script may hold 128 MB, a vehicle's scripts 256 MB, one player's 512 MB and all of them 2 GB, and is stopped past that; a player's first 64 MB are his whatever the others hold |

How to get a recording is described in the `README.md` at the root. The file must be
readable by the server's account; `$SW_ROOT/replay/` is a convenient place. The path
of `--record` is relative to `$SW_ROOT/server`.

The server spawns vehicles from the game's vehicle files in `server/data/vehicles/`
(`<name>.xml`; files from the game's `rom/data/preset_vehicles_advanced` and ones
saved in the editor both work): with `--spawn name` at start, or with the admin
command `?vehicle name` in the game's chat (`?vehicles` lists them). Admins are
listed in `<admins>` of `server_config.xml`.

For spawning from a workbench, and for vehicles to stand where they should, the
server needs the game's component definitions: put the `rom/data/definitions` folder
of an installed game (about 15 MB, 759 files) into
`server/data/rom/data/definitions`. `--rom` names another place for the `rom` folder.
At start the server logs how many definitions it found. The world itself is made from
`rom/data/tiles` and `rom/data/debris` (and the ground from the `*.phys` files of
`rom/meshes`): copy those too, unless the server is given a recorded world with `--world`.

No Steam login is needed (not even in SteamCMD): the server registers with Steam
anonymously as a game server, as the original does.

## Where things are

| Path | What |
|---|---|
| `src/` | the sources and these scripts |
| `toolchain/` | Rust (rustup and cargo), about 620 MB |
| `steamcmd/` | SteamCMD, about 210 MB |
| `home/` | the home folder for Steam (`.steam/sdk64/steamclient.so`, logs) |
| `server/` | `sw-server`, `libsteam_api.so`, `data/server_config.xml` |
| `tmp/` | temporary build files |

## Network

The server listens only on the query port, one above the game port of the config
(25565/udp by default). It does not open the game port (25564): players connect
through Steam Networking, for which outgoing connections are enough.

For the server to show up in the game's list, the query port must be reachable from
outside: Steam keeps the server in its master list without it, but the game then asks
every server directly. The scripts do not touch the firewall; add a rule for
`udp/25565` wherever yours is configured.

To check that the server answers such a query (on the machine itself and from
outside):

```bash
python3 /opt/stormworks-rs/src/deploy/a2s-info.py 127.0.0.1 25565
```

What Steam knows about servers at an address (put in the machine's public address):

```bash
curl -s "https://api.steampowered.com/ISteamApps/GetServersAtAddress/v1/?addr=ADDRESS"
```

A build reads the worlds of all earlier ones, not of later ones: before updating copy
the `saves` folder, to be able to go back. An earlier build that finds a later one's world
moves it to `world.bin.bad` and starts a new one: put the copied folder back first.
The world is kept between runs in `saves/<save_name>/world.bin` of the data folder;
`--no-persist` in `live.conf` turns that off. The players' characters are kept in
`players.bin` there either way, and `map.txt` says which map both are of: the seed, the
DLCs, `base_island` and `unlock_all_islands` of `server_config.xml` count for a new world
only, as in the original. For a new world give another `save_name`, or move the folder
away.

A damaged file does not stop the server: what of `players.bin` and `addons.bin` still
reads is kept, the damaged file stays beside it as `.bad` (`.bad2` and so on when there is
one already), and the log has an ERROR line that says so. A damaged `world.bin` goes aside
with its `addons.bin` and a new world starts: to go back, stop the server and put both in
their places again, or a copy of the folder. One vehicle's state that does not read, or is
of another build of it, costs that vehicle's state alone (`save: vehicle ... its state` in
the log). A world that would not read again is not written: an ERROR line says so at each
save, and the last good file stays.

One server at a time uses a save folder: it holds `in_use.lock` there locked while it runs.
A second one refuses to start. The file stays when the server has gone and needs no
cleaning up, after a crash either.

To go from a recorded world (`--world`) to one the server makes itself and keep the save,
start this version once with the recording as before, which writes `map.txt`, then take
`--world` (and `--spawn-at`) out of `live.conf`. Without that first start the server
refuses to put the save into another map. The recording has to be of the same version of
the game: another one may have made another map of the seed.

## What is not here yet

- the game's data is not downloaded for you: put the `rom` folder in place yourself;
