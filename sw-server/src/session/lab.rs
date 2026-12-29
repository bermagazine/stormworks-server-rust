//! For tests: a scene as the runs on the original server v1.15.33 had it.
//! One player joins and stands where players come in (tile island12, from
//! `SW_GAME_ROM`), an addon's script puts characters and vehicles there,
//! and the test reads where they are each tick and what the player is told.

use super::*;
use crate::handshake::tests::{good_handshake, AnyTicket};
use sw_proto::{ClientRequest, Requests};
use sw_script::addon::AddonInfo;

/// Where the runs' scripts counted from: beside the player.
pub(crate) const HERE: [f64; 3] = [-56.57, 24.95, -0.52];

pub(crate) struct Lab {
    pub s: Sessions,
    pub cfg: ServerConfig,
    /// The ticks of the script.
    pub t: i32,
    /// What the player was told in the last tick.
    pub told: Vec<PoolItem>,
}

/// One tick, with what the player's client sends.
fn step(s: &mut Sessions, cfg: &ServerConfig, msgs: &[Message]) -> Vec<PoolItem> {
    let now = (u64::from(s.network_tick()) + 1) * 16;
    s.begin_tick(now, 16);
    let mut out = if msgs.is_empty() { Vec::new() } else { s.handle_packet(cfg, &AnyTicket, 1, 42, &sw_proto::encode(msgs).unwrap()) };
    out.extend(s.end_tick());
    let updates = out.iter().filter(|o| o.peer_id == 1).flat_map(|o| &o.messages);
    updates
        .filter_map(|m| match m {
            Message::Update(u) => match &u.events {
                Pool::Items(items) => Some(items.clone()),
                Pool::Undecoded { .. } => None,
            },
            _ => None,
        })
        .flatten()
        .collect()
}

impl Lab {
    /// The game's files, where a test may use them.
    pub fn rom() -> Option<std::path::PathBuf> {
        let rom = std::env::var("SW_GAME_ROM").ok().map(std::path::PathBuf::from)?;
        rom.join("data/tiles/island12.xml").is_file().then_some(rom)
    }

    /// `script` runs its `act(t)` every tick, with `t` from 0 and `at(x, y,
    /// z)` a place counted from [`HERE`]; `put(name, vehicle)` spawns the
    /// `n`th of `vehicles` (numbers of the stock addon `default_ai`'s
    /// vehicle files) and `who[name]`
    /// keeps what it made. `None` without the game's files.
    pub fn new(script: &str, vehicles: &[u32]) -> Option<Lab> {
        Lab::of_world(script, vehicles, |_, _| ())
    }

    /// The same with something done to the world before a server has it.
    pub fn of_world(script: &str, vehicles: &[u32], change: impl FnOnce(&mut World, &mut sw_core::definition::Catalog)) -> Option<Lab> {
        let Some(rom) = Lab::rom() else {
            println!("lab: no data/tiles/island12.xml under SW_GAME_ROM, skipped");
            return None;
        };
        // As the runs were: damage on, the rest as it comes.
        let cfg = ServerConfig { vehicle_damage: true, player_damage: true, npc_damage: true, ..ServerConfig::default() };
        let mut s = Sessions::new();
        let mut world = crate::world::tests::sample();
        world.set_settings(&cfg.game_settings(Default::default())).unwrap();
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        change(&mut world, &mut catalog);
        s.set_world(world);
        s.set_definitions(catalog);
        s.set_game(Some(&rom), false, 30);
        s.set_physics(Some(rom.clone()));
        step(&mut s, &cfg, &[Message::Handshake(good_handshake())]);
        step(&mut s, &cfg, &[Message::SetLoaded]);
        for _ in 0..30 {
            step(&mut s, &cfg, &[]);
        }
        let parts: String = vehicles
            .iter()
            .map(|n| format!(r#"<c component_type="3" id="{n}" name="v" vehicle_file_name="data/missions_working/vehicle_{n}.xml" vehicle_file_store="4"/>"#))
            .collect();
        let xml = format!(r#"<playlist folder_path="data/missions/lab" file_store="4" name="lab"><locations><locations><l id="1" tile="" name="labs"><components>{parts}</components></l></locations></locations></playlist>"#);
        let locations = crate::playlist::parse(&xml).unwrap().locations;
        let info = AddonInfo { name: "lab".into(), path: "lab".into(), file_store: 4, locations, folder: Some(rom.join("data/missions/default_ai")) };
        let text = format!(
            "t = -1 who = {{}} X, Y, Z = {}, {}, {}\n\
             function at(x, y, z) return matrix.translation(X + x, Y + y, Z + z) end\n\
             function put(name, m, n) local v = server.spawnAddonComponent(m, 0, 0, n - 1, 0) who[name] = type(v) == 'table' and (v.id or v.vehicle_id) or v _ENV[name] = who[name] return who[name] end\n\
             function man(name, m, outfit) who[name] = server.spawnCharacter(m, outfit or 1) _ENV[name] = who[name] return who[name] end\n\
             function onTick() t = t + 1 act(t) end\n{script}",
            HERE[0], HERE[1], HERE[2]
        );
        s.set_playlists(&cfg, vec![(info, text.into_bytes())]);
        Some(Lab { s, cfg, t: -1, told: Vec::new() })
    }

    /// A whole addon folder and others of the game's (`data/missions/..`),
    /// in a world with every tile of a real one, joined afterwards as a
    /// run's client joins.
    pub fn of_folder(folder: &std::path::Path, also: &[&str]) -> Option<Lab> {
        let rom = Lab::rom()?;
        let mut cfg = ServerConfig { vehicle_damage: true, player_damage: true, npc_damage: true, ..ServerConfig::default() };
        cfg.playlists = std::iter::once(folder.to_string_lossy().into_owned()).chain(also.iter().map(|p| rom.join(p).to_string_lossy().into_owned())).collect();
        let mut s = Sessions::new();
        let mut world = crate::world::tests::sample();
        world.set_settings(&cfg.game_settings(Default::default())).unwrap();
        let map = std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/world_tiles.txt")).ok()?;
        for line in map.lines() {
            if let ["tile", x, y, name] = line.split_whitespace().collect::<Vec<_>>()[..] {
                let tile = Event::InitTile { x: x.parse().unwrap(), y: y.parse().unwrap(), name: name.as_bytes().to_vec(), flag: false };
                crate::world::tests::add_recorded(&mut world, tile.to_item().unwrap());
            }
        }
        s.set_world(world);
        s.set_definitions(sw_core::definition::Catalog::new(rom.join("data/definitions")));
        s.set_game(Some(&rom), false, 30);
        s.set_physics(Some(rom));
        s.load_playlists(&cfg, std::path::Path::new(""));
        step(&mut s, &cfg, &[Message::Handshake(good_handshake())]);
        step(&mut s, &cfg, &[Message::SetLoaded]);
        Some(Lab { s, cfg, t: -1, told: Vec::new() })
    }

    /// The world's settings, from another configuration.
    pub fn configure(&mut self, change: impl FnOnce(&mut ServerConfig)) {
        change(&mut self.cfg);
        let settings = self.cfg.game_settings(Default::default());
        self.s.world.as_mut().unwrap().set_settings(&settings).unwrap();
    }

    /// What the scripts announced in the last tick.
    pub fn said(&self) -> Vec<String> {
        let texts = self.told.iter().filter_map(|item| match Event::decode_pool(1, &[&item.type_id.to_le_bytes()[..], &item.body].concat()).0.into_iter().next() {
            Some(Event::ChatMessage { text, .. }) => Some(String::from_utf8_lossy(&text).into_owned()),
            _ => None,
        });
        texts.collect()
    }

    /// One tick, whatever the script does wrong in it.
    pub fn tick(&mut self) {
        self.told = step(&mut self.s, &self.cfg, &[]);
        self.t += 1;
    }

    pub fn step(&mut self) {
        self.tick();
        let addon = &self.s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "tick {}: {:?}", self.t, addon.first_errors());
    }

    /// One tick, with a request of the player's.
    pub fn ask(&mut self, type_id: u32, body: Vec<u8>) {
        let requests = Requests { items: vec![Request::Other { type_id, body }], rest: None };
        self.told = step(&mut self.s, &self.cfg, &[Message::Request(ClientRequest { peer_id: 1, requests })]);
        self.t += 1;
    }

    /// Up to the end of the script's tick `t`.
    pub fn until(&mut self, t: i32) {
        while self.t < t {
            self.step();
        }
    }

    /// Runs up to `t`, adding up what the player was told of `types`.
    pub fn hear(&mut self, t: i32, types: &[u32]) -> Vec<(i32, PoolItem)> {
        let mut heard = Vec::new();
        while self.t < t {
            self.step();
            heard.extend(self.told.iter().filter(|i| types.contains(&i.type_id)).map(|i| (self.t, i.clone())));
        }
        heard
    }

    /// A number the script keeps.
    pub fn number(&self, name: &str) -> f64 {
        self.s.addons().unwrap().list()[0].global_number(name).unwrap_or_else(|| panic!("{name} is no number at {}", self.t))
    }

    /// The object the script's `who[name]` stands for: the script sets a
    /// global of that name as well.
    pub fn id(&self, name: &str) -> u32 {
        self.number(name) as u32
    }

    pub fn object(&self, id: u32) -> &Object {
        self.s.loose.iter().find(|o| o.id as u32 == id).unwrap_or_else(|| panic!("no object {id} loaded at {}", self.t))
    }

    /// Where an object is, from [`HERE`].
    pub fn at(&self, id: u32) -> [f64; 3] {
        let p = self.object(id).position();
        [0, 1, 2].map(|k| p[k] - HERE[k])
    }

    pub fn vitals(&self, id: u32) -> &sw_proto::object::Vitals {
        match &self.object(id).body {
            Body::Character { vitals, .. } | Body::Creature { vitals, .. } => vitals,
            other => panic!("{id} is no character: {other:?}"),
        }
    }
}
