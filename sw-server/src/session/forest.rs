//! The trees of the world on the server (`sw_core::forest`,
//! `reference/notes/damage_weapons.md` 2.11): the forest fires. The host
//! burns, spreads and puts them out; the players are told of each tree
//! that caught, is out or fell (events 63 and 64), and who joins gets the
//! state of all of them (event 62).
//!
//! The trees come from the game's files, tile by tile as the world has
//! them. Without the files there are none here and event 62 stays the
//! recorded one.

use std::path::Path;

use sw_core::forest::{read, Around, Forest, Tracked, Tree};
use sw_core::prof::{zone, Zone};
use sw_core::weather::Weather;
use sw_script::addon::Arg;

use super::*;

/// The forest and its fires as the addons know them.
#[derive(Debug, Default)]
pub(super) struct Woods {
    pub(super) forest: Forest,
    pub(super) tracked: Tracked,
    /// Some tree burns, burnt or fell since the world was made.
    changed: bool,
}

struct Here<'a> {
    physics: Option<&'a crate::physics::Physics>,
    weather: &'a Weather,
}

impl Around for Here<'_> {
    fn sea(&self, x: f64, z: f64) -> f64 {
        self.physics.map_or(f64::NEG_INFINITY, |p| p.water_height(x, z))
    }

    /// With the tornadoes' (`sub_14022A790`, its last argument 1).
    fn rain(&self, at: [f64; 3]) -> f32 {
        self.weather.sample(at).field[1]
    }
}

/// The trees' file of a tile's.
fn trees_of(tile: &str) -> String {
    format!("{}_instances.xml", tile.strip_suffix(".xml").unwrap_or(tile))
}

impl Sessions {
    /// Reads the trees of the world's tiles (v1.15.33 `sub_1404D4430`) and
    /// gives them the state the world has of them.
    pub(super) fn make_forest(&mut self, rom: Option<&Path>) {
        self.woods = Woods::default();
        let (Some(rom), Some(world)) = (rom, &self.world) else { return };
        let mut passed = 0;
        let mut files: HashMap<String, Vec<Tree>> = HashMap::default();
        let mut forest = Forest::default();
        for (x, y, name) in world.tiles() {
            let trees = files.entry(name).or_insert_with_key(|name| std::fs::read(sw_core::mods::file(rom, &trees_of(name))).map_or_else(|_| Vec::new(), |b| read(&String::from_utf8_lossy(&b))));
            forest.plant((x, y), trees);
        }
        if forest.is_empty() {
            if !files.is_empty() {
                self.info("the game's files have no trees for the world's tiles: no forest fires".to_owned());
            }
            return;
        }
        let state = world.recorded(62).and_then(|body| Event::decode_body(62, &mut sw_proto::Reader::new(body)));
        if let Some(Event::LoadTreeStates { data }) = state {
            passed = forest.load(&data);
        }
        self.woods.tracked = Tracked::of(world.forest_fires().to_vec());
        self.woods.changed = forest.cells().iter().any(|c| c.state.iter().any(|s| *s != [0; 2]));
        self.woods.forest = forest;
        if passed > 0 {
            self.info(format!("the trees of {passed} cell(s) of the world are not those of the game's files: they are as new"));
        }
    }

    #[cfg(test)]
    pub(crate) fn forest(&self) -> &Forest {
        &self.woods.forest
    }

    /// The forest's tick (`sub_1404BAE70`, in the world step after the
    /// weather's).
    pub(super) fn forest_step(&mut self) {
        let forest = &mut self.woods.forest;
        if forest.is_empty() {
            return;
        }
        let _z = zone(Zone::Forest);
        let fires: Vec<([f64; 3], f32)> = if forest.counter() == 0 { self.world_fires.fires.iter().map(|f| (f.position, f.magnitude)).collect() } else { Vec::new() };
        let here = Here { physics: self.physics.as_ref(), weather: &self.sky.weather };
        forest.tick(&here, &fires, &mut sw_core::fish::crt_rand);
        // The wind the next step goes by, as of the tick before it: the
        // original takes it at the end of each. That is at the camera's
        // place, which nothing moves on a dedicated server: the origin
        // (measured: the trees lit fit the direction there, not the one
        // over them).
        if forest.counter() == 0 {
            let s = self.sky.weather.sample([0.0; 3]);
            let (x, z) = (s.wind[0], s.wind[2]);
            let length = (x * x + z * z).sqrt();
            let along = if length <= 0.0 { [1.0, 0.0] } else { [x / length, z / length] };
            forest.wind = [f64::from(along[0] * s.field[4]), 0.0, f64::from(along[1] * s.field[4])];
        }
        self.tell_trees();
    }

    /// What the addons hear of the forest's fires (`sub_140532A50`), in the
    /// world step after the explosions and the flight of the hand-held
    /// drops, before any drop puts something out.
    pub(super) fn track_forest_fires(&mut self) {
        for (began, at, id) in self.woods.tracked.tick(&self.woods.forest) {
            let args = std::iter::once(Arg::Int(i64::from(id))).chain(at.map(Arg::Num)).collect();
            self.addon_event(if began { "onForestFireSpawned" } else { "onForestFireExtinguished" }, args);
        }
    }

    /// What the step did to the trees: those hit hard enough fell, told
    /// with the forest's next tick, as the original tells them.
    pub(super) fn trees_stepped(&mut self) {
        if let Some(physics) = &mut self.physics {
            physics.trees_stepped(&mut self.woods.forest, &mut sw_core::fish::crt_rand);
        }
    }

    /// Request 104 `sync_tree_velocity`: whose copy of a tree has fallen
    /// asks how fast it goes, and is told how fast it turns while there is
    /// one (event 173, v1.15.33 `sub_1406EF370`). The original's name for it
    /// says velocity, but it sends the angular one, and the client sets its
    /// copy's angular velocity to it (`sub_1406F8DF0`, `sub_140108580`).
    pub(super) fn tree_velocity(&mut self, index: usize, body: &[u8]) {
        let Some(id) = body.first_chunk().map(|b| u32::from_le_bytes(*b)) else { return };
        if !self.woods.forest.felled().iter().any(|f| f.id == id) {
            return;
        }
        let spin = self.physics.as_ref().and_then(|p| p.trunk_spin(id)).unwrap_or_default();
        let body = id.to_le_bytes().into_iter().chain(spin.into_iter().flat_map(f32::to_le_bytes)).collect();
        self.peers[index].events.push(PoolItem { type_id: 173, body });
    }

    /// Every player is told what changed of the trees.
    pub(super) fn tell_trees(&mut self) {
        let told = self.woods.forest.take_told();
        if told.is_empty() {
            return;
        }
        self.woods.changed = true;
        for t in told {
            let (type_id, body) = t.wire();
            self.tell_everyone_item(&PoolItem { type_id, body });
        }
    }

    /// The drops of what sprays against the burning trees, after the fires
    /// of the world (`sub_140547AD0`).
    pub(super) fn douse_trees(&mut self) {
        let forest = &mut self.woods.forest;
        if !forest.burns() {
            return;
        }
        let _z = zone(Zone::Drops);
        let spraying::Spraying { bodies, hands } = &mut self.spraying;
        for sprays in bodies.values_mut().chain([hands]) {
            sprays.douse_trees(forest);
        }
        self.tell_trees();
    }

    /// A lit flare (state 3), but no smoke, lights the tree nearest to it
    /// within a metre, after the drops (v1.15.33 `sub_140547AD0` with
    /// `sub_1404BDAC0`). The original asks the flare's record (`+60`), and
    /// a hand flare's always says smoke, whatever its object does
    /// (`sub_14049A440` case 57): it lights none.
    pub(super) fn flares_light(&mut self) {
        let forest = &mut self.woods.forest;
        if forest.is_empty() {
            return;
        }
        for flare in self.loose.iter().filter(|o| items::is_flare(o.kind()) && o.kind() != items::FLARE && o.flare_state == 3 && !o.flare_smoke) {
            forest.light_at(flare.position(), 1.0);
        }
        self.tell_trees();
    }

    /// What an explosion's shell does to the trees and the fires of the
    /// world within it (v1.15.33 `sub_1404F2320`): the fires are lit, warm
    /// and larger by 0.4 to 0.6, every tick.
    pub(super) fn shells_light(&mut self) {
        let mut rand = sw_core::fish::crt_rand;
        for (at, radius, magnitude) in self.blasts.shells() {
            self.woods.forest.blast(at, radius, magnitude, &mut rand);
            for f in &mut self.world_fires.fires {
                let d = [0, 1, 2].map(|k| at[k] - f.position[k]);
                if f64::from(radius * radius) > d[0] * d[0] + d[1] * d[1] + d[2] * d[2] {
                    f.lit = true;
                    f.magnitude += (rand() & 0x7FFF) as f32 / 32767.0 * 0.200_000_02 + 0.400_000_01;
                    f.warmth = 1.0;
                }
            }
        }
        self.tell_trees();
    }

    /// Event 62 as the trees are now, for who joins and for the save; none
    /// while they are as the world was made.
    pub(super) fn trees_now(&self) -> Option<PoolItem> {
        if !self.woods.changed {
            return None;
        }
        Event::LoadTreeStates { data: self.woods.forest.save() }.to_item().ok()
    }
}
