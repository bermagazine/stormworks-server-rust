//! The world a joining client is given.
//!
//! It is a list of events in the original's order, and comes from one of two
//! places. A new world is made from the game's files and the configuration's
//! seed ([`crate::generate`]). Or it is the world the original server
//! described to a client in a recording, described again: everything in it
//! that is not about a player - the map, the tiles, trees, environment,
//! settings, time - goes out as recorded, and what the recording has standing
//! in it is in the state of that moment. The players are the server's own
//! either way.

use sw_core::hash::HashMap;
use sw_core::worldgen::StaticVehicle;
use sw_script::addon::TileInventory;

use sw_proto::object::Body;
use sw_proto::world::{AddVehicle, GameSettings, MapTile};
use sw_proto::{
    EncodeError, Event, Message, Object, Pool, PoolItem, Reader, ServerHandshake, SetVehicleData, Transform,
};

use crate::replay::Replay;
use crate::vehicle::{Definition, Vehicle};

/// The first record made by sub_14047FD00 for a tile.
const INITIAL_TILE_INVENTORY: TileInventory = TileInventory { coal: 100, uranium: 0, diesel: 500.0, jet: 200.0, solid: 0 };

/// What the row of a tile's stock fell short of in a first fill
/// ([`World::fill_from_tile_stock`]); diesel and jet fuel are one.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Short {
    pub fuel: bool,
    pub coal: bool,
    pub uranium: bool,
    pub solid: bool,
}

/// Whether a recorded vehicle that is no player's is a tile's own
/// (`sub_1404D0840` of v1.15.33): static (`V+210`) and not drawn
/// (`V+211`), as every bed is. An addon's component (`sub_1405F84D0`,
/// `sub_14052C080`) leaves `V+211` as made, 1, be its document a structure
/// or not. (The one tile vehicle that is drawn, `fuel_store_1` of
/// `island_3`, is on no tile the game lays out.)
fn a_tiles(is_static: bool, drawn: bool) -> bool {
    is_static && !drawn
}

/// From how many vehicles on the list is gone through once for them all: a
/// document may be cut into hundreds, and one taken out of the list moves
/// all that come after it.
const TOGETHER: usize = 4;

/// Takes the vehicles with these ids out of a list, in the order of the
/// ids; the others keep theirs.
fn taken_out(from: &mut Vec<Vehicle>, ids: &[u32]) -> Vec<Vehicle> {
    let order: HashMap<u32, usize> = ids.iter().enumerate().map(|(at, id)| (*id, at)).collect();
    let (mut gone, kept): (Vec<_>, Vec<_>) = std::mem::take(from).into_iter().partition(|v| order.contains_key(&v.id));
    *from = kept;
    gone.sort_by_key(|v| order[&v.id]);
    gone
}

fn inventory_from_item(item: &PoolItem) -> Option<((i32, i32), TileInventory)> {
    if item.type_id != 169 {
        return None;
    }
    let Event::UpdateWorkbenchInventory { qword_10, values } = Event::decode_body(169, &mut Reader::new(&item.body))? else {
        return None;
    };
    Some((
        (qword_10 as u32 as i32, (qword_10 >> 32) as u32 as i32),
        TileInventory { coal: values[0], uranium: values[1], diesel: f32::from_bits(values[2]), jet: f32::from_bits(values[3]), solid: values[4] },
    ))
}

/// A place in the list of events sent to a client that has loaded.
#[derive(Debug, Clone, PartialEq)]
enum Slot {
    /// An event sent as it was recorded.
    Recorded(PoolItem),
    /// Where `spawn_player` goes, one for every player in the game.
    Players,
    /// Where the "Joined / There are N players connected" notification goes.
    JoinNotice,
}

/// A player's character and the peer it belongs to.
#[derive(Debug, Clone, PartialEq)]
pub struct PlayerCharacter<'a> {
    pub peer_id: u16,
    pub character: &'a Object,
}

#[derive(Debug, Clone, PartialEq)]
pub struct World {
    /// The reply to the handshake recorded with this world. Its seed and
    /// settings block belong to the world.
    handshake: ServerHandshake,
    /// What the original sent in answer to "client loaded", in its order.
    slots: Vec<Slot>,
    /// Where a new character appears: where the recorded player's did.
    spawn_position: [f64; 3],
    /// Id for the next object the server creates.
    next_object_id: i32,
    /// The state of the tiles the recorded client asked about, as the
    /// original answered (`update_tile_state`), by tile coordinates.
    tile_states: HashMap<(i32, i32), Vec<u8>>,
    /// The original's shared per-tile warehouse row (`sub_14047FD00`),
    /// also used by Lua inventory calls and event 169.
    tile_inventory: HashMap<(i32, i32), TileInventory>,
    /// The tiles whose state above is the server's own: the state it left
    /// a tile in when it let it go (`crate::tiles`), rather than the
    /// recorded one.
    own_tile_states: sw_core::hash::HashSet<(i32, i32)>,
    /// The discovered tiles of the second world, which no event of those
    /// who join has ([`World::add_met`]).
    moon_discovered: Vec<(i32, i32)>,
    /// What stands in the world.
    contents: Contents,
    /// New characters are marked as having had their looks chosen. See
    /// [`World::set_characters_generated`].
    characters_generated: bool,
    /// Vehicles the server has put into the world itself, in the order they
    /// were spawned - those loaded, in the order they were loaded (the
    /// original's containers, `W+15384`).
    spawned: Vec<Vehicle>,
    /// The vehicles the server has spawned that are not loaded (records
    /// without a container, `V+224 == 0`), or are being loaded, by id
    /// (`crate::streamer`).
    unloaded: Vec<Vehicle>,
    /// The last vehicle id and the last group id given out. The original
    /// counts both up from 0 for a new world; here they go on from the
    /// recorded vehicles'.
    vehicle_counter: u32,
    group_counter: u32,
    /// The objects that lie about a new world, for the streamer to load
    /// ([`World::take_objects`]); a recorded one has those of its contents.
    objects: Vec<Object>,
    /// The vehicles the game puts on a tile as it loads it, by tile, for a
    /// new world.
    tile_vehicles: HashMap<(i32, i32), Vec<StaticVehicle>>,
    /// See [`World::researched`].
    researched: Vec<String>,
    /// See [`World::forest_fires`].
    forest_fires: Vec<sw_core::forest::ForestFire>,
    /// See [`World::tile_index`].
    tile_index: TileIndexOnce,
}

/// The tiles of a world, for what asks for them by place or by name again
/// and again: a stock mission's search asks thousands of times in a tick.
#[derive(Debug, Clone, Default)]
pub struct TileIndex {
    /// Place in the grid and file, in the order of the world's events.
    pub list: Vec<(i32, i32, String)>,
    /// Where in the list each place is (the first of it).
    pub at: HashMap<(i32, i32), usize>,
    /// The places whose tile has a file.
    pub named: sw_core::hash::HashSet<(i32, i32)>,
}

/// Made when it is first asked for; no part of what a world is.
#[derive(Debug, Clone, Default)]
struct TileIndexOnce(std::sync::OnceLock<TileIndex>);

impl PartialEq for TileIndexOnce {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

/// The vehicles and objects of the recorded world.
#[derive(Debug, Clone, PartialEq, Default)]
struct Contents {
    vehicles: usize,
    objects: usize,
    /// `add_vehicle` for each vehicle, `add_object` for each object, then
    /// the last `sync_object_physics` recorded for each object.
    events: Vec<PoolItem>,
    /// Where the vehicles are, which players are told in message 18 like
    /// where the server's own are ([`crate::motion`]).
    motions: Vec<RecordedMotion>,
    /// What each vehicle is made of, as the original answered
    /// `get_vehicle_data`, by vehicle id.
    vehicle_data: HashMap<u32, SetVehicleData>,
    /// The original's answer to `get_vehicle_state` for each vehicle: its
    /// initial state and its physics.
    vehicle_states: HashMap<u32, Vec<PoolItem>>,
}

/// Where a recorded vehicle stands: it never moves again.
#[derive(Debug, Clone, PartialEq)]
pub struct RecordedMotion {
    pub vehicle_id: u32,
    pub poses: crate::motion::Poses,
    /// Whom message 18 told of it, and when.
    pub told: crate::motion::Records,
}

impl World {
    /// Takes the world out of a recording of the original server.
    pub fn from_replay(replay: &Replay) -> Result<World, String> {
        let reply = sw_proto::decode(&replay.handshake_reply);
        let [Message::ServerHandshake(handshake)] = &reply.messages[..] else {
            return Err("the recorded handshake reply does not decode".into());
        };
        if !reply.is_clean() {
            return Err("the recorded handshake reply does not decode to its end".into());
        }

        let decoded = sw_proto::decode(&replay.world);
        let update = decoded.messages.iter().find_map(|m| match m {
            Message::Update(u) => Some(u),
            _ => None,
        });
        let Some(update) = update else {
            return Err("the recorded world packet has no update in it".into());
        };
        let Pool::Items(items) = &update.events else {
            return Err(format!(
                "the recorded world has an event of a type that is not ported ({}) among its {} events",
                update.events.unread_type().map_or_else(|| "unknown".to_owned(), |t| t.to_string()),
                update.events.len()
            ));
        };
        if !decoded.is_clean() {
            return Err("the recorded world packet does not decode to its end".into());
        }

        let mut slots = Vec::with_capacity(items.len());
        let mut tile_inventory = HashMap::default();
        let mut recorded_player: Option<Object> = None;
        let mut has_notice = false;
        for item in items {
            if let Some((tile, inventory)) = inventory_from_item(item) {
                tile_inventory.insert(tile, inventory);
            }
            match item.type_id {
                // spawn_player
                6 => {
                    let Some(Event::SpawnPlayer { data, .. }) =
                        Event::decode_body(item.type_id, &mut Reader::new(&item.body))
                    else {
                        return Err("a recorded spawn_player does not decode".into());
                    };
                    let object = Object::decode(&data).ok_or("a recorded character does not decode")?;
                    if recorded_player.is_none() {
                        slots.push(Slot::Players);
                        recorded_player = Some(object);
                    }
                }
                // add_hud_notification: the one a joining client gets.
                123 if !has_notice => {
                    has_notice = true;
                    slots.push(Slot::JoinNotice);
                }
                _ => slots.push(Slot::Recorded(item.clone())),
            }
        }
        let player = recorded_player.ok_or("the recorded world has no player in it (no spawn_player)")?;
        if !matches!(player.body, Body::Character { .. }) {
            return Err("the recorded player's object is not a character".into());
        }

        // What followed the world in the recording.
        //  * The answers to the recorded client's questions about tiles are
        //    kept, to give the same answers.
        //  * When the tiles around the player had loaded, the original added
        //    what stands on them: vehicles and objects, then where the
        //    vehicles' bodies are (message 18), and from then on the physics of one object
        //    after another. These are kept as the contents of the world, each
        //    object with the last state recorded for it.
        let mut tile_states = HashMap::default();
        let (mut vehicles, mut objects) = (Vec::new(), Vec::new());
        // Each vehicle's place as last told.
        let mut motions: Vec<RecordedMotion> = Vec::new();
        let mut physics: Vec<(u32, PoolItem)> = Vec::new();
        let mut vehicle_data = HashMap::default();
        let mut vehicle_states: HashMap<u32, Vec<PoolItem>> = HashMap::default();
        let mut next_object_id = player.id.wrapping_add(1);
        let (mut vehicle_counter, mut group_counter) = (0, 0);
        for packet in &replay.later {
            for message in sw_proto::decode(&packet.bytes).messages {
                let update = match message {
                    // The answer to the recorded client's get_vehicle_data.
                    Message::SetVehicleData(data) => {
                        vehicle_data.insert(data.vehicle_id, data);
                        continue;
                    }
                    Message::TransformStream(stream) => {
                        for v in &stream.vehicles {
                            let poses = crate::motion::Poses::from_told(v);
                            match motions.iter_mut().find(|m| m.vehicle_id == v.vehicle_id) {
                                Some(m) => m.poses = poses,
                                None => motions.push(RecordedMotion { vehicle_id: v.vehicle_id, poses, told: Default::default() }),
                            }
                        }
                        continue;
                    }
                    Message::Update(update) => update,
                    _ => continue,
                };
                let Pool::Items(items) = update.events else { continue };
                for item in items {
                    let Some(event) = Event::decode_body(item.type_id, &mut Reader::new(&item.body)) else { continue };
                    match event {
                        Event::UpdateTileState { x, y, data } => {
                            tile_states.insert((x, y), data);
                        }
                        Event::AddVehicle(added) => {
                            vehicle_counter = vehicle_counter.max(added.vehicle_id);
                            group_counter = group_counter.max(added.group_id);
                            vehicles.push(item);
                        }
                        Event::SetInitialVehicleState { vehicle_id, .. } | Event::SyncVehiclePhysics { vehicle_id, .. } => {
                            vehicle_states.entry(vehicle_id).or_default().push(item);
                        }
                        Event::AddObject { object_id, data } => {
                            next_object_id = next_object_id.max((object_id as i32).wrapping_add(1));
                            // The recorded player's character is among the
                            // objects; players are not part of the world.
                            let is_player = Object::decode(&data).is_some_and(|o| o.char_network_peer_id != 0xFFFF);
                            if !is_player {
                                objects.push(item);
                            }
                        }
                        Event::SyncObjectPhysics { object_id, .. } => {
                            match physics.iter_mut().find(|(id, _)| *id == object_id) {
                                Some(entry) => entry.1 = item,
                                None => physics.push((object_id, item)),
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
        let contents = Contents {
            motions,
            vehicles: vehicles.len(),
            objects: objects.len(),
            events: vehicles.into_iter().chain(objects).chain(physics.into_iter().map(|(_, item)| item)).collect(),
            vehicle_data,
            vehicle_states,
        };
        Ok(World {
            handshake: handshake.clone(),
            slots,
            spawn_position: player.position(),
            next_object_id,
            tile_states,
            tile_inventory,
            own_tile_states: Default::default(),
            moon_discovered: Vec::new(),
            contents,
            characters_generated: false,
            spawned: Vec::new(),
            unloaded: Vec::new(),
            vehicle_counter,
            group_counter,
            objects: Vec::new(),
            tile_vehicles: HashMap::default(),
            researched: Vec::new(),
            forest_fires: Vec::new(),
            tile_index: Default::default(),
        })
    }

    /// A new world (see [`crate::generate`]): `events` are what a joining
    /// client is told, in the original's order without the two about players
    /// - `spawn_player` goes after the money (98), the notice that somebody
    /// joined after the islands (67), as in the original's list.
    pub(crate) fn new(
        handshake: ServerHandshake,
        events: Vec<PoolItem>,
        spawn_position: [f64; 3],
        objects: Vec<Object>,
        tile_vehicles: HashMap<(i32, i32), Vec<StaticVehicle>>,
    ) -> World {
        let mut slots = Vec::with_capacity(events.len() + 2);
        for item in events {
            let after = match item.type_id {
                98 => Some(Slot::Players),
                67 => Some(Slot::JoinNotice),
                _ => None,
            };
            slots.push(Slot::Recorded(item));
            slots.extend(after);
        }
        World {
            handshake,
            slots,
            spawn_position,
            next_object_id: objects.iter().map(|o| o.id).max().unwrap_or(0) + 1,
            tile_states: HashMap::default(),
            tile_inventory: HashMap::default(),
            own_tile_states: Default::default(),
            moon_discovered: Vec::new(),
            contents: Contents::default(),
            characters_generated: false,
            spawned: Vec::new(),
            unloaded: Vec::new(),
            vehicle_counter: 0,
            group_counter: 0,
            objects,
            tile_vehicles,
            researched: Vec::new(),
            forest_fires: Vec::new(),
            tile_index: Default::default(),
        }
    }

    /// The objects that lie about a new world, given out once: the streamer
    /// has them from then on.
    pub fn take_objects(&mut self) -> Vec<Object> {
        std::mem::take(&mut self.objects)
    }

    /// The same, to look at.
    pub fn objects(&self) -> &[Object] {
        &self.objects
    }

    /// The vehicles the game puts on a tile as it loads it, where they stand
    /// in the world.
    pub fn tile_vehicles(&self, x: i32, y: i32) -> &[StaticVehicle] {
        self.tile_vehicles.get(&(x, y)).map_or(&[], Vec::as_slice)
    }

    /// The names of all of them, each once, in order.
    pub fn tile_vehicle_names(&self) -> Vec<String> {
        let mut names: Vec<String> = self.tile_vehicles.values().flatten().map(|v| v.name.clone()).collect();
        names.sort_unstable();
        names.dedup();
        names
    }

    /// What stands in the recorded world - vehicles and objects with where
    /// they are - as the events that add them, for a client that has just
    /// been sent the world.
    pub fn contents(&self) -> &[PoolItem] {
        &self.contents.events
    }

    /// The objects of the recorded world the original's scheduler tells
    /// of, in the order they were added (`crate::sparse`): those the
    /// recording has a `sync_object_physics` for, each where that puts it
    /// (its first three `f64`), with the last one recorded. The server
    /// does not move them; they lie as the original last told them.
    pub fn synced_objects(&self) -> Vec<crate::sparse::Synced> {
        let events = &self.contents.events;
        // The contents keep one, the last, per object.
        let mut synced: sw_core::hash::HashMap<u32, Event> = events
            .iter()
            .filter(|i| i.type_id == 80)
            .filter_map(|i| match Event::decode_body(80, &mut Reader::new(&i.body)) {
                Some(event @ Event::SyncObjectPhysics { object_id, .. }) => Some((object_id, event)),
                _ => None,
            })
            .collect();
        let mut out = Vec::new();
        for item in events.iter().filter(|i| i.type_id == 77) {
            let Some(Event::AddObject { object_id, data }) = Event::decode_body(77, &mut Reader::new(&item.body)) else { continue };
            let Some(object) = Object::decode(&data) else { continue };
            let Some(event) = synced.remove(&object_id) else { continue };
            let Event::SyncObjectPhysics { data, .. } = &event else { continue };
            // A character's blob begins with its health, not with where it
            // is (`sub_140454350`): its place is the object's.
            let char_type = match &object.body {
                Body::Character { character, .. } => character.char_type,
                _ => 0,
            };
            let at = if object.body.kind() == 1 {
                Some(object.position())
            } else {
                data.get(..24).map(|p| [0, 8, 16].map(|i| f64::from_le_bytes(p[i..i + 8].try_into().expect("8 bytes"))))
            };
            let Some(at) = at else { continue };
            out.push(crate::sparse::Synced { id: object_id, kind: object.body.kind(), char_type, at, event: Some(event) });
        }
        out
    }

    /// The recorded world's objects (the players' characters aside) in the
    /// order they were added, each where the last physics recorded for it
    /// puts it (where it was added, for one without): the loaded objects
    /// the streamer starts with.
    pub fn recorded_objects(&self) -> Vec<(Object, [f64; 3])> {
        let synced: HashMap<u32, [f64; 3]> = self.synced_objects().into_iter().map(|s| (s.id, s.at)).collect();
        self.contents
            .events
            .iter()
            .filter(|i| i.type_id == 77)
            .filter_map(|item| {
                let Some(Event::AddObject { data, .. }) = Event::decode_body(77, &mut Reader::new(&item.body)) else { return None };
                let o = Object::decode(&data)?;
                let at = synced.get(&(o.id as u32)).copied().unwrap_or_else(|| o.position());
                Some((o, at))
            })
            .collect()
    }

    /// An object of the recorded world as it was added.
    pub fn recorded_object(&self, object_id: u32) -> Option<Object> {
        let item = self.contents.events.iter().find(|i| i.type_id == 77 && i.body.get(..4) == Some(&object_id.to_le_bytes()[..]))?;
        let Some(Event::AddObject { data, .. }) = Event::decode_body(77, &mut Reader::new(&item.body)) else { return None };
        Object::decode(&data)
    }

    /// Whether the recorded world has an object.
    pub fn has_object(&self, object_id: u32) -> bool {
        self.contents.events.iter().any(|i| i.type_id == 77 && i.body.get(..4) == Some(&object_id.to_le_bytes()[..]))
    }

    /// Takes an object of the recorded world out of it, for good - a
    /// player picked it up - with the physics recorded for it; those who
    /// come later are not given it. `None` when the world has no such
    /// object, or one of a type `wanted` says no to.
    pub fn take_object(&mut self, object_id: u32, wanted: impl Fn(&Object) -> bool) -> Option<Object> {
        let id = object_id.to_le_bytes();
        let ours = |item: &PoolItem, type_id: u32| item.type_id == type_id && item.body.get(..4) == Some(&id[..]);
        let at = self.contents.events.iter().position(|item| ours(item, 77))?;
        let Some(Event::AddObject { data, .. }) = Event::decode_body(77, &mut Reader::new(&self.contents.events[at].body)) else {
            return None;
        };
        let object = Object::decode(&data).filter(|o| wanted(o))?;
        self.contents.events.retain(|item| !ours(item, 77) && !ours(item, 80));
        self.contents.objects -= 1;
        Some(object)
    }

    /// Puts a vehicle into the world. It gets the next vehicle id and a
    /// group of its own, as one spawned from a workbench does
    /// (`sub_1405FF0A0`).
    pub fn spawn_vehicle(&mut self, name: &str, definition: Definition, transform: Transform) -> &Vehicle {
        self.spawn_group(name, vec![definition], transform);
        self.spawned.last().expect("just pushed")
    }

    /// Puts the vehicles one spawn made of a document
    /// ([`Definition::cut`]) into the world, all at `transform` (their
    /// bodies share the document's grid): one new group for them all, and
    /// each the next vehicle id, in their order (`sub_1405FF0A0`: `V+4 =
    /// ++M+0` for every set, `V+8` the group's). Returns their ids.
    pub fn spawn_group(&mut self, name: &str, definitions: Vec<Definition>, transform: Transform) -> Vec<u32> {
        self.group_counter += 1;
        let mut ids = Vec::with_capacity(definitions.len());
        for definition in definitions {
            self.vehicle_counter += 1;
            self.spawned.push(Vehicle::new(self.vehicle_counter, self.group_counter, name, definition, transform));
            ids.push(self.vehicle_counter);
        }
        ids
    }

    /// Puts a record back under the id and the group it has, not loaded: a
    /// save's or the recorded world's. The counters go on past both.
    pub(crate) fn put_record(&mut self, vehicle: Vehicle) {
        self.vehicle_counter = self.vehicle_counter.max(vehicle.id);
        self.group_counter = self.group_counter.max(vehicle.group_id);
        let place = self.unloaded.partition_point(|v| v.id < vehicle.id);
        self.unloaded.insert(place, vehicle);
    }

    /// The last vehicle id, the last group id and the next object id given
    /// out (the original's save has the counters too).
    pub(crate) fn counters(&self) -> (u32, u32, i32) {
        (self.vehicle_counter, self.group_counter, self.next_object_id)
    }

    /// The same as a save had them: never back.
    pub(crate) fn set_counters(&mut self, (vehicle, group, object): (u32, u32, i32)) {
        self.vehicle_counter = self.vehicle_counter.max(vehicle);
        self.group_counter = self.group_counter.max(group);
        self.next_object_id = self.next_object_id.max(object);
    }

    /// The objects of the world are these, as a save had them, and none of
    /// those it was made or recorded with.
    pub(crate) fn set_objects(&mut self, objects: Vec<Object>) {
        self.objects = objects;
        self.contents.events.retain(|item| !matches!(item.type_id, 77 | 80));
        self.contents.objects = 0;
    }

    /// The spawned vehicles of the group `vehicle_id` is in, in the order
    /// they were spawned; empty for an id that is not a spawned vehicle's.
    pub fn group_of(&self, vehicle_id: u32) -> Vec<u32> {
        let Some(group) = self.record(vehicle_id).map(|v| v.group_id) else { return Vec::new() };
        let mut ids: Vec<u32> = self.records().filter(|v| v.group_id == group).map(|v| v.id).collect();
        ids.sort_unstable();
        ids
    }

    /// Every vehicle the server has spawned, loaded or not: those loaded
    /// first, in the order they were loaded, then the others by id.
    pub fn records(&self) -> impl Iterator<Item = &Vehicle> {
        self.spawned.iter().chain(&self.unloaded)
    }

    /// The same.
    pub fn records_mut(&mut self) -> impl Iterator<Item = &mut Vehicle> {
        self.spawned.iter_mut().chain(&mut self.unloaded)
    }

    /// A vehicle the server has spawned, loaded or not.
    pub fn record(&self, vehicle_id: u32) -> Option<&Vehicle> {
        self.spawned.iter().find(|v| v.id == vehicle_id).or_else(|| self.away(vehicle_id).map(|at| &self.unloaded[at]))
    }

    /// The same, to change.
    pub fn record_mut(&mut self, vehicle_id: u32) -> Option<&mut Vehicle> {
        let away = self.away(vehicle_id);
        self.spawned.iter_mut().find(|v| v.id == vehicle_id).or(away.map(|at| &mut self.unloaded[at]))
    }

    /// Where in [`World::unloaded`] a vehicle is.
    fn away(&self, vehicle_id: u32) -> Option<usize> {
        self.unloaded.binary_search_by_key(&vehicle_id, |v| v.id).ok()
    }

    /// The vehicles the server has spawned that are not loaded, or are
    /// being loaded, by id.
    pub fn unloaded(&self) -> &[Vehicle] {
        &self.unloaded
    }

    pub fn unloaded_mut(&mut self) -> &mut [Vehicle] {
        &mut self.unloaded
    }

    /// A loaded vehicle let go (`crate::streamer`): kept, without its
    /// container. `None` for one that is not loaded.
    pub fn let_go(&mut self, vehicle_id: u32) -> Option<&mut Vehicle> {
        let at = self.spawned.iter().position(|v| v.id == vehicle_id)?;
        let vehicle = self.spawned.remove(at);
        let place = self.unloaded.partition_point(|v| v.id < vehicle_id);
        self.unloaded.insert(place, vehicle);
        Some(&mut self.unloaded[place])
    }

    /// The same of all of these.
    pub fn let_go_all(&mut self, ids: &[u32]) {
        if ids.len() < TOGETHER {
            for &id in ids {
                self.let_go(id);
            }
            return;
        }
        let gone = taken_out(&mut self.spawned, ids);
        self.unloaded.extend(gone);
        self.unloaded.sort_by_key(|v| v.id);
    }

    /// A vehicle loaded again: its container comes after those there are
    /// (`sub_1404562F0` appends it). `None` for one that is loaded.
    pub fn take_up(&mut self, vehicle_id: u32) -> Option<&mut Vehicle> {
        let at = self.away(vehicle_id)?;
        let vehicle = self.unloaded.remove(at);
        self.spawned.push(vehicle);
        self.spawned.last_mut()
    }

    /// The same of all of these, in this order; those that were not loaded.
    pub fn take_up_all(&mut self, ids: &[u32]) -> Vec<u32> {
        if ids.len() < TOGETHER {
            return ids.iter().copied().filter(|id| self.take_up(*id).is_some()).collect();
        }
        let taken = taken_out(&mut self.unloaded, ids);
        let ids = taken.iter().map(|v| v.id).collect();
        self.spawned.extend(taken);
        ids
    }

    /// The recorded world's vehicles that are only what clients are told of
    /// them, each as it was added.
    fn recorded_vehicles(&self) -> impl Iterator<Item = AddVehicle> + '_ {
        self.contents.events.iter().filter(|item| item.type_id == 43).filter_map(|item| match Event::decode_body(43, &mut Reader::new(&item.body)) {
            Some(Event::AddVehicle(added)) => Some(added),
            _ => None,
        })
    }

    /// Their ids.
    pub fn ghosts(&self) -> Vec<u32> {
        self.recorded_vehicles().map(|v| v.vehicle_id).collect()
    }

    /// Of the recorded vehicles that are only told of, those not among
    /// `kept` go (a save has what became of them).
    pub(crate) fn keep_ghosts(&mut self, kept: &[u32]) {
        self.forget_recorded(|id| !kept.contains(&id));
    }

    /// Takes the recorded vehicles that `gone` names out of what clients
    /// are told of, the map's list included.
    fn forget_recorded(&mut self, gone: impl Fn(u32) -> bool) {
        let id_of = |item: &PoolItem| item.body.get(..4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes")));
        let vehicles = &mut self.contents.vehicles;
        self.contents.events.retain(|item| {
            let ours = item.type_id == 43 && matches!(Event::decode_body(43, &mut Reader::new(&item.body)), Some(Event::AddVehicle(v)) if gone(v.vehicle_id));
            *vehicles -= usize::from(ours);
            !ours
        });
        self.contents.motions.retain(|m| !gone(m.vehicle_id));
        self.contents.vehicle_data.retain(|id, _| !gone(*id));
        self.contents.vehicle_states.retain(|id, _| !gone(*id));
        self.slots.retain(|slot| !matches!(slot, Slot::Recorded(item) if item.type_id == 55 && id_of(item).is_some_and(&gone)));
    }

    /// Makes the recorded world's vehicles vehicles of this server: records
    /// under their recorded ids, where they stood, which the streamer loads
    /// and addons and players use like any other. One whose document the
    /// recording does not have (its client never asked), or that does not
    /// read as one vehicle with a weight, stays what clients are told of
    /// it. They start with the state of their document, not the recorded
    /// one. How many there are now, and what is worth a line in the log.
    pub fn adopt_recorded(&mut self, catalog: &mut sw_core::definition::Catalog) -> (usize, Vec<String>) {
        let mut notes = Vec::new();
        let mut adopted = Vec::new();
        for added in self.recorded_vehicles().collect::<Vec<_>>() {
            let Some(data) = self.contents.vehicle_data.get(&added.vehicle_id).filter(|d| d.bins.is_empty()) else { continue };
            let Some(text) = sw_proto::pack::unpack(&data.definition).and_then(|t| String::from_utf8(t).ok()) else { continue };
            let mut read = match Definition::cut_fixed(&text, Some(added.is_static), Some(&mut *catalog), &mut Default::default()) {
                Ok(read) => read,
                Err(reason) => {
                    notes.push(format!("the recorded vehicle {} stays as told: {reason}", added.vehicle_id));
                    continue;
                }
            };
            if read.len() != 1 || read[0].unweighed.is_some() {
                notes.push(format!("the recorded vehicle {} stays as told: it is {} vehicle(s) here", added.vehicle_id, read.len()));
                continue;
            }
            let mut definition = read.remove(0).shared();
            definition.structure = added.structure;
            // The map code tells a mission's (2) from another's (1); one
            // off the map is an addon's component's when it is nobody else's.
            let mission = match added.map_code {
                0 => !data.player_created && !a_tiles(added.is_static, added.is_render_vehicle),
                code => code == 2,
            };
            let mut vehicle = Vehicle::new(added.vehicle_id, added.group_id, "recorded", definition, Transform::default());
            vehicle.record = crate::vehicle::Record {
                on_map: added.map_code != 0,
                player_created: data.player_created,
                editable: added.is_editable,
                invulnerable: added.is_invulnerable,
                mission,
                render: added.is_render_vehicle,
                ..Default::default()
            };
            vehicle.custom_tooltip = added.custom_tooltip;
            vehicle.first_spawn = false;
            // `add_vehicle` has the place of its first body, which it was
            // loaded with.
            vehicle.streamed.placed = true;
            vehicle.streamed.recorded = true;
            vehicle.put(added.transform);
            adopted.push(vehicle);
        }
        let ids: sw_core::hash::HashSet<u32> = adopted.iter().map(|v| v.id).collect();
        self.forget_recorded(|id| ids.contains(&id));
        adopted.into_iter().for_each(|v| self.put_record(v));
        (ids.len(), notes)
    }

    /// Takes out what addons had made in the recorded world, for addons
    /// that make it anew: the vehicles that are neither a player's nor a
    /// tile's own ([`a_tiles`]), and the objects marked a mission's. How
    /// many of each went.
    pub(crate) fn drop_addon_made(&mut self) -> (usize, usize) {
        let player = |added: &AddVehicle| match self.contents.vehicle_data.get(&added.vehicle_id) {
            Some(data) => data.player_created,
            None => !added.edit_grid_id.is_empty(),
        };
        let told: Vec<u32> = self.recorded_vehicles().filter(|v| !a_tiles(v.is_static, v.is_render_vehicle) && !player(v)).map(|v| v.vehicle_id).collect();
        self.forget_recorded(|id| told.contains(&id));
        let before = self.unloaded.len() + self.spawned.len();
        for vehicles in [&mut self.unloaded, &mut self.spawned] {
            vehicles.retain(|v| !v.streamed.recorded || v.record.player_created || a_tiles(v.definition.is_static, v.record.render));
        }
        let objects: Vec<u32> = self.recorded_objects().into_iter().filter(|(o, _)| o.is_mission).map(|(o, _)| o.id as u32).collect();
        for id in &objects {
            self.take_object(*id, |_| true);
        }
        (told.len() + before - self.unloaded.len() - self.spawned.len(), objects.len())
    }

    /// Notes that a spawned vehicle came from a workbench.
    pub fn set_workbench(&mut self, vehicle_id: u32, from: crate::vehicle::FromWorkbench) {
        if let Some(vehicle) = self.record_mut(vehicle_id) {
            vehicle.workbench = Some(from);
        }
    }

    /// Sets every vehicle the server has spawned so far flying a circle
    /// around where it stands. For seeing what a client makes of a vehicle
    /// the server moves.
    pub fn circle_spawned(&mut self) {
        for vehicle in &mut self.spawned {
            vehicle.circles = Some(vehicle.transform.pos);
        }
    }

    /// Starts or stops the test circle of one spawned vehicle, around where
    /// it is now. Returns whether it now circles; `None` for an id that is
    /// not a spawned vehicle's.
    pub fn toggle_circle(&mut self, vehicle_id: u32) -> Option<bool> {
        let vehicle = self.spawned.iter_mut().find(|v| v.id == vehicle_id)?;
        vehicle.circles = match vehicle.circles {
            Some(_) => None,
            None => Some(vehicle.transform.pos),
        };
        Some(vehicle.circles.is_some())
    }

    /// One tick of the vehicles the server moves on the test circle. The
    /// clients are told where they are in message 18 like any other.
    pub fn step_vehicles(&mut self, tick: u32) {
        for vehicle in &mut self.spawned {
            vehicle.step(tick);
        }
    }

    /// The server's vehicles, and where the recorded ones stand: what
    /// message 18 tells of.
    pub fn told_vehicles(&mut self) -> (&mut [Vehicle], &mut [RecordedMotion]) {
        (&mut self.spawned, &mut self.contents.motions)
    }

    /// Moves the place where characters appear.
    pub fn set_spawn_position(&mut self, position: [f64; 3]) {
        self.spawn_position = position;
    }

    /// The vehicles the server has put into the world itself.
    pub fn spawned(&self) -> &[Vehicle] {
        &self.spawned
    }

    /// The same, for what moves them.
    pub fn spawned_mut(&mut self) -> &mut [Vehicle] {
        &mut self.spawned
    }

    /// The first-spawn fill of a player's workbench spawn that pays for
    /// what it is given (`sub_1404E45B0` with its stock gate `v128`, see
    /// `Sessions::fill_from_stock`): component by component, every coal
    /// hopper and duct, fuel rod, diesel or jet-fuel spawner and type-8
    /// tank and solid rocket takes what it would take without the gate, but
    /// no more than the row of `tile` holds (`sub_14047FD00`, which makes
    /// the row on its first lookup), and the row is drawn down, which
    /// nobody is told (event 169 is only sent at the spawn request, by
    /// `server.setTileInventory` and to who joins: `sub_1401AF1B0` of
    /// v1.15.33 has no other caller). Returns what fell short.
    pub fn fill_from_tile_stock(&mut self, vehicle_id: u32, tile: (i32, i32)) -> Short {
        let mut short = Short::default();
        if !self.record(vehicle_id).is_some_and(|vehicle| vehicle.logic.is_some()) {
            return short;
        }
        let mut row = self.tile_inventory(tile);
        let vehicle = self.record_mut(vehicle_id).expect("looked up above");
        let (logic, state) = (&mut vehicle.logic, &mut vehicle.state);
        let block = state.as_mut().map(|state| state.block_mut());
        if let Some(logic) = logic.as_mut() {
            [short.coal, short.uranium] = logic.fill_resources_from(&mut row.coal, &mut row.uranium);
            let mut fuel = [row.diesel, row.jet];
            short.fuel = logic.drive_mut().fluids.initialize_air(block, Some(&mut fuel));
            [row.diesel, row.jet] = fuel;
            for island in &mut logic.drive_mut().islands {
                let (left, missing) = island.fill_from_store(row.solid);
                row.solid = left;
                short.solid |= missing;
            }
        }
        self.tile_inventory.insert(tile, row);
        short
    }

    /// Gets a tile's row, lazily making the original's initial stock.
    pub fn tile_inventory(&mut self, tile: (i32, i32)) -> TileInventory {
        *self.tile_inventory.entry(tile).or_insert(INITIAL_TILE_INVENTORY)
    }

    /// Sets a tile's complete warehouse row.
    pub fn set_tile_inventory(&mut self, tile: (i32, i32), inventory: TileInventory) {
        self.tile_inventory.insert(tile, inventory);
    }

    /// Adds recovered vehicle contents; nobody is told, as of a fill
    /// ([`World::fill_from_tile_stock`]).
    pub fn return_tile_inventory(&mut self, tile: (i32, i32), delta: TileInventory) {
        let mut inventory = self.tile_inventory(tile);
        inventory.coal = inventory.coal.wrapping_add(delta.coal);
        inventory.uranium = inventory.uranium.wrapping_add(delta.uranium);
        inventory.diesel += delta.diesel;
        inventory.jet += delta.jet;
        inventory.solid = inventory.solid.wrapping_add(delta.solid);
        self.set_tile_inventory(tile, inventory);
    }

    /// Event 169 (`update_workbench_inventory`): key, coal, uranium,
    /// diesel, jet and solid, in the original's order.
    pub fn tile_inventory_item(tile: (i32, i32), inventory: TileInventory) -> PoolItem {
        let key = u64::from(tile.0 as u32) | (u64::from(tile.1 as u32) << 32);
        let mut body = Vec::with_capacity(28);
        body.extend_from_slice(&key.to_le_bytes());
        body.extend_from_slice(&inventory.coal.to_le_bytes());
        body.extend_from_slice(&inventory.uranium.to_le_bytes());
        body.extend_from_slice(&inventory.diesel.to_le_bytes());
        body.extend_from_slice(&inventory.jet.to_le_bytes());
        body.extend_from_slice(&inventory.solid.to_le_bytes());
        PoolItem { type_id: 169, body }
    }

    /// The complete rows to keep in world.bin, in deterministic order.
    pub fn tile_inventories(&self) -> Vec<((i32, i32), TileInventory)> {
        let mut rows: Vec<_> = self.tile_inventory.iter().map(|(tile, inventory)| (*tile, *inventory)).collect();
        rows.sort_unstable_by_key(|(tile, _)| *tile);
        rows
    }

    /// Restores complete warehouse rows from world.bin.
    pub fn set_tile_inventories(&mut self, rows: &[((i32, i32), TileInventory)]) {
        self.tile_inventory.clear();
        self.tile_inventory.extend(rows.iter().copied());
    }

    /// A compatibility view of diesel and jet stocks for older save code.
    pub fn tile_fuel_stocks(&self) -> Vec<((i32, i32), [f32; 2])> {
        let mut stocks: Vec<_> = self.tile_inventory.iter().map(|(tile, inventory)| (*tile, [inventory.diesel, inventory.jet])).collect();
        stocks.sort_unstable_by_key(|(tile, _)| *tile);
        stocks
    }

    /// Restores the fuel-only records of an older world.bin without
    /// discarding the non-fuel fields of a row already loaded.
    pub fn set_tile_fuel_stocks(&mut self, stocks: &[((i32, i32), [f32; 2])]) {
        for (tile, stock) in stocks {
            let inventory = self.tile_inventory.entry(*tile).or_insert(INITIAL_TILE_INVENTORY);
            inventory.diesel = stock[0];
            inventory.jet = stock[1];
        }
    }

    /// The tiles the recorded world tells a joining client to load: those
    /// around the recorded player.
    pub fn added_tiles(&self) -> Vec<(i32, i32)> {
        self.slots
            .iter()
            .filter_map(|slot| match slot {
                Slot::Recorded(item) if item.type_id == 69 => Event::decode_body(item.type_id, &mut Reader::new(&item.body)),
                _ => None,
            })
            .filter_map(|event| match event {
                Event::AddTile { x, y, .. } => Some((x, y)),
                _ => None,
            })
            .collect()
    }

    /// The tiles of the world: place in the grid and file. Their events are
    /// read once: a world's tiles are there from its beginning, only whose
    /// they are changes.
    pub fn tile_index(&self) -> &TileIndex {
        self.tile_index.0.get_or_init(|| {
            let mut index = TileIndex { list: self.read_tiles(), ..TileIndex::default() };
            for (k, (x, z, name)) in index.list.iter().enumerate() {
                index.at.entry((*x, *z)).or_insert(k);
                if !name.is_empty() {
                    index.named.insert((*x, *z));
                }
            }
            index
        })
    }

    /// The list of [`World::tile_index`].
    pub fn tiles(&self) -> Vec<(i32, i32, String)> {
        self.tile_index().list.clone()
    }

    fn read_tiles(&self) -> Vec<(i32, i32, String)> {
        self.slots
            .iter()
            .filter_map(|slot| match slot {
                Slot::Recorded(item) if item.type_id == 68 => Event::decode_body(item.type_id, &mut Reader::new(&item.body)),
                _ => None,
            })
            .filter_map(|event| match event {
                Event::InitTile { x, y, name, .. } => Some((x, y, String::from_utf8(name).ok()?)),
                _ => None,
            })
            .collect()
    }

    /// The tiles the players own, as the recorded world has it: those its
    /// `init_tile` says so of. Workbenches work on these only.
    pub fn owned_tiles(&self) -> Vec<(i32, i32)> {
        self.slots
            .iter()
            .filter_map(|slot| match slot {
                Slot::Recorded(item) if item.type_id == 68 || item.type_id == 69 => {
                    Event::decode_body(item.type_id, &mut Reader::new(&item.body))
                }
                _ => None,
            })
            .filter_map(|event| match event {
                Event::InitTile { x, y, flag: true, .. } | Event::AddTile { x, y, flag: true } => Some((x, y)),
                _ => None,
            })
            .collect()
    }

    /// Makes the world say of these tiles that the players own them, for
    /// those who join from now on.
    pub fn set_owned(&mut self, owned: &sw_core::hash::HashSet<(i32, i32)>) {
        for slot in &mut self.slots {
            let Slot::Recorded(item) = slot else { continue };
            let event = match Event::decode_body(item.type_id, &mut Reader::new(&item.body)) {
                Some(Event::InitTile { x, y, name, flag: false }) if owned.contains(&(x, y)) => {
                    Event::InitTile { x, y, name, flag: true }
                }
                Some(Event::AddTile { x, y, flag: false }) if owned.contains(&(x, y)) => Event::AddTile { x, y, flag: true },
                // What the map draws: the same flag, once more per tile.
                Some(Event::InitialiseMapData { mut tiles, discovered }) => {
                    for tile in tiles.iter_mut().filter(|t| t.world == 0 && owned.contains(&(t.x, t.y))) {
                        tile.flag_88 = true;
                    }
                    Event::InitialiseMapData { tiles, discovered }
                }
                _ => continue,
            };
            if let Ok(changed) = event.to_item() {
                *item = changed;
            }
        }
    }

    /// Takes a vehicle the server spawned out of the world. `None` for any
    /// other id: the recorded world's own vehicles stay.
    pub fn despawn_vehicle(&mut self, vehicle_id: u32) -> Option<Vehicle> {
        if let Some(at) = self.spawned.iter().position(|v| v.id == vehicle_id) {
            return Some(self.spawned.remove(at));
        }
        let at = self.away(vehicle_id)?;
        Some(self.unloaded.remove(at))
    }

    /// The same of all of these: those that were loaded, and the others.
    pub fn despawn_all(&mut self, ids: &[u32]) -> [Vec<Vehicle>; 2] {
        if ids.len() < TOGETHER {
            let mut gone = [Vec::new(), Vec::new()];
            for &id in ids {
                let away = usize::from(self.away(id).is_some());
                gone[away].extend(self.despawn_vehicle(id));
            }
            return gone;
        }
        [taken_out(&mut self.spawned, ids), taken_out(&mut self.unloaded, ids)]
    }

    /// Changes the tooltip kept with a vehicle record. Original host
    /// `sub_1405B6760` writes the live record and the map record;
    /// recorded add_vehicle bytes are the live record this replay retains.
    pub fn set_vehicle_tooltip(&mut self, vehicle_id: u32, text: &[u8]) -> bool {
        if let Some(vehicle) = self.spawned.iter_mut().chain(self.unloaded.iter_mut()).find(|v| v.id == vehicle_id) {
            vehicle.custom_tooltip = text.to_vec();
            return true;
        }
        for item in &mut self.contents.events {
            if item.type_id != 43 {
                continue;
            }
            let Some(Event::AddVehicle(mut vehicle)) = Event::decode_body(43, &mut Reader::new(&item.body)) else {
                continue;
            };
            if vehicle.vehicle_id == vehicle_id {
                vehicle.custom_tooltip = text.to_vec();
                if let Ok(updated) = Event::AddVehicle(vehicle).to_item() {
                    *item = updated;
                }
                return true;
            }
        }
        false
    }

    /// What a vehicle is made of: the answer to `get_vehicle_data`. `None`
    /// for a vehicle that is neither one the server spawned nor one the
    /// recording has an answer for.
    pub fn vehicle_data_at(&mut self, vehicle_id: u32, peer: u16, view: Option<[f64; 3]>) -> Option<SetVehicleData> {
        match self.spawned.iter_mut().find(|v| v.id == vehicle_id) {
            Some(vehicle) => Some(vehicle.data_for_at(peer, view)),
            None => self.contents.vehicle_data.get(&vehicle_id).cloned(),
        }
    }

    pub fn vehicle_data(&mut self, vehicle_id: u32, peer: u16) -> Option<SetVehicleData> {
        match self.spawned.iter_mut().find(|v| v.id == vehicle_id) {
            Some(vehicle) => Some(vehicle.data_for(peer)),
            None => self.contents.vehicle_data.get(&vehicle_id).cloned(),
        }
    }

    /// A peer has left the game: what it was told of the vehicles goes
    /// with it.
    pub fn forget_peer(&mut self, peer: u16) {
        for vehicle in &mut self.spawned {
            vehicle.forget(peer);
        }
    }

    /// The state of a vehicle: the events that answer `get_vehicle_state`.
    /// Empty for a vehicle there is no answer for. `tick` is the tick the
    /// answer goes out in. Where the vehicle is, the player is told in the
    /// same tick's message 18: he counts as never told of it.
    pub fn vehicle_state(&mut self, vehicle_id: u32, tick: u32, peer: u16) -> Vec<PoolItem> {
        if let Some(vehicle) = self.spawned.iter_mut().find(|v| v.id == vehicle_id) {
            return vehicle.state_for(peer, tick).iter().filter_map(|e| e.to_item().ok()).collect();
        }
        if let Some(m) = self.contents.motions.iter_mut().find(|m| m.vehicle_id == vehicle_id) {
            m.told.forget(peer);
        }
        self.contents.vehicle_states.get(&vehicle_id).cloned().unwrap_or_default()
    }

    /// Marks the characters created from now on as having had their looks
    /// chosen (`is_generated`). The original leaves the mark off for a new
    /// player, and the game then opens the character editor before the
    /// player enters the world; with it on, an unattended client goes
    /// straight in.
    pub fn set_characters_generated(&mut self, on: bool) {
        self.characters_generated = on;
    }

    pub fn seed(&self) -> u32 {
        self.handshake.seed
    }

    /// The DLCs of the server a recorded world is of (`server_dlc_flags`).
    pub fn recorded_dlc(&self) -> u32 {
        self.handshake.dlc_flags
    }

    pub fn spawn_position(&self) -> [f64; 3] {
        self.spawn_position
    }

    /// Number of events a joining client is sent besides those about players.
    pub fn recorded_events(&self) -> usize {
        self.slots.iter().filter(|s| matches!(s, Slot::Recorded(_))).count()
    }

    /// The state of a tile, as `update_tile_state` carries it: what the
    /// original answered for it in the recording, or nothing - the state of
    /// a tile nothing has happened to - for a tile it was not asked about.
    pub fn tile_state(&self, x: i32, y: i32) -> &[u8] {
        self.tile_states.get(&(x, y)).map_or(&[][..], Vec::as_slice)
    }

    /// The state the server left a tile in when it let it go (the
    /// original's `working_server/tiles/tile_XXXX_YYYY.bin`): from now on
    /// the tile's state here.
    pub fn set_tile_state(&mut self, x: i32, y: i32, data: Vec<u8>) {
        self.tile_states.insert((x, y), data);
        self.own_tile_states.insert((x, y));
    }

    /// Every tile's state: where, the state, whether it is the server's own
    /// ([`World::set_tile_state`]) rather than the recorded one.
    pub fn tile_states(&self) -> Vec<((i32, i32), Vec<u8>, bool)> {
        let mut out: Vec<_> = self.tile_states.iter().map(|(at, d)| (*at, d.clone(), self.own_tile_states.contains(at))).collect();
        out.sort_unstable_by_key(|(at, _, _)| *at);
        out
    }

    /// The tiles discovered in the recorded world: those its map data says
    /// so of (event 72), and those it revealed (event 73).
    pub fn discovered_tiles(&self) -> Vec<(i32, i32)> {
        let mut out = self.moon_discovered.clone();
        for slot in &self.slots {
            let Slot::Recorded(item) = slot else { continue };
            match (item.type_id, Event::decode_body(item.type_id, &mut Reader::new(&item.body))) {
                (72, Some(Event::InitialiseMapData { discovered, .. })) => out.extend(discovered.into_iter().map(|[x, y]| (x, y))),
                (73, Some(Event::RevealTile { x, y })) => out.push((x, y)),
                _ => {}
            }
        }
        out
    }

    /// Tiles discovered since, and the records made for tiles of the open
    /// sea (world, tile: `sub_1404D60C0`): those who join from now on are
    /// told of them, as `sub_1406EC5A0` makes its events of its records.
    /// Event 72 has the discovered ones of the first world only (its grid's
    /// `+312`), and of the moon's records the middle 32 by 32. A record of
    /// the open sea has no name and is the last of its world, there and
    /// among the `init_tile` (68).
    pub fn add_met(&mut self, discovered: &[(i32, i32)], sea: &[(usize, i32, i32)]) {
        // The second world's grid begins at 152 (`crate::tiles`).
        let second = |x: i32| x >= 152;
        for &(w, x, y) in sea {
            let Ok(item) = (Event::InitTile { x, y, name: Vec::new(), flag: false }).to_item() else { continue };
            let of_it = |slot: &Slot| matches!(slot, Slot::Recorded(i) if i.type_id == 68 && (w == 1 || !Reader::new(&i.body).i32().is_some_and(second)));
            let Some(last) = self.slots.iter().rposition(of_it) else { continue };
            self.slots.insert(last + 1, Slot::Recorded(item));
        }
        let (moon, discovered): (Vec<_>, Vec<_>) = discovered.iter().copied().partition(|(x, _)| second(*x));
        self.moon_discovered.extend(moon);
        let sea: Vec<(usize, i32, i32)> = sea.iter().copied().filter(|(w, x, y)| *w == 0 || ((184..216).contains(x) && (-16..16).contains(y))).collect();
        if discovered.is_empty() && sea.is_empty() {
            return;
        }
        for slot in &mut self.slots {
            let Slot::Recorded(item) = slot else { continue };
            if item.type_id != 72 {
                continue;
            }
            let Some(Event::InitialiseMapData { tiles: mut map, discovered: mut seen }) = Event::decode_body(72, &mut Reader::new(&item.body)) else { continue };
            for &(x, y) in &discovered {
                if !seen.contains(&[x, y]) {
                    seen.push([x, y]);
                }
            }
            for &(w, x, y) in &sea {
                let at = if w == 0 { map.iter().rposition(|t| t.world == 0).map_or(0, |i| i + 1) } else { map.len() };
                // `+16`: the middle tile of its world.
                map.insert(at, MapTile { world: w as u32, x, y, qword_10: [0, 200][w], ..MapTile::default() });
            }
            if let Ok(new) = (Event::InitialiseMapData { tiles: map, discovered: seen }).to_item() {
                *item = new;
            }
        }
    }

    /// One-line description for the log.
    pub fn summary(&self) -> String {
        let [x, y, z] = self.spawn_position;
        format!(
            "seed {}, {} event(s) of world data, the state of {} tile(s), {} vehicle(s) and {} object(s), players spawn at ({x:.1}, {y:.1}, {z:.1}), next object id {}",
            self.handshake.seed,
            self.recorded_events(),
            self.tile_states.len(),
            self.contents.vehicles,
            self.contents.objects + self.objects.len(),
            self.next_object_id
        )
    }

    /// Gives the world these settings in place of the recorded ones, where
    /// the recording states them: in the reply to the handshake, and in the
    /// `sync_creative_menu_settings` among the events of the world. What else
    /// of the recorded world came from the recorded server's settings stays as
    /// recorded.
    pub fn set_settings(&mut self, settings: &GameSettings) -> Result<(), EncodeError> {
        self.handshake.settings = settings.encode()?;
        let menu = Event::SyncCreativeMenuSettings(settings.creative_menu_settings()).to_item()?;
        for slot in &mut self.slots {
            if matches!(slot, Slot::Recorded(item) if item.type_id == menu.type_id) {
                *slot = Slot::Recorded(menu.clone());
            }
        }
        Ok(())
    }

    /// The switches of an event 135 the server sends go into its own
    /// settings, as the original's hidden peer takes the event in
    /// (`sub_1406A2AD0` case 136 writes the settings struct that
    /// `sub_1401B2F70` returns, and the handshake reply `sub_1401B1430`
    /// writes): the weapons' ceasefire gate, vehicle damage, infinite ammo
    /// and the rest follow the menu, and who joins later is told them.
    /// Nothing happens when the settings cannot be read.
    pub fn take_menu_switches(&mut self, menu: &sw_proto::world::CreativeMenuSettings) {
        let Some(mut settings) = self.settings() else { return };
        settings.take_creative_menu(menu);
        if let Ok(block) = settings.encode() {
            self.handshake.settings = block;
        }
    }

    /// The settings' `day_length` (minutes, settings+0) the handshake
    /// reply carries; `None` when its settings cannot be read.
    pub fn day_length(&self) -> Option<u32> {
        self.settings().map(|s| s.day_length)
    }

    /// Who joins from now on is told a day of `minutes` (the original's
    /// reply writes settings+0 as it is, `sub_1401B1430`); the rest of the
    /// settings stays as it is. Nothing happens when they cannot be read.
    pub fn set_day_length(&mut self, minutes: u32) {
        let Some(mut settings) = self.settings() else { return };
        settings.day_length = minutes;
        if let Ok(block) = settings.encode() {
            self.handshake.settings = block;
        }
    }

    /// The settings the world tells clients in the reply to the handshake;
    /// `None` when they cannot be read.
    pub fn settings(&self) -> Option<GameSettings> {
        GameSettings::decode(&self.handshake.settings)
    }

    /// Puts an event in the place of the recorded one of its type, for what
    /// a player changes while the server runs - the time of day, the
    /// settings of the menu - so that who joins later is told how it is
    /// now. Nothing happens when the recording has no event of the type.
    pub fn replace_recorded(&mut self, event: PoolItem) {
        for slot in &mut self.slots {
            if matches!(slot, Slot::Recorded(item) if item.type_id == event.type_id) {
                *slot = Slot::Recorded(event.clone());
            }
        }
    }

    /// The configuration's `wildlife_enabled` in place of the recorded
    /// server's: event 164, which the original sends each joining client
    /// with its world's flag (`sub_1406961B0` -> `sub_140162670`) and which
    /// its own peer takes in, clearing the fish when it is off
    /// (`sub_1406A2AD0` case 0xA5 -> `sub_140498230`). The server's fish
    /// follow it (`Sessions::wildlife_from_world`). Nothing happens when the
    /// recording has no event 164: such a world has no wildlife anyway.
    pub fn set_wildlife_enabled(&mut self, on: bool) -> Result<(), EncodeError> {
        self.replace_recorded(Event::SetWildlifeEnabled { on }.to_item()?);
        Ok(())
    }

    /// The money of the configuration and the research points a new career
    /// starts with, in place of the recorded server's (event 98). A save read
    /// afterwards has its own.
    pub fn set_starting_currency(&mut self, starting_currency: i32) {
        self.replace_or_add_recorded(crate::session::currency_item(crate::config::starting_money(starting_currency), crate::session::STARTING_RESEARCH));
    }

    /// Replaces a recorded event, or adds it if this recording had none.
    /// Used for session state such as currency that must be saved even when
    /// the starting recording did not contain that event type.
    pub fn replace_or_add_recorded(&mut self, event: PoolItem) {
        let mut found = false;
        for slot in &mut self.slots {
            if matches!(slot, Slot::Recorded(item) if item.type_id == event.type_id) {
                *slot = Slot::Recorded(event.clone());
                found = true;
            }
        }
        if !found {
            self.slots.push(Slot::Recorded(event));
        }
    }

    /// The original sea-floor height at a world position, from the exact
    /// island records sent in event 67. These are the same records kept at
    /// world+136 by sub_1404FA090; tile XMLs are not used to rebuild them.
    pub fn sea_floor_height_at(&self, x: f64, z: f64) -> Option<f32> {
        Some(sw_core::ground::sea_floor::height_at(&self.sea_floor_islands()?, x, z))
    }

    /// The tiles that are islands, each with its floor.
    pub fn sea_floor_islands(&self) -> Option<Vec<sw_core::ground::sea_floor::Island>> {
        let body = self.recorded(67)?;
        let Event::InitialiseIslandPositions { islands } = Event::decode_body(67, &mut Reader::new(body))? else {
            return None;
        };
        Some(islands.into_iter().map(|island| (island.x, island.y, island.float_10)).collect())
    }

    /// The research under way as joining clients are told it (event 125,
    /// before the finished ones, as in the original), or that there is none.
    pub(crate) fn set_research(&mut self, begun: Option<PoolItem>) {
        self.slots.retain(|slot| !matches!(slot, Slot::Recorded(item) if item.type_id == 125));
        if let Some(item) = begun {
            let at = self.slots.iter().position(|slot| matches!(slot, Slot::Recorded(item) if item.type_id == 122));
            self.slots.insert(at.unwrap_or(self.slots.len()), Slot::Recorded(item));
        }
    }

    /// The components researched by name that event 128 does not list
    /// ([`World::unlock`]), as a save has them.
    pub(crate) fn researched(&self) -> &[String] {
        &self.researched
    }

    pub(crate) fn set_researched(&mut self, names: Vec<String>) {
        self.researched = names;
    }

    /// The components as a save has them (its event 128), over the list of
    /// this start. The original makes the list anew at every start, of the
    /// game's and the mods' files as they are now (`sub_1403D2B40`), and
    /// takes from its save only the names of what is unlocked; then all that
    /// is under a technology that is done is unlocked (`sub_1403D6050` at the
    /// end of `sub_140613030`), so that a part new to the game or of a new
    /// mod is not locked for good. What the list has no more is still known
    /// by its name. A world without a list takes the save's.
    pub(crate) fn restore_components(&mut self, saved: &PoolItem) {
        let read = |body: &[u8]| match Event::decode_body(128, &mut Reader::new(body)) {
            Some(Event::SetInventory { items }) => Some(items),
            _ => None,
        };
        let Some(mut items) = self.recorded(128).and_then(read).filter(|items| !items.is_empty()) else {
            return self.replace_or_add_recorded(saved.clone());
        };
        let done = match self.recorded(122).and_then(|b| Event::decode_body(122, &mut Reader::new(b))) {
            Some(Event::SetUnlockedResearch { ids }) => ids,
            _ => Vec::new(),
        };
        let lowered = |name: &[u8]| String::from_utf8_lossy(name).to_ascii_lowercase();
        let mut unlocked: std::collections::BTreeSet<String> = read(&saved.body).into_iter().flatten().filter(|i| i.flag).map(|i| lowered(&i.name)).collect();
        unlocked.extend(self.researched.iter().map(|name| name.to_ascii_lowercase()));
        for item in &mut items {
            let name = lowered(&item.name);
            item.flag |= unlocked.remove(&name) || crate::session::unlocked_with(&name, &done);
        }
        if let Ok(item) = (Event::SetInventory { items }).to_item() {
            self.replace_recorded(item);
        }
        self.researched = unlocked.into_iter().collect();
    }

    /// The forest fires the addons knew of when the world was saved, for
    /// `Sessions::make_forest`.
    pub(crate) fn forest_fires(&self) -> &[sw_core::forest::ForestFire] {
        &self.forest_fires
    }

    pub(crate) fn set_forest_fires(&mut self, fires: Vec<sw_core::forest::ForestFire>) {
        self.forest_fires = fires;
    }

    /// A technology done (event 122) and components unlocked, by their
    /// lowered names (their flags in event 128), for who joins from now on.
    /// The original puts a component researched by its name into a list of
    /// its own (`W+769088`, `sub_1406473B0`), a hidden one too; here that
    /// has those event 128 leaves out.
    pub(crate) fn unlock(&mut self, technology: Option<u32>, components: &[String]) -> Result<(), EncodeError> {
        let read = |type_id: u32| Event::decode_body(type_id, &mut Reader::new(self.recorded(type_id)?));
        let (done, inventory) = (read(122), read(128));
        if let Some(technology) = technology {
            let mut ids = match done {
                Some(Event::SetUnlockedResearch { ids }) => ids,
                _ => Vec::new(),
            };
            if !ids.contains(&technology) {
                ids.push(technology);
            }
            self.replace_or_add_recorded(Event::SetUnlockedResearch { ids }.to_item()?);
        }
        if let Some(Event::SetInventory { mut items }) = inventory {
            for item in &mut items {
                item.flag |= components.iter().any(|c| c.as_bytes().eq_ignore_ascii_case(&item.name));
            }
            if technology.is_none() {
                let unlisted = |c: &&String| !items.iter().any(|item| c.as_bytes().eq_ignore_ascii_case(&item.name)) && !self.researched.contains(c);
                let more: Vec<String> = components.iter().filter(unlisted).cloned().collect();
                self.researched.extend(more);
            }
            self.replace_recorded(Event::SetInventory { items }.to_item()?);
        }
        Ok(())
    }

    /// The body of the recorded event of a type, when there is one.
    pub fn recorded(&self, type_id: u32) -> Option<&[u8]> {
        self.slots.iter().find_map(|slot| match slot {
            Slot::Recorded(item) if item.type_id == type_id => Some(&item.body[..]),
            _ => None,
        })
    }

    /// The reply to an accepted handshake: the recorded one, which carries
    /// this world's seed and settings, for the given peer.
    pub fn handshake_reply(&self, peer_id: u16, max_players: u32, dlc_flags: u32) -> ServerHandshake {
        ServerHandshake { peer_id: peer_id as u32, max_players, dlc_flags, ..self.handshake.clone() }
    }

    /// The id for an object the server makes: one past the last given out.
    pub fn new_object_id(&mut self) -> i32 {
        let id = self.next_object_id;
        self.next_object_id = self.next_object_id.wrapping_add(1);
        id
    }

    /// Creates the character of a player who has none, as the original does
    /// (`sub_1404F9B60`): at the spawn point, with default looks and items.
    pub fn new_character(&mut self, peer_id: u16, account_id: u64, name: &[u8]) -> Object {
        let id = self.new_object_id();
        // The original picks this at random.
        let is_male = account_id % 2 == 0;
        let mut object = Object::new_player(id, peer_id, account_id, name, self.spawn_position, is_male);
        if let Body::Character { character, .. } = &mut object.body {
            character.visual.is_generated = self.characters_generated;
        }
        object
    }

    /// The events for a client that has loaded, in the original's order:
    /// the recorded world with `players` in it. `connected` is the number of
    /// connected clients, for the notification.
    pub fn joining_events(
        &self,
        players: &[PlayerCharacter],
        connected: usize,
    ) -> Result<Vec<PoolItem>, EncodeError> {
        let mut items = Vec::with_capacity(self.slots.len() + players.len() + self.tile_inventory.len());
        let inventory_rows = self.tile_inventories();
        let mut sent_inventories = Vec::new();
        for slot in &self.slots {
            match slot {
                Slot::Recorded(item) => {
                    if let Some((tile, _)) = inventory_from_item(item) {
                        if let Some((_, inventory)) = inventory_rows.iter().find(|(at, _)| *at == tile) {
                            items.push(Self::tile_inventory_item(tile, *inventory));
                            sent_inventories.push(tile);
                        } else {
                            items.push(item.clone());
                        }
                    } else {
                        items.push(item.clone());
                    }
                },
                Slot::Players => {
                    for p in players {
                        items.push(spawn_player(p)?.to_item()?);
                    }
                }
                Slot::JoinNotice => items.push(
                    Event::AddHudNotification {
                        title: b"Joined".to_vec(),
                        text: format!("There are {connected} players connected").into_bytes(),
                        kind: 7,
                    }
                    .to_item()?,
                ),
            }
        }
        for (tile, inventory) in inventory_rows {
            if !sent_inventories.contains(&tile) {
                items.push(Self::tile_inventory_item(tile, inventory));
            }
        }
        Ok(items)
    }

    /// The same, with the tiles the server has loaded told in place of the
    /// recorded `add_tile`s: the original tells a joining client every tile
    /// it wants (`sub_1406961B0`, 0x14069a1f0), and the recorded ones were
    /// those it wanted then. They go where the first recorded one was, or
    /// after the last `init_tile` when none was recorded.
    pub fn joining_events_with_tiles(
        &self,
        players: &[PlayerCharacter],
        connected: usize,
        added: &[Event],
    ) -> Result<Vec<PoolItem>, EncodeError> {
        let items = self.joining_events(players, connected)?;
        let added: Vec<PoolItem> = added.iter().map(Event::to_item).collect::<Result<_, _>>()?;
        let at = items.iter().position(|i| i.type_id == 69).or_else(|| items.iter().rposition(|i| i.type_id == 68).map(|k| k + 1)).unwrap_or(items.len());
        let before = items[..at].iter().filter(|i| i.type_id != 69).cloned();
        let after = items[at..].iter().filter(|i| i.type_id != 69).cloned();
        Ok(before.chain(added).chain(after).collect())
    }
}

/// `spawn_player` for a player's character.
pub fn spawn_player(p: &PlayerCharacter) -> Result<Event, EncodeError> {
    Ok(Event::SpawnPlayer { peer_id: p.peer_id, object_id: p.character.id as u32, data: p.character.encode()? })
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use sw_proto::world::RogueWave;
    use sw_proto::{PlayerEntry, Update};

    fn hex(bytes: &[u8]) -> String {
        bytes.iter().map(|b| format!("{b:02x}")).collect()
    }

    fn line(bytes: &[u8]) -> String {
        format!("{{\"dir\": \"s2c\", \"ch\": 0, \"hex\": \"{}\"}}", hex(bytes))
    }

    /// A recording of a tiny world, shaped like a real one: the recorded
    /// player "recorded" is peer 1 with character 3132 at (-56.5, 25, -0.5).
    pub(crate) fn sample_replay() -> Replay {
        Replay::from_capture(&sample_text()).unwrap()
    }

    fn sample_text() -> String {
        let reply = Message::ServerHandshake(ServerHandshake {
            seed: 29718,
            peer_id: 1,
            max_players: 4,
            settings: vec![1, 1, 0, 0],
            ..ServerHandshake::default()
        });
        let recorded = Object::new_player(3132, 1, 76561198000000009, b"recorded", [-56.5, 25.0, -0.5], false);
        let events = [
            Event::SetCurrency { dword_10: 20000, dword_14: 5 },
            Event::SpawnPlayer { peer_id: 1, object_id: 3132, data: recorded.encode().unwrap() },
            Event::SetTimeOfDay { value: 54449 },
            Event::SpawnRogueWave(RogueWave::IDLE),
            Event::AddHudNotification {
                title: b"Joined".to_vec(),
                text: b"There are 1 players connected".to_vec(),
                kind: 7,
            },
            Event::InitTile { x: 0, y: 0, name: b"data/tiles/island12.xml".to_vec(), flag: true },
            Event::SetSleep { on: false },
            Event::RevealTile { x: 0, y: 0 },
            Event::AddTile { x: 0, y: 0, flag: true },
        ];
        let world = [
            Message::SetNetworkTick { tick: 451, dword_14: 450 },
            Message::Update(Update { tick: 452, delta_ms: 0, events: Pool::from_events(&events).unwrap() }),
            Message::ConnectedPlayers(vec![PlayerEntry {
                peer_id: 1,
                name: b"recorded".to_vec(),
                flags: [false, false, true],
            }]),
        ];
        [
            line(&sw_proto::encode(&[reply]).unwrap()),
            line(&sw_proto::encode(&world).unwrap()),
            line(&sw_proto::encode(&[Message::Update(Update {
                tick: 490,
                delta_ms: 16,
                events: Pool::from_events(&[Event::NotifyReadyToSpawn]).unwrap(),
            })])
            .unwrap()),
            // The recorded client asked about two tiles; one has a state.
            line(&sw_proto::encode(&[Message::Update(Update {
                tick: 500,
                delta_ms: 16,
                events: Pool::from_events(&[
                    Event::UpdateTileState { x: 0, y: -1, data: Vec::new() },
                    Event::UpdateTileState { x: 0, y: 0, data: vec![0, 0x10, 0, 0] },
                ])
                .unwrap(),
            })])
            .unwrap()),
        ]
        .join("\n")
    }

    pub(crate) fn sample() -> World {
        World::from_replay(&sample_replay()).unwrap()
    }

    /// For tests elsewhere: puts an event into the recorded world.
    pub(crate) fn add_recorded(world: &mut World, item: PoolItem) {
        world.slots.push(Slot::Recorded(item));
        world.tile_index = Default::default();
    }

    #[test]
    fn ocean_floor_query_uses_the_recorded_island_positions() {
        let mut world = World::from_replay(&sample_replay()).unwrap();
        let islands = Event::InitialiseIslandPositions {
            islands: vec![
                sw_proto::world::IslandPosition { x: 0, y: 0, map_x: 0.0, map_y: 0.0, float_10: -6.0 },
                sw_proto::world::IslandPosition { x: 0, y: 8, map_x: 0.0, map_y: 32.0, float_10: -6.0 },
            ],
        };
        world.slots.push(Slot::Recorded(islands.to_item().unwrap()));

        let at_island = world.sea_floor_height_at(0.0, 8000.0).unwrap();
        let between_grid_points = world.sea_floor_height_at(125.0, 8125.0).unwrap();
        assert_eq!(at_island, -6.0);
        assert!((between_grid_points + 9.7331).abs() < 2e-3, "{between_grid_points}");
        assert_eq!(world.sea_floor_height_at(20_000.0, 20_000.0), Some(-300.0));
    }

    #[test]
    fn session_events_can_be_added_when_the_recording_has_none() {
        let mut world = sample();
        world.slots.retain(|slot| !matches!(slot, Slot::Recorded(item) if item.type_id == 98));
        let first = Event::SetCurrency { dword_10: 123, dword_14: 4 }.to_item().unwrap();
        world.replace_or_add_recorded(first.clone());
        assert_eq!(world.recorded(98), Some(&first.body[..]));
        let later = Event::SetCurrency { dword_10: 456, dword_14: 7 }.to_item().unwrap();
        world.replace_or_add_recorded(later.clone());
        assert_eq!(world.recorded(98), Some(&later.body[..]));
        assert!(world.joining_events(&[], 0).unwrap().contains(&later));
        assert_eq!(world.slots.iter().filter(|slot| matches!(slot, Slot::Recorded(item) if item.type_id == 98)).count(), 1);
    }

    #[test]
    fn the_servers_own_settings_take_the_place_of_the_recorded_ones() {
        use crate::config::ServerConfig;
        let mut world = sample();
        // A recorded world states the settings in two places.
        let recorded_menu = ServerConfig::default().game_settings(0).creative_menu_settings();
        world.slots.push(Slot::Recorded(Event::SyncCreativeMenuSettings(recorded_menu).to_item().unwrap()));
        let before = world.joining_events(&[], 0).unwrap();

        let cfg = ServerConfig { vehicle_damage: true, settings_menu: true, starting_currency: 7, ..Default::default() };
        let settings = cfg.game_settings(1);
        world.set_settings(&settings).unwrap();
        let reply = world.handshake_reply(3, 8, 0);
        assert_eq!(GameSettings::decode(&reply.settings), Some(settings.clone()));
        assert_eq!((reply.seed, reply.peer_id), (29718, 3), "the seed is the world's still");
        let after = world.joining_events(&[], 0).unwrap();
        assert_eq!(after.len(), before.len());
        assert_eq!(after[..after.len() - 1], before[..before.len() - 1], "everything else is as recorded");
        let menu = Event::decode_body(135, &mut Reader::new(&after.last().unwrap().body));
        assert_eq!(menu, Some(Event::SyncCreativeMenuSettings(settings.creative_menu_settings())));
        assert!(settings.creative_menu_settings().vehicle_damage && !recorded_menu.vehicle_damage);
    }

    /// The original v1.15.33, asked with `starting_currency` 5000 and with
    /// none given: its first player was told 5000 and 5, and 20000 and 5.
    #[test]
    fn a_new_career_starts_with_the_configurations_money() {
        let mut world = sample();
        world.replace_or_add_recorded(Event::SetCurrency { dword_10: 123, dword_14: 456 }.to_item().unwrap());
        for (asked, money) in [(5000, 5000), (20000, 20000), (-1, 1_000_000_000)] {
            world.set_starting_currency(asked);
            assert_eq!(world.recorded(98), Some(&Event::SetCurrency { dword_10: money, dword_14: 5 }.to_item().unwrap().body[..]));
        }
    }

    #[test]
    fn the_configurations_wildlife_switch_takes_the_place_of_the_recorded_one() {
        let mut world = sample();
        world.slots.retain(|slot| !matches!(slot, Slot::Recorded(item) if item.type_id == 164));
        // A recording without event 164 has no wildlife, and stays so.
        world.set_wildlife_enabled(true).unwrap();
        assert_eq!(world.recorded(164), None);
        world.slots.push(Slot::Recorded(Event::SetWildlifeEnabled { on: true }.to_item().unwrap()));
        world.set_wildlife_enabled(false).unwrap();
        let told = world.recorded(164).and_then(|b| Event::decode_body(164, &mut Reader::new(b)));
        assert_eq!(told, Some(Event::SetWildlifeEnabled { on: false }));
        let joining = world.joining_events(&[], 0).unwrap();
        assert_eq!(joining.iter().filter(|e| e.type_id == 164).map(|e| e.body.clone()).collect::<Vec<_>>(), vec![vec![0u8]]);
    }

    /// The same recording going on as a real one does: the tiles around the
    /// player load, and a vehicle and an object on them are added.
    pub(crate) fn sample_with_contents() -> World {
        use sw_proto::object::translation;
        use sw_proto::world::AddVehicle;
        let update = |tick: u32, events: &[Event]| {
            line(&sw_proto::encode(&[Message::Update(Update {
                tick,
                delta_ms: 16,
                events: Pool::from_events(events).unwrap(),
            })])
            .unwrap())
        };
        let stands = |tick| sw_proto::TransformStream {
            tick,
            vehicles: vec![sw_proto::VehicleMotion {
                vehicle_id: 7,
                interval: 5,
                resting: false,
                reference: 0,
                place: ([0.0, 0.0, 0.0, 1.0], [3.0, 4.0, 5.0]),
                others: vec![],
            }],
        };
        let recorded = Object::new_player(3132, 1, 76561198000000009, b"recorded", [-56.5, 25.0, -0.5], false);
        let crate_ = Object::new(4000, Body::Other(14), translation([1.0, 2.0, 3.0]));
        let text = [
            sample_text(),
            update(
                575,
                &[
                    Event::AddObject { object_id: 4000, data: crate_.encode().unwrap() },
                    // The recorded player's own character comes with the objects.
                    Event::AddObject { object_id: 3132, data: recorded.encode().unwrap() },
                    Event::AddVehicle(AddVehicle { vehicle_id: 7, ..AddVehicle::default() }),
                    Event::SetCurrency { dword_10: 20000, dword_14: 5 },
                ],
            ),
            line(&sw_proto::encode(&[Message::TransformStream(stands(576))]).unwrap()),
            update(583, &[Event::SyncObjectPhysics { object_id: 4000, data: vec![1; 64] }]),
            update(591, &[Event::SyncObjectPhysics { object_id: 4000, data: vec![2; 64] }]),
            // The recorded client asked what the vehicle is made of...
            line(&sw_proto::encode(&[Message::SetVehicleData(SetVehicleData {
                vehicle_id: 7,
                definition: vec![0xDC, 5, 0, 0, 0x78, 1],
                state: vec![0; 446],
                ..SetVehicleData::default()
            })])
            .unwrap()),
            // ...and for its state.
            update(
                962,
                &[
                    Event::SetInitialVehicleState { vehicle_id: 7, delta: vec![0, 0xBE, 1, 0, 0] },
                    Event::SyncVehiclePhysics { vehicle_id: 7, data: vec![0, 1, 0, 0, 0x78, 1] },
                ],
            ),
            update(973, &[Event::DeltaUpdateVehicleState { vehicle_id: 7, delta: vec![0, 0xBE, 1, 0, 0] }]),
        ]
        .join("\n");
        World::from_replay(&Replay::from_capture(&text).unwrap()).unwrap()
    }

    #[test]
    fn tooltip_mutates_recorded_and_spawned_vehicle_for_late_joiners() {
        let mut world = sample_with_contents();
        assert!(world.set_vehicle_tooltip(7, b"Recorded"));
        let item = world.contents().iter().find(|item| item.type_id == 43).unwrap();
        let Some(Event::AddVehicle(recorded)) = Event::decode_body(43, &mut Reader::new(&item.body)) else {
            panic!("recorded add_vehicle");
        };
        assert_eq!(recorded.custom_tooltip, b"Recorded");

        let spawned_id = world.spawn_vehicle("small", crate::vehicle::tests::small(77).definition, Transform::default()).id;
        assert!(world.set_vehicle_tooltip(spawned_id, b"Spawned"));
        let spawned = world.spawned().iter().find(|v| v.id == spawned_id).unwrap();
        let Event::AddVehicle(added) = spawned.added(false) else { panic!("spawned add_vehicle") };
        assert_eq!(added.custom_tooltip, b"Spawned");
        assert!(!world.set_vehicle_tooltip(999_999, b"Missing"));
    }

    #[test]
    fn what_stands_in_the_recorded_world_is_kept_without_the_player() {
        let mut world = sample_with_contents();
        assert!(world.summary().contains("1 vehicle(s) and 1 object(s)"), "{}", world.summary());
        assert!(world.summary().ends_with("next object id 4001"), "ids go on past the recorded objects");
        assert_eq!(
            names(world.contents()),
            ["add_vehicle", "add_object", "sync_object_physics"]
        );
        // Where the vehicle stands goes by message 18.
        let [stands] = &world.contents.motions[..] else { panic!("{:?}", world.contents.motions) };
        assert_eq!((stands.vehicle_id, stands.poses.bodies.len(), stands.poses.bodies[0].at), (7, 1, [3.0, 4.0, 5.0]));
        // Each object with the last state recorded for it.
        let events = Pool::Items(world.contents().to_vec()).events().unwrap();
        assert_eq!(events[2], Event::SyncObjectPhysics { object_id: 4000, data: vec![2; 64] });
        // The world itself is as before: these come after it.
        assert_eq!(world.joining_events(&[], 0).unwrap(), sample().joining_events(&[], 0).unwrap());
        // What the original answered about the vehicle is kept for giving
        // the same answers; the later "nothing changed" is not part of them.
        assert_eq!(world.vehicle_data(7, 1).map(|d| d.state.len()), Some(446));
        assert_eq!(world.vehicle_data(8, 1), None);
        assert_eq!(
            names(&world.vehicle_state(7, 1000, 1)),
            ["set_initial_vehicle_state", "sync_vehicle_physics"]
        );
        assert!(world.vehicle_state(8, 1000, 1).is_empty());
    }

    /// The recorded vehicles whose documents the recording has become this
    /// server's own; what addons had made goes when they make it anew.
    #[test]
    fn recorded_vehicles_become_vehicles_of_this_server() {
        let mut world = sample();
        let mut catalog = crate::session::tests::driving();
        let text = crate::session::tests::built(&[("01_block", 0, "", [0, 0, 0], "")], &[]);
        // A tile's, a player's, an addon's, another tile's; one without its
        // document; an addon's that is a structure (a lift), off the map.
        let told = [(7, false, true, false), (8, true, false, true), (9, false, false, true), (10, false, true, false), (11, false, false, true), (12, false, true, true)];
        for (id, player_created, fixed, drawn) in told {
            let added = AddVehicle {
                transform: Transform { pos: [f64::from(id), 0.0, 0.0], ..Transform::default() },
                vehicle_id: id,
                group_id: id + 20,
                is_static: fixed,
                structure: fixed,
                is_render_vehicle: drawn,
                map_code: [1, 2, 0][usize::from(id == 9) + 2 * usize::from(id == 12)],
                ..AddVehicle::default()
            };
            world.contents.events.push(Event::AddVehicle(added).to_item().unwrap());
            world.contents.vehicles += 1;
            if id != 11 {
                let data = SetVehicleData { vehicle_id: id, definition: sw_proto::pack::pack(text.as_bytes()), player_created, ..SetVehicleData::default() };
                world.contents.vehicle_data.insert(id, data);
            }
        }
        assert_eq!(world.adopt_recorded(&mut catalog), (5, Vec::new()));
        assert_eq!(world.ghosts(), [11]);
        let there = |world: &World| world.records().map(|v| (v.id, v.group_id, v.record.player_created, v.definition.structure)).collect::<Vec<_>>();
        assert_eq!(there(&world), [(7, 27, false, true), (8, 28, true, false), (9, 29, false, false), (10, 30, false, true), (12, 32, false, true)]);
        assert_eq!(world.records().map(|v| v.record.mission).collect::<Vec<_>>(), [false, false, true, false, true]);
        assert_eq!(world.unloaded()[2].frame().pos, [9.0, 0.0, 0.0]);
        assert!(world.unloaded()[0].record.on_map);

        // The addons start anew: what was theirs goes, their object too.
        for (id, is_mission) in [(50, true), (51, false)] {
            let object = Object { is_mission, ..Object::new(id, Body::Other(9), sw_proto::object::translation([0.0; 3])) };
            world.contents.events.push(Event::AddObject { object_id: id as u32, data: object.encode().unwrap() }.to_item().unwrap());
            world.contents.objects += 1;
        }
        assert_eq!(world.drop_addon_made(), (3, 1), "the lift would stand twice");
        assert_eq!(there(&world).iter().map(|v| v.0).collect::<Vec<_>>(), [7, 8, 10]);
        assert_eq!(world.recorded_objects().iter().map(|(o, _)| o.id).collect::<Vec<_>>(), [51]);
        assert!(world.ghosts().is_empty());
    }

    #[test]
    fn vehicles_the_server_spawns_are_numbered_on_from_the_recorded_ones() {
        use crate::vehicle::tests::SMALL;
        let mut world = sample_with_contents();
        let definition = Definition::parse(SMALL, None).unwrap();
        let at = Transform { pos: [1.0, 2.0, 3.0], ..Transform::default() };
        // The recorded world has vehicle 7 (in group 0 in this sample).
        let first = world.spawn_vehicle("small", definition.clone(), at).clone();
        assert_eq!((first.id, first.group_id, &first.name[..]), (8, 1, "small"));
        assert_eq!(world.spawn_vehicle("small", definition, at).id, 9);
        assert_eq!(world.spawned().len(), 2);
        // They are answered for like the recorded one, from what they are.
        assert_eq!(world.vehicle_data(8, 1), Some(first.data()));
        assert_eq!(
            names(&world.vehicle_state(8, 50, 1)),
            ["set_initial_vehicle_state", "sync_vehicle_physics"]
        );
        assert_eq!(world.vehicle_data(7, 1).map(|d| d.state.len()), Some(446), "the recorded one is as before");
        // Only what the server spawned can be taken out again.
        assert_eq!(world.despawn_vehicle(7), None);
        assert_eq!(world.despawn_vehicle(8).map(|v| v.id), Some(8));
        assert_eq!(world.despawn_vehicle(8), None);
        assert_eq!(world.vehicle_data(8, 1), None);
        assert_eq!(world.spawned().iter().map(|v| v.id).collect::<Vec<_>>(), [9]);
        // Ids are not given out twice.
        assert_eq!(world.spawn_vehicle("small", Definition::parse(SMALL, None).unwrap(), at).id, 10);
    }

    #[test]
    fn the_vehicles_of_one_spawn_share_a_group_and_number_on_in_order() {
        let mut world = sample();
        let at = Transform::default();
        let one = || Definition::parse(crate::vehicle::tests::SMALL, None).unwrap();
        let first = world.spawn_vehicle("small", one(), at).id;
        let ids = world.spawn_group("three", vec![one(), one(), one()], at);
        assert_eq!(ids, [first + 1, first + 2, first + 3]);
        let groups: Vec<u32> = world.spawned().iter().map(|v| v.group_id).collect();
        assert_eq!((groups[1], groups[1] == groups[2] && groups[2] == groups[3], groups[0] != groups[1]), (groups[0] + 1, true, true));
        assert_eq!(world.group_of(first + 2), ids);
        assert_eq!(world.group_of(first), [first]);
        assert!(world.group_of(999).is_empty());
    }

    fn names(items: &[PoolItem]) -> Vec<&'static str> {
        items.iter().map(|i| Event::type_name(i.type_id).unwrap()).collect()
    }

    #[test]
    fn a_recording_becomes_a_world_without_its_player() {
        let world = sample();
        assert_eq!(world.seed(), 29718);
        assert_eq!(world.spawn_position(), [-56.5, 25.0, -0.5]);
        assert_eq!(world.recorded_events(), 7);
        assert_eq!(
            world.summary(),
            "seed 29718, 7 event(s) of world data, the state of 2 tile(s), \
             0 vehicle(s) and 0 object(s), players spawn at (-56.5, 25.0, -0.5), next object id 3133"
        );
        assert!(world.contents().is_empty());
        // Tiles are in the state the original reported; one it was not asked
        // about is taken to be untouched.
        assert_eq!(world.tile_state(0, 0), [0, 0x10, 0, 0]);
        assert_eq!(world.tile_state(0, -1), [0u8; 0]);
        assert_eq!(world.tile_state(7, 7), [0u8; 0]);
        // Nobody in the game: the recorded player is not there either.
        let items = world.joining_events(&[], 0).unwrap();
        assert_eq!(
            names(&items),
            [
                "set_currency",
                "set_time_of_day",
                "spawn_rogue_wave",
                "add_hud_notification",
                "init_tile",
                "set_sleep",
                "reveal_tile",
                "add_tile"
            ]
        );
    }

    #[test]
    fn players_take_the_recorded_players_place() {
        let mut world = sample();
        let alice = world.new_character(1, 76561198000000002, b"alice");
        let bob = world.new_character(2, 76561198000000003, b"bob");
        assert_eq!((alice.id, bob.id), (3133, 3134));
        assert_eq!(alice.position(), world.spawn_position());
        let players =
            [PlayerCharacter { peer_id: 1, character: &alice }, PlayerCharacter { peer_id: 2, character: &bob }];
        let items = world.joining_events(&players, 2).unwrap();
        assert_eq!(&names(&items)[..4], ["set_currency", "spawn_player", "spawn_player", "set_time_of_day"]);

        let events = Pool::Items(items).events().unwrap();
        let Event::SpawnPlayer { peer_id, object_id, data } = &events[2] else { panic!() };
        assert_eq!((*peer_id, *object_id), (2, 3134));
        let sent = Object::decode(data).unwrap();
        assert_eq!(sent, bob);
        assert_eq!((sent.char_network_peer_id, sent.char_steam_id), (2, 76561198000000003));
        assert!(events.contains(&Event::AddHudNotification {
            title: b"Joined".to_vec(),
            text: b"There are 2 players connected".to_vec(),
            kind: 7,
        }));
        // What is not about players is as recorded.
        assert!(events.contains(&Event::InitTile { x: 0, y: 0, name: b"data/tiles/island12.xml".to_vec(), flag: true }));
    }

    #[test]
    fn tiles_the_players_own_are_theirs_on_the_map_too() {
        let mut world = sample();
        let tile = |x: i32, owned: bool| sw_proto::world::MapTile {
            name: b"data/tiles/t.xml".to_vec(),
            x,
            flag_88: owned,
            dword_8c: 5000,
            ..Default::default()
        };
        let map = Event::InitialiseMapData { tiles: vec![tile(0, true), tile(4, false), tile(5, false)], discovered: vec![[1, 2]] };
        world.slots.push(Slot::Recorded(map.to_item().unwrap()));
        world.set_owned(&[(4, 0)].into_iter().collect());
        let told = Event::decode_body(72, &mut Reader::new(world.recorded(72).unwrap()));
        let Some(Event::InitialiseMapData { tiles, discovered }) = told else { panic!("got {told:?}") };
        assert_eq!(tiles.iter().map(|t| (t.x, t.flag_88, t.dword_8c)).collect::<Vec<_>>(), [(0, true, 5000), (4, true, 5000), (5, false, 5000)]);
        assert_eq!(discovered, [[1, 2]]);
        assert_eq!(world.owned_tiles(), [(0, 0), (0, 0)]);
        // Discovered: the map's and those revealed; more told to who joins
        // later, each once.
        assert_eq!(world.discovered_tiles(), [(0, 0), (1, 2)]);
        world.add_met(&[(1, 2), (-3, 4), (200, 0)], &[]);
        let told = Event::decode_body(72, &mut Reader::new(world.recorded(72).unwrap()));
        let Some(Event::InitialiseMapData { discovered, .. }) = told else { panic!("got {told:?}") };
        assert_eq!(discovered, [[1, 2], [-3, 4]], "not the moon's");
    }

    /// The records of the open sea's tiles a player came near are told to
    /// who joins later: nameless, the last of their world.
    #[test]
    fn tiles_of_the_open_sea_that_were_wanted_are_told_later() {
        let mut world = sample();
        let moon = Event::InitTile { x: 185, y: 0, name: b"data/tiles/moon_surface_0_0.xml".to_vec(), flag: false };
        let at = world.slots.iter().position(|s| matches!(s, Slot::Recorded(i) if i.type_id == 68)).unwrap();
        world.slots.insert(at + 1, Slot::Recorded(moon.to_item().unwrap()));
        let tile = |world: u32, x: i32| MapTile { world, x, name: b"data/tiles/t.xml".to_vec(), ..Default::default() };
        let map = Event::InitialiseMapData { tiles: vec![tile(0, 0), tile(1, 185)], discovered: Vec::new() };
        world.slots.push(Slot::Recorded(map.to_item().unwrap()));
        world.add_met(&[(3, 4)], &[(0, 3, 4), (0, 3, 5), (1, 152, -3), (1, 215, 15)]);
        let told: Vec<_> = world.tiles().into_iter().map(|(x, y, name)| (x, y, name.len())).collect();
        assert_eq!(told, [(0, 0, 23), (3, 4, 0), (3, 5, 0), (185, 0, 31), (152, -3, 0), (215, 15, 0)]);
        let Some(Event::InitialiseMapData { tiles, discovered }) = Event::decode_body(72, &mut Reader::new(world.recorded(72).unwrap())) else { panic!() };
        assert_eq!(tiles.iter().map(|t| (t.world, t.x, t.y, t.qword_10)).collect::<Vec<_>>(), [(0, 0, 0, 0), (0, 3, 4, 0), (0, 3, 5, 0), (1, 185, 0, 0), (1, 215, 15, 200)]);
        assert_eq!(discovered, [[3, 4]]);
    }

    /// A joining client is told the tiles the server has loaded where the
    /// recorded add_tile was, in place of it.
    #[test]
    fn a_joining_client_is_told_the_tiles_the_server_has_loaded() {
        let world = sample();
        let names = |items: &[PoolItem]| items.iter().map(|i| i.type_id).collect::<Vec<_>>();
        let recorded = world.joining_events(&[], 0).unwrap();
        let at = recorded.iter().position(|i| i.type_id == 69).unwrap();
        let added = [Event::AddTile { x: 1, y: 2, flag: false }, Event::AddTile { x: 0, y: 0, flag: true }];
        let items = world.joining_events_with_tiles(&[], 0, &added).unwrap();
        assert_eq!(items.len(), recorded.len() + 1);
        assert_eq!(names(&items[..at]), names(&recorded[..at]));
        assert_eq!(items[at], added[0].to_item().unwrap());
        assert_eq!(items[at + 1], added[1].to_item().unwrap());
        let none = world.joining_events_with_tiles(&[], 0, &[]).unwrap();
        assert!(none.iter().all(|i| i.type_id != 69));
        assert_eq!(none.len(), recorded.len() - 1);
    }

    #[test]
    fn event_169_carries_the_shared_tile_inventory_to_returners_and_joiners() {
        let mut world = sample();
        let tile = (-3, 4);
        let delta = TileInventory { coal: 2, uranium: 3, diesel: 1.25, jet: 2.5, solid: 4 };
        world.return_tile_inventory(tile, delta);
        let update = World::tile_inventory_item(tile, world.tile_inventory(tile));
        let key = u64::from(tile.0 as u32) | (u64::from(tile.1 as u32) << 32);
        assert_eq!(update.type_id, 169);
        assert_eq!(update.body.len(), 28);
        assert_eq!(
            Event::decode_body(169, &mut Reader::new(&update.body)),
            Some(Event::UpdateWorkbenchInventory {
                qword_10: key,
                values: [102, 3, 501.25f32.to_bits(), 202.5f32.to_bits(), 4],
            })
        );

        // A stale row from the recording is replaced by the server's current
        // warehouse, and a new row is sent even if the recording had none.
        world.slots.push(Slot::Recorded(World::tile_inventory_item(
            tile,
            TileInventory { coal: 99, uranium: 99, diesel: 99.0, jet: 99.0, solid: 99 },
        )));
        world.set_tile_inventory((8, -2), TileInventory { coal: 7, uranium: 6, diesel: 5.0, jet: 4.0, solid: 3 });
        let events = world.joining_events(&[], 0).unwrap();
        let mut keyed = events.iter().filter(|item| inventory_from_item(item).is_some_and(|(at, _)| at == tile));
        let current = keyed.next().expect("one current event for the recorded warehouse row");
        assert!(keyed.next().is_none(), "a tile inventory is not sent twice");
        assert_eq!(inventory_from_item(current), Some((tile, TileInventory { coal: 102, uranium: 3, diesel: 501.25, jet: 202.5, solid: 4 })));
        assert!(events.iter().any(|item| inventory_from_item(item).is_some_and(|(at, stock)| {
            at == (8, -2) && stock == TileInventory { coal: 7, uranium: 6, diesel: 5.0, jet: 4.0, solid: 3 }
        })));
    }

    #[test]
    fn the_handshake_reply_keeps_the_worlds_seed_and_settings() {
        let reply = sample().handshake_reply(7, 32, 2);
        assert_eq!((reply.seed, reply.peer_id, reply.max_players, reply.dlc_flags), (29718, 7, 32, 2));
        assert_eq!(reply.settings, [1, 1, 0, 0]);
    }

    #[test]
    fn recordings_that_cannot_be_used_are_refused_with_a_reason() {
        let mut replay = sample_replay();
        // An update whose pool holds an event type that is not ported.
        replay.world = [1u32, 8, 452, 0, 1, 0xFFFF].iter().flat_map(|v| v.to_le_bytes()).collect();
        assert!(World::from_replay(&replay).unwrap_err().contains("not ported"));
        // No player in it.
        replay.world = sw_proto::encode(&[Message::Update(Update {
            tick: 452,
            delta_ms: 0,
            events: Pool::from_events(&[Event::SetSleep { on: false }]).unwrap(),
        })])
        .unwrap();
        assert!(World::from_replay(&replay).unwrap_err().contains("no player"));
        replay.handshake_reply = vec![1, 0, 0, 0, 9, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        assert!(World::from_replay(&replay).unwrap_err().contains("handshake reply"));
    }
}
