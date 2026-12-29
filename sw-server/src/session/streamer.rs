//! What the vehicle manager's streamer decides, done (`crate::streamer`,
//! `reference/notes/vehicle_streamer.md`): vehicles and objects loaded -
//! into the physics, announced to every client with events 43 / 77 - and
//! let go - taken off every client with events 44 / 79, out of the
//! physics, a vehicle's logic stopped where it was and its bodies kept as
//! the original's state file keeps them, an object kept in the tree of
//! those not loaded - things in the space worlds moved, and what the
//! addons are told of it.

use sw_proto::object::{VehicleAttachment, Vitals};

use super::*;
use crate::streamer::{self, Pending, Record, Stage, Thing, Viewer};

/// The block of a living thing, with what it holds on to.
pub(super) fn vitals_mut(object: &mut Object) -> Option<&mut Vitals> {
    match &mut object.body {
        Body::Character { vitals, .. } | Body::Animal { vitals, .. } | Body::Creature { vitals, .. } => Some(vitals),
        _ => None,
    }
}

/// The 4x4 of a move by `d` (identity, translation `d`), as events 181
/// and 182 carry it.
fn offset_body(id: u32, d: [f64; 3]) -> Vec<u8> {
    let mut m = [0.0f64; 16];
    m[0] = 1.0;
    m[5] = 1.0;
    m[10] = 1.0;
    m[15] = 1.0;
    m[12..15].copy_from_slice(&d);
    let mut body = Vec::with_capacity(132);
    body.extend_from_slice(&id.to_le_bytes());
    for v in m {
        body.extend_from_slice(&v.to_le_bytes());
    }
    body
}

/// How far (m, along x and z) from the players and the keep-active vehicles
/// an object that is not loaded is looked at. What a pass loads is within
/// 1900 m of one of them, or meets the box of a batch that is within
/// 2500 m of the tile one was last counted on; this is well past both, and
/// leaves out nearly all of the thousands that lie about a new world.
const REACH: f64 = 10_000.0;
/// Ticks somebody waits for the ground under him.
const GROUND_WAIT: u32 = 120;
/// How many vehicles are put into the world in one tick; those that are
/// left of a larger batch come in the next.
const LOADS: usize = 256;
/// Ticks a batch waits for one of its vehicles to be read, at most.
const READ_WAIT: u32 = 1200;

/// What [`crate::physics::Physics::bodies_to_keep`] gives of a vehicle.
type Bodies = (Vec<streamer::Piece>, streamer::Parts);

impl Sessions {
    /// The peers in the game as the streamer sees them.
    fn streamer_viewers(&self) -> Vec<Viewer> {
        self.peers
            .iter()
            // In the game (`+128`): loaded; within a tick every loaded peer
            // has its update, and a spawn made between ticks counts them too.
            .filter(|p| p.state == PeerState::Loaded)
            .map(|p| {
                // Peer +64 (`sub_1404E9CE0` reads +64..+80).
                let view = p.view_or_character().unwrap_or([0.0; 3]);
                Viewer {
                    peer_id: p.peer_id,
                    character: p.character.is_some(),
                    view,
                    raw: p.world_at.unwrap_or(view),
                    tile: self.tiles.as_ref().map_or((0, 0), |t| t.peer_tile(p.peer_id)),
                }
            })
            .collect()
    }

    /// The vehicle records as the streamer sees them, by id (the order
    /// they were made in), and the loaded ones among them in the order they
    /// were loaded.
    fn streamer_records(&self) -> (Vec<Record>, Vec<usize>) {
        let Some(world) = &self.world else { return (Vec::new(), Vec::new()) };
        let active: std::collections::HashSet<u32> = world.spawned().iter().map(|v| v.id).collect();
        let mut records: Vec<Record> = world
            .records()
            .map(|v| {
                let stage = if active.contains(&v.id) {
                    Stage::Active
                } else if v.streamed.loading.is_some() {
                    Stage::Loading
                } else {
                    Stage::Unloaded
                };
                let speed = match (stage, &self.physics) {
                    (Stage::Active, Some(physics)) => physics.heaviest_speed(v.id),
                    _ => [0.0; 3],
                };
                let at = v.frame().pos;
                let tile = self.tiles.as_ref().map_or_else(|| crate::tiles::tile_of(at), |t| t.vehicle_tile(v.id));
                Record { id: v.id, stage, at, no_sleep: v.definition.no_sleep, load_d2: v.streamed.load_d2, bounds: v.world_bounds(), speed, tile }
            })
            .collect();
        records.sort_by_key(|r| r.id);
        // A container being unloaded (`S+0`) is not counted loaded.
        let containers = world.spawned().iter().filter(|v| !v.streamed.unload_now).filter_map(|v| records.binary_search_by_key(&v.id, |r| r.id).ok()).collect();
        (records, containers)
    }

    /// An object as the streamer sees it, at `at` (its translation
    /// replaced) in `stage`.
    fn thing(&self, o: &Object, at: [f64; 3], stage: Stage, peer: Option<u16>) -> Thing {
        let mut m = o.transform;
        m[12..15].copy_from_slice(&at);
        let b = o.bounds.map(f64::from);
        let w = sw_script::addon::world_box(&m, b);
        let player = o.kind() == 1 && matches!(&o.body, sw_proto::object::Body::Character { character, .. } if character.char_type == 0);
        Thing {
            id: o.id as u32,
            stage,
            at,
            bounds: streamer::Aabb { min: [w[0], w[1], w[2]], max: [w[3], w[4], w[5]] },
            load_d2: self.streamer.object_d2.get(&(o.id as u32)).copied().unwrap_or(0.0),
            player,
            peer,
        }
    }

    /// The object manager's objects as the streamer sees them, and those
    /// not loaded (`+56`) and loaded (`+32`) among them, each in its order:
    /// the recorded world's (where their last recorded physics put them),
    /// then the loose ones, then the players' characters (the original's
    /// order of these three is its order of making them; not kept here).
    /// Of those not loaded only the ones a pass can reach ([`REACH`]).
    fn streamer_things(&self, viewers: &[Viewer], records: &[Record]) -> (Vec<Thing>, Vec<usize>, Vec<usize>) {
        let mut things = Vec::new();
        if let Some(world) = &self.world {
            for (o, at) in world.recorded_objects() {
                things.push(self.thing(&o, at, Stage::Active, None));
            }
        }
        for o in &self.loose {
            things.push(self.thing(o, o.position(), Stage::Active, None));
        }
        for p in self.peers.iter().filter(|p| p.state == PeerState::Loaded) {
            let Some(c) = &p.character else { continue };
            let free = self.seats.seat_of(c.id as u32).is_none();
            things.push(self.thing(c, c.position(), Stage::Active, free.then_some(p.peer_id)));
        }
        let loaded: Vec<usize> = (0..things.len()).collect();
        let middle = |(x, y): (i32, i32)| [f64::from(x) * 1000.0, f64::from(y) * 1000.0];
        let mut about: Vec<[f64; 2]> = viewers.iter().flat_map(|v| [[v.view[0], v.view[2]], [v.raw[0], v.raw[2]], middle(v.tile)]).collect();
        about.extend(records.iter().filter(|r| r.no_sleep).flat_map(|r| [[r.at[0], r.at[2]], middle(r.tile)]));
        let reached = |[x, _, z]: [f64; 3]| about.iter().any(|a| (x - a[0]).abs() <= REACH && (z - a[1]).abs() <= REACH);
        for o in self.streamer.away.iter().filter(|o| reached(o.position())) {
            things.push(self.thing(o, o.position(), Stage::Unloaded, None));
        }
        let stored = (loaded.len()..things.len()).collect();
        (things, stored, loaded)
    }

    /// A vehicle just spawned is a record only: the streamer's next pass
    /// (0 to 60 ticks away) loads it when a player is within 1900 m or it
    /// is keep-active (`sub_1405FF0A0` makes no container and sends no
    /// `add_vehicle`; `vehicle_spawn.md` 3.3, 3.4).
    /// So are all the vehicles of a spawn (`vehicles`), put at one place.
    pub(super) fn records_only(&mut self, vehicles: &[u32]) {
        let viewers = self.streamer_viewers();
        if let Some(world) = &mut self.world {
            world.let_go_all(vehicles);
            // The ground where it stands read ahead, for the pass that loads
            // it; one nobody is near (a new world has hundreds) waits.
            let near = |at: &[f64; 3]| viewers.iter().any(|v| (0..3).map(|k| (v.view[k] - at[k]).powi(2)).sum::<f64>() < f64::from(streamer::LOAD).powi(2));
            let at = vehicles.first().and_then(|id| world.record(*id)).map(|v| v.transform.pos).filter(near);
            if let (Some(physics), Some(at)) = (&mut self.physics, at) {
                physics.ground_ahead(at);
            }
        }
    }

    /// The vehicle manager's part of the tick (`sub_1404DF200`): the
    /// containers to unload at once (`S+0`), the pass when it is due, then
    /// (`sub_1404E45B0`) the loads read since are finished, the batches the
    /// pass let go are let go and those it moves are moved.
    pub(super) fn streamer_step(&mut self, tick: u32) {
        if self.world.is_none() {
            return;
        }
        let _z = sw_core::prof::zone(sw_core::prof::Zone::Streamer);
        self.unload_flagged();
        let despawned = std::mem::take(&mut self.streamer.despawned);
        if despawned.len() > MANY {
            self.remove_vehicles(&despawned);
        } else {
            for id in despawned {
                self.remove_vehicle(id);
            }
        }
        for id in std::mem::take(&mut self.streamer.discarded) {
            let loose = self.loose.iter().position(|o| o.id as u32 == id);
            if self.streamer.away.take(id).is_some() || loose.is_some() {
                self.object_removed(id);
                self.forget_object_name(id);
            }
            if let Some(index) = loose {
                self.loose.remove(index);
                self.tell_everyone(&Event::RemoveObject { object_id: id });
            }
        }
        self.sit_again();
        let plan = if self.streamer.due() {
            let _z = sw_core::prof::zone(sw_core::prof::Zone::StreamerPass);
            self.streamer_pass(tick)
        } else {
            streamer::Plan::default()
        };
        {
            let _z = sw_core::prof::zone(sw_core::prof::Zone::StreamerLoad);
            self.finish_loads(tick);
        }
        for (objects, vehicles) in plan.object_unloads.into_iter().zip(plan.unloads) {
            for id in objects {
                self.let_object_go(id);
            }
            self.let_vehicles_go(&vehicles, true);
        }
        for m in plan.moves {
            self.move_batch(&m);
        }
    }

    /// The top of `sub_1404DF200` (0x1404DF331 ..): every loaded container
    /// whose unload byte `S+0` is set - a vehicle sent back to its
    /// workbench (`sub_140602A30`) - is let go now, its state file deleted
    /// when its record is a first spawn again or discarded (`V+212`,
    /// `V+1`), else written.
    fn unload_flagged(&mut self) {
        let flagged: Vec<(u32, bool)> =
            self.world.as_ref().map_or_else(Vec::new, |w| w.spawned().iter().filter(|v| v.streamed.unload_now).map(|v| (v.id, !(v.first_spawn || v.streamed.discard))).collect());
        for alike in flagged.chunk_by(|a, b| a.1 == b.1) {
            let ids: Vec<u32> = alike.iter().map(|(id, _)| *id).collect();
            self.let_vehicles_go(&ids, alike[0].1);
        }
    }

    /// One pass: the loads begun (finished in this tick for a batch of
    /// objects only, else in a later one), what goes and what moves.
    fn streamer_pass(&mut self, tick: u32) -> streamer::Plan {
        let viewers = self.streamer_viewers();
        let (mut records, containers) = self.streamer_records();
        let (mut things, mut stored, mut loaded) = self.streamer_things(&viewers, &records);
        let plan = streamer::pass_with(&viewers, &mut records, &containers, &mut things, &mut stored, &mut loaded);
        // A batch given up puts its objects at the end of the loaded list:
        // the loose ones follow that order.
        let mut order = sw_core::hash::IdMap::default();
        for (at, &i) in loaded.iter().enumerate() {
            order.entry(things[i].id).or_insert(at);
        }
        self.loose.sort_by_key(|o| order.get(&(o.id as u32)).copied().unwrap_or(usize::MAX));
        let Some(world) = &mut self.world else { return plan };
        for (batch, objects) in plan.loads.iter().zip(&plan.object_loads) {
            for load in batch {
                let Some(v) = world.unloaded_mut().iter_mut().find(|v| v.id == load.id) else { continue };
                // The ground it will be put on read ahead, by the next tick.
                if let Some(physics) = &mut self.physics {
                    physics.ground_ahead(v.transform.pos);
                }
                v.streamed.load_d2 = load.d2;
                // The first pass clears the record's first-spawn flag as it
                // starts the load; a batch that takes a vehicle in leaves
                // it set, so its next load is a first spawn again.
                v.streamed.loading = Some((tick, v.first_spawn, !load.direct && v.first_spawn));
                v.streamed.was_made = false;
                if load.direct {
                    v.first_spawn = false;
                }
            }
            let mut pending = Pending { since: tick, vehicles: batch.iter().map(|l| l.id).collect(), objects: Vec::new() };
            for id in objects {
                let Some(object) = self.streamer.away.take(*id) else { continue };
                if let Some(physics) = &mut self.physics {
                    physics.ground_ahead(object.position());
                }
                pending.objects.push(object);
                if let Some(t) = things.iter().find(|t| t.id == *id) {
                    self.streamer.object_d2.insert(*id, t.load_d2);
                }
            }
            self.streamer.loading.push(pending);
        }
        if self.preparer.is_some() {
            for batch in &plan.loads {
                self.fresh_from_documents(&batch.iter().map(|l| l.id).collect::<Vec<_>>());
            }
        }
        plan
    }

    /// Who came back with a seat in its attach state sits down there once the
    /// vehicle is loaded too (`sub_1406363A0`, for each character every
    /// tick), as by request 12.
    fn sit_again(&mut self) {
        // Of those who left there can be many.
        let mut left: Option<HashMap<u32, usize>> = None;
        for id in std::mem::take(&mut self.streamer.to_sit) {
            let object = match self.loose_at.find(&self.loose, id) {
                Some(i) => Some(&mut self.loose[i]),
                None => {
                    let left = left.get_or_insert_with(|| self.departed.iter().enumerate().map(|(i, (_, o))| (o.id as u32, i)).collect());
                    left.get(&id).map(|i| &mut self.departed[*i].1)
                }
            };
            let Some(vitals) = object.and_then(vitals_mut) else { continue };
            let at = vitals.attach.vehicle_seat;
            let Some(world) = &self.world else { continue };
            if !world.spawned().iter().any(|v| v.id == at.vehicle_id as u32) {
                if world.record(at.vehicle_id as u32).is_some() {
                    self.streamer.to_sit.push(id);
                } else {
                    vitals.attach.vehicle_seat = VehicleAttachment::default();
                }
                continue;
            }
            vitals.attach.vehicle_seat = VehicleAttachment::default();
            let [x, y, z] = at.voxel_position;
            let request = [id as i32, at.vehicle_id, at.body_index, x, y, z].map(i32::to_le_bytes).concat();
            self.seat_request(crate::seat::ATTACH_TO_SEAT, None, &request);
        }
    }

    /// The batches being loaded whose vehicles are read - begun before
    /// this tick, and none of whose is being made of its document again, or
    /// with none (`sub_1404E45B0`: a batch is done when none of its
    /// containers is still in state 2): the objects first, then each vehicle.
    /// One that is made a second time, or for longer than [`READ_WAIT`], is
    /// left behind: the others may be anybody's.
    /// Not the original's: where the server is not to be held up
    /// ([`Sessions::patient`]) somebody who stands on the ground waits until
    /// it is made, two seconds at most.
    fn finish_loads(&mut self, tick: u32) {
        let loading = std::mem::take(&mut self.streamer.loading);
        let walks = |o: &&Object| matches!(o.body, Body::Character { .. } | Body::Animal { .. } | Body::Creature { .. });
        let mut standing = |p: &Pending| match self.physics.as_mut().filter(|_| self.patient && tick.wrapping_sub(p.since) < GROUND_WAIT) {
            Some(physics) => p.objects.iter().filter(walks).all(|o| physics.ground_ready(o.position())),
            None => true,
        };
        let away = self.world.as_ref().map_or(&[][..], |w| w.unloaded());
        let making = |id: &u32| away.binary_search_by_key(id, |v| v.id).ok().map(|at| &away[at].streamed).filter(|s| s.making);
        let (mut done, mut waiting) = (Vec::new(), Vec::new());
        for mut p in loading {
            let late = tick.wrapping_sub(p.since) >= READ_WAIT;
            let ready = match p.vehicles.is_empty() {
                true => standing(&p),
                false => p.since != tick && (late || p.vehicles.iter().filter_map(making).all(|s| s.was_made)),
            };
            if !ready {
                waiting.push(p);
                continue;
            }
            let (behind, made): (Vec<u32>, Vec<u32>) = p.vehicles.iter().partition(|id| making(id).is_some());
            if !behind.is_empty() {
                waiting.push(Pending { since: p.since, vehicles: behind, objects: Vec::new() });
            }
            p.vehicles = made;
            if !p.vehicles.is_empty() || !p.objects.is_empty() {
                done.push(p);
            }
        }
        let (mut room, mut left) = (LOADS, Vec::new());
        for mut batch in done {
            for object in std::mem::take(&mut batch.objects) {
                self.finish_object_load(object);
            }
            let more = batch.vehicles.split_off(room.min(batch.vehicles.len()));
            room -= batch.vehicles.len();
            for id in self.world.as_mut().map_or_else(Vec::new, |w| w.take_up_all(&batch.vehicles)) {
                self.finish_load(id);
            }
            if !more.is_empty() {
                left.push(Pending { vehicles: more, objects: Vec::new(), ..batch });
            }
        }
        left.extend(waiting);
        self.streamer.loading = left;
    }

    /// An object loaded (`sub_1404E45B0` 0x1404E4700 ..): into the physics
    /// and the loaded list (state 4), `onObjectLoad` queued (entry 5), and
    /// every peer but the host told (event 77).
    pub(super) fn finish_object_load(&mut self, mut object: Object) {
        let id = object.id as u32;
        // A character and a creature look for their seats every tick
        // (`session::npc`).
        if !matches!(object.body, Body::Character { .. } | Body::Creature { .. }) && vitals_mut(&mut object).is_some_and(|v| v.attach.vehicle_seat.is_attached) {
            self.streamer.to_sit.push(id);
        }
        self.add_loose(object);
        self.addon_queue("onObjectLoad", vec![sw_script::addon::Arg::Int(i64::from(id))]);
    }

    /// An object let go (0x1404E6700 ..): every peer but the host told it
    /// is gone (event 79 `remove_object`), out of the physics, back in the
    /// tree of those not loaded (state 0) unless it is to be discarded
    /// (`obj+5`: then it is taken out for good, `+4`), `onObjectUnload`
    /// queued (entry 6). An object of the recorded world leaves the
    /// recording for good and is kept where its physics last was.
    pub(super) fn let_object_go(&mut self, object_id: u32) {
        let object = match self.loose.iter().position(|o| o.id as u32 == object_id) {
            Some(i) => Some(self.loose.remove(i)),
            None => self.world.as_mut().and_then(|w| {
                let at = w.recorded_objects().into_iter().find(|(o, _)| o.id as u32 == object_id).map(|(_, at)| at)?;
                let mut o = w.take_object(object_id, |_| true)?;
                o.transform[12..15].copy_from_slice(&at);
                Some(o)
            }),
        };
        let Some(mut object) = object else { return };
        self.world_fires.remove_object(object.id);
        self.tell_everyone(&Event::RemoveObject { object_id });
        // Its seat is free while it is away (`sub_140441E60`), but it keeps
        // the place in its attach state (`obj+1104`), to sit there again.
        if let Some(left) = self.seats.detach(object_id) {
            self.occupy(&left, false);
            if let Some(vitals) = vitals_mut(&mut object) {
                vitals.attach.vehicle_seat = left.place.attachment();
            }
        }
        self.frees_its_prey(object_id);
        self.mouth_empties(object_id);
        self.unheld(object_id);
        // A rod's body goes with its object (`sub_1404521B0`); the other
        // loose objects', the animals' and the characters' go as those of
        // what is no longer among the loaded (`Physics::keep_movables` and
        // its kin).
        if let Some(physics) = &mut self.physics {
            physics.remove_rod(object_id);
        }
        if let Some(fighter) = self.npc_guns.get_mut(&object_id) {
            fighter.leaves();
        }
        if object.is_discard {
            self.object_removed(object_id);
            self.forget_object_name(object_id);
            self.streamer.object_d2.remove(&object_id);
        } else {
            self.streamer.away.push(object);
        }
        self.addon_queue("onObjectUnload", vec![sw_script::addon::Arg::Int(i64::from(object_id))]);
    }

    /// An object made where the streamer finds it (`sub_140452B50` and its
    /// kin: an addon's component, `spawnObject` ..): into the tree of
    /// those not loaded; the next pass loads it when a player is within
    /// 1900 m.
    pub(super) fn add_away(&mut self, object: Object) {
        self.streamer.away.push(object);
    }

    /// A vehicle [taken up](crate::world::World::take_up_all) loaded.
    fn finish_load(&mut self, vehicle_id: u32) {
        let Some(vehicle) = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == vehicle_id)) else { return };
        vehicle.wake(self.signs);
        if let Some(logic) = &mut vehicle.logic {
            logic.drive_mut().set_signs(self.signs);
        }
        let (_, first, keep_first) = vehicle.streamed.loading.take().unwrap_or((0, vehicle.first_spawn, false));
        let reloaded = vehicle.streamed.saved.is_some();
        // The loader fills the weapons (`sub_140420BF0` -> `sub_14041CB20`):
        // paid for by every load that is a first spawn, one sent home too.
        // What it leaves on another load the state file overrides.
        if first {
            self.pay_for_ammunition(vehicle_id, reloaded);
        }
        let Some(vehicle) = self.world.as_mut().and_then(|w| w.record_mut(vehicle_id)) else { return };
        // The load does what a first spawn does when it is one (`S+69`),
        // and says so in its announcement.
        vehicle.first_spawn = first;
        if let Some(physics) = &mut self.physics {
            physics.add(vehicle);
        }
        vehicle.streamed.saved = None;
        vehicle.streamed.placed = true;
        vehicle.first_spawn = keep_first;
        let added = {
            let _z = sw_core::prof::zone(sw_core::prof::Zone::Added);
            vehicle.added(first)
        };
        let [x, y, z] = vehicle.transform.pos;
        let name = crate::log::brief(vehicle.name.as_bytes(), super::VEHICLE_SHOWN);
        let notices = super::load_notices::load_notices(&vehicle.definition);
        let text = format!(
            "vehicle {vehicle_id} ({name}) loaded at ({x:.1}, {y:.1}, {z:.1}){}",
            if reloaded { ", as it was let go" } else if first { " as spawned" } else { "" }
        );
        // What is wrong with it, before the vehicle itself (0x140538AF0:1826).
        for notice in &notices {
            self.tell_everyone(notice);
        }
        // To every peer but the host: event 43, then event 98 with the
        // money (`sub_1404E45B0` 0x1404E6457 ..; `sub_140538AF0` of
        // v1.15.33), which the load may have paid for ammunition out of.
        self.tell_everyone(&added);
        self.tell_everyone(&Event::SetCurrency { dword_10: self.money, dword_14: self.research });
        self.info(text);
        self.addon_queue("onVehicleLoad", vec![sw_script::addon::Arg::Int(i64::from(vehicle_id))]);
    }

    /// A vehicle let go (`sub_1404E45B0`, 0x1404E6860 ..; or at once for
    /// a container flagged `S+0`, the top of `sub_1404DF200`): every client
    /// told it is gone (event 44) and its record of it dropped; its state
    /// file written when `keep` (its bodies, through text), else deleted;
    /// out of the physics; kept, without its container; `onVehicleUnload`.
    /// It stays on the maps. A discarded one (`V+1`) is then despawned
    /// (`onVehicleDespawn`, the record removed).
    pub(super) fn let_vehicles_go(&mut self, vehicles: &[u32], keep: bool) {
        let (one, all) = if vehicles.len() > MANY { (&[][..], vehicles) } else { (vehicles, &[][..]) };
        for &id in one {
            if let Some(bodies) = self.stop_vehicle(id, keep).filter(|_| self.world.as_mut().is_some_and(|w| w.let_go(id).is_some())) {
                if let Some(physics) = &mut self.physics {
                    physics.remove(id);
                }
                self.vehicle_let_go(id, bodies);
            }
        }
        // The many at once: what is done for each goes through all there are.
        let stopped: Vec<_> = all.iter().filter_map(|&id| Some((id, self.stop_vehicle(id, keep)?))).collect();
        let ids: Vec<u32> = stopped.iter().map(|(id, _)| *id).collect();
        if let Some(world) = self.world.as_mut().filter(|_| !ids.is_empty()) {
            world.let_go_all(&ids);
        }
        if let Some(physics) = self.physics.as_mut().filter(|_| !ids.is_empty()) {
            physics.remove_all(&ids);
        }
        for (id, bodies) in stopped {
            self.vehicle_let_go(id, bodies);
        }
        self.fresh_from_documents(vehicles);
    }

    /// A loaded vehicle about to be let go: nobody sits in it any more, and
    /// what its state file keeps of its bodies (nothing unless `keep`).
    fn stop_vehicle(&mut self, vehicle_id: u32, keep: bool) -> Option<Option<Bodies>> {
        // Whose player has left goes on sitting there once it is back, as
        // any other object let go in a seat.
        for (_, character) in &mut self.departed {
            let Some(place) = self.seats.seat_of(character.id as u32).map(|s| s.place).filter(|p| p.vehicle == vehicle_id) else { continue };
            if let Some(vitals) = vitals_mut(character) {
                vitals.attach.vehicle_seat = place.attachment();
                self.streamer.to_sit.push(character.id as u32);
            }
        }
        self.empty_seats(vehicle_id);
        self.world.as_ref()?.spawned().iter().find(|v| v.id == vehicle_id)?;
        Some(self.physics.as_ref().filter(|_| keep).and_then(|p| p.bodies_to_keep(vehicle_id)))
    }

    /// The rest of it, out of the physics already.
    fn vehicle_let_go(&mut self, vehicle_id: u32, bodies: Option<Bodies>) {
        let Some(vehicle) = self.world.as_mut().and_then(|w| w.record_mut(vehicle_id)) else { return };
        vehicle.forget_everyone();
        if let Some(logic) = vehicle.logic.as_mut() {
            logic.lua_parts().for_each(|(_, _, part)| part.put_away());
            // Its state file has neither the fires on its bodies nor the
            // holes in them (v1.15.33 `sub_140429D70`), only what they
            // damaged: it comes back without.
            logic.extinguish_all();
            logic.damage_mut().close_breaches();
        }
        // Its bodies are unmade, and their message 18 records with them: a
        // vehicle loaded again is told to everybody afresh.
        vehicle.told = Default::default();
        vehicle.last_poses = None;
        vehicle.streamed.unload_now = false;
        let discard = vehicle.streamed.discard;
        let t = vehicle.transform;
        vehicle.streamed.saved = bodies.map(|(pieces, parts)| streamer::Saved { transform: t, pieces, parts }.written());
        let name = crate::log::brief(vehicle.name.as_bytes(), super::VEHICLE_SHOWN);
        let [x, y, z] = t.pos;
        // Sent back to its workbench or put somewhere by an addon: its
        // record is there, not where its bodies were let go.
        if let Some(home) = vehicle.streamed.home.take() {
            vehicle.put(home);
        }
        self.tell_everyone(&Event::RemoveVehicle { vehicle_id });
        self.info(format!("vehicle {vehicle_id} ({name}) let go at ({x:.1}, {y:.1}, {z:.1})"));
        self.addon_queue("onVehicleUnload", vec![sw_script::addon::Arg::Int(i64::from(vehicle_id))]);
        if discard {
            // Not loaded now: no second event 44.
            self.despawn_vehicle(vehicle_id);
        }
    }

    /// Those of these vehicles flagged [`streamer::Kept::fresh`], let go:
    /// their logic and state made again from their documents, as a spawn
    /// makes them (the original loads a vehicle again from
    /// `working_server/vehicles/<id>.xml`, its state file deleted). That
    /// runs every script's text, so it is done where vehicles from
    /// workbenches are read ([`crate::prepare`]), and here and now only
    /// without threads for it; those of one spawn together. With threads the
    /// same is done for those that would run their scripts' texts as they
    /// are loaded, being copies ([`crate::vehicle::Vehicle::wake`]).
    pub(super) fn fresh_from_documents(&mut self, vehicles: &[u32]) {
        let (Some(world), Some(catalog)) = (self.world.as_mut(), self.catalog.as_mut()) else { return };
        let mut spawns: Vec<((u64, u32), Vec<crate::vehicle::AsBuilt>)> = Vec::new();
        for &id in vehicles {
            // One that is being read already is read as it is wanted.
            let apart = self.preparer.is_some();
            let Some(vehicle) = world.record_mut(id).filter(|v| (v.streamed.fresh || apart && v.wakes_scripts()) && !v.streamed.making) else { continue };
            vehicle.streamed.making = true;
            let of = (if vehicle.streamed.fresh_for != 0 { vehicle.streamed.fresh_for } else { vehicle.payer() }, vehicle.group_id);
            let one = crate::vehicle::AsBuilt::of(vehicle, self.signs);
            match spawns.iter_mut().find(|(spawn, _)| *spawn == of) {
                Some((_, all)) => all.push(one),
                None => spawns.push((of, vec![one])),
            }
        }
        for ((whose, _), all) in spawns {
            match &mut self.preparer {
                Some(preparer) => preparer.again(whose, all),
                None => {
                    for (id, made) in crate::vehicle::AsBuilt::make_all(&all, Some(&mut *catalog)) {
                        if let Some(vehicle) = world.record_mut(id) {
                            vehicle.is_made(made);
                        }
                    }
                }
            }
        }
    }

    /// `server.despawnVehicle(id, false)` (`sub_1405AA020`): the record is
    /// to be discarded (`V+1`); one that is not loaded is removed at the
    /// end of the tick (`V+0`, no callback: the record removal at the end of
    /// `sub_1404E45B0` calls none), a loaded one when it is let go.
    pub(super) fn discard_vehicle(&mut self, vehicle_id: u32) -> bool {
        let Some(world) = &mut self.world else { return false };
        if let Some(v) = world.spawned_mut().iter_mut().find(|v| v.id == vehicle_id) {
            v.streamed.discard = true;
            return true;
        }
        let Some(v) = world.unloaded_mut().iter_mut().find(|v| v.id == vehicle_id) else { return false };
        if v.streamed.loading.is_some() {
            // Its container is being read (`V+224` set): it is loaded
            // first, and goes when it is let go.
            v.streamed.discard = true;
            return true;
        }
        self.streamer.despawned.push(vehicle_id);
        true
    }

    /// A batch moved (`sub_1404E45B0` 0x1404E6E80 ..): each object by the
    /// offset (a free-standing player's character with its peer's places),
    /// every peer but the host told (event 182 `offset_object`); then each
    /// vehicle, its record and bodies (speeds kept), event 181
    /// `offset_vehicle`. UNVERIFIED: the bodies go through the state
    /// file's six decimals here (taken out and put back in the physics);
    /// the recorded world's objects are not moved.
    pub(super) fn move_batch(&mut self, m: &streamer::Move) {
        let d = m.offset;
        for &id in &m.objects {
            let shift = |t: &mut [f64; 16]| (0..3).for_each(|k| t[12 + k] += d[k]);
            if let Some(o) = self.loose_mut(id) {
                shift(&mut o.transform);
                let place = o.transform;
                // Its bodies with it, whatever it is (0x1404E6E80).
                if let Some(physics) = &mut self.physics {
                    physics.teleport_npc(id, [place[12], place[13], place[14]]);
                    physics.put_animal(id, &place);
                    physics.put_creature(id, &place);
                    physics.place_movable(id, [place[12], place[13], place[14]]);
                }
            } else if let Some(p) = self.peers.iter_mut().find(|p| p.character.as_ref().is_some_and(|c| c.id as u32 == id)) {
                let c = p.character.as_mut().expect("found");
                shift(&mut c.transform);
                let at = c.position();
                // v1.15.33 `sub_140538AF0` lines 2320-2326: and what the
                // client reports is not taken for 60 ticks, it is still of
                // the old place.
                for place in [&mut p.world_at, &mut p.view].into_iter().flatten() {
                    (0..3).for_each(|k| place[k] += d[k]);
                }
                p.hold_off_ticks = RESPAWN_HOLD_OFF_TICKS;
                if let Some(physics) = &mut self.physics {
                    physics.teleport_character(id, at);
                }
            } else {
                continue;
            }
            self.tell_everyone_item(&PoolItem { type_id: 182, body: offset_body(id, d) });
        }
        for &id in &m.vehicles {
            self.offset_vehicle(id, d);
        }
    }

    /// A loaded vehicle moved by `d` as it is, its speeds kept, and event
    /// 181 `offset_vehicle` to every peer: a batch's move and
    /// `server.moveVehicle`.
    pub(super) fn offset_vehicle(&mut self, id: u32, d: [f64; 3]) {
        let bodies = self.physics.as_ref().and_then(|p| p.bodies_to_keep(id));
        let Some(vehicle) = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == id)) else { return };
        let was = vehicle.transform;
        vehicle.streamed.saved = bodies.map(|(pieces, parts)| streamer::Saved { transform: was, ..streamer::Saved { transform: was, pieces, parts }.written() });
        (0..3).for_each(|k| vehicle.transform.pos[k] += d[k]);
        vehicle.circles = None;
        vehicle.poses.clear();
        if let Some(physics) = &mut self.physics {
            // Its bodies are not made anew: it stays as old as it was.
            let age = physics.age(id);
            physics.remove(id);
            physics.add(vehicle);
            physics.set_age(id, age);
        }
        vehicle.streamed.saved = None;
        self.tell_everyone_item(&PoolItem { type_id: 181, body: offset_body(id, d) });
    }

    /// For tests: the streamer's pass now and its loads finished, as the
    /// next pass and the tick after it would do (what it lets go is left).
    #[cfg(test)]
    pub(crate) fn stream_now(&mut self) {
        let tick = self.network_tick;
        let _ = self.streamer_pass(tick);
        self.finish_loads(tick.wrapping_add(1));
        while self.streamer.loading.iter().any(|p| !p.vehicles.is_empty()) {
            self.wait_for_prepared();
            self.take_in_prepared();
            self.finish_loads(tick.wrapping_add(1));
        }
    }

    /// Whether a vehicle the server spawned has its container, and whether
    /// it is simulated (`sub_1405AA390`: `S+16 == 5`, a vehicle object with
    /// bodies, the unload flag clear); `None` for one there is not.
    pub(super) fn vehicle_streamed(&self, vehicle_id: u32) -> Option<(bool, bool)> {
        let world = self.world.as_ref()?;
        if let Some(v) = world.spawned().iter().find(|v| v.id == vehicle_id) {
            return Some((true, !v.streamed.unload_now));
        }
        let v = world.unloaded().iter().find(|v| v.id == vehicle_id)?;
        Some((v.streamed.loading.is_some(), false))
    }
}

#[cfg(test)]
mod tests {
    use super::super::players::tests::{request, tick, two_in_the_world};
    use super::*;
    use sw_core::space::{with_backend, Backend};

    /// A player pushed out of the middle of a space world is at the new
    /// place, and stays there though his client's reports on the way are
    /// still of the old one.
    #[test]
    fn a_player_moved_with_a_batch_is_not_put_back_by_late_reports() {
        let (mut s, cfg) = two_in_the_world();
        let report = |at: [f64; 3]| request(2, vec![Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids: [0, 0] }]);
        let at = |s: &Sessions| {
            let p = s.peer(2).unwrap();
            (p.world_at.unwrap(), p.character().unwrap().position())
        };
        // 25 km from the middle: pushed 40 km, out of the ring.
        let (here, there) = ([100_000.0, 153_000.0, 5.0], [100_000.0, 193_000.0, 5.0]);
        tick(&mut s, &cfg, 2, 43, &[report(here)]);
        let mut waited = 0;
        while at(&s) == (here, here) {
            waited += 1;
            assert!(waited < 200, "not moved");
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        assert_eq!(at(&s), (there, there));
        tick(&mut s, &cfg, 2, 43, &[report(here)]);
        assert_eq!(at(&s), (there, there));
        for _ in 0..60 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        let on = [100_000.0, 193_001.0, 5.0];
        tick(&mut s, &cfg, 2, 43, &[report(on)]);
        assert_eq!(at(&s), (on, on));
    }

    /// What is moved in the space worlds takes its bodies along
    /// (0x1404E6E80): an animal, a creature, a loose object and an NPC.
    #[test]
    fn a_batch_moves_with_its_bodies() {
        with_backend(Backend::Bullet, || {
            let script = "function act(t) if t == 0 then man('man', at(1.5, 0.5, 0)) who.goat = server.spawnCreature(at(4, 0.4, -7), 40, 1)\n\
                who.shark = server.spawnAnimal(matrix.translation(1000, -20, 0), 0, 1) who.box = server.spawnObject(at(3, 1, 0), 2)\n\
                goat, shark, box = who.goat, who.shark, who.box end end";
            let Some(mut lab) = lab::Lab::new(script, &[]) else { return };
            lab.s.addons.as_mut().unwrap().with_arid_dlc();
            lab.until(60);
            let ids = ["man", "goat", "shark", "box"].map(|n| lab.id(n));
            let was = ids.map(|id| lab.object(id).position());
            lab.s.move_batch(&streamer::Move { offset: [0.0, 300.0, 0.0], objects: ids.to_vec(), vehicles: Vec::new() });
            // Its body is where the next tick takes the object's place from.
            lab.step();
            for (id, was) in ids.into_iter().zip(was) {
                let at = lab.object(id).position();
                println!("{was:.2?} {at:.2?}");
                assert!((at[1] - was[1] - 300.0).abs() < 1.0, "{was:?} {at:?}");
            }
        });
    }
}
