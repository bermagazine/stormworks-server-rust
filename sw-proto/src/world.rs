//! Records inside the events that describe the world to a joining client.
//!
//! Layouts are read from the serializers of the original and checked against
//! a recording of it. Fields whose meaning is not established are named after
//! their offset in the original's object (`dword_8c`), with what is known about
//! them in the comment.

use crate::buffer::{EncodeError, Reader, Writer};
use crate::message::{Transform, WireString};

/// Reads a `u16`-counted list. Stops early when the data runs out, so a count
/// that promises more than is there does not allocate for it.
pub(crate) fn read_list<T>(r: &mut Reader, mut item: impl FnMut(&mut Reader) -> T) -> Vec<T> {
    let n = r.list_len();
    let mut out = Vec::new();
    for _ in 0..n {
        if r.truncated() {
            break;
        }
        out.push(item(r));
    }
    out
}

pub(crate) fn write_list<T>(
    w: &mut Writer,
    items: &[T],
    mut item: impl FnMut(&mut Writer, &T) -> Result<(), EncodeError>,
) -> Result<(), EncodeError> {
    w.list_len(items.len())?;
    items.iter().try_for_each(|it| item(w, it))
}

/// One entry of `give_rewards` (`sub_140763950`).
#[derive(Debug, Clone, PartialEq)]
pub struct Reward {
    /// The component of a [`Reward::COMPONENT`], else empty.
    pub name: WireString,
    pub amount: u32,
    pub kind: u32,
}

impl Reward {
    pub const COMPONENT: u32 = 0;
    pub const MONEY: u32 = 1;
    pub const RESEARCH: u32 = 2;
}

/// One entry of `initialise_island_positions` (`sub_14074F570`, 20 bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IslandPosition {
    /// Tile coordinates.
    pub x: i32,
    pub y: i32,
    /// The original fills these with `x * 4.0` and `y * 4.0`.
    pub map_x: f32,
    pub map_y: f32,
    /// From the tile (`+196`), -10.0 unless set there. Recorded values run
    /// from -6 to -180; looks like a depth. Meaning not established.
    pub float_10: f32,
}

impl IslandPosition {
    pub(crate) fn decode(r: &mut Reader) -> Self {
        let [x, y] = r.i32_pair().unwrap_or_default();
        let [map_x, map_y] = r.f32_pair().unwrap_or_default();
        IslandPosition { x, y, map_x, map_y, float_10: r.f32().unwrap_or(0.0) }
    }

    pub(crate) fn encode(&self, w: &mut Writer) {
        w.i32(self.x);
        w.i32(self.y);
        w.f32(self.map_x);
        w.f32(self.map_y);
        w.f32(self.float_10);
    }
}

/// A label on the map: position, text and a label type (0..=12 recorded).
#[derive(Debug, Clone, PartialEq)]
pub struct MapLabel {
    pub position: [f64; 3],
    pub text: WireString,
    pub kind: u32,
}

/// An entry of the fourth list of [`MapTile`] (`sub_140151D50`): a marker of
/// the tile that trades fluid (which, and whether the players sell there). It
/// was empty for every tile of the recording, so the layout rests on the code
/// alone.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MapTileItem {
    pub position: [f64; 3],
    pub dword_28: u32,
    pub flag_2c: bool,
    /// The original sends `1.0 / value` of what it keeps.
    pub float_30: f32,
}

/// One tile of `initialise_map_data` (`sub_140151E80`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MapTile {
    /// Tile definition, e.g. `data/tiles/island12.xml`. Empty for open sea.
    pub name: WireString,
    /// A value of the tile's world (`world + 48`); 0 in the recording.
    pub qword_10: u64,
    /// Index of the world the tile is in (0 or 1).
    pub world: u32,
    pub x: i32,
    pub y: i32,
    /// Positions taken from the tile's items of type 6. Sent twice: the
    /// original fills both lists with the same values.
    pub points_28: Vec<[f64; 3]>,
    pub points_40: Vec<[f64; 3]>,
    /// `tile + 205`. Set only for the starting island in the recording: looks
    /// like "owned".
    pub flag_88: bool,
    /// `tile + 208`. 0, or 10000..=220000 on the 22 tiles that have points:
    /// looks like a purchase price.
    pub dword_8c: u32,
    pub labels: Vec<MapLabel>,
    pub items_70: Vec<MapTileItem>,
}

impl MapTile {
    pub(crate) fn decode(r: &mut Reader) -> Self {
        MapTile {
            name: r.string(),
            qword_10: r.u64().unwrap_or(0),
            world: r.u32().unwrap_or(0),
            x: r.i32().unwrap_or(0),
            y: r.i32().unwrap_or(0),
            points_28: read_list(r, |r| r.vec3d().unwrap_or_default()),
            points_40: read_list(r, |r| r.vec3d().unwrap_or_default()),
            flag_88: r.bool().unwrap_or(false),
            dword_8c: r.u32().unwrap_or(0),
            labels: read_list(r, |r| MapLabel {
                position: r.vec3d().unwrap_or_default(),
                text: r.string(),
                kind: r.u32().unwrap_or(0),
            }),
            items_70: read_list(r, |r| MapTileItem {
                position: r.vec3d().unwrap_or_default(),
                dword_28: r.u32().unwrap_or(0),
                flag_2c: r.bool().unwrap_or(false),
                float_30: r.f32().unwrap_or(0.0),
            }),
        }
    }

    pub(crate) fn encode(&self, w: &mut Writer) -> Result<(), EncodeError> {
        w.string(&self.name)?;
        w.u64(self.qword_10);
        w.u32(self.world);
        w.i32(self.x);
        w.i32(self.y);
        for points in [&self.points_28, &self.points_40] {
            write_list(w, points, |w, p| {
                w.vec3d(*p);
                Ok(())
            })?;
        }
        w.bool(self.flag_88);
        w.u32(self.dword_8c);
        write_list(w, &self.labels, |w, label| {
            w.vec3d(label.position);
            w.string(&label.text)?;
            w.u32(label.kind);
            Ok(())
        })?;
        write_list(w, &self.items_70, |w, item| {
            w.vec3d(item.position);
            w.u32(item.dword_28);
            w.bool(item.flag_2c);
            w.f32(item.float_30);
            Ok(())
        })
    }
}

/// `add_vehicle` (`sub_1401510A0`): a vehicle is in the world. The client
/// then asks what it is made of (`get_vehicle_data`). Names are those of the
/// original's save file for the vehicle record and its group.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct AddVehicle {
    pub transform: Transform,
    /// The workbench zone the vehicle's group was spawned from; empty for a
    /// vehicle that did not come from a workbench.
    pub edit_grid_id: WireString,
    pub custom_tooltip: WireString,
    /// Where that workbench is; zeros without one.
    pub edit_grid_pos: [f64; 3],
    /// A group is what one spawn made: one vehicle, or several that were
    /// spawned together.
    pub group_id: u32,
    pub vehicle_id: u32,
    /// 0 not shown on the map, 1 shown, 2 shown as a mission's.
    pub map_code: u32,
    /// Fixed in place, as the record had it before it was loaded.
    pub is_static: bool,
    /// False for the recorded vehicles of the base; true is the record's
    /// default, so presumably for anything a player spawns.
    pub is_render_vehicle: bool,
    /// The vehicle has just been loaded for the first time.
    pub is_first_spawn: bool,
    pub is_editable: bool,
    pub is_invulnerable: bool,
    /// The group is a static structure.
    pub structure: bool,
}

impl AddVehicle {
    pub(crate) fn decode(r: &mut Reader) -> Self {
        let on = |r: &mut Reader| r.bool().unwrap_or(false);
        AddVehicle {
            transform: Transform::decode(r),
            edit_grid_id: r.string(),
            custom_tooltip: r.string(),
            edit_grid_pos: r.vec3d().unwrap_or_default(),
            group_id: r.u32().unwrap_or(0),
            vehicle_id: r.u32().unwrap_or(0),
            map_code: r.u32().unwrap_or(0),
            is_static: on(r),
            is_render_vehicle: on(r),
            is_first_spawn: on(r),
            is_editable: on(r),
            is_invulnerable: on(r),
            structure: on(r),
        }
    }

    pub(crate) fn encode(&self, w: &mut Writer) -> Result<(), EncodeError> {
        self.transform.encode(w);
        w.string(&self.edit_grid_id)?;
        w.string(&self.custom_tooltip)?;
        w.vec3d(self.edit_grid_pos);
        w.u32(self.group_id);
        w.u32(self.vehicle_id);
        w.u32(self.map_code);
        for on in [
            self.is_static,
            self.is_render_vehicle,
            self.is_first_spawn,
            self.is_editable,
            self.is_invulnerable,
            self.structure,
        ] {
            w.bool(on);
        }
        Ok(())
    }
}

/// What `sync_vehicle_physics` carries about one body of a vehicle
/// (`sub_1403C82B0` with the physics flag).
#[derive(Debug, Clone, PartialEq)]
pub struct BodyPhysics {
    /// Where the body is within the vehicle: a 4x4 matrix, rows are the
    /// axes, the fourth row the translation.
    pub local_transform: [f32; 16],
    /// The rigid body, when the body has one.
    pub rigid: Option<RigidBody>,
    /// The records of the body's components that write one, in the order
    /// of the components: wheels and doors, for the vehicle recorded (a
    /// tractor: four wheels and a sliding door).
    pub parts: Vec<PartPhysics>,
}

/// A component's record in `sync_vehicle_physics` (its class serializer
/// with flag 2).
#[derive(Debug, Clone, PartialEq)]
pub enum PartPhysics {
    /// A rigid body of its own (`sub_14014DDB0`, 64 bytes): a wheel's, a
    /// ski's or a train wheel's `body`, a door's `door_physics`, a
    /// harness's `hanging_physics`.
    Rigid(RigidBody),
    /// A winch (`sub_1402F5780`): `cable_position`, then its rope's soft
    /// body (`sub_14014CFA0`): each node, then each link; no counts.
    Winch { cable_position: f32, nodes: Vec<RopeNode>, links: Vec<RopeLink> },
}

/// A node of a rope's soft body (`sub_14014CFA0`, 72 bytes): `x` where it
/// is, `q` where it was, `n` its normal, `v` its velocity.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RopeNode {
    pub x: [f64; 3],
    pub q: [f64; 3],
    pub n: [f32; 3],
    pub v: [f32; 3],
}

/// A link of a rope's soft body (`sub_14014CFA0`, 28 bytes): its rest
/// length `rl` and the solver's constants `c0`, `c1`, `c2`, `c3` (Bullet's
/// `btSoftBody::Link`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RopeLink {
    pub rl: f32,
    pub c0: f32,
    pub c1: f32,
    pub c2: f32,
    pub c3: [f32; 3],
}

/// A rigid body's place and motion in the world (`sub_14014DDB0`, 64 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RigidBody {
    pub position: [f64; 3],
    /// x, y, z, w.
    pub rotation: [f32; 4],
    pub linear_velocity: [f32; 3],
    pub angular_velocity: [f32; 3],
}

/// The block of `sync_vehicle_physics` before it is packed (see
/// [`crate::pack`]): where the vehicle and each of its bodies are
/// (`sub_1403D60C0` with the physics flag). There are no counts in it: the
/// reader walks the bodies and components of the vehicle it built from the
/// definition, so what is written has to be those, in the definition's
/// order. A reader that runs out of bytes leaves the rest as it has it.
#[derive(Debug, Clone, PartialEq)]
pub struct VehiclePhysics {
    /// The vehicle's 4x4 matrix: rows are the axes, the fourth row the
    /// translation.
    pub transform: [f64; 16],
    pub bodies: Vec<BodyPhysics>,
}

impl VehiclePhysics {
    /// Writes the block, not packed.
    pub fn encode(&self) -> Vec<u8> {
        let mut w = Writer::new();
        self.transform.iter().for_each(|v| w.f64(*v));
        let rigid = |w: &mut Writer, rigid: &RigidBody| {
            w.vec3d(rigid.position);
            w.quat(rigid.rotation);
            w.vec3f(rigid.linear_velocity);
            w.vec3f(rigid.angular_velocity);
        };
        for body in &self.bodies {
            body.local_transform.iter().for_each(|v| w.f32(*v));
            body.rigid.iter().for_each(|r| rigid(&mut w, r));
            for part in &body.parts {
                match part {
                    PartPhysics::Rigid(r) => rigid(&mut w, r),
                    PartPhysics::Winch { cable_position, nodes, links } => {
                        w.f32(*cable_position);
                        for n in nodes {
                            w.vec3d(n.x);
                            w.vec3d(n.q);
                            w.vec3f(n.n);
                            w.vec3f(n.v);
                        }
                        for l in links {
                            [l.rl, l.c0, l.c1, l.c2].iter().for_each(|v| w.f32(*v));
                            w.vec3f(l.c3);
                        }
                    }
                }
            }
        }
        w.into_bytes()
    }

    /// Reads a block, not packed. The block does not say what is in it, so
    /// the caller does: for each body, whether it has a rigid body and how
    /// many of its components have one (rigid bodies only: no winches). `None` when the block is not
    /// exactly that long.
    pub fn decode(block: &[u8], shape: &[(bool, usize)]) -> Option<Self> {
        let r = &mut Reader::new(block);
        let mut transform = [0.0; 16];
        for v in &mut transform {
            *v = r.f64()?;
        }
        let rigid = |r: &mut Reader| {
            Some(RigidBody {
                position: r.vec3d()?,
                rotation: r.quat()?,
                linear_velocity: r.vec3f()?,
                angular_velocity: r.vec3f()?,
            })
        };
        let mut bodies = Vec::with_capacity(shape.len());
        for (has_rigid, parts) in shape {
            let mut local_transform = [0.0; 16];
            for v in &mut local_transform {
                *v = r.f32()?;
            }
            let body = if *has_rigid { Some(rigid(r)?) } else { None };
            let parts = (0..*parts).map(|_| rigid(r).map(PartPhysics::Rigid)).collect::<Option<Vec<_>>>()?;
            bodies.push(BodyPhysics { local_transform, rigid: body, parts });
        }
        (r.remaining() == 0).then_some(VehiclePhysics { transform, bodies })
    }
}

/// State of the rogue wave, sent as `spawn_rogue_wave` (`sub_1401541E0`) to
/// every joining client whether or not a wave is running.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RogueWave {
    pub x: f32,
    pub z: f32,
    /// Ticks; 18000 when a wave is spawned.
    pub timer: u32,
    /// 0 when a wave is spawned, 2 when there is none.
    pub state: u32,
    pub float_20: f32,
    /// Clamped to 0.03..=1.0 when a wave is spawned.
    pub magnitude: f32,
    pub dword_28: u32,
    pub dword_2c: u32,
}

impl RogueWave {
    /// No wave: what the original sends for a fresh world.
    pub const IDLE: RogueWave =
        RogueWave { x: 0.0, z: 0.0, timer: 0, state: 2, float_20: 0.0, magnitude: 1.0, dword_28: 0, dword_2c: 0 };

    pub(crate) fn decode(r: &mut Reader) -> Self {
        let [x, z] = r.f32_pair().unwrap_or_default();
        RogueWave {
            x,
            z,
            timer: r.u32().unwrap_or(0),
            state: r.u32().unwrap_or(0),
            float_20: r.f32().unwrap_or(0.0),
            magnitude: r.f32().unwrap_or(0.0),
            dword_28: r.u32().unwrap_or(0),
            dword_2c: r.u32().unwrap_or(0),
        }
    }

    pub(crate) fn encode(&self, w: &mut Writer) {
        w.f32(self.x);
        w.f32(self.z);
        w.u32(self.timer);
        w.u32(self.state);
        w.f32(self.float_20);
        w.f32(self.magnitude);
        w.u32(self.dword_28);
        w.u32(self.dword_2c);
    }
}

/// One record of `set_net_stats` (`sub_140152870`, 30 bytes): what the
/// player list shows about a peer. The original sends every peer one record
/// per peer in the game, every 16 ticks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NetStats {
    /// The server's measured tick rate, the same in every record; 60, at
    /// times 59, in the recording.
    pub tick_rate: u32,
    /// The peer the record is about. 0 is the server's own host peer.
    pub peer_id: u16,
    /// First value of the peer's own `set_net_stats` request; looks like its
    /// frame rate.
    pub dword_18: u32,
    /// Second value of that request: updates the client has received and not
    /// yet applied.
    pub pending_updates: u32,
    /// Third value of that request.
    pub dword_20: u32,
    pub dword_24: u32,
    /// How many ticks the client's counter was behind the server's when it
    /// last sent that request.
    pub ticks_behind: u32,
    /// From the connection layer; looks like the ping in milliseconds (146
    /// and 147 recorded).
    pub dword_2c: u32,
}

impl NetStats {
    pub(crate) fn decode(r: &mut Reader) -> Self {
        NetStats {
            tick_rate: r.u32().unwrap_or(0),
            peer_id: r.u16().unwrap_or(0),
            dword_18: r.u32().unwrap_or(0),
            pending_updates: r.u32().unwrap_or(0),
            dword_20: r.u32().unwrap_or(0),
            dword_24: r.u32().unwrap_or(0),
            ticks_behind: r.u32().unwrap_or(0),
            dword_2c: r.u32().unwrap_or(0),
        }
    }

    pub(crate) fn encode(&self, w: &mut Writer) {
        w.u32(self.tick_rate);
        w.u16(self.peer_id);
        w.u32(self.dword_18);
        w.u32(self.pending_updates);
        w.u32(self.dword_20);
        w.u32(self.dword_24);
        w.u32(self.ticks_behind);
        w.u32(self.dword_2c);
    }
}

/// State of a rigid body as `sync_object_physics` carries it for ordinary
/// objects (`sub_14014DDB0`, 64 bytes): where it is and how it moves.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BodyState {
    pub transform: Transform,
    pub linear_velocity: [f32; 3],
    pub angular_velocity: [f32; 3],
}

impl BodyState {
    /// Reads the blob of a `sync_object_physics`. `None` unless it is exactly
    /// one body state: characters, fires and one more kind of object send
    /// other forms, which are not ported.
    pub fn decode(blob: &[u8]) -> Option<BodyState> {
        let mut r = Reader::new(blob);
        let state = BodyState {
            transform: Transform::decode(&mut r),
            linear_velocity: r.vec3f().unwrap_or_default(),
            angular_velocity: r.vec3f().unwrap_or_default(),
        };
        (!r.truncated() && r.remaining() == 0).then_some(state)
    }

    pub fn encode(&self) -> Vec<u8> {
        let mut w = Writer::new();
        self.transform.encode(&mut w);
        w.vec3f(self.linear_velocity);
        w.vec3f(self.angular_velocity);
        w.into_bytes()
    }
}

/// Where one body of a vehicle is, in `set_vehicle_body_motion_state`
/// (`sub_140155EA0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BodyMotion {
    /// Kind 1: the vehicle's reference body, in world coordinates (41 bytes).
    /// From the code alone.
    Absolute { rotation: [f32; 4], position: [f64; 3] },
    /// Kind 2: relative to the reference body of the same event, or in world
    /// coordinates when the event has none (29 bytes).
    Relative { rotation: [f32; 4], position: [f32; 3] },
    /// Any other kind (the original sends 0): unchanged since the last
    /// event, nothing follows the kind byte. From the code alone.
    Unchanged { kind: u8 },
}

impl BodyMotion {
    pub(crate) fn decode(r: &mut Reader) -> Self {
        match r.u8().unwrap_or(0) {
            1 => BodyMotion::Absolute {
                rotation: r.quat().unwrap_or_default(),
                position: r.vec3d().unwrap_or_default(),
            },
            2 => BodyMotion::Relative {
                rotation: r.quat().unwrap_or_default(),
                position: r.vec3f().unwrap_or_default(),
            },
            kind => BodyMotion::Unchanged { kind },
        }
    }

    pub(crate) fn encode(&self, w: &mut Writer) {
        match self {
            BodyMotion::Absolute { rotation, position } => {
                w.u8(1);
                w.quat(*rotation);
                w.vec3d(*position);
            }
            BodyMotion::Relative { rotation, position } => {
                w.u8(2);
                w.quat(*rotation);
                w.vec3f(*position);
            }
            BodyMotion::Unchanged { kind } => w.u8(*kind),
        }
    }
}

/// An entry of `set_inventory`: a component definition name such as
/// `01_block`, and a flag (looks like "available"; set for 183 of the 703
/// recorded entries).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct InventoryItem {
    pub name: WireString,
    pub flag: bool,
}

/// The game settings carried by `sync_creative_menu_settings`
/// (`sub_1401545F0`), in wire order. Names are those of the save file; where
/// `server_config.xml` uses another name it is given in the comment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreativeMenuSettings {
    /// `settings_menu_lock` in the server config.
    pub host_lock: bool,
    pub vehicle_damage: bool,
    pub npc_damage: bool,
    pub player_damage: bool,
    /// `aggressive_animals` in the server config.
    pub sharks: bool,
    /// `sea_monsters` in the server config.
    pub megalodon: bool,
    pub lightning: bool,
    pub auto_refuel: bool,
    /// `infinite_resources` in the server config.
    pub infinite_money: bool,
    pub infinite_batteries: bool,
    pub infinite_fuel: bool,
    pub engine_overheating: bool,
    pub ceasefire: bool,
    pub infinite_ammo: bool,
    pub map_show_players: bool,
    pub map_show_vehicles: bool,
    pub show_3d_waypoints: bool,
    pub third_person: bool,
    pub third_person_vehicle: bool,
    pub no_clip: bool,
    /// `map_teleport` in the server config.
    pub dev_goto: bool,
    pub fast_travel: bool,
    pub teleport_vehicle: bool,
    pub show_name_plates: bool,
    pub cleanup_vehicle: bool,
    pub clear_fow: bool,
    /// `vehicle_spawn` in the server config.
    pub vehicle_spawning: bool,
    pub photo_mode: bool,
    pub respawning: bool,
    pub override_weather: bool,
    pub override_time: bool,
    pub override_wind: bool,
    /// `settings_menu` in the server config.
    pub creative_menu: bool,
}

impl CreativeMenuSettings {
    pub const COUNT: usize = 33;

    pub fn from_wire(b: [bool; Self::COUNT]) -> Self {
        CreativeMenuSettings {
            host_lock: b[0],
            vehicle_damage: b[1],
            npc_damage: b[2],
            player_damage: b[3],
            sharks: b[4],
            megalodon: b[5],
            lightning: b[6],
            auto_refuel: b[7],
            infinite_money: b[8],
            infinite_batteries: b[9],
            infinite_fuel: b[10],
            engine_overheating: b[11],
            ceasefire: b[12],
            infinite_ammo: b[13],
            map_show_players: b[14],
            map_show_vehicles: b[15],
            show_3d_waypoints: b[16],
            third_person: b[17],
            third_person_vehicle: b[18],
            no_clip: b[19],
            dev_goto: b[20],
            fast_travel: b[21],
            teleport_vehicle: b[22],
            show_name_plates: b[23],
            cleanup_vehicle: b[24],
            clear_fow: b[25],
            vehicle_spawning: b[26],
            photo_mode: b[27],
            respawning: b[28],
            override_weather: b[29],
            override_time: b[30],
            override_wind: b[31],
            creative_menu: b[32],
        }
    }

    pub fn to_wire(&self) -> [bool; Self::COUNT] {
        [
            self.host_lock,
            self.vehicle_damage,
            self.npc_damage,
            self.player_damage,
            self.sharks,
            self.megalodon,
            self.lightning,
            self.auto_refuel,
            self.infinite_money,
            self.infinite_batteries,
            self.infinite_fuel,
            self.engine_overheating,
            self.ceasefire,
            self.infinite_ammo,
            self.map_show_players,
            self.map_show_vehicles,
            self.show_3d_waypoints,
            self.third_person,
            self.third_person_vehicle,
            self.no_clip,
            self.dev_goto,
            self.fast_travel,
            self.teleport_vehicle,
            self.show_name_plates,
            self.cleanup_vehicle,
            self.clear_fow,
            self.vehicle_spawning,
            self.photo_mode,
            self.respawning,
            self.override_weather,
            self.override_time,
            self.override_wind,
            self.creative_menu,
        ]
    }
}

/// The game settings as the reply to a handshake carries them: the two
/// groups of a save file's `<game_data>` in the binary form of the save
/// serializers (`sub_1401B0B00`, `sub_1401B1430`), then two fields the
/// handshake handler adds (`sub_140694E20`). 56 bytes and the base island's
/// name; 79 with the default island. Fields are in wire order. Names are
/// those of the save file; where `server_config.xml` uses another name it is
/// given in the comment.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GameSettings {
    pub third_person: bool,
    pub third_person_vehicle: bool,
    pub vehicle_damage: bool,
    pub player_damage: bool,
    pub npc_damage: bool,
    /// `sharks` or `aggressive_animals` in the server config.
    pub sharks: bool,
    pub starting_currency: u32,
    pub fast_travel: bool,
    pub teleport_vehicle: bool,
    /// Not in the server config: the dedicated server sets it to false.
    pub rogue_mode: bool,
    pub auto_refuel: bool,
    /// `megalodon` or `sea_monsters` in the server config.
    pub megalodon: bool,
    pub lightning: bool,
    pub map_show_players: bool,
    pub map_show_vehicles: bool,
    pub show_3d_waypoints: bool,
    pub show_name_plates: bool,
    /// Minutes, 1 to 60.
    pub day_length: u32,
    /// Minutes, 1 to 60.
    pub night_length: u32,
    /// `infinite_money` or `infinite_resources` in the server config.
    pub infinite_money: bool,
    /// `settings_menu` in the server config.
    pub creative_menu: bool,
    /// Tile file of the starting base, e.g. `data/tiles/island12.xml`.
    pub base_island: WireString,
    pub unlock_all_islands: bool,
    pub infinite_batteries: bool,
    pub infinite_fuel: bool,
    pub engine_overheating: bool,
    pub ceasefire: bool,
    pub infinite_ammo: bool,
    pub no_clip: bool,
    /// `map_teleport` in the server config.
    pub dev_goto: bool,
    pub cleanup_vehicle: bool,
    pub clear_fow: bool,
    /// `vehicle_spawn` in the server config.
    pub vehicle_spawning: bool,
    pub photo_mode: bool,
    pub respawning: bool,
    /// `settings_menu_lock` in the server config.
    pub host_lock: bool,
    pub despawn_on_leave: bool,
    /// `unlock_components` in the server config.
    pub unlock_all_components: bool,
    pub override_weather: bool,
    pub override_time: bool,
    pub override_wind: bool,
    /// Not a setting: the original works it out from the date when it
    /// starts. Bit 0 from 24 October to 1 November, bit 1 from 8 to 31
    /// December (UTC); what they switch on is seasonal content.
    pub event_flags: u32,
    pub component_mods: bool,
}

impl GameSettings {
    /// Reads the block of a handshake reply. `None` unless it is exactly one
    /// set of settings.
    pub fn decode(block: &[u8]) -> Option<Self> {
        let r = &mut Reader::new(block);
        let on = |r: &mut Reader| r.bool().unwrap_or(false);
        let number = |r: &mut Reader| r.u32().unwrap_or(0);
        let settings = GameSettings {
            third_person: on(r),
            third_person_vehicle: on(r),
            vehicle_damage: on(r),
            player_damage: on(r),
            npc_damage: on(r),
            sharks: on(r),
            starting_currency: number(r),
            fast_travel: on(r),
            teleport_vehicle: on(r),
            rogue_mode: on(r),
            auto_refuel: on(r),
            megalodon: on(r),
            lightning: on(r),
            map_show_players: on(r),
            map_show_vehicles: on(r),
            show_3d_waypoints: on(r),
            show_name_plates: on(r),
            day_length: number(r),
            night_length: number(r),
            infinite_money: on(r),
            creative_menu: on(r),
            base_island: r.string(),
            unlock_all_islands: on(r),
            infinite_batteries: on(r),
            infinite_fuel: on(r),
            engine_overheating: on(r),
            ceasefire: on(r),
            infinite_ammo: on(r),
            no_clip: on(r),
            dev_goto: on(r),
            cleanup_vehicle: on(r),
            clear_fow: on(r),
            vehicle_spawning: on(r),
            photo_mode: on(r),
            respawning: on(r),
            host_lock: on(r),
            despawn_on_leave: on(r),
            unlock_all_components: on(r),
            override_weather: on(r),
            override_time: on(r),
            override_wind: on(r),
            event_flags: number(r),
            component_mods: on(r),
        };
        (!r.truncated() && r.remaining() == 0).then_some(settings)
    }

    /// Writes the block for a handshake reply.
    pub fn encode(&self) -> Result<Vec<u8>, EncodeError> {
        let mut w = Writer::new();
        for on in [
            self.third_person,
            self.third_person_vehicle,
            self.vehicle_damage,
            self.player_damage,
            self.npc_damage,
            self.sharks,
        ] {
            w.bool(on);
        }
        w.u32(self.starting_currency);
        for on in [
            self.fast_travel,
            self.teleport_vehicle,
            self.rogue_mode,
            self.auto_refuel,
            self.megalodon,
            self.lightning,
            self.map_show_players,
            self.map_show_vehicles,
            self.show_3d_waypoints,
            self.show_name_plates,
        ] {
            w.bool(on);
        }
        w.u32(self.day_length);
        w.u32(self.night_length);
        w.bool(self.infinite_money);
        w.bool(self.creative_menu);
        w.string(&self.base_island)?;
        for on in [
            self.unlock_all_islands,
            self.infinite_batteries,
            self.infinite_fuel,
            self.engine_overheating,
            self.ceasefire,
            self.infinite_ammo,
            self.no_clip,
            self.dev_goto,
            self.cleanup_vehicle,
            self.clear_fow,
            self.vehicle_spawning,
            self.photo_mode,
            self.respawning,
            self.host_lock,
            self.despawn_on_leave,
            self.unlock_all_components,
            self.override_weather,
            self.override_time,
            self.override_wind,
        ] {
            w.bool(on);
        }
        w.u32(self.event_flags);
        w.bool(self.component_mods);
        Ok(w.into_bytes())
    }

    /// Writes the switches of an event 135 into the settings, as the
    /// original's event handler does on every peer, the server's own too
    /// (`sub_1406A2AD0`, case 136: each object offset back into the settings
    /// struct, `c2s_requests.md` 1.5 / 3.9). The rest stays.
    pub fn take_creative_menu(&mut self, m: &CreativeMenuSettings) {
        self.host_lock = m.host_lock;
        self.vehicle_damage = m.vehicle_damage;
        self.npc_damage = m.npc_damage;
        self.player_damage = m.player_damage;
        self.sharks = m.sharks;
        self.megalodon = m.megalodon;
        self.lightning = m.lightning;
        self.auto_refuel = m.auto_refuel;
        self.infinite_money = m.infinite_money;
        self.infinite_batteries = m.infinite_batteries;
        self.infinite_fuel = m.infinite_fuel;
        self.engine_overheating = m.engine_overheating;
        self.ceasefire = m.ceasefire;
        self.infinite_ammo = m.infinite_ammo;
        self.map_show_players = m.map_show_players;
        self.map_show_vehicles = m.map_show_vehicles;
        self.show_3d_waypoints = m.show_3d_waypoints;
        self.third_person = m.third_person;
        self.third_person_vehicle = m.third_person_vehicle;
        self.no_clip = m.no_clip;
        self.dev_goto = m.dev_goto;
        self.fast_travel = m.fast_travel;
        self.teleport_vehicle = m.teleport_vehicle;
        self.show_name_plates = m.show_name_plates;
        self.cleanup_vehicle = m.cleanup_vehicle;
        self.clear_fow = m.clear_fow;
        self.vehicle_spawning = m.vehicle_spawning;
        self.photo_mode = m.photo_mode;
        self.respawning = m.respawning;
        self.override_weather = m.override_weather;
        self.override_time = m.override_time;
        self.override_wind = m.override_wind;
        self.creative_menu = m.creative_menu;
    }

    /// The part of the settings that `sync_creative_menu_settings` carries.
    pub fn creative_menu_settings(&self) -> CreativeMenuSettings {
        CreativeMenuSettings {
            host_lock: self.host_lock,
            vehicle_damage: self.vehicle_damage,
            npc_damage: self.npc_damage,
            player_damage: self.player_damage,
            sharks: self.sharks,
            megalodon: self.megalodon,
            lightning: self.lightning,
            auto_refuel: self.auto_refuel,
            infinite_money: self.infinite_money,
            infinite_batteries: self.infinite_batteries,
            infinite_fuel: self.infinite_fuel,
            engine_overheating: self.engine_overheating,
            ceasefire: self.ceasefire,
            infinite_ammo: self.infinite_ammo,
            map_show_players: self.map_show_players,
            map_show_vehicles: self.map_show_vehicles,
            show_3d_waypoints: self.show_3d_waypoints,
            third_person: self.third_person,
            third_person_vehicle: self.third_person_vehicle,
            no_clip: self.no_clip,
            dev_goto: self.dev_goto,
            fast_travel: self.fast_travel,
            teleport_vehicle: self.teleport_vehicle,
            show_name_plates: self.show_name_plates,
            cleanup_vehicle: self.cleanup_vehicle,
            clear_fow: self.clear_fow,
            vehicle_spawning: self.vehicle_spawning,
            photo_mode: self.photo_mode,
            respawning: self.respawning,
            override_weather: self.override_weather,
            override_time: self.override_time,
            override_wind: self.override_wind,
            creative_menu: self.creative_menu,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        let s: String = s.chars().filter(|c| !c.is_whitespace()).collect();
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    /// The settings block of the original's handshake reply, as recorded
    /// from a server with the configuration it writes by default.
    fn recorded_settings() -> Vec<u8> {
        hex("010100000000 204e0000 01010000 0000 01010101
             1e000000 1e000000 00 00 1700 646174612f74696c65732f69736c616e6431322e786d6c
             00000001010100000000010101010001000000
             00000000 01")
    }

    #[test]
    fn the_recorded_settings_decode_and_encode_back() {
        let block = recorded_settings();
        assert_eq!(block.len(), 79);
        let s = GameSettings::decode(&block).unwrap();
        assert_eq!((s.starting_currency, s.day_length, s.night_length), (20000, 30, 30));
        assert_eq!(s.base_island, b"data/tiles/island12.xml");
        // What that server's config had switched on, and nothing else.
        let on = [
            s.third_person,
            s.third_person_vehicle,
            s.fast_travel,
            s.teleport_vehicle,
            s.map_show_players,
            s.map_show_vehicles,
            s.show_3d_waypoints,
            s.show_name_plates,
            s.engine_overheating,
            s.ceasefire,
            s.infinite_ammo,
            s.vehicle_spawning,
            s.photo_mode,
            s.respawning,
            s.host_lock,
            s.unlock_all_components,
            s.component_mods,
        ];
        assert!(on.iter().all(|b| *b));
        assert_eq!(block.iter().filter(|b| **b == 1).count(), on.len());
        assert_eq!(s.event_flags, 0);
        assert_eq!(s.encode().unwrap(), block);
        // The same server's sync_creative_menu_settings, as recorded.
        let recorded_menu = hex("010000000000000000000001010101010101010000010101000001010100000000");
        let menu: Vec<u8> = s.creative_menu_settings().to_wire().iter().map(|b| *b as u8).collect();
        assert_eq!(menu, recorded_menu);
    }

    /// Every one of the 33 switches goes to its own setting and back: the
    /// owner's menu with ceasefire turned off and vehicle damage on reads
    /// back as such, and what the menu does not carry stays.
    #[test]
    fn the_menus_switches_go_into_the_settings_one_by_one() {
        let base = GameSettings::decode(&recorded_settings()).unwrap();
        for i in 0..CreativeMenuSettings::COUNT {
            let mut wire = base.creative_menu_settings().to_wire();
            wire[i] = !wire[i];
            let mut s = base.clone();
            s.take_creative_menu(&CreativeMenuSettings::from_wire(wire));
            assert_eq!(s.creative_menu_settings().to_wire(), wire, "switch {i}");
            assert_eq!((s.starting_currency, s.day_length, &s.base_island, s.component_mods), (base.starting_currency, base.day_length, &base.base_island, base.component_mods));
        }
        let mut s = base.clone();
        let mut m = base.creative_menu_settings();
        (m.ceasefire, m.vehicle_damage) = (false, true);
        s.take_creative_menu(&m);
        assert!(!s.ceasefire && s.vehicle_damage && s.infinite_ammo);
    }

    #[test]
    fn settings_blocks_of_another_length_are_refused() {
        let block = recorded_settings();
        assert!(GameSettings::decode(&block[..78]).is_none());
        assert!(GameSettings::decode(&[&block[..], &[0]].concat()).is_none());
        assert!(GameSettings::decode(&[]).is_none());
        // The island's name is the one part of variable length.
        let mut s = GameSettings::decode(&block).unwrap();
        s.base_island = b"data/tiles/arid_island_5_14.xml".to_vec();
        s.event_flags = 2;
        let longer = s.encode().unwrap();
        assert_eq!(longer.len(), 56 + 31);
        assert_eq!(GameSettings::decode(&longer), Some(s));
    }
}
