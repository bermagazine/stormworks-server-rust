//! Server -> client events: the items of the pool inside `s2c_update`.
//!
//! The original has about 170 types (factory `sub_14015A1A0`). Ported so far
//! are the ones a joining client is sent before it may spawn - the world, as
//! built by `sub_1406961B0` - and a few small ones around them. Layouts are
//! taken from each class's `serialize` and checked against a recording of the
//! original server (see `tests/capture.rs`); the handful that the recording
//! does not contain are marked "from the code alone".
//!
//! Fields whose meaning is not established are named after their offset in
//! the original's event object (`dword_14`).

use crate::buffer::{EncodeError, Reader, Writer};
use crate::message::WireString;
use crate::pool::PoolItem;
use crate::ropes::Corner;
use crate::world::{
    read_list, write_list, AddVehicle, BodyMotion, CreativeMenuSettings, InventoryItem, IslandPosition, MapTile,
    NetStats, Reward, RogueWave,
};

/// The number [`Event::SetVehicleBodyMotionState`] goes by here: no version
/// of the game has it.
pub const OLD_BODY_MOTION: u32 = 0x8000_0081;

/// Today's number of the event that was `old` up to v1.15.27, where 129 was
/// `set_vehicle_body_motion_state`; every later one moved down by one when
/// it went.
pub fn from_old_number(old: u32) -> u32 {
    match old {
        129 => OLD_BODY_MOTION,
        130..=196 => old - 1,
        _ => old,
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    /// 1, `chat_message`. The text travels first, the sender second. From
    /// the code alone.
    ChatMessage { text: WireString, sender: WireString },
    /// 2, `voice_message` (built by `sub_14015D180`, serializer
    /// `sub_14014FA20`): a player's voice packet passed on to one peer by
    /// the request `send_voice_message` (`sub_140698FF0` case 3). `data`
    /// and `dword_30` are the request's blob and `u32` as they came;
    /// `str_20` is a string the builder never sets (empty); `peer_id` the
    /// talker; `range` 15 m, or the speaker's range for a voice heard
    /// through one; `offset` where the voice comes from less where the
    /// listener is; `float_48` and `through_speaker` 0 and false, or
    /// `1 - speaker+20` and true. 35 bytes and the voice. From the code
    /// alone.
    VoiceMessage {
        data: Vec<u8>,
        str_20: WireString,
        dword_30: u32,
        peer_id: u32,
        range: f32,
        offset: [f32; 3],
        float_48: f32,
        through_speaker: bool,
    },
    /// 3, `player_connected`: told to the peers already in the game.
    /// `flag_28` is the server's "local host peer" flag, false for a remote
    /// client. From the code alone.
    PlayerConnected { peer_id: u16, name: WireString, flag_28: bool, is_admin: bool, is_auth: bool },
    /// 4, `player_disconnected`: told to the peers in the game when one
    /// leaves (`sub_1401729D0`), together with the top-level message of the
    /// same name. From the code alone.
    PlayerDisconnected { peer_id: u16 },
    /// 5, `set_net_stats`: one peer's line of the player list. Every 16
    /// ticks each peer in the game gets one of these per peer in the game.
    SetNetStats(NetStats),
    /// 6, `spawn_player`: sent for every connected peer when a client has
    /// loaded, and to the others when a new one has. `data` is the peer's
    /// character object as written by `sub_140443D30`.
    SpawnPlayer { peer_id: u16, object_id: u32, data: Vec<u8> },
    /// 9, `notify_ready_to_spawn`: no fields. Answer to the client's
    /// `notify_waiting_to_spawn`.
    NotifyReadyToSpawn,
    /// 10, `set_sleep`.
    SetSleep { on: bool },
    /// 11, `set_peer_transform`: where another player is, as that player's
    /// client reported it in `set_authoritative_transform`. `position` is
    /// relative to what `parent_ids` name when they are not zero. The
    /// original sends it, with 12, about every other player in the game on
    /// every 10th tick (`sub_1406AC6E0`). From the code alone.
    SetPeerTransform { peer_id: u16, position: [f64; 3], parent_ids: [u32; 2] },
    /// 12, `set_animation_state`: two values and four flags of another
    /// player's animation, relayed like 11. From the code alone.
    SetAnimationState { peer_id: u16, word_12: u16, word_14: u16, flags: [bool; 4] },
    /// 29, `set_vehicle_hopper_level`: the new count of one kind of coal or
    /// ore in the coal network of the steam part at a cell. The
    /// coordinates are the component's raw integer voxel position
    /// (sub_14015DE00, sub_140150530); `body_index` is the body's place in
    /// the vehicle (the apply, `sub_1405F5490`, indexes the vehicle's
    /// bodies with it). `word_10` is not read by the apply.
    SetVehicleHopperLevel { word_10: u16, vehicle_id: u32, body_index: u32, voxel: [i32; 3], level: f32, item_kind: u32 },
    /// 43, `add_vehicle`.
    AddVehicle(AddVehicle),
    /// 44, `remove_vehicle`: the vehicle is gone, or out of everybody's
    /// reach and unloaded (it is then added again when somebody comes
    /// near). From the code alone.
    RemoveVehicle { vehicle_id: u32 },
    /// 45, `set_initial_vehicle_state`: the first part of the answer to the
    /// client's `get_vehicle_state`. `delta` is the vehicle's state as a
    /// difference from the state block of `s2c_set_vehicle_data`, in the
    /// form the original uses for such differences: runs of `0, u32 n` (n
    /// bytes unchanged) and `1, u32 n, n bytes` (n bytes replaced). For a
    /// vehicle nothing has happened to it is one run over the whole block.
    SetInitialVehicleState { vehicle_id: u32, delta: Vec<u8> },
    /// 46, `delta_update_vehicle_state`: what has changed in a vehicle's
    /// state since the last one, in the same form. Sent for one vehicle
    /// every few ticks to clients that have asked for its state.
    DeltaUpdateVehicleState { vehicle_id: u32, delta: Vec<u8> },
    /// 47, `sync_vehicle_physics`: the second part of the answer to
    /// `get_vehicle_state`. `data` is a [`crate::world::VehiclePhysics`],
    /// packed (see [`crate::pack`]): where the vehicle and its bodies are.
    SyncVehiclePhysics { vehicle_id: u32, data: Vec<u8> },
    /// 48, `create_connection`: two connectors (class 17) have locked
    /// together (`reference/notes/joints.md`, 4.5). Each end is named by
    /// its vehicle and the voxel of its component in its body; the client
    /// looks the component up in every body of the vehicle
    /// (`sub_1403CC710`). Sent to everyone when it happens, and once per
    /// connected end in the answer to `get_vehicle_state`.
    CreateConnection { vehicle_a: u32, voxel_a: [i32; 3], vehicle_b: u32, voxel_b: [i32; 3] },
    /// 49, `destroy_connection`: the connector at that voxel of that
    /// vehicle has let go of its partner.
    DestroyConnection { vehicle_id: u32, voxel: [i32; 3] },
    /// 50, `set_train_connector_state` (builder `sub_1401600D0`,
    /// serializer `sub_140152EF0`): a train bogie (class 36) of that vehicle
    /// at that voxel is put on a rail at `position` along `axis`, or taken
    /// off it (`attached` false; then (0, 0, 0) and (0, 0, 1)). Sent to
    /// everyone when it happens (`sub_1403D7990`), and for each bogie on a
    /// rail in the answer to `get_vehicle_state`. 53 bytes.
    SetTrainConnectorState { vehicle_id: u32, voxel: [i32; 3], position: [f64; 3], axis: [f32; 3], attached: bool },
    /// 55, `add_map_vehicle`: a vehicle for the map, which is drawn from
    /// these and not from `add_vehicle`
    /// (`reference/notes/map_vehicles.md`). `code` is 1, or 2 for a
    /// mission's vehicle; the names make the tooltip. From the code alone.
    AddMapVehicle {
        vehicle_id: u32,
        position: [f64; 3],
        /// x, y, z, w.
        rotation: [f32; 4],
        code: u8,
        is_editable: bool,
        map_name: WireString,
        author: WireString,
    },
    /// 56, `remove_map_vehicle`. From the code alone.
    RemoveMapVehicle { vehicle_id: u32 },
    /// 57, `update_map_vehicle`: where a vehicle of the map is now, once a
    /// second. From the code alone.
    UpdateMapVehicle { vehicle_id: u32, position: [f32; 3], rotation: [f32; 4] },
    /// 140, `update_map_addon_zone`: a zone of the addons shown on the map
    /// (`sub_140538AF0`, by its index among the world's zones). `kind` is 1
    /// for one with the tag `hospital`, 2 with `type=cargo_terminal`, else 0.
    UpdateMapAddonZone { position: [f64; 3], name: Vec<u8>, zone: u32, kind: u32 },
    /// 62, `load_tree_states`: the content of the server's `tree_state.bin`,
    /// `u32 n; n * { i32 x; i32 y; u32 k; k * u16 }`.
    LoadTreeStates { data: Vec<u8> },
    /// 65, `load_env_state`: six saved-state blocks in the binary form of the
    /// save file. In order: meteors and fallout; ropes, nets and sails; fish;
    /// volcanos; one not identified; oil chunk indices (six `u32`).
    LoadEnvState { blobs: [Vec<u8>; 6] },
    /// 66, `load_oil_spill_states`: the content of `oil_spill_state.bin`, two
    /// 256x256 grids of 4-byte cells.
    LoadOilSpillStates { data: Vec<u8> },
    /// 67, `initialise_island_positions`.
    InitialiseIslandPositions { islands: Vec<IslandPosition> },
    /// 68, `init_tile`: one for every tile the world defines. `flag` is the
    /// tile's `+205`, as in [`MapTile::flag_88`].
    InitTile { x: i32, y: i32, name: WireString, flag: bool },
    /// 69, `add_tile`: a tile is now loaded on the server. Same `flag`.
    AddTile { x: i32, y: i32, flag: bool },
    /// 70, `remove_tile`: the server no longer has the tile loaded
    /// (`sub_140492620`, nobody near it); the client unloads it. Two `i32`
    /// (`sub_140151480`).
    RemoveTile { x: i32, y: i32 },
    /// 71, `update_tile_state`: the answer to the client's request of the
    /// same name, one per tile asked about. `data` is the tile's state as a
    /// difference from the tile as it is defined; empty for a tile nothing
    /// has happened to (23 of the 25 around the start in the recording). A
    /// client that has been told it may spawn stays on "Spawning..." until
    /// it has these for the tiles around it.
    UpdateTileState { x: i32, y: i32, data: Vec<u8> },
    /// 72, `initialise_map_data`: every tile for the map, then the
    /// coordinates of the tiles already discovered.
    InitialiseMapData { tiles: Vec<MapTile>, discovered: Vec<[i32; 2]> },
    /// 73, `reveal_tile`.
    RevealTile { x: i32, y: i32 },
    /// 77, `add_object`. `data` is the object as written by `sub_140443D30`,
    /// the same form as in [`Event::SpawnPlayer`].
    AddObject { object_id: u32, data: Vec<u8> },
    /// 79, `remove_object`. From the code alone.
    RemoveObject { object_id: u32 },
    /// 80, `sync_object_physics`: the server's state of one object's physics.
    /// The original sends one object every few ticks, the one whose state is
    /// the most out of date for its distance. For ordinary objects `data` is
    /// a [`BodyState`]; players' characters are not sent this way.
    SyncObjectPhysics { object_id: u32, data: Vec<u8> },
    /// 87, `set_time_of_day`: an integer (54449 recorded), unit not
    /// established.
    SetTimeOfDay { value: u32 },
    /// 88, `set_game_date`: three 32-bit values; `0, 5, 2032` recorded.
    SetGameDate { dword_10: u32, dword_14: u32, dword_18: u32 },
    /// 89, `set_time_of_day_stepping`: true unless the `override_time`
    /// setting is on.
    SetTimeOfDayStepping { on: bool },
    /// 54, `purchase_fuel_from_vehicle` (made by `sub_1401B1930`, serializer
    /// `sub_1401A6160` of v1.15.33): the compartment of a vehicle's body a
    /// fuel trade marker of a tile fills (`amount` above 0) or empties
    /// (below), of which fluid, for how much money, and where the marker is.
    /// Every client pays and fills its own copy by it (`sub_14064FEA0`). From
    /// the code alone.
    PurchaseFuelFromVehicle { vehicle_id: u32, body_index: u32, compartment: u32, amount: f32, price: i32, fluid: u32, position: [f64; 3] },
    /// 90, `set_weather_parameters`: four values of the weather object;
    /// which is fog, rain and wind is not established.
    SetWeatherParameters { values: [f32; 4] },
    /// 93, `set_weather_stepping`: true unless the `override_weather`
    /// setting is on.
    SetWeatherStepping { on: bool },
    /// 96, `use_wardrobe`: a player's `use_wardrobe` request, told to every
    /// player, the one who sent it included. The original sends it twice.
    /// From the code alone.
    UseWardrobe { peer_id: u16 },
    /// 97, `leave_wardrobe`: a player's `leave_wardrobe` request with its
    /// block of data unchanged, told to every player. From the code alone.
    LeaveWardrobe { peer_id: u16, data: Vec<u8> },
    /// 98, `set_currency`: money, then a second value (20000 and 5 recorded
    /// for a fresh world; the second looks like research points).
    SetCurrency { dword_10: u32, dword_14: u32 },
    /// 99, `respawn_character`: a player's character is put at `position`,
    /// in answer to its `respawn_player` request. From the code alone.
    RespawnCharacter { peer_id: u16, position: [f64; 3] },
    /// 100, `kill_character`: the character with this object id has died,
    /// as its player's `notify_dead` request said. From the code alone.
    KillCharacter { object_id: u32 },
    /// 104, `spawn_fish`. `position` and the unit vector `direction` are read
    /// that way from the recorded values.
    SpawnFish { dword_10: u32, dword_14: u32, position: [f64; 3], direction: [f32; 3], float_3c: f32 },
    /// 106, `sync_fish`: how one fish behaves. Fish have no id of their own
    /// on the wire: a fish's id is its place in the order of the
    /// `spawn_fish` events. The two floats are steering terms, the timers
    /// count ticks (0, 180 and 2000 recorded).
    SyncFish { fish_id: u32, state: u32, float_18: f32, float_1c: f32, heading: [f32; 3], timers: [u16; 3] },
    /// 105, `despawn_fish`: the fish of this id is gone (`sub_140160660`,
    /// serialized by the one-`u32` `sub_14014F530`; applied by
    /// `sub_1405F93B0`).
    DespawnFish { fish_id: u32 },
    /// 172, `sync_mineral_deposit` ("sync_deposit", builder `sub_1401628E0`,
    /// serializer `sub_1401509B0`): the count of ore left in the world's
    /// mineral deposit at `index` (its place in the mineral manager's
    /// list, `game+762664`), after a drill took one (`sub_1405E73A0`) or
    /// it grew one back (`sub_1404F34E0`). Non-host peers.
    SyncMineralDeposit { index: u16, count: u32 },
    /// 175, `update_drill_rod_constraints` (builder `sub_140162A50`,
    /// serializer `sub_140157FB0`): a drill rod's new place after a weld or
    /// unweld (`sub_140698FF0`), its position and turn (`sub_140708B30`).
    UpdateDrillRodConstraints { rod_id: u32, position: [f64; 3], rotation: [f32; 4] },
    /// 176, `component_drill_rod_constraint` (builder `sub_140162B70`,
    /// serializer `sub_140157FF0`): an oil rig part at a cell of a body
    /// takes (`kind` 1; 0 when a storage spawned the rod, request 107) or
    /// lets go of (2) a drill rod; `flip` which way round it holds it.
    ComponentDrillRodConstraint { kind: u32, rod_id: u32, vehicle_id: u32, body_id: u32, voxel: [i32; 3], flip: bool },
    /// 177, `remove_drill_rod_data` (inline in `sub_1403FF510`, serializer
    /// `sub_14014F530`): the record of a drill rod that is gone.
    RemoveDrillRodData { record_id: u32 },
    /// 194, `generate_fish`: a lobster pot caught a fish of `kind`
    /// (`sub_14036BF20`; serializer `sub_140159F40`): the peer it is sent
    /// to, the vehicle, the body, the pot's voxel.
    GenerateFish { peer_id: u16, vehicle_id: u32, body_id: u32, voxel: [i32; 3], kind: u32 },
    /// 184, `create_rope` (serializer `sub_140158550` of 1.15.27, 48
    /// bytes): a rope link of a spawned document became a rope record
    /// (`sub_140460E20`; `reference/notes/read_other_forces.md` 1.7). Each
    /// end is named by its vehicle, its body's `unique_id` (`body+5164`)
    /// and the cell of its rope node; `kind` is the record's `+120`, the
    /// four flags `+125..+128` (a winch, pulley, hose pulley or cable
    /// pulley at either end). The client's apply (`sub_1406A2AD0` case
    /// 0xB9) makes the same pending record, which its own rope manager
    /// pairs once both vehicles are in its world: without it the client
    /// has no rope between two vehicles, and nothing goes along it.
    CreateRope { vehicle_a: u32, body_a: u32, voxel_a: [i32; 3], vehicle_b: u32, body_b: u32, voxel_b: [i32; 3], kind: u32, flags: [bool; 4] },
    /// 185, `sync_rope` (serializer `sub_140158320` of 1.15.27, 44 bytes):
    /// a rope's two ends as in 184 (vehicle, body `unique_id`, rope node
    /// cell; the record's `+208..+224` and `+264..+280`) and its length
    /// (`+136`). Sent by `c_scene_ropes` slot 5 (`sub_14042EC20`) for each
    /// rope with an end on a vehicle, to every peer, each time the event-46
    /// scheduler (`sub_1404E9220`) picked that vehicle. The client's apply
    /// (`sub_1406A2AD0` case 0xBA, `sub_140437AF0`) finds its rope by both
    /// vehicles, both bodies and both cells and, when its length differs by
    /// more than 0.1, takes this one and sets its soft body's rest length.
    SyncRope { vehicle_a: u32, body_a: u32, voxel_a: [i32; 3], vehicle_b: u32, body_b: u32, voxel_b: [i32; 3], length: f32 },
    /// 186, `destroy_rope` (41 bytes; v1.15.33 `sub_140657B70`): the rope
    /// between these two ends goes from the client's world, or with
    /// `destroy` off is put back among those that wait for their vehicles.
    DestroyRope { ends: [Corner; 2], destroy: bool },
    /// 187, `create_net`, and 191, `create_sail` (v1.15.33 `sub_1404B4E10`):
    /// four net or sail hooks of a spawn close a ring; the sail in the
    /// colour of its first corner's hook.
    CreateNet { corners: [Corner; 4] },
    CreateSail { corners: [Corner; 4], color: [u8; 4] },
    /// 188, `sync_net`, and 192, `sync_sail` (v1.15.33 `sub_1404829B0`),
    /// after the ropes of a vehicle (185): the corners, each with the length
    /// of the side that starts there.
    SyncNet { corners: [Corner; 4], lengths: [f32; 4] },
    SyncSail { corners: [Corner; 4], lengths: [f32; 4] },
    /// 134, `update_transponder_locator` (v1.15.33 `sub_1401A0500`): the
    /// locator at this cell of this body pulses. A client's copy pulses on
    /// this and nothing else.
    UpdateTransponderLocator { voxel: [i32; 3], vehicle_id: u32, body_id: u32 },
    /// 37, `transponder_locator_pulse` (v1.15.33 `sub_1401A08A0`): the
    /// locator in this player's hands pulses.
    TransponderLocatorPulse { peer_id: u16 },
    /// 63, `update_tree` (v1.15.33 `sub_1401A2FB0`): a tree of the tiles,
    /// by its cell and its number in it (`sw_core::forest`). `kind` 0: it
    /// falls, `value` the running number of the fallen tree; 1 to 3 how it
    /// burns, with its flags.
    UpdateTree { kind: u32, cell: [i32; 2], tree: u32, value: u32, flags: u16 },
    /// 173, `sync_tree_velocity` (v1.15.33 `sub_1401A8760`): how fast a
    /// fallen tree turns, the answer to request 104. The name is the
    /// original's; what it carries is the angular velocity.
    SyncTreeVelocity { number: u32, spin: [f32; 3] },
    /// 110, `spawn_rogue_wave`.
    SpawnRogueWave(RogueWave),
    /// 122, `set_unlocked_research`. Only the empty form was recorded.
    SetUnlockedResearch { ids: Vec<u32> },
    /// 123, `add_hud_notification`. A joining client gets "Joined" / "There
    /// are N players connected" with kind 7; the others get "Player Joined" /
    /// "NAME has joined the game" with kind 5.
    AddHudNotification { title: WireString, text: WireString, kind: u32 },
    /// 124, `give_rewards` (`sub_140657910`, serializer `sub_1401A2810` and
    /// `sub_140763950` of v1.15.33): what collected loot gave, which every
    /// client adds to its own money, research points or unlocked
    /// components (`sub_140519040`). `from_loot` is what the only sender
    /// sets. As the original sent it for loot.
    GiveRewards { from_loot: bool, rewards: Vec<Reward> },
    /// 125, `add_local_research`: a research is under way, `ticks` of its
    /// time already done (`sub_140651D00`, and `sub_1406EC5A0` for a joining
    /// client). `kind` 0 is a technology by its `id`, 1 a component by its
    /// `name`.
    AddLocalResearch { kind: u32, id: u32, name: WireString, ticks: u32 },
    /// 126, `remove_local_research` (`sub_1403D4C30`, serializer
    /// `sub_1401A6D70`): it is no longer under way.
    RemoveLocalResearch { kind: u32, id: u32, name: WireString },
    /// 127, `unlock_research`, the same layout: it is done, and a client
    /// unlocks the components it gives itself (`sub_1406473B0`).
    UnlockResearch { kind: u32, id: u32, name: WireString },
    /// 128, `set_inventory`: every component definition the client may use.
    SetInventory { items: Vec<InventoryItem> },
    /// `set_vehicle_body_motion_state`, 129 up to v1.15.27 and gone since:
    /// a client is told where the bodies are by message 18
    /// ([`crate::motion`]). Kept under a number of its own
    /// ([`OLD_BODY_MOTION`]) for the recordings of the older original and
    /// the comparisons with them; never sent. One entry per body in the
    /// vehicle's own order, then one per ray-cast wheel; `due_tick` the
    /// tick by which the next one is due.
    SetVehicleBodyMotionState { vehicle_id: u32, due_tick: u32, bodies: Vec<BodyMotion> },
    /// 129, `set_dynamic_motion_state`: 131 for objects. From the code alone.
    SetDynamicMotionState { object_id: u32, tick: u32, position: [f64; 3], rotation: [f32; 4] },
    /// 130, `set_dynamic_motion_state_grounded_vehicle`: 129 of an object
    /// grounded on a vehicle (a drill rod a part holds, `sub_1404483E0`),
    /// with that vehicle, its body and the object's place in the body's
    /// frame (serializer `sub_1401562E0`: `+64`, `+68`, `+72..+80`).
    SetDynamicMotionStateGroundedVehicle {
        object_id: u32,
        tick: u32,
        position: [f64; 3],
        rotation: [f32; 4],
        vehicle_id: u32,
        body_id: u32,
        local: [f32; 3],
    },
    /// 131, `set_wildlife_motion_state`: where a fish is at `tick`. The
    /// client ignores one that is not newer than the last it has.
    SetWildlifeMotionState { fish_id: u32, tick: u32, position: [f64; 3], rotation: [f32; 4] },
    /// 132, `update_door_seal_state`: a door object of a body's hull (its
    /// place in the body's list of door objects, `body+4896`) has changed
    /// whether its panel is welded (`D+124`) or apart from its frame
    /// (`D+122`). Built by `sub_1402E9360`, serializer `sub_14014F680`:
    /// `u32 door, u32 vehicle, u32 body (unique_id), bool welded, bool
    /// open`. Applied by the handler at 0x1406A2E65.
    UpdateDoorSealState { door: u32, vehicle_id: u32, body_id: u32, welded: bool, open: bool },
    /// 133, `update_magall_state`: a Mag-All took hold or let go
    /// (`sub_1402F0C90`, serializer `sub_14014F800`): its voxel, vehicle,
    /// body (unique_id), whether it holds (`+40`), then the force it last
    /// read (`(int) comp+520`, `+36`).
    UpdateMagallState { voxel: [i32; 3], vehicle_id: u32, body_id: u32, attached: bool, force: i32 },
    /// 135, `sync_creative_menu_settings`.
    SyncCreativeMenuSettings(CreativeMenuSettings),
    /// 138, `set_ocean_wave_params`: three values, re-sent periodically.
    SetOceanWaveParams { values: [f32; 3] },
    /// 149, `set_vehicle_tooltip`: one vehicle id and a wire string.
    SetVehicleTooltip { vehicle_id: u32, text: WireString },
    /// 164, `set_wildlife_enabled`.
    SetWildlifeEnabled { on: bool },
    /// 169, `update_workbench_inventory`. From the code alone.
    UpdateWorkbenchInventory { qword_10: u64, values: [u32; 5] },
}

impl Event {
    pub fn type_id(&self) -> u32 {
        match self {
            Event::ChatMessage { .. } => 1,
            Event::VoiceMessage { .. } => 2,
            Event::PlayerConnected { .. } => 3,
            Event::PlayerDisconnected { .. } => 4,
            Event::SetNetStats(_) => 5,
            Event::SpawnPlayer { .. } => 6,
            Event::NotifyReadyToSpawn => 9,
            Event::SetSleep { .. } => 10,
            Event::SetPeerTransform { .. } => 11,
            Event::SetAnimationState { .. } => 12,
            Event::SetVehicleHopperLevel { .. } => 29,
            Event::AddVehicle(_) => 43,
            Event::RemoveVehicle { .. } => 44,
            Event::SetInitialVehicleState { .. } => 45,
            Event::DeltaUpdateVehicleState { .. } => 46,
            Event::SyncVehiclePhysics { .. } => 47,
            Event::CreateConnection { .. } => 48,
            Event::DestroyConnection { .. } => 49,
            Event::SetTrainConnectorState { .. } => 50,
            Event::PurchaseFuelFromVehicle { .. } => 54,
            Event::AddMapVehicle { .. } => 55,
            Event::RemoveMapVehicle { .. } => 56,
            Event::UpdateMapVehicle { .. } => 57,
            Event::UpdateMapAddonZone { .. } => 140,
            Event::LoadTreeStates { .. } => 62,
            Event::LoadEnvState { .. } => 65,
            Event::LoadOilSpillStates { .. } => 66,
            Event::InitialiseIslandPositions { .. } => 67,
            Event::InitTile { .. } => 68,
            Event::AddTile { .. } => 69,
            Event::RemoveTile { .. } => 70,
            Event::UpdateTileState { .. } => 71,
            Event::InitialiseMapData { .. } => 72,
            Event::RevealTile { .. } => 73,
            Event::AddObject { .. } => 77,
            Event::RemoveObject { .. } => 79,
            Event::SyncObjectPhysics { .. } => 80,
            Event::SetTimeOfDay { .. } => 87,
            Event::SetGameDate { .. } => 88,
            Event::SetTimeOfDayStepping { .. } => 89,
            Event::SetWeatherParameters { .. } => 90,
            Event::SetWeatherStepping { .. } => 93,
            Event::UseWardrobe { .. } => 96,
            Event::LeaveWardrobe { .. } => 97,
            Event::SetCurrency { .. } => 98,
            Event::RespawnCharacter { .. } => 99,
            Event::KillCharacter { .. } => 100,
            Event::SpawnFish { .. } => 104,
            Event::SyncFish { .. } => 106,
            Event::DespawnFish { .. } => 105,
            Event::SyncMineralDeposit { .. } => 172,
            Event::UpdateDrillRodConstraints { .. } => 175,
            Event::ComponentDrillRodConstraint { .. } => 176,
            Event::RemoveDrillRodData { .. } => 177,
            Event::GenerateFish { .. } => 194,
            Event::CreateRope { .. } => 184,
            Event::SyncRope { .. } => 185,
            Event::DestroyRope { .. } => 186,
            Event::CreateNet { .. } => 187,
            Event::SyncNet { .. } => 188,
            Event::CreateSail { .. } => 191,
            Event::SyncSail { .. } => 192,
            Event::UpdateTransponderLocator { .. } => 134,
            Event::TransponderLocatorPulse { .. } => 37,
            Event::UpdateTree { .. } => 63,
            Event::SyncTreeVelocity { .. } => 173,
            Event::SpawnRogueWave(_) => 110,
            Event::SetUnlockedResearch { .. } => 122,
            Event::AddHudNotification { .. } => 123,
            Event::GiveRewards { .. } => 124,
            Event::AddLocalResearch { .. } => 125,
            Event::RemoveLocalResearch { .. } => 126,
            Event::UnlockResearch { .. } => 127,
            Event::SetInventory { .. } => 128,
            Event::SetVehicleBodyMotionState { .. } => OLD_BODY_MOTION,
            Event::SetDynamicMotionState { .. } => 129,
            Event::SetDynamicMotionStateGroundedVehicle { .. } => 130,
            Event::SetWildlifeMotionState { .. } => 131,
            Event::UpdateDoorSealState { .. } => 132,
            Event::UpdateMagallState { .. } => 133,
            Event::SyncCreativeMenuSettings(_) => 135,
            Event::SetOceanWaveParams { .. } => 138,
            Event::SetVehicleTooltip { .. } => 149,
            Event::SetWildlifeEnabled { .. } => 164,
            Event::UpdateWorkbenchInventory { .. } => 169,
        }
    }

    /// Name of the original class for a type id, without the
    /// `c_server_to_client_event_` prefix; `None` for types not ported.
    pub fn type_name(type_id: u32) -> Option<&'static str> {
        Some(match type_id {
            1 => "chat_message",
            2 => "voice_message",
            3 => "player_connected",
            4 => "player_disconnected",
            5 => "set_net_stats",
            6 => "spawn_player",
            9 => "notify_ready_to_spawn",
            10 => "set_sleep",
            11 => "set_peer_transform",
            12 => "set_animation_state",
            29 => "set_vehicle_hopper_level",
            43 => "add_vehicle",
            37 => "transponder_locator_pulse",
            44 => "remove_vehicle",
            45 => "set_initial_vehicle_state",
            46 => "delta_update_vehicle_state",
            47 => "sync_vehicle_physics",
            48 => "create_connection",
            49 => "destroy_connection",
            50 => "set_train_connector_state",
            54 => "purchase_fuel_from_vehicle",
            55 => "add_map_vehicle",
            56 => "remove_map_vehicle",
            57 => "update_map_vehicle",
            62 => "load_tree_states",
            63 => "update_tree",
            65 => "load_env_state",
            66 => "load_oil_spill_states",
            67 => "initialise_island_positions",
            68 => "init_tile",
            69 => "add_tile",
            70 => "remove_tile",
            71 => "update_tile_state",
            72 => "initialise_map_data",
            73 => "reveal_tile",
            77 => "add_object",
            79 => "remove_object",
            80 => "sync_object_physics",
            87 => "set_time_of_day",
            88 => "set_game_date",
            89 => "set_time_of_day_stepping",
            90 => "set_weather_parameters",
            93 => "set_weather_stepping",
            96 => "use_wardrobe",
            97 => "leave_wardrobe",
            98 => "set_currency",
            99 => "respawn_character",
            100 => "kill_character",
            104 => "spawn_fish",
            105 => "despawn_fish",
            106 => "sync_fish",
            110 => "spawn_rogue_wave",
            122 => "set_unlocked_research",
            123 => "add_hud_notification",
            124 => "give_rewards",
            125 => "add_local_research",
            126 => "remove_local_research",
            127 => "unlock_research",
            128 => "set_inventory",
            OLD_BODY_MOTION => "set_vehicle_body_motion_state",
            129 => "set_dynamic_motion_state",
            130 => "set_dynamic_motion_state_grounded_vehicle",
            131 => "set_wildlife_motion_state",
            132 => "update_door_seal_state",
            133 => "update_magall_state",
            134 => "update_transponder_locator",
            135 => "sync_creative_menu_settings",
            138 => "set_ocean_wave_params",
            140 => "update_map_addon_zone",
            149 => "set_vehicle_tooltip",
            164 => "set_wildlife_enabled",
            169 => "update_workbench_inventory",
            172 => "sync_mineral_deposit",
            173 => "sync_tree_velocity",
            175 => "update_drill_rod_constraints",
            176 => "component_drill_rod_constraint",
            177 => "remove_drill_rod_data",
            184 => "create_rope",
            185 => "sync_rope",
            186 => "destroy_rope",
            187 => "create_net",
            188 => "sync_net",
            191 => "create_sail",
            192 => "sync_sail",
            194 => "generate_fish",
            _ => return None,
        })
    }

    /// Name of the original class, without the `c_server_to_client_event_`
    /// prefix.
    pub fn name(&self) -> &'static str {
        Event::type_name(self.type_id()).expect("every variant has a name")
    }

    fn encode_body(&self, w: &mut Writer) -> Result<(), EncodeError> {
        match self {
            Event::ChatMessage { text, sender } => {
                w.string(text)?;
                w.string(sender)?;
            }
            Event::VoiceMessage { data, str_20, dword_30, peer_id, range, offset, float_48, through_speaker } => {
                w.blob(data)?;
                w.string(str_20)?;
                w.u32(*dword_30);
                w.u32(*peer_id);
                w.f32(*range);
                offset.iter().for_each(|v| w.f32(*v));
                w.f32(*float_48);
                w.bool(*through_speaker);
            }
            Event::PlayerConnected { peer_id, name, flag_28, is_admin, is_auth } => {
                w.u16(*peer_id);
                w.string(name)?;
                w.bool(*flag_28);
                w.bool(*is_admin);
                w.bool(*is_auth);
            }
            Event::PlayerDisconnected { peer_id } | Event::UseWardrobe { peer_id } => w.u16(*peer_id),
            Event::LeaveWardrobe { peer_id, data } => {
                w.u16(*peer_id);
                w.blob(data)?;
            }
            Event::SetNetStats(stats) => stats.encode(w),
            Event::SpawnPlayer { peer_id, object_id, data } => {
                w.u16(*peer_id);
                w.u32(*object_id);
                w.blob(data)?;
            }
            Event::NotifyReadyToSpawn => {}
            Event::SetPeerTransform { peer_id, position, parent_ids } => {
                w.u16(*peer_id);
                w.vec3d(*position);
                parent_ids.iter().for_each(|id| w.u32(*id));
            }
            Event::SetAnimationState { peer_id, word_12, word_14, flags } => {
                w.u16(*peer_id);
                w.u16(*word_12);
                w.u16(*word_14);
                flags.iter().for_each(|f| w.bool(*f));
            }
            Event::SetVehicleHopperLevel { word_10, vehicle_id, body_index, voxel, level, item_kind } => {
                w.u16(*word_10);
                w.u32(*vehicle_id);
                w.u32(*body_index);
                voxel.iter().for_each(|v| w.i32(*v));
                w.f32(*level);
                w.u32(*item_kind);
            }
            Event::SetSleep { on }
            | Event::SetTimeOfDayStepping { on }
            | Event::SetWeatherStepping { on }
            | Event::SetWildlifeEnabled { on } => w.bool(*on),
            Event::AddVehicle(v) => v.encode(w)?,
            Event::LoadTreeStates { data } | Event::LoadOilSpillStates { data } => w.blob(data)?,
            Event::LoadEnvState { blobs } => {
                for b in blobs {
                    w.blob(b)?;
                }
            }
            Event::InitialiseIslandPositions { islands } => write_list(w, islands, |w, i| {
                i.encode(w);
                Ok(())
            })?,
            Event::InitTile { x, y, name, flag } => {
                w.i32(*x);
                w.i32(*y);
                w.string(name)?;
                w.bool(*flag);
            }
            Event::AddTile { x, y, flag } => {
                w.i32(*x);
                w.i32(*y);
                w.bool(*flag);
            }
            Event::RemoveTile { x, y } => {
                w.i32(*x);
                w.i32(*y);
            }
            Event::UpdateTileState { x, y, data } => {
                w.i32(*x);
                w.i32(*y);
                w.blob(data)?;
            }
            Event::InitialiseMapData { tiles, discovered } => {
                write_list(w, tiles, |w, t| t.encode(w))?;
                write_list(w, discovered, |w, [x, y]| {
                    w.i32(*x);
                    w.i32(*y);
                    Ok(())
                })?;
            }
            Event::RevealTile { x, y } => {
                w.i32(*x);
                w.i32(*y);
            }
            Event::AddObject { object_id: id, data }
            | Event::SyncObjectPhysics { object_id: id, data }
            | Event::SetInitialVehicleState { vehicle_id: id, delta: data }
            | Event::DeltaUpdateVehicleState { vehicle_id: id, delta: data }
            | Event::SyncVehiclePhysics { vehicle_id: id, data } => {
                w.u32(*id);
                w.blob(data)?;
            }
            Event::RemoveObject { object_id } | Event::KillCharacter { object_id } | Event::DespawnFish { fish_id: object_id } => {
                w.u32(*object_id)
            }
            Event::SyncMineralDeposit { index, count } => {
                w.u16(*index);
                w.u32(*count);
            }
            Event::UpdateDrillRodConstraints { rod_id, position, rotation } => {
                w.u32(*rod_id);
                w.vec3d(*position);
                w.quat(*rotation);
            }
            Event::ComponentDrillRodConstraint { kind, rod_id, vehicle_id, body_id, voxel, flip } => {
                for v in [*kind, *rod_id, *vehicle_id, *body_id] {
                    w.u32(v);
                }
                for v in voxel {
                    w.i32(*v);
                }
                w.bool(*flip);
            }
            Event::RemoveDrillRodData { record_id } => w.u32(*record_id),
            Event::GenerateFish { peer_id, vehicle_id, body_id, voxel, kind } => {
                w.u16(*peer_id);
                w.u32(*vehicle_id);
                w.u32(*body_id);
                voxel.iter().for_each(|v| w.i32(*v));
                w.u32(*kind);
            }
            Event::CreateRope { vehicle_a, body_a, voxel_a, vehicle_b, body_b, voxel_b, kind, flags } => {
                w.u32(*vehicle_a);
                w.u32(*body_a);
                voxel_a.iter().for_each(|v| w.i32(*v));
                w.u32(*vehicle_b);
                w.u32(*body_b);
                voxel_b.iter().for_each(|v| w.i32(*v));
                w.u32(*kind);
                flags.iter().for_each(|f| w.bool(*f));
            }
            Event::SyncRope { vehicle_a, body_a, voxel_a, vehicle_b, body_b, voxel_b, length } => {
                w.u32(*vehicle_a);
                w.u32(*body_a);
                voxel_a.iter().for_each(|v| w.i32(*v));
                w.u32(*vehicle_b);
                w.u32(*body_b);
                voxel_b.iter().for_each(|v| w.i32(*v));
                w.f32(*length);
            }
            Event::DestroyRope { ends, destroy } => {
                ends.iter().for_each(|c| c.write(w));
                w.bool(*destroy);
            }
            Event::CreateNet { corners } => corners.iter().for_each(|c| c.write(w)),
            Event::CreateSail { corners, color } => {
                corners.iter().for_each(|c| c.write(w));
                w.raw(color);
            }
            Event::SyncNet { corners, lengths } | Event::SyncSail { corners, lengths } => {
                for (corner, length) in corners.iter().zip(lengths) {
                    corner.write(w);
                    w.f32(*length);
                }
            }
            Event::UpdateTransponderLocator { voxel, vehicle_id, body_id } => {
                voxel.iter().for_each(|v| w.i32(*v));
                w.u32(*vehicle_id);
                w.u32(*body_id);
            }
            Event::TransponderLocatorPulse { peer_id } => w.u16(*peer_id),
            Event::UpdateTree { kind, cell, tree, value, flags } => {
                w.u32(*kind);
                cell.iter().for_each(|v| w.i32(*v));
                w.u32(*tree);
                w.u32(*value);
                w.u16(*flags);
            }
            Event::SyncTreeVelocity { number, spin } => {
                w.u32(*number);
                spin.iter().for_each(|v| w.f32(*v));
            }
            Event::CreateConnection { vehicle_a, voxel_a, vehicle_b, voxel_b } => {
                w.u32(*vehicle_a);
                voxel_a.iter().for_each(|v| w.i32(*v));
                w.u32(*vehicle_b);
                voxel_b.iter().for_each(|v| w.i32(*v));
            }
            Event::DestroyConnection { vehicle_id, voxel } => {
                w.u32(*vehicle_id);
                voxel.iter().for_each(|v| w.i32(*v));
            }
            Event::UpdateDoorSealState { door, vehicle_id, body_id, welded, open } => {
                w.u32(*door);
                w.u32(*vehicle_id);
                w.u32(*body_id);
                w.bool(*welded);
                w.bool(*open);
            }
            Event::UpdateMagallState { voxel, vehicle_id, body_id, attached, force } => {
                voxel.iter().for_each(|v| w.i32(*v));
                w.u32(*vehicle_id);
                w.u32(*body_id);
                w.bool(*attached);
                w.i32(*force);
            }
            Event::SetTrainConnectorState { vehicle_id, voxel, position, axis, attached } => {
                w.u32(*vehicle_id);
                voxel.iter().for_each(|v| w.i32(*v));
                w.vec3d(*position);
                w.vec3f(*axis);
                w.bool(*attached);
            }
            Event::RemoveVehicle { vehicle_id } | Event::RemoveMapVehicle { vehicle_id } => w.u32(*vehicle_id),
            Event::AddMapVehicle { vehicle_id, position, rotation, code, is_editable, map_name, author } => {
                w.u32(*vehicle_id);
                w.vec3d(*position);
                rotation.iter().for_each(|v| w.f32(*v));
                w.u8(*code);
                w.bool(*is_editable);
                w.string(map_name)?;
                w.string(author)?;
            }
            Event::UpdateMapVehicle { vehicle_id, position, rotation } => {
                w.u32(*vehicle_id);
                w.vec3f(*position);
                rotation.iter().for_each(|v| w.f32(*v));
            }
            Event::UpdateMapAddonZone { position, name, zone, kind } => {
                w.vec3d(*position);
                w.string(name)?;
                w.u32(*zone);
                w.u32(*kind);
            }
            Event::RespawnCharacter { peer_id, position } => {
                w.u16(*peer_id);
                w.vec3d(*position);
            }
            Event::SetTimeOfDay { value } => w.u32(*value),
            Event::SetGameDate { dword_10, dword_14, dword_18 } => {
                w.u32(*dword_10);
                w.u32(*dword_14);
                w.u32(*dword_18);
            }
            Event::SetWeatherParameters { values } => values.iter().for_each(|v| w.f32(*v)),
            Event::SetCurrency { dword_10, dword_14 } => {
                w.u32(*dword_10);
                w.u32(*dword_14);
            }
            Event::SpawnFish { dword_10, dword_14, position, direction, float_3c } => {
                w.u32(*dword_10);
                w.u32(*dword_14);
                w.vec3d(*position);
                w.vec3f(*direction);
                w.f32(*float_3c);
            }
            Event::SyncFish { fish_id, state, float_18, float_1c, heading, timers } => {
                w.u32(*fish_id);
                w.u32(*state);
                w.f32(*float_18);
                w.f32(*float_1c);
                w.vec3f(*heading);
                timers.iter().for_each(|t| w.u16(*t));
            }
            Event::SpawnRogueWave(wave) => wave.encode(w),
            Event::SetVehicleBodyMotionState { vehicle_id, due_tick, bodies } => {
                w.u32(*vehicle_id);
                w.u32(*due_tick);
                write_list(w, bodies, |w, body| {
                    body.encode(w);
                    Ok(())
                })?;
            }
            Event::SetDynamicMotionState { object_id: id, tick, position, rotation }
            | Event::SetWildlifeMotionState { fish_id: id, tick, position, rotation } => {
                w.u32(*id);
                w.u32(*tick);
                w.vec3d(*position);
                w.quat(*rotation);
            }
            Event::SetDynamicMotionStateGroundedVehicle {
                object_id,
                tick,
                position,
                rotation,
                vehicle_id,
                body_id,
                local,
            } => {
                w.u32(*object_id);
                w.u32(*tick);
                w.vec3d(*position);
                w.quat(*rotation);
                w.u32(*vehicle_id);
                w.u32(*body_id);
                w.vec3f(*local);
            }
            Event::SetUnlockedResearch { ids } => write_list(w, ids, |w, id| {
                w.u32(*id);
                Ok(())
            })?,
            Event::AddHudNotification { title, text, kind } => {
                w.string(title)?;
                w.string(text)?;
                w.u32(*kind);
            }
            Event::PurchaseFuelFromVehicle { vehicle_id, body_index, compartment, amount, price, fluid, position } => {
                w.u32(*vehicle_id);
                w.u32(*body_index);
                w.u32(*compartment);
                w.f32(*amount);
                w.i32(*price);
                w.u32(*fluid);
                w.vec3d(*position);
            }
            Event::GiveRewards { from_loot, rewards } => {
                w.bool(*from_loot);
                write_list(w, rewards, |w, reward| {
                    w.string(&reward.name)?;
                    w.u32(reward.amount);
                    w.u32(reward.kind);
                    Ok(())
                })?;
            }
            Event::AddLocalResearch { kind, id, name, ticks } => {
                w.u32(*kind);
                w.u32(*id);
                w.string(name)?;
                w.u32(*ticks);
            }
            Event::RemoveLocalResearch { kind, id, name } | Event::UnlockResearch { kind, id, name } => {
                w.u32(*kind);
                w.u32(*id);
                w.string(name)?;
            }
            Event::SetInventory { items } => write_list(w, items, |w, item| {
                w.string(&item.name)?;
                w.bool(item.flag);
                Ok(())
            })?,
            Event::SyncCreativeMenuSettings(settings) => settings.to_wire().iter().for_each(|b| w.bool(*b)),
            Event::SetOceanWaveParams { values } => values.iter().for_each(|v| w.f32(*v)),
            Event::SetVehicleTooltip { vehicle_id, text } => {
                w.u32(*vehicle_id);
                w.string(text)?;
            },
            Event::UpdateWorkbenchInventory { qword_10, values } => {
                w.u64(*qword_10);
                values.iter().for_each(|v| w.u32(*v));
            }
        }
        Ok(())
    }

    /// Serializes the event into a pool item for `s2c_update`.
    pub fn to_item(&self) -> Result<PoolItem, EncodeError> {
        let mut w = Writer::new();
        self.encode_body(&mut w)?;
        Ok(PoolItem { type_id: self.type_id(), body: w.into_bytes() })
    }

    /// Reads one event body. `None` for a type that is not ported. Like the
    /// original, a body that is cut short leaves the missing fields at their
    /// defaults; the reader's `truncated` flag tells.
    pub fn decode_body(type_id: u32, r: &mut Reader) -> Option<Event> {
        let on = |r: &mut Reader| r.bool().unwrap_or(false);
        Some(match type_id {
            1 => Event::ChatMessage { text: r.string(), sender: r.string() },
            2 => Event::VoiceMessage {
                data: r.blob(),
                str_20: r.string(),
                dword_30: r.u32().unwrap_or(0),
                peer_id: r.u32().unwrap_or(0),
                range: r.f32().unwrap_or(0.0),
                offset: r.vec3f().unwrap_or([0.0; 3]),
                float_48: r.f32().unwrap_or(0.0),
                through_speaker: on(r),
            },
            3 => Event::PlayerConnected {
                peer_id: r.u16().unwrap_or(0),
                name: r.string(),
                flag_28: on(r),
                is_admin: on(r),
                is_auth: on(r),
            },
            4 => Event::PlayerDisconnected { peer_id: r.u16().unwrap_or(0) },
            5 => Event::SetNetStats(NetStats::decode(r)),
            6 => Event::SpawnPlayer {
                peer_id: r.u16().unwrap_or(0),
                object_id: r.u32().unwrap_or(0),
                data: r.blob(),
            },
            9 => Event::NotifyReadyToSpawn,
            10 => Event::SetSleep { on: on(r) },
            11 => Event::SetPeerTransform {
                peer_id: r.u16().unwrap_or(0),
                position: r.vec3d().unwrap_or_default(),
                parent_ids: std::array::from_fn(|_| r.u32().unwrap_or(0)),
            },
            12 => Event::SetAnimationState {
                peer_id: r.u16().unwrap_or(0),
                word_12: r.u16().unwrap_or(0),
                word_14: r.u16().unwrap_or(0),
                flags: std::array::from_fn(|_| on(r)),
            },
            29 => Event::SetVehicleHopperLevel {
                word_10: r.u16().unwrap_or(0),
                vehicle_id: r.u32().unwrap_or(0),
                body_index: r.u32().unwrap_or(0),
                voxel: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                level: r.f32().unwrap_or(0.0),
                item_kind: r.u32().unwrap_or(0),
            },
            43 => Event::AddVehicle(AddVehicle::decode(r)),
            44 => Event::RemoveVehicle { vehicle_id: r.u32().unwrap_or(0) },
            45 => Event::SetInitialVehicleState { vehicle_id: r.u32().unwrap_or(0), delta: r.blob() },
            46 => Event::DeltaUpdateVehicleState { vehicle_id: r.u32().unwrap_or(0), delta: r.blob() },
            47 => Event::SyncVehiclePhysics { vehicle_id: r.u32().unwrap_or(0), data: r.blob() },
            48 => Event::CreateConnection {
                vehicle_a: r.u32().unwrap_or(0),
                voxel_a: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                vehicle_b: r.u32().unwrap_or(0),
                voxel_b: std::array::from_fn(|_| r.i32().unwrap_or(0)),
            },
            49 => Event::DestroyConnection { vehicle_id: r.u32().unwrap_or(0), voxel: std::array::from_fn(|_| r.i32().unwrap_or(0)) },
            132 => Event::UpdateDoorSealState {
                door: r.u32().unwrap_or(0),
                vehicle_id: r.u32().unwrap_or(0),
                body_id: r.u32().unwrap_or(0),
                welded: r.bool().unwrap_or(false),
                open: r.bool().unwrap_or(false),
            },
            133 => Event::UpdateMagallState {
                voxel: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                vehicle_id: r.u32().unwrap_or(0),
                body_id: r.u32().unwrap_or(0),
                attached: r.bool().unwrap_or(false),
                force: r.i32().unwrap_or(0),
            },
            50 => Event::SetTrainConnectorState {
                vehicle_id: r.u32().unwrap_or(0),
                voxel: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                position: r.vec3d().unwrap_or_default(),
                axis: r.vec3f().unwrap_or_default(),
                attached: r.bool().unwrap_or(false),
            },
            54 => Event::PurchaseFuelFromVehicle {
                vehicle_id: r.u32().unwrap_or(0),
                body_index: r.u32().unwrap_or(0),
                compartment: r.u32().unwrap_or(0),
                amount: r.f32().unwrap_or(0.0),
                price: r.i32().unwrap_or(0),
                fluid: r.u32().unwrap_or(0),
                position: r.vec3d().unwrap_or_default(),
            },
            55 => Event::AddMapVehicle {
                vehicle_id: r.u32().unwrap_or(0),
                position: r.vec3d().unwrap_or_default(),
                rotation: std::array::from_fn(|_| r.f32().unwrap_or(0.0)),
                code: r.u8().unwrap_or(0),
                is_editable: r.bool().unwrap_or(false),
                map_name: r.string(),
                author: r.string(),
            },
            56 => Event::RemoveMapVehicle { vehicle_id: r.u32().unwrap_or(0) },
            57 => Event::UpdateMapVehicle {
                vehicle_id: r.u32().unwrap_or(0),
                position: r.vec3f().unwrap_or_default(),
                rotation: std::array::from_fn(|_| r.f32().unwrap_or(0.0)),
            },
            62 => Event::LoadTreeStates { data: r.blob() },
            65 => Event::LoadEnvState { blobs: std::array::from_fn(|_| r.blob()) },
            66 => Event::LoadOilSpillStates { data: r.blob() },
            67 => Event::InitialiseIslandPositions { islands: read_list(r, IslandPosition::decode) },
            68 => Event::InitTile {
                x: r.i32().unwrap_or(0),
                y: r.i32().unwrap_or(0),
                name: r.string(),
                flag: on(r),
            },
            69 => Event::AddTile { x: r.i32().unwrap_or(0), y: r.i32().unwrap_or(0), flag: on(r) },
            70 => Event::RemoveTile { x: r.i32().unwrap_or(0), y: r.i32().unwrap_or(0) },
            71 => Event::UpdateTileState { x: r.i32().unwrap_or(0), y: r.i32().unwrap_or(0), data: r.blob() },
            72 => Event::InitialiseMapData {
                tiles: read_list(r, MapTile::decode),
                discovered: read_list(r, |r| r.i32_pair().unwrap_or_default()),
            },
            73 => Event::RevealTile { x: r.i32().unwrap_or(0), y: r.i32().unwrap_or(0) },
            77 => Event::AddObject { object_id: r.u32().unwrap_or(0), data: r.blob() },
            79 => Event::RemoveObject { object_id: r.u32().unwrap_or(0) },
            80 => Event::SyncObjectPhysics { object_id: r.u32().unwrap_or(0), data: r.blob() },
            87 => Event::SetTimeOfDay { value: r.u32().unwrap_or(0) },
            88 => Event::SetGameDate {
                dword_10: r.u32().unwrap_or(0),
                dword_14: r.u32().unwrap_or(0),
                dword_18: r.u32().unwrap_or(0),
            },
            89 => Event::SetTimeOfDayStepping { on: on(r) },
            90 => Event::SetWeatherParameters { values: std::array::from_fn(|_| r.f32().unwrap_or(0.0)) },
            93 => Event::SetWeatherStepping { on: on(r) },
            96 => Event::UseWardrobe { peer_id: r.u16().unwrap_or(0) },
            97 => Event::LeaveWardrobe { peer_id: r.u16().unwrap_or(0), data: r.blob() },
            98 => Event::SetCurrency { dword_10: r.u32().unwrap_or(0), dword_14: r.u32().unwrap_or(0) },
            99 => Event::RespawnCharacter {
                peer_id: r.u16().unwrap_or(0),
                position: r.vec3d().unwrap_or_default(),
            },
            100 => Event::KillCharacter { object_id: r.u32().unwrap_or(0) },
            105 => Event::DespawnFish { fish_id: r.u32().unwrap_or(0) },
            140 => Event::UpdateMapAddonZone {
                position: r.vec3d().unwrap_or_default(),
                name: r.string(),
                zone: r.u32().unwrap_or(0),
                kind: r.u32().unwrap_or(0),
            },
            172 => Event::SyncMineralDeposit { index: r.u16().unwrap_or(0), count: r.u32().unwrap_or(0) },
            175 => Event::UpdateDrillRodConstraints {
                rod_id: r.u32().unwrap_or(0),
                position: r.vec3d().unwrap_or_default(),
                rotation: r.quat().unwrap_or_default(),
            },
            176 => Event::ComponentDrillRodConstraint {
                kind: r.u32().unwrap_or(0),
                rod_id: r.u32().unwrap_or(0),
                vehicle_id: r.u32().unwrap_or(0),
                body_id: r.u32().unwrap_or(0),
                voxel: [r.i32().unwrap_or(0), r.i32().unwrap_or(0), r.i32().unwrap_or(0)],
                flip: r.bool().unwrap_or(false),
            },
            177 => Event::RemoveDrillRodData { record_id: r.u32().unwrap_or(0) },
            184 => Event::CreateRope {
                vehicle_a: r.u32().unwrap_or(0),
                body_a: r.u32().unwrap_or(0),
                voxel_a: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                vehicle_b: r.u32().unwrap_or(0),
                body_b: r.u32().unwrap_or(0),
                voxel_b: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                kind: r.u32().unwrap_or(0),
                flags: std::array::from_fn(|_| r.bool().unwrap_or(false)),
            },
            185 => Event::SyncRope {
                vehicle_a: r.u32().unwrap_or(0),
                body_a: r.u32().unwrap_or(0),
                voxel_a: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                vehicle_b: r.u32().unwrap_or(0),
                body_b: r.u32().unwrap_or(0),
                voxel_b: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                length: r.f32().unwrap_or(0.0),
            },
            134 => Event::UpdateTransponderLocator {
                voxel: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                vehicle_id: r.u32().unwrap_or(0),
                body_id: r.u32().unwrap_or(0),
            },
            37 => Event::TransponderLocatorPulse { peer_id: r.u16().unwrap_or(0) },
            63 => Event::UpdateTree {
                kind: r.u32().unwrap_or(0),
                cell: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                tree: r.u32().unwrap_or(0),
                value: r.u32().unwrap_or(0),
                flags: r.u16().unwrap_or(0),
            },
            173 => Event::SyncTreeVelocity { number: r.u32().unwrap_or(0), spin: std::array::from_fn(|_| r.f32().unwrap_or(0.0)) },
            186 => Event::DestroyRope {
                ends: std::array::from_fn(|_| Corner::read(r).unwrap_or_default()),
                destroy: r.bool().unwrap_or(false),
            },
            187 => Event::CreateNet { corners: Corner::four(r) },
            191 => Event::CreateSail { corners: Corner::four(r), color: r.bytes().unwrap_or([0xFF; 4]) },
            188 | 192 => {
                let (mut corners, mut lengths) = ([Corner::default(); 4], [0.0; 4]);
                for (corner, length) in corners.iter_mut().zip(&mut lengths) {
                    (*corner, *length) = (Corner::read(r).unwrap_or_default(), r.f32().unwrap_or(0.0));
                }
                if type_id == 188 {
                    Event::SyncNet { corners, lengths }
                } else {
                    Event::SyncSail { corners, lengths }
                }
            }
            194 => Event::GenerateFish {
                peer_id: r.u16().unwrap_or(0),
                vehicle_id: r.u32().unwrap_or(0),
                body_id: r.u32().unwrap_or(0),
                voxel: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                kind: r.u32().unwrap_or(0),
            },
            104 => Event::SpawnFish {
                dword_10: r.u32().unwrap_or(0),
                dword_14: r.u32().unwrap_or(0),
                position: r.vec3d().unwrap_or_default(),
                direction: r.vec3f().unwrap_or_default(),
                float_3c: r.f32().unwrap_or(0.0),
            },
            106 => Event::SyncFish {
                fish_id: r.u32().unwrap_or(0),
                state: r.u32().unwrap_or(0),
                float_18: r.f32().unwrap_or(0.0),
                float_1c: r.f32().unwrap_or(0.0),
                heading: r.vec3f().unwrap_or_default(),
                timers: std::array::from_fn(|_| r.u16().unwrap_or(0)),
            },
            110 => Event::SpawnRogueWave(RogueWave::decode(r)),
            122 => Event::SetUnlockedResearch { ids: read_list(r, |r| r.u32().unwrap_or(0)) },
            123 => Event::AddHudNotification { title: r.string(), text: r.string(), kind: r.u32().unwrap_or(0) },
            124 => Event::GiveRewards {
                from_loot: r.bool().unwrap_or(false),
                rewards: read_list(r, |r| Reward { name: r.string(), amount: r.u32().unwrap_or(0), kind: r.u32().unwrap_or(0) }),
            },
            125 => Event::AddLocalResearch {
                kind: r.u32().unwrap_or(0),
                id: r.u32().unwrap_or(0),
                name: r.string(),
                ticks: r.u32().unwrap_or(0),
            },
            126 => Event::RemoveLocalResearch { kind: r.u32().unwrap_or(0), id: r.u32().unwrap_or(0), name: r.string() },
            127 => Event::UnlockResearch { kind: r.u32().unwrap_or(0), id: r.u32().unwrap_or(0), name: r.string() },
            128 => Event::SetInventory {
                items: read_list(r, |r| InventoryItem { name: r.string(), flag: r.bool().unwrap_or(false) }),
            },
            OLD_BODY_MOTION => Event::SetVehicleBodyMotionState {
                vehicle_id: r.u32().unwrap_or(0),
                due_tick: r.u32().unwrap_or(0),
                bodies: read_list(r, BodyMotion::decode),
            },
            129 => Event::SetDynamicMotionState {
                object_id: r.u32().unwrap_or(0),
                tick: r.u32().unwrap_or(0),
                position: r.vec3d().unwrap_or_default(),
                rotation: r.quat().unwrap_or_default(),
            },
            130 => Event::SetDynamicMotionStateGroundedVehicle {
                object_id: r.u32().unwrap_or(0),
                tick: r.u32().unwrap_or(0),
                position: r.vec3d().unwrap_or_default(),
                rotation: r.quat().unwrap_or_default(),
                vehicle_id: r.u32().unwrap_or(0),
                body_id: r.u32().unwrap_or(0),
                local: r.vec3f().unwrap_or_default(),
            },
            131 => Event::SetWildlifeMotionState {
                fish_id: r.u32().unwrap_or(0),
                tick: r.u32().unwrap_or(0),
                position: r.vec3d().unwrap_or_default(),
                rotation: r.quat().unwrap_or_default(),
            },
            135 => Event::SyncCreativeMenuSettings(CreativeMenuSettings::from_wire(std::array::from_fn(|_| on(r)))),
            138 => Event::SetOceanWaveParams { values: std::array::from_fn(|_| r.f32().unwrap_or(0.0)) },
            149 => Event::SetVehicleTooltip { vehicle_id: r.u32().unwrap_or(0), text: r.string() },
            164 => Event::SetWildlifeEnabled { on: on(r) },
            169 => Event::UpdateWorkbenchInventory {
                qword_10: r.u64().unwrap_or(0),
                values: std::array::from_fn(|_| r.u32().unwrap_or(0)),
            },
            _ => return None,
        })
    }

    /// Splits the body of an event pool into events, as far as the types are
    /// known. Returns the events and whether everything was decoded.
    pub fn decode_pool(count: u32, bytes: &[u8]) -> (Vec<Event>, bool) {
        let mut r = Reader::new(bytes);
        let mut events = Vec::new();
        for _ in 0..count {
            let Some(type_id) = r.u32() else { return (events, false) };
            match Event::decode_body(type_id, &mut r) {
                Some(e) => events.push(e),
                None => return (events, false),
            }
        }
        let complete = !r.truncated() && r.remaining() == 0;
        (events, complete)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        let s: String = s.chars().filter(|c| !c.is_whitespace()).collect();
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    /// Decodes `body` as `type_id`, checks it is `expected`, used every byte
    /// and encodes back to the same bytes.
    fn check(type_id: u32, body: &[u8], expected: Event) {
        let mut r = Reader::new(body);
        let event = Event::decode_body(type_id, &mut r).expect("ported type");
        assert!(!r.truncated() && r.remaining() == 0, "{}: body not consumed exactly", event.name());
        assert_eq!(event, expected);
        let item = event.to_item().unwrap();
        assert_eq!((item.type_id, &item.body[..]), (type_id, body), "{}", event.name());
    }

    #[test]
    fn idle_rogue_wave_as_recorded() {
        let body = hex("00000000 00000000 00000000 02000000 00000000 0000803f 00000000 00000000");
        check(110, &body, Event::SpawnRogueWave(RogueWave::IDLE));
    }

    #[test]
    fn tiles_around_the_player_as_recorded() {
        check(73, &hex("feffffff feffffff"), Event::RevealTile { x: -2, y: -2 });
        check(69, &hex("feffffff feffffff 00"), Event::AddTile { x: -2, y: -2, flag: false });
        check(70, &hex("feffffff 03000000"), Event::RemoveTile { x: -2, y: 3 });
        // The state of a tile nothing has happened to: an empty block.
        check(71, &hex("feffffff ffffffff 00000000"), Event::UpdateTileState { x: -2, y: -1, data: vec![] });
        check(71, &hex("00000000 ffffffff 02000000 0026"), Event::UpdateTileState { x: 0, y: -1, data: vec![0, 0x26] });
        let mut body = hex("00000000 00000000 1700");
        body.extend_from_slice(b"data/tiles/island12.xml");
        body.push(1);
        check(68, &body, Event::InitTile { x: 0, y: 0, name: b"data/tiles/island12.xml".to_vec(), flag: true });
    }

    #[test]
    fn join_notification_as_recorded() {
        let mut body = hex("0600");
        body.extend_from_slice(b"Joined");
        body.extend_from_slice(&hex("1d00"));
        body.extend_from_slice(b"There are 1 players connected");
        body.extend_from_slice(&hex("07000000"));
        assert_eq!(body.len(), 43);
        check(
            123,
            &body,
            Event::AddHudNotification {
                title: b"Joined".to_vec(),
                text: b"There are 1 players connected".to_vec(),
                kind: 7,
            },
        );
    }

    #[test]
    fn creative_menu_settings_as_recorded() {
        let body = hex("01 00 00 00 00 00 00 00 00 00 00 01 01 01 01 01 01 01 01 00 00 01 01 01 00 00 01 01 01 00 00 00 00");
        let mut r = Reader::new(&body);
        let Some(Event::SyncCreativeMenuSettings(s)) = Event::decode_body(135, &mut r) else { panic!() };
        // The recorded server ran with these on in its config...
        assert!(s.host_lock && s.engine_overheating && s.ceasefire && s.infinite_ammo);
        assert!(s.third_person && s.third_person_vehicle && s.fast_travel && s.teleport_vehicle);
        assert!(s.vehicle_spawning && s.photo_mode && s.respawning && s.show_name_plates);
        // ...and these off.
        assert!(!s.vehicle_damage && !s.infinite_money && !s.no_clip && !s.creative_menu && !s.override_weather);
        check(135, &body, Event::SyncCreativeMenuSettings(s));
    }

    #[test]
    fn one_byte_and_fixed_size_events() {
        check(93, &[1], Event::SetWeatherStepping { on: true });
        check(89, &[1], Event::SetTimeOfDayStepping { on: true });
        check(164, &[1], Event::SetWildlifeEnabled { on: true });
        check(10, &[0], Event::SetSleep { on: false });
        check(90, &[0; 16], Event::SetWeatherParameters { values: [0.0; 4] });
        check(122, &[0, 0], Event::SetUnlockedResearch { ids: vec![] });
        check(122, &hex("0200 07000000 09000000"), Event::SetUnlockedResearch { ids: vec![7, 9] });
        // As the original sent them: a research that a save had under way,
        // and its end 801 ticks later.
        check(125, &hex("00000000 05000000 0000 01bc0200"), Event::AddLocalResearch { kind: 0, id: 5, name: vec![], ticks: 179_201 });
        check(126, &hex("00000000 05000000 0000"), Event::RemoveLocalResearch { kind: 0, id: 5, name: vec![] });
        check(127, &hex("00000000 05000000 0000"), Event::UnlockResearch { kind: 0, id: 5, name: vec![] });
        check(
            138,
            &hex("0000803f 000000c0 0000003f"),
            Event::SetOceanWaveParams { values: [1.0, -2.0, 0.5] },
        );
        check(
            169,
            &hex("0102030405060708 01000000 02000000 03000000 04000000 05000000"),
            Event::UpdateWorkbenchInventory { qword_10: 0x0807060504030201, values: [1, 2, 3, 4, 5] },
        );
        check(98, &hex("204e0000 05000000"), Event::SetCurrency { dword_10: 20000, dword_14: 5 });
        // sub_1401A6160: four u32, the amount, the price, then where.
        check(
            54,
            &hex(concat!("05000000", "01000000", "02000000", "cdccccbd", "ffffffff", "01000000", "000000000000f03f", "0000000000000040", "00000000000008c0")),
            Event::PurchaseFuelFromVehicle { vehicle_id: 5, body_index: 1, compartment: 2, amount: -0.1, price: -1, fluid: 1, position: [1.0, 2.0, -3.0] },
        );
        // sub_140763950: the name, the amount, then the kind.
        check(
            124,
            &hex(concat!("01", "0200", "0000", "06000000", "02000000", "0000", "b80b0000", "01000000")),
            Event::GiveRewards {
                from_loot: true,
                rewards: vec![
                    Reward { name: vec![], amount: 6, kind: Reward::RESEARCH },
                    Reward { name: vec![], amount: 3000, kind: Reward::MONEY },
                ],
            },
        );
        check(4, &hex("0200"), Event::PlayerDisconnected { peer_id: 2 });
        check(96, &hex("0200"), Event::UseWardrobe { peer_id: 2 });
        check(100, &hex("3d0c0000"), Event::KillCharacter { object_id: 3133 });
        check(105, &hex("07000000"), Event::DespawnFish { fish_id: 7 });
        check(172, &hex("030062000000"), Event::SyncMineralDeposit { index: 3, count: 98 });
        check(177, &hex("09000000"), Event::RemoveDrillRodData { record_id: 9 });
        check(
            176,
            &hex(concat!("01000000", "09000000", "05000000", "02000000", "ffffffff", "00000000", "03000000", "01")),
            Event::ComponentDrillRodConstraint { kind: 1, rod_id: 9, vehicle_id: 5, body_id: 2, voxel: [-1, 0, 3], flip: true },
        );
        check(
            194,
            &hex(concat!("0200", "05000000", "01000000", "ffffffff", "02000000", "03000000", "30000000")),
            Event::GenerateFish { peer_id: 2, vehicle_id: 5, body_id: 1, voxel: [-1, 2, 3], kind: 48 },
        );
        // sub_140158550: ten u32, the type, then four bools; 48 bytes.
        check(
            184,
            &hex(concat!(
                "87000000", "3a0d0000", "17000000", "02000000", "04000000",
                "89000000", "350d0000", "11000000", "02000000", "06000000",
                "00000000", "00", "01", "00", "00"
            )),
            Event::CreateRope {
                vehicle_a: 135,
                body_a: 3386,
                voxel_a: [23, 2, 4],
                vehicle_b: 137,
                body_b: 3381,
                voxel_b: [17, 2, 6],
                kind: 0,
                flags: [false, true, false, false],
            },
        );
        // sub_140158320: ten u32 and the length; 44 bytes.
        check(
            185,
            &hex(concat!(
                "87000000", "3a0d0000", "17000000", "02000000", "04000000",
                "89000000", "350d0000", "11000000", "02000000", "06000000",
                "0000c03f"
            )),
            Event::SyncRope { vehicle_a: 135, body_a: 3386, voxel_a: [23, 2, 4], vehicle_b: 137, body_b: 3381, voxel_b: [17, 2, 6], length: 1.5 },
        );
        // Not recorded: the words in the order of the serializers.
        let corner = |k: u32| Corner { vehicle: 135, body: k, voxel: [k as i32, 2, -1] };
        let corners = [corner(1), corner(2), corner(3), corner(4)];
        let one = |k: u32| format!("87000000{k:02x}000000{k:02x}00000002000000ffffffff");
        let four: String = (1..=4).map(one).collect();
        let four_and_lengths: String = (1..=4).map(|k| one(k) + "0000c03f").collect();
        check(186, &hex(&(one(1) + &one(2) + "01")), Event::DestroyRope { ends: [corner(1), corner(2)], destroy: true });
        check(187, &hex(&four), Event::CreateNet { corners });
        check(188, &hex(&four_and_lengths), Event::SyncNet { corners, lengths: [1.5; 4] });
        check(191, &hex(&(four.clone() + "a04000ff")), Event::CreateSail { corners, color: [0xA0, 0x40, 0, 0xFF] });
        check(192, &hex(&four_and_lengths), Event::SyncSail { corners, lengths: [1.5; 4] });
        check(134, &hex("fdffffff02000000040000008700000003000000"), Event::UpdateTransponderLocator { voxel: [-3, 2, 4], vehicle_id: 135, body_id: 3 });
        check(37, &hex("0200"), Event::TransponderLocatorPulse { peer_id: 2 });
        check(63, &hex("00000000daffffff0400000007000000020000000000"), Event::UpdateTree { kind: 0, cell: [-38, 4], tree: 7, value: 2, flags: 0 });
        check(173, &hex("020000000000803f00000000000000bf"), Event::SyncTreeVelocity { number: 2, spin: [1.0, 0.0, -0.5] });
        // A vehicle nothing has happened to, as recorded: one run of 446
        // unchanged bytes. First in answer to get_vehicle_state, later as
        // the periodic update.
        let unchanged = hex("00 be010000");
        check(
            45,
            &hex("01000000 05000000 00be010000"),
            Event::SetInitialVehicleState { vehicle_id: 1, delta: unchanged.clone() },
        );
        check(
            46,
            &hex("06000000 05000000 00be010000"),
            Event::DeltaUpdateVehicleState { vehicle_id: 6, delta: unchanged },
        );
        check(
            47,
            &hex("01000000 06000000 00010000 7801"),
            Event::SyncVehiclePhysics { vehicle_id: 1, data: hex("00010000 7801") },
        );
        check(
            99,
            &hex("0200 000000000000f03f 0000000000000040 00000000000008c0"),
            Event::RespawnCharacter { peer_id: 2, position: [1.0, 2.0, -3.0] },
        );
        check(97, &hex("0200 03000000 010203"), Event::LeaveWardrobe { peer_id: 2, data: vec![1, 2, 3] });
        // Peer first, then the position, then what it is relative to.
        check(
            11,
            &hex("0200 000000000000f03f 0000000000000040 00000000000008c0 07000000 01000000"),
            Event::SetPeerTransform { peer_id: 2, position: [1.0, 2.0, -3.0], parent_ids: [7, 1] },
        );
        check(
            12,
            &hex("0200 0300 0400 01 00 00 01"),
            Event::SetAnimationState { peer_id: 2, word_12: 3, word_14: 4, flags: [true, false, false, true] },
        );
        check(79, &hex("3d0c0000"), Event::RemoveObject { object_id: 3133 });
        check(44, &hex("09000000"), Event::RemoveVehicle { vehicle_id: 9 });
        // `joints.md`, 4.5: 32 and 16 bytes.
        check(
            48,
            &hex("07000000 feffffff 0c000000 00000000 07000000 fcffffff 0c000000 00000000"),
            Event::CreateConnection { vehicle_a: 7, voxel_a: [-2, 12, 0], vehicle_b: 7, voxel_b: [-4, 12, 0] },
        );
        check(49, &hex("07000000 feffffff 0c000000 00000000"), Event::DestroyConnection { vehicle_id: 7, voxel: [-2, 12, 0] });
        // From the serializers alone: `sub_14014F680` (14 bytes) and
        // `sub_14014F800` (25 bytes, the bool before the int).
        check(132, &hex("03000000 07000000 02000000 01 00"), Event::UpdateDoorSealState { door: 3, vehicle_id: 7, body_id: 2, welded: true, open: false });
        check(
            133,
            &hex("feffffff 0c000000 00000000 07000000 02000000 01 2c010000"),
            Event::UpdateMagallState { voxel: [-2, 12, 0], vehicle_id: 7, body_id: 2, attached: true, force: 300 },
        );
        // 4 + 12 + 24 + 12 + 1 = 53 bytes, in sub_140152EF0's order.
        check(
            50,
            &hex("07000000 00000000 faffffff acffffff 0000000000408fc0 0000000000002e40 0000000000c08240 0000803f 00000000 00000000 01"),
            Event::SetTrainConnectorState { vehicle_id: 7, voxel: [0, -6, -84], position: [-1000.0, 15.0, 600.0], axis: [1.0, 0.0, 0.0], attached: true },
        );
    }

    #[test]
    fn island_positions_are_twenty_bytes_each() {
        // (0, 0, 0.0, 0.0, -6.0) and (-21, -3, -84.0, -12.0, -6.0), as recorded.
        let body = hex(
            "0200
             00000000 00000000 00000000 00000000 0000c0c0
             ebffffff fdffffff 0000a8c2 000040c1 0000c0c0",
        );
        check(
            67,
            &body,
            Event::InitialiseIslandPositions {
                islands: vec![
                    IslandPosition { x: 0, y: 0, map_x: 0.0, map_y: 0.0, float_10: -6.0 },
                    IslandPosition { x: -21, y: -3, map_x: -84.0, map_y: -12.0, float_10: -6.0 },
                ],
            },
        );
    }

    #[test]
    fn map_data_keeps_the_flag_and_price_between_the_lists() {
        use crate::world::{MapLabel, MapTileItem};
        let tile = MapTile {
            name: b"data/tiles/island12.xml".to_vec(),
            qword_10: 0,
            world: 0,
            x: 0,
            y: 0,
            points_28: vec![[1.0, 2.0, 3.0]],
            points_40: vec![[1.0, 2.0, 3.0]],
            flag_88: true,
            dword_8c: 10000,
            labels: vec![MapLabel { position: [8.0, 32.5, 11.0], text: b"Coastguard Outpost Beginner".to_vec(), kind: 11 }],
            items_70: vec![MapTileItem { position: [0.0; 3], dword_28: 4, flag_2c: true, float_30: 0.5 }],
        };
        let sea = MapTile { x: -21, y: -3, ..MapTile::default() };
        let event = Event::InitialiseMapData { tiles: vec![tile, sea], discovered: vec![[0, 0], [-1, 2]] };
        let item = event.to_item().unwrap();
        // The second, empty tile: empty name, u64, world, x, y, two empty
        // lists, flag, price, two empty lists.
        let empty_tile = hex("0000 0000000000000000 00000000 ebffffff fdffffff 0000 0000 00 00000000 0000 0000");
        let tail = [empty_tile, hex("0200 00000000 00000000 ffffffff 02000000")].concat();
        assert!(item.body.ends_with(&tail));
        // The first tile, up to its second list of points: flag and price follow.
        let head = 2 + (2 + 23) + 8 + 4 + 4 + 4 + (2 + 24) + (2 + 24);
        assert_eq!(&item.body[head..head + 5], hex("01 10270000"));
        check(72, &item.body, event);
    }

    #[test]
    fn vehicle_tooltip_event_150_uses_id_and_wire_string() {
        let event = Event::SetVehicleTooltip { vehicle_id: 0x12345678, text: b"Cabin".to_vec() };
        let body = [0x12345678u32.to_le_bytes().as_slice(), 5u16.to_le_bytes().as_slice(), b"Cabin"].concat();
        check(149, &body, event);
    }

    #[test]
    fn vehicle_object_fish_and_the_rest_round_trip() {
        use crate::message::Transform;
        let vehicle = AddVehicle {
            transform: Transform { pos: [-57.25, 24.5, 0.5], rot: [0.0, 0.9135, 0.0, -0.4067] },
            edit_grid_id: Vec::new(),
            custom_tooltip: b"name".to_vec(),
            edit_grid_pos: [0.0; 3],
            group_id: 7,
            vehicle_id: 7,
            map_code: 0,
            is_static: true,
            is_render_vehicle: false,
            is_first_spawn: true,
            is_editable: false,
            is_invulnerable: false,
            structure: true,
        };
        let item = Event::AddVehicle(vehicle.clone()).to_item().unwrap();
        assert_eq!(item.body.len(), 40 + 2 + (2 + 4) + 24 + 12 + 6);
        assert_eq!(&item.body[item.body.len() - 6..], [1, 0, 1, 0, 0, 1]);
        check(43, &item.body, Event::AddVehicle(vehicle));

        for event in [
            Event::AddObject { object_id: 5, data: vec![1, 2, 3] },
            Event::SpawnPlayer { peer_id: 1, object_id: 3132, data: vec![9; 859] },
            Event::SpawnFish {
                dword_10: 2,
                dword_14: 0,
                position: [-66.37, -8.29, 107.37],
                direction: [0.548, -0.0, -0.836],
                float_3c: 1.0,
            },
            Event::LoadTreeStates { data: vec![0; 10] },
            Event::LoadOilSpillStates { data: vec![0; 8] },
            Event::LoadEnvState { blobs: [vec![0, 0], vec![0; 12], vec![1], vec![], vec![2, 3], vec![4; 24]] },
            Event::SetInventory {
                items: vec![
                    InventoryItem { name: b"01_block".to_vec(), flag: true },
                    InventoryItem { name: b"02_wedge".to_vec(), flag: false },
                ],
            },
            Event::AddLocalResearch { kind: 1, id: 2, name: b"x".to_vec(), ticks: 3 },
            Event::PlayerConnected { peer_id: 2, name: b"bob".to_vec(), flag_28: false, is_admin: false, is_auth: true },
            Event::ChatMessage { text: b"hello".to_vec(), sender: b"[Server]".to_vec() },
            Event::SetTimeOfDay { value: 54449 },
            Event::SetGameDate { dword_10: 0, dword_14: 5, dword_18: 2032 },
            Event::NotifyReadyToSpawn,
        ] {
            let item = event.to_item().unwrap();
            check(item.type_id, &item.body.clone(), event);
        }
        // spawn_fish is 48 bytes, as recorded.
        let fish = Event::SpawnFish { dword_10: 0, dword_14: 0, position: [0.0; 3], direction: [0.0; 3], float_3c: 0.0 };
        assert_eq!(fish.to_item().unwrap().body.len(), 48);
        // Text first, sender second.
        let chat = Event::ChatMessage { text: b"hi".to_vec(), sender: b"me".to_vec() }.to_item().unwrap();
        assert_eq!(chat.body, [2, 0, b'h', b'i', 2, 0, b'm', b'e']);
        // A voice packet: blob, empty string, u32, u32 talker, f32 range,
        // three f32, f32, bool (sub_14014FA20).
        let voice = Event::VoiceMessage {
            data: vec![7, 8, 9],
            str_20: Vec::new(),
            dword_30: 0x0102_0304,
            peer_id: 2,
            range: 15.0,
            offset: [1.0, -2.0, 0.5],
            float_48: 0.0,
            through_speaker: false,
        };
        let item = voice.to_item().unwrap();
        assert_eq!((item.type_id, item.body.len()), (2, 35 + 3));
        assert_eq!(item.body[..9], [3, 0, 0, 0, 7, 8, 9, 0, 0]);
        assert_eq!(item.body[9..17], [4, 3, 2, 1, 2, 0, 0, 0]);
        assert_eq!(item.body[17..21], 15.0f32.to_le_bytes());
        check(2, &item.body.clone(), voice);
    }

    #[test]
    fn stream_events_as_recorded() {
        use crate::message::Transform;
        use crate::world::BodyState;
        // The two records sent every 16 ticks: the server's own peer 0, then
        // the one player, whose last value is 146.
        check(
            5,
            &hex("3c000000 0000 3c000000 00000000 00000000 00000000 00000000 00000000"),
            Event::SetNetStats(NetStats { tick_rate: 60, peer_id: 0, dword_18: 60, ..NetStats::default() }),
        );
        check(
            5,
            &hex("3c000000 0100 00000000 00000000 00000000 00000000 00000000 92000000"),
            Event::SetNetStats(NetStats { tick_rate: 60, peer_id: 1, dword_2c: 146, ..NetStats::default() }),
        );
        // A vehicle at rest: one body, kind 2, where add_vehicle put it.
        let body = hex(
            "01000000 45020000 0100
             02 00000000 0000803f 00000000 00000000 0000a0c1 00004041 0000003f",
        );
        assert_eq!(body.len(), 39);
        check(
            OLD_BODY_MOTION,
            &body,
            Event::SetVehicleBodyMotionState {
                vehicle_id: 1,
                due_tick: 581,
                bodies: vec![BodyMotion::Relative { rotation: [0.0, 1.0, 0.0, 0.0], position: [-20.0, 12.0, 0.5] }],
            },
        );
        // The other two kinds: a reference body, and one that has not moved.
        let event = Event::SetVehicleBodyMotionState {
            vehicle_id: 7,
            due_tick: 9,
            bodies: vec![
                BodyMotion::Absolute { rotation: [0.0, 0.0, 0.0, 1.0], position: [1.0, 2.0, 3.0] },
                BodyMotion::Unchanged { kind: 0 },
                BodyMotion::Relative { rotation: [0.0, 0.0, 0.0, 1.0], position: [0.5, 0.0, 0.0] },
            ],
        };
        let item = event.to_item().unwrap();
        assert_eq!(item.body.len(), 10 + 41 + 1 + 29);
        check(OLD_BODY_MOTION, &item.body.clone(), event);

        // An object's physics: 64 bytes of position, rotation and velocities.
        let state = BodyState {
            transform: Transform { pos: [-60.25, 24.0, -3.75], rot: [0.0, -0.25, 0.0, 0.5] },
            linear_velocity: [0.0, -0.5, 0.0],
            angular_velocity: [0.25, 0.0, 0.0],
        };
        let blob = state.encode();
        assert_eq!(blob.len(), 64);
        assert_eq!(BodyState::decode(&blob), Some(state));
        assert_eq!(BodyState::decode(&blob[..63]), None);
        let event = Event::SyncObjectPhysics { object_id: 1, data: blob };
        let item = event.to_item().unwrap();
        assert_eq!(item.body.len(), 72);
        check(80, &item.body.clone(), event);

        for (event, size) in [
            (
                Event::SyncFish {
                    fish_id: 16,
                    state: 0,
                    float_18: 0.0,
                    float_1c: 0.0,
                    heading: [0.25, 0.0, 0.5],
                    timers: [0, 180, 2000],
                },
                34,
            ),
            (
                Event::SetWildlifeMotionState {
                    fish_id: 3,
                    tick: 558,
                    position: [10.0, -5.5, 20.0],
                    rotation: [0.0, 0.5, 0.0, 0.5],
                },
                48,
            ),
            (
                Event::SetDynamicMotionState { object_id: 3, tick: 9, position: [1.0; 3], rotation: [0.5; 4] },
                48,
            ),
            (
                Event::SetDynamicMotionStateGroundedVehicle {
                    object_id: 3,
                    tick: 9,
                    position: [1.0; 3],
                    rotation: [0.5; 4],
                    vehicle_id: 1,
                    body_id: 2,
                    local: [7.0; 3],
                },
                68,
            ),
        ] {
            let item = event.to_item().unwrap();
            assert_eq!(item.body.len(), size, "{}", event.name());
            check(item.type_id, &item.body.clone(), event);
        }
    }

    #[test]
    fn every_ported_type_has_a_name() {
        let named: Vec<u32> = (0..256).filter(|t| Event::type_name(*t).is_some()).collect();
        let decodable: Vec<u32> =
            (0..256).filter(|t| Event::decode_body(*t, &mut Reader::new(&[])).is_some()).collect();
        assert_eq!(named, decodable);
        assert_eq!(named.len(), 84);
        for t in named {
            let event = Event::decode_body(t, &mut Reader::new(&[])).unwrap();
            assert_eq!(event.type_id(), t);
        }
    }

    #[test]
    fn a_count_that_promises_more_than_is_there_does_not_allocate_for_it() {
        // 0x8000 map tiles announced, nothing behind the count.
        let mut r = Reader::new(&[0x00, 0x80]);
        let Some(Event::InitialiseMapData { tiles, .. }) = Event::decode_body(72, &mut r) else { panic!() };
        assert!(tiles.len() <= 1 && r.truncated());
    }
}
