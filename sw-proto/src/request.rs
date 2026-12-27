//! Client -> server requests: the items of the pool inside `c2s_request`.
//!
//! The original creates them in the dispatcher `sub_1401665F0`: 112 types.
//! Items carry no length, so a pool can be read only as far as the shapes of
//! its items are known. They are known for all 112 ([`LAYOUTS`], read from
//! each class's serializer); a type outside the table ends decoding, and the
//! remainder of the pool is kept as raw bytes ([`UndecodedRest`]).
//!
//! The requests the server looks into have a variant of their own in
//! [`Request`]; every other type is carried as [`Request::Other`], its body
//! unread. The typed ones a real client sends from joining to standing in the
//! world are checked against a recording of one doing that; the shapes of
//! the rest come from the code alone.

use crate::buffer::{EncodeError, Reader, Writer, MAX_STRING_LEN};

/// One part of a request's body: as much as splitting a pool needs to know.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Part {
    /// This many bytes of fixed-size fields.
    Fixed(usize),
    /// `u16` length and that many bytes.
    Str,
    /// `u32` length and that many bytes.
    Blob,
}

use Part::{Blob, Fixed, Str};

/// Every request type of the original: id, class name without the
/// `c_client_to_server_request_` prefix, and the shape of its body.
pub const LAYOUTS: &[(u32, &str, &[Part])] = &[
    (1, "set_input", &[Fixed(69)]),
    (2, "send_chat_message", &[Str]),
    (3, "send_voice_message", &[Blob, Fixed(4)]),
    (4, "update_voice_state", &[Fixed(1)]),
    (5, "use_interactable", &[Fixed(5)]),
    (6, "pickup_movable_object", &[Fixed(21)]),
    (7, "collect_loot", &[Fixed(4)]),
    (8, "set_throwing", &[Fixed(1)]),
    (9, "repair_vehicle", &[Fixed(48)]),
    (10, "use_vehicle_button", &[Fixed(34), Str]),
    (11, "set_vehicle_button_float_input", &[Fixed(28)]),
    (12, "attach_character_to_seat", &[Fixed(24)]),
    (13, "detach_character_from_seat", &[Fixed(4)]),
    (14, "attach_to_ladder", &[Fixed(28)]),
    (15, "detach_from_ladder", &[Fixed(16)]),
    (16, "attach_to_handle", &[Fixed(23)]),
    (17, "attach_to_scope", &[Fixed(20)]),
    (18, "detach_from_scope", &[]),
    (19, "attach_character_to_character", &[Fixed(8)]),
    (20, "character_follow_character", &[Fixed(8)]),
    (21, "use_workbench", &[Fixed(4)]),
    (22, "use_wardrobe", &[]),
    (23, "leave_wardrobe", &[Blob]),
    (24, "teleport", &[Fixed(24)]),
    (25, "purchase_island", &[Fixed(9)]),
    (26, "purchase_islands_all", &[]),
    (27, "get_vehicle_data", &[Fixed(4)]),
    (28, "edit_vehicle", &[Fixed(4)]),
    (29, "teleport_vehicle", &[Fixed(5)]),
    (30, "set_time_of_day", &[Fixed(4)]),
    (31, "update_time_of_day", &[]),
    (32, "set_weather", &[Fixed(4)]),
    (33, "clear_all_vehicles", &[]),
    (34, "fast_travel", &[Fixed(25)]),
    (35, "debug_spawn_vehicle", &[Fixed(128), Str]),
    (36, "debug_spawn_character", &[Fixed(149)]),
    (37, "debug_spawn_animal", &[Fixed(136)]),
    (38, "spawn_creature", &[Fixed(136)]),
    (39, "spawn_fish", &[Fixed(48)]),
    (40, "update_tile_state", &[Fixed(8)]),
    (41, "get_vehicle_state", &[Fixed(4)]),
    (42, "set_weather_parameters", &[Fixed(12)]),
    (43, "clear_fow", &[]),
    (44, "set_weather_stepping", &[Fixed(1)]),
    (45, "play_emote_index", &[Fixed(4)]),
    (46, "notify_waiting_to_spawn", &[]),
    (47, "set_authoritative_transform", &[Fixed(56)]),
    (48, "set_animation_state", &[Fixed(8)]),
    (49, "set_time_of_day_percent", &[Fixed(4)]),
    (50, "set_time_of_day_stepping", &[Fixed(1)]),
    (51, "set_sleep", &[Fixed(1)]),
    (52, "set_net_stats", &[Fixed(20)]),
    (53, "use_vehicle_inventory", &[Fixed(46)]),
    (54, "respawn_player", &[]),
    (55, "notify_dead", &[]),
    (56, "recover_character", &[Fixed(9)]),
    (57, "sync_character_health", &[Fixed(21)]),
    (58, "spawn_rogue_wave", &[Fixed(28)]),
    (59, "cancel_rogue_wave", &[]),
    (60, "spawn_whirlpool", &[Fixed(28)]),
    (61, "spawn_tornado", &[Fixed(24)]),
    (62, "despawn_tornado", &[]),
    (63, "spawn_meteor", &[Fixed(28)]),
    (64, "spawn_volcanic_eruption", &[Fixed(24)]),
    (65, "spawn_emp", &[Fixed(36)]),
    (66, "set_master_data", &[Fixed(8)]),
    (67, "strike_lightning", &[]),
    (68, "set_parachute_open", &[Fixed(1)]),
    (69, "set_map_state", &[Fixed(1)]),
    (70, "begin_research", &[Fixed(8), Str]),
    (71, "ban_steam_id", &[Fixed(9)]),
    (72, "sync_creative_menu_settings", &[Fixed(33)]),
    (73, "set_wind_direction", &[Fixed(4)]),
    (74, "set_wind_direction_stepping", &[Fixed(1)]),
    (75, "set_daylight_hours", &[Fixed(4)]),
    (76, "sync_item_slot", &[Fixed(30)]),
    (77, "collect_dynamic_item", &[Fixed(56)]),
    (78, "discard_inventory_item", &[Fixed(170)]),
    (79, "collect_fish", &[Fixed(60)]),
    (80, "set_active_inventory_slot", &[Fixed(4)]),
    (81, "on_use_inventory_equipment", &[Fixed(38)]),
    (82, "play_equipment_sfx", &[Fixed(8), Str, Fixed(9)]),
    (83, "use_rope_hook", &[Fixed(59)]),
    (84, "reload_ammo_belt", &[Fixed(47)]),
    (85, "load_coal", &[Fixed(47)]),
    (86, "set_manual_door", &[Fixed(22)]),
    (87, "launch_flare", &[Fixed(50)]),
    (88, "launch_glowstick", &[Fixed(40)]),
    (89, "map_vehicle_pressed", &[Fixed(4)]),
    (90, "damage_player", &[Fixed(4)]),
    (91, "extinguish_vehicle_body_fire", &[Fixed(8)]),
    (92, "place_bomb", &[Fixed(153)]),
    (93, "detonate_bomb", &[Fixed(4)]),
    (94, "spawn_projectile", &[Fixed(64)]),
    (95, "spawn_grenade", &[Fixed(36)]),
    (96, "spawn_coal", &[Fixed(40)]),
    (97, "clear_radiation", &[]),
    (98, "reload_handheld_equipment", &[Fixed(8)]),
    (99, "damage_raycast", &[Fixed(52)]),
    (100, "set_input_buttons", &[Fixed(16)]),
    (101, "set_input_axis", &[Fixed(5)]),
    (102, "set_input_move", &[Fixed(16)]),
    (103, "pet_creature", &[Fixed(8)]),
    (104, "sync_tree_velocity", &[Fixed(4)]),
    (105, "weld_drill_rods", &[Fixed(50)]),
    (106, "unweld_drill_rods", &[Fixed(7)]),
    (107, "spawn_drill_rod_storage", &[Fixed(20)]),
    (108, "set_fishing_state", &[Fixed(16)]),
    (109, "update_fishing_lure", &[Fixed(36)]),
    (110, "hook_fish", &[Fixed(20)]),
    (111, "snap_rope", &[Fixed(21)]),
    (112, "load_fish", &[Fixed(47)]),
];

/// Name and body shape of a request type; `None` for an id the original
/// does not have.
pub fn layout(type_id: u32) -> Option<(&'static str, &'static [Part])> {
    // The table is in id order, starting at 1.
    let (id, name, parts) = *LAYOUTS.get((type_id as usize).checked_sub(1)?)?;
    (id == type_id).then_some((name, parts))
}

/// Moves `r` past a body of the given shape. Strings and blobs are stepped
/// over the way the original reads them: a string length of 0 or above the
/// limit means no bytes follow it.
fn skip(parts: &[Part], r: &mut Reader) {
    for part in parts {
        match part {
            Fixed(n) => r.skip(*n),
            Str => {
                if let Some(len) = r.u16() {
                    if (1..=MAX_STRING_LEN).contains(&(len as usize)) {
                        r.skip(len as usize);
                    }
                }
            }
            Blob => {
                if let Some(len) = r.u32() {
                    r.skip(len as usize);
                }
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum Request {
    /// 2, `send_chat_message`: a line typed into the chat. Lines starting
    /// with `?` are commands to the server. From the code alone.
    SendChatMessage { text: Vec<u8> },
    /// 4, `update_voice_state` (object 0x18): one byte at +16. A client sends
    /// it a few times a second.
    UpdateVoiceState { active: bool },
    /// 22, `use_wardrobe` (object 0x10): no fields. The server tells every
    /// player (event 96). From the code alone.
    UseWardrobe,
    /// 23, `leave_wardrobe` (object 0x20): one block of data, which the
    /// server passes on to every player unchanged (event 97). A new player's
    /// game opens the character editor before entering the world and sends
    /// this when the player confirms; the block is taken to be the looks
    /// chosen. From the code alone.
    LeaveWardrobe { data: Vec<u8> },
    /// 27, `get_vehicle_data`: a client asks for the make-up of each vehicle
    /// it is told about (`add_vehicle`); the answer is the message
    /// `s2c_set_vehicle_data`.
    GetVehicleData { vehicle_id: u32 },
    /// 41, `get_vehicle_state`: asks for a vehicle's state; the answer is the
    /// events `set_initial_vehicle_state` and `sync_vehicle_physics`, and the
    /// client is from then on sent the vehicle's changes. From the code and
    /// from what the original answered to a scripted client.
    GetVehicleState { vehicle_id: u32 },
    /// 40, `update_tile_state` (object 0x18): coordinates of a tile. A client
    /// sends one for every tile it has been told is loaded (`add_tile`), once
    /// it has the world.
    UpdateTileState { x: i32, y: i32 },
    /// 46, `notify_waiting_to_spawn` (object 0x10): no fields. Sent once after
    /// `c2s_set_loaded`; the server answers with the `notify_ready_to_spawn`
    /// event once the tiles around the player have been sent.
    NotifyWaitingToSpawn,
    /// 47, `set_authoritative_transform` (object 0x48): where the player's
    /// character is, sent every frame once it is in the world. `position` is
    /// relative to what `parent_ids` name (a vehicle and one of its bodies)
    /// when they are not zero; `vec_28` is a second position, equal to the
    /// first for a character with no parent. The server keeps these and
    /// relays `position` and `parent_ids` to the other players
    /// (`set_peer_transform`).
    SetAuthoritativeTransform { position: [f64; 3], vec_28: [f64; 3], parent_ids: [u32; 2] },
    /// 48, `set_animation_state` (object 0x18): two values and four flags of
    /// the character's animation, relayed to the other players in the event
    /// of the same name. From the code alone.
    SetAnimationState { word_10: u16, word_12: u16, flags: [bool; 4] },
    /// 52, `set_net_stats` (object 0x28), about twice a second: the client's
    /// copy of the tick counter, then three values for the player list. The
    /// first is its frame rate (180 recorded), the second the updates it has
    /// received and not applied yet.
    SetNetStats { qword_10: u64, dword_18: u32, dword_1c: u32, dword_20: u32 },
    /// 54, `respawn_player` (object 0x10): no fields.
    RespawnPlayer,
    /// 55, `notify_dead` (object 0x10): no fields.
    NotifyDead,
    /// Any other type of [`LAYOUTS`]: its id and its body as it came.
    Other { type_id: u32, body: Vec<u8> },
}

impl Request {
    pub fn type_id(&self) -> u32 {
        match self {
            Request::SendChatMessage { .. } => 2,
            Request::UpdateVoiceState { .. } => 4,
            Request::UseWardrobe => 22,
            Request::LeaveWardrobe { .. } => 23,
            Request::GetVehicleData { .. } => 27,
            Request::UpdateTileState { .. } => 40,
            Request::GetVehicleState { .. } => 41,
            Request::NotifyWaitingToSpawn => 46,
            Request::SetAuthoritativeTransform { .. } => 47,
            Request::SetAnimationState { .. } => 48,
            Request::SetNetStats { .. } => 52,
            Request::RespawnPlayer => 54,
            Request::NotifyDead => 55,
            Request::Other { type_id, .. } => *type_id,
        }
    }

    /// Name of the original class, without the `c_client_to_server_request_`
    /// prefix.
    pub fn name(&self) -> &'static str {
        layout(self.type_id()).map_or("unknown", |(name, _)| name)
    }

    fn decode_body(type_id: u32, r: &mut Reader) -> Option<Request> {
        Some(match type_id {
            2 => Request::SendChatMessage { text: r.string() },
            4 => Request::UpdateVoiceState { active: r.bool().unwrap_or(false) },
            22 => Request::UseWardrobe,
            23 => Request::LeaveWardrobe { data: r.blob() },
            27 => Request::GetVehicleData { vehicle_id: r.u32().unwrap_or(0) },
            40 => Request::UpdateTileState { x: r.i32().unwrap_or(0), y: r.i32().unwrap_or(0) },
            41 => Request::GetVehicleState { vehicle_id: r.u32().unwrap_or(0) },
            46 => Request::NotifyWaitingToSpawn,
            47 => Request::SetAuthoritativeTransform {
                position: r.vec3d().unwrap_or_default(),
                vec_28: r.vec3d().unwrap_or_default(),
                parent_ids: std::array::from_fn(|_| r.u32().unwrap_or(0)),
            },
            48 => Request::SetAnimationState {
                word_10: r.u16().unwrap_or(0),
                word_12: r.u16().unwrap_or(0),
                flags: std::array::from_fn(|_| r.bool().unwrap_or(false)),
            },
            52 => Request::SetNetStats {
                qword_10: r.u64().unwrap_or(0),
                dword_18: r.u32().unwrap_or(0),
                dword_1c: r.u32().unwrap_or(0),
                dword_20: r.u32().unwrap_or(0),
            },
            54 => Request::RespawnPlayer,
            55 => Request::NotifyDead,
            _ => {
                let (_, parts) = layout(type_id)?;
                let start = r.position();
                skip(parts, r);
                Request::Other { type_id, body: r.slice(start, r.position()).to_vec() }
            }
        })
    }

    fn encode_body(&self, w: &mut Writer) -> Result<(), EncodeError> {
        match self {
            Request::SendChatMessage { text } => w.string(text)?,
            Request::UpdateVoiceState { active } => w.bool(*active),
            Request::LeaveWardrobe { data } => w.blob(data)?,
            Request::GetVehicleData { vehicle_id } | Request::GetVehicleState { vehicle_id } => w.u32(*vehicle_id),
            Request::UpdateTileState { x, y } => {
                w.i32(*x);
                w.i32(*y);
            }
            Request::SetAuthoritativeTransform { position, vec_28, parent_ids } => {
                w.vec3d(*position);
                w.vec3d(*vec_28);
                parent_ids.iter().for_each(|id| w.u32(*id));
            }
            Request::SetAnimationState { word_10, word_12, flags } => {
                w.u16(*word_10);
                w.u16(*word_12);
                flags.iter().for_each(|f| w.bool(*f));
            }
            Request::SetNetStats { qword_10, dword_18, dword_1c, dword_20 } => {
                w.u64(*qword_10);
                w.u32(*dword_18);
                w.u32(*dword_1c);
                w.u32(*dword_20);
            }
            Request::UseWardrobe | Request::NotifyWaitingToSpawn | Request::RespawnPlayer | Request::NotifyDead => {}
            Request::Other { body, .. } => w.raw(body),
        }
        Ok(())
    }
}

/// What is left of a request pool from the first item whose type has no
/// decoder: that item and everything after it, to the end of the packet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UndecodedRest {
    /// Items not decoded, including the unknown one.
    pub count: u32,
    /// Raw bytes starting at the unknown item's type id.
    pub bytes: Vec<u8>,
}

impl UndecodedRest {
    /// Type id of the item that stopped the decoder.
    pub fn first_type(&self) -> Option<u32> {
        self.bytes.get(..4).map(|b| u32::from_le_bytes(b.try_into().unwrap()))
    }
}

/// The request pool of one `c2s_request`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Requests {
    /// Items decoded, in order.
    pub items: Vec<Request>,
    /// Present when an unknown item type ended decoding early.
    pub rest: Option<UndecodedRest>,
}

impl Requests {
    pub fn is_empty(&self) -> bool {
        self.items.is_empty() && self.rest.is_none()
    }

    pub(crate) fn decode(r: &mut Reader) -> Requests {
        let count = r.u32().unwrap_or(0);
        let mut out = Requests::default();
        for i in 0..count {
            // The count comes from the peer; a failed read ends the loop, so
            // it is bounded by the buffer.
            let Some(type_id) = r.u32() else {
                out.rest = Some(UndecodedRest { count: count - i, bytes: Vec::new() });
                break;
            };
            match Request::decode_body(type_id, r) {
                Some(request) => out.items.push(request),
                None => {
                    let mut bytes = type_id.to_le_bytes().to_vec();
                    bytes.extend_from_slice(r.take_rest());
                    out.rest = Some(UndecodedRest { count: count - i, bytes });
                    break;
                }
            }
        }
        out
    }

    pub(crate) fn encode(&self, w: &mut Writer) -> Result<(), EncodeError> {
        let rest_count = self.rest.as_ref().map_or(0, |r| r.count);
        let count = u32::try_from(self.items.len())
            .ok()
            .and_then(|n| n.checked_add(rest_count))
            .ok_or(EncodeError::TooLarge(self.items.len()))?;
        w.u32(count);
        for item in &self.items {
            w.u32(item.type_id());
            item.encode_body(w)?;
        }
        if let Some(rest) = &self.rest {
            w.raw(&rest.bytes);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn body_of(request: &Request) -> Vec<u8> {
        let mut w = Writer::new();
        request.encode_body(&mut w).unwrap();
        w.into_bytes()
    }

    #[test]
    fn the_table_lists_every_type_once_in_order() {
        assert_eq!(LAYOUTS.len(), 112);
        for (i, (id, name, _)) in LAYOUTS.iter().enumerate() {
            assert_eq!(*id as usize, i + 1);
            assert_eq!(layout(*id).map(|(n, _)| n), Some(*name));
        }
        assert_eq!(layout(0), None);
        assert_eq!(layout(113), None);
    }

    #[test]
    fn typed_requests_have_the_shape_the_table_gives_them() {
        let typed = [
            Request::SendChatMessage { text: b"hello".to_vec() },
            Request::UpdateVoiceState { active: true },
            Request::UseWardrobe,
            Request::LeaveWardrobe { data: vec![1, 2, 3] },
            Request::GetVehicleData { vehicle_id: 7 },
            Request::GetVehicleState { vehicle_id: 7 },
            Request::UpdateTileState { x: -2, y: 2 },
            Request::NotifyWaitingToSpawn,
            Request::SetAuthoritativeTransform { position: [1.0; 3], vec_28: [2.0; 3], parent_ids: [3, 4] },
            Request::SetAnimationState { word_10: 1, word_12: 2, flags: [true; 4] },
            Request::SetNetStats { qword_10: 1, dword_18: 2, dword_1c: 3, dword_20: 4 },
            Request::RespawnPlayer,
            Request::NotifyDead,
        ];
        for request in typed {
            let body = body_of(&request);
            let (name, parts) = layout(request.type_id()).unwrap();
            let mut r = Reader::new(&body);
            skip(parts, &mut r);
            assert!(!r.truncated() && r.remaining() == 0, "{name}: {} bytes left of {}", r.remaining(), body.len());
            assert_eq!(request.name(), name);
        }
    }

    #[test]
    fn untyped_requests_are_kept_whole_and_the_pool_goes_on() {
        // A pool as a client in the world sends it: buttons, one axis, a chat
        // line, a vehicle button with a name, then its position.
        let buttons = Request::Other { type_id: 100, body: vec![0; 16] };
        let axis = Request::Other { type_id: 101, body: vec![2, 0, 0, 0x80, 0x3f] };
        let chat = Request::SendChatMessage { text: b"hello".to_vec() };
        let button = Request::Other { type_id: 10, body: [&[7u8; 34][..], &[3, 0], b"on!"].concat() };
        let voice = Request::Other { type_id: 3, body: [&[2u8, 0, 0, 0][..], &[9, 9], &[1, 0, 0, 0]].concat() };
        let at = Request::SetAuthoritativeTransform { position: [1.0; 3], vec_28: [1.0; 3], parent_ids: [0, 0] };
        let pool = Requests { items: vec![buttons, axis, chat, button, voice, at], rest: None };
        let mut w = Writer::new();
        pool.encode(&mut w).unwrap();
        let bytes = w.into_bytes();
        let mut r = Reader::new(&bytes);
        let decoded = Requests::decode(&mut r);
        assert!(!r.truncated() && r.remaining() == 0);
        assert_eq!(decoded, pool);
        assert_eq!(
            decoded.items.iter().map(Request::name).collect::<Vec<_>>(),
            [
                "set_input_buttons",
                "set_input_axis",
                "send_chat_message",
                "use_vehicle_button",
                "send_voice_message",
                "set_authoritative_transform"
            ]
        );
    }

    #[test]
    fn an_empty_string_takes_only_its_length() {
        // send_chat_message with no text, then a request with no body.
        let bytes = [2u32.to_le_bytes().to_vec(), 2u32.to_le_bytes().to_vec(), vec![0, 0], 46u32.to_le_bytes().to_vec()]
            .concat();
        let decoded = Requests::decode(&mut Reader::new(&bytes));
        assert_eq!(decoded.items, [Request::SendChatMessage { text: vec![] }, Request::NotifyWaitingToSpawn]);
    }

    #[test]
    fn a_type_outside_the_table_ends_decoding() {
        let bytes = [2u32.to_le_bytes(), 46u32.to_le_bytes(), 113u32.to_le_bytes()].concat();
        let decoded = Requests::decode(&mut Reader::new(&[&bytes[..], &[1, 2, 3]].concat()));
        assert_eq!(decoded.items, [Request::NotifyWaitingToSpawn]);
        let rest = decoded.rest.unwrap();
        assert_eq!((rest.count, rest.first_type()), (1, Some(113)));
        assert_eq!(rest.bytes.len(), 7);
    }

    #[test]
    fn a_body_cut_short_is_flagged() {
        // set_input_buttons wants 16 bytes; 3 are there.
        let bytes = [1u32.to_le_bytes().to_vec(), 100u32.to_le_bytes().to_vec(), vec![1, 2, 3]].concat();
        let mut r = Reader::new(&bytes);
        Requests::decode(&mut r);
        assert!(r.truncated());
    }
}
