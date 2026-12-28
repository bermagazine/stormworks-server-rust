//! Game objects as they travel in `spawn_player` and `add_object`.
//!
//! One serializer of the original, `sub_140443D30`, writes every kind of
//! object: characters, animals, items, flares, fires. The result is a plain
//! sequence of fields with no tags, counts or padding: a header common to all
//! objects, a block that depends on the object's type, and a common trailer.
//! Field names are those of the original's save file, where the same function
//! writes the same fields as XML attributes.
//!
//! Checked against a recording of the original server: the character of a
//! newly joined player and the objects of the starting island decode and
//! encode back to the same bytes, and [`Object::new_player`] reproduces the
//! recorded character.

use crate::buffer::{EncodeError, Reader, Writer};
use crate::message::WireString;

/// Colour as four bytes: red, green, blue, alpha.
pub type Rgba = [u8; 4];

const WHITE: Rgba = [0xFF; 4];

/// Type ids that have a block of their own on the wire. Only the character's
/// name is certain; the others are named after the fields their blocks hold.
pub mod kind {
    pub const CHARACTER: u32 = 1;
    pub const LOOT: u32 = 24;
    pub const ANIMAL: u32 = 59;
    pub const CARTRIDGE: u32 = 64;
    pub const ITEM: u32 = 65;
    pub const BOMB: u32 = 66;
    pub const CREATURE: u32 = 72;
    pub const DRILL: u32 = 73;
}

/// Attachment to something of the scene (`sub_14014C7D0`, 5 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SceneAttachment {
    pub scene_object_id: i32,
    pub is_attached: bool,
}

impl SceneAttachment {
    fn decode(r: &mut Reader) -> Self {
        SceneAttachment { scene_object_id: r.i32().unwrap_or(0), is_attached: r.bool().unwrap_or(false) }
    }

    fn encode(&self, w: &mut Writer) {
        w.i32(self.scene_object_id);
        w.bool(self.is_attached);
    }
}

/// Attachment to a place on a vehicle (`sub_14014C5B0`, 21 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct VehicleAttachment {
    pub vehicle_id: i32,
    pub body_index: i32,
    pub voxel_position: [i32; 3],
    pub is_attached: bool,
}

impl VehicleAttachment {
    fn decode(r: &mut Reader) -> Self {
        VehicleAttachment {
            vehicle_id: r.i32().unwrap_or(0),
            body_index: r.i32().unwrap_or(0),
            voxel_position: std::array::from_fn(|_| r.i32().unwrap_or(0)),
            is_attached: r.bool().unwrap_or(false),
        }
    }

    fn encode(&self, w: &mut Writer) {
        w.i32(self.vehicle_id);
        w.i32(self.body_index);
        self.voxel_position.iter().for_each(|v| w.i32(*v));
        w.bool(self.is_attached);
    }
}

/// What a character, animal or creature is holding on to (`sub_14014C910`,
/// 120 bytes). Fields are in wire order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AttachState {
    pub carrying_object: SceneAttachment,
    pub scene_ladder: SceneAttachment,
    pub vehicle_seat: VehicleAttachment,
    pub vehicle_ladder: VehicleAttachment,
    pub vehicle_handle_left: VehicleAttachment,
    pub vehicle_handle_right: VehicleAttachment,
    pub animal: SceneAttachment,
    pub vehicle_scope: VehicleAttachment,
}

impl AttachState {
    /// Its 120 bytes, as event 80 of a character has them too.
    pub fn bytes(&self) -> Vec<u8> {
        let mut w = Writer::new();
        self.encode(&mut w);
        w.into_bytes()
    }

    fn decode(r: &mut Reader) -> Self {
        AttachState {
            carrying_object: SceneAttachment::decode(r),
            scene_ladder: SceneAttachment::decode(r),
            vehicle_seat: VehicleAttachment::decode(r),
            vehicle_ladder: VehicleAttachment::decode(r),
            vehicle_handle_left: VehicleAttachment::decode(r),
            vehicle_handle_right: VehicleAttachment::decode(r),
            animal: SceneAttachment::decode(r),
            vehicle_scope: VehicleAttachment::decode(r),
        }
    }

    fn encode(&self, w: &mut Writer) {
        self.carrying_object.encode(w);
        self.scene_ladder.encode(w);
        self.vehicle_seat.encode(w);
        self.vehicle_ladder.encode(w);
        self.vehicle_handle_left.encode(w);
        self.vehicle_handle_right.encode(w);
        self.animal.encode(w);
        self.vehicle_scope.encode(w);
    }
}

/// State shared by characters, animals and creatures (the `pseudo_*`
/// attributes of the save file, then `attach_state`; 157 bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vitals {
    pub health: f32,
    pub max_health: f32,
    pub health_factor: f32,
    pub oxygen: f32,
    pub dryness: f32,
    pub radiation: f32,
    pub temperature: f32,
    pub incapacitated_ticks: u32,
    pub damaged: bool,
    pub debuffs: i32,
    pub attach: AttachState,
}

impl Default for Vitals {
    /// What the original's constructor sets.
    fn default() -> Self {
        Vitals {
            health: 100.0,
            max_health: 100.0,
            health_factor: 0.0,
            oxygen: 100.0,
            dryness: 100.0,
            radiation: 0.0,
            temperature: 5.0,
            incapacitated_ticks: 36000,
            damaged: false,
            debuffs: 0,
            attach: AttachState::default(),
        }
    }
}

impl Vitals {
    fn decode(r: &mut Reader) -> Self {
        Vitals {
            health: r.f32().unwrap_or(0.0),
            max_health: r.f32().unwrap_or(0.0),
            health_factor: r.f32().unwrap_or(0.0),
            oxygen: r.f32().unwrap_or(0.0),
            dryness: r.f32().unwrap_or(0.0),
            radiation: r.f32().unwrap_or(0.0),
            temperature: r.f32().unwrap_or(0.0),
            incapacitated_ticks: r.u32().unwrap_or(0),
            damaged: r.bool().unwrap_or(false),
            debuffs: r.i32().unwrap_or(0),
            attach: AttachState::decode(r),
        }
    }

    fn encode(&self, w: &mut Writer) {
        w.f32(self.health);
        w.f32(self.max_health);
        w.f32(self.health_factor);
        w.f32(self.oxygen);
        w.f32(self.dryness);
        w.f32(self.radiation);
        w.f32(self.temperature);
        w.u32(self.incapacitated_ticks);
        w.bool(self.damaged);
        w.i32(self.debuffs);
        self.attach.encode(w);
    }
}

/// A character's looks (`sub_140711110`, 106 bytes). Fields are in wire
/// order, which is not the order of the meshes in memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VisualData {
    pub is_male: bool,
    pub color_skin: Rgba,
    pub color_chest: Rgba,
    pub color_shoulders: Rgba,
    pub color_arms: Rgba,
    pub color_belt: Rgba,
    pub color_legs_upper: Rgba,
    pub color_legs_lower: Rgba,
    pub color_feet: Rgba,
    pub color_mesh_hat: Rgba,
    pub color_mesh_hair: Rgba,
    pub color_glasses: Rgba,
    pub color_mesh_mask: Rgba,
    pub color_mesh_clothing: Rgba,
    pub hair_mesh: u32,
    pub upper_mesh: u32,
    pub mid_mesh: u32,
    pub lower_mesh: u32,
    /// The game's reader resets values of 103 and above to 0.
    pub hat_mesh: u32,
    pub glasses_mesh: u32,
    pub mask_mesh: u32,
    /// The game's reader resets values of 159 and above to 0.
    pub clothing_mesh: u32,
    pub special_outfit_mesh: u32,
    pub chest_style: u32,
    pub leg_style: u32,
    pub feet_style: u32,
    pub is_generated: bool,
    pub hat_mesh_override: u32,
}

impl VisualData {
    /// Size on the wire.
    pub const SIZE: usize = 106;

    /// Reads the looks from the block a client sends when it leaves the
    /// character editor (`leave_wardrobe`), which is these 106 bytes and
    /// nothing else (`sub_1405F79C0` reads it with `sub_140711110`). `None`
    /// for a block of another size. Mesh numbers the game does not have are
    /// reset to 0, as its reader does.
    pub fn from_wire(block: &[u8]) -> Option<Self> {
        if block.len() != Self::SIZE {
            return None;
        }
        let mut looks = Self::decode(&mut Reader::new(block));
        if looks.hat_mesh >= 103 {
            looks.hat_mesh = 0;
        }
        if looks.clothing_mesh >= 159 {
            looks.clothing_mesh = 0;
        }
        Some(looks)
    }

    /// The looks as they go over the wire.
    pub fn to_wire(&self) -> Vec<u8> {
        let mut w = Writer::new();
        self.encode(&mut w);
        w.into_bytes()
    }

    /// The looks the original gives a newly created character
    /// (`sub_14019B8D0`): bare skin colours and the first hair. The meshes
    /// are those of a male character whichever `is_male` is, because the
    /// original picks `is_male` at random after it has derived them.
    pub fn new_character(is_male: bool) -> Self {
        const SKIN: Rgba = [0xF7, 0xBB, 0x94, 0xFF];
        const CLOTH: Rgba = [0x45, 0x45, 0x45, 0xFF];
        VisualData {
            is_male,
            color_skin: SKIN,
            color_chest: SKIN,
            color_shoulders: SKIN,
            color_arms: SKIN,
            color_belt: SKIN,
            color_legs_upper: WHITE,
            color_legs_lower: SKIN,
            color_feet: SKIN,
            color_mesh_hat: CLOTH,
            color_mesh_hair: [0xFE, 0xDB, 0x97, 0xFF],
            color_glasses: CLOTH,
            color_mesh_mask: CLOTH,
            color_mesh_clothing: CLOTH,
            hair_mesh: 1,
            upper_mesh: 1,
            mid_mesh: 0,
            lower_mesh: 0,
            hat_mesh: 0,
            glasses_mesh: 0,
            mask_mesh: 0,
            clothing_mesh: 0,
            special_outfit_mesh: 0,
            chest_style: 0,
            leg_style: 0,
            feet_style: 0,
            is_generated: false,
            hat_mesh_override: 0,
        }
    }

    fn decode(r: &mut Reader) -> Self {
        let rgba = |r: &mut Reader| r.bytes::<4>().unwrap_or(WHITE);
        VisualData {
            is_male: r.bool().unwrap_or(false),
            color_skin: rgba(r),
            color_chest: rgba(r),
            color_shoulders: rgba(r),
            color_arms: rgba(r),
            color_belt: rgba(r),
            color_legs_upper: rgba(r),
            color_legs_lower: rgba(r),
            color_feet: rgba(r),
            color_mesh_hat: rgba(r),
            color_mesh_hair: rgba(r),
            color_glasses: rgba(r),
            color_mesh_mask: rgba(r),
            color_mesh_clothing: rgba(r),
            hair_mesh: r.u32().unwrap_or(0),
            upper_mesh: r.u32().unwrap_or(0),
            mid_mesh: r.u32().unwrap_or(0),
            lower_mesh: r.u32().unwrap_or(0),
            hat_mesh: r.u32().unwrap_or(0),
            glasses_mesh: r.u32().unwrap_or(0),
            mask_mesh: r.u32().unwrap_or(0),
            clothing_mesh: r.u32().unwrap_or(0),
            special_outfit_mesh: r.u32().unwrap_or(0),
            chest_style: r.u32().unwrap_or(0),
            leg_style: r.u32().unwrap_or(0),
            feet_style: r.u32().unwrap_or(0),
            is_generated: r.bool().unwrap_or(false),
            hat_mesh_override: r.u32().unwrap_or(0),
        }
    }

    fn encode(&self, w: &mut Writer) {
        w.bool(self.is_male);
        for colour in [
            self.color_skin,
            self.color_chest,
            self.color_shoulders,
            self.color_arms,
            self.color_belt,
            self.color_legs_upper,
            self.color_legs_lower,
            self.color_feet,
            self.color_mesh_hat,
            self.color_mesh_hair,
            self.color_glasses,
            self.color_mesh_mask,
            self.color_mesh_clothing,
        ] {
            w.raw(&colour);
        }
        for mesh in [
            self.hair_mesh,
            self.upper_mesh,
            self.mid_mesh,
            self.lower_mesh,
            self.hat_mesh,
            self.glasses_mesh,
            self.mask_mesh,
            self.clothing_mesh,
            self.special_outfit_mesh,
            self.chest_style,
            self.leg_style,
            self.feet_style,
        ] {
            w.u32(mesh);
        }
        w.bool(self.is_generated);
        w.u32(self.hat_mesh_override);
    }
}

/// An item in an inventory slot or lying in the world (`sub_14074F6D0`,
/// 22 bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Item {
    /// Item id; 0 is "nothing".
    pub item: u32,
    /// The item's float value: charge of a battery, air of a tank.
    pub oxygen: f32,
    /// The item's integer value.
    pub uses: u32,
    pub is_active: bool,
    pub color: Rgba,
    pub vehicle_inventory_id: i32,
    /// Spelled as in the original.
    pub is_surpressed: bool,
}

impl Item {
    /// An empty slot.
    pub const EMPTY: Item = Item {
        item: 0,
        oxygen: 0.0,
        uses: 0,
        is_active: false,
        color: WHITE,
        vehicle_inventory_id: 0,
        is_surpressed: false,
    };

    fn decode(r: &mut Reader) -> Self {
        Item {
            item: r.u32().unwrap_or(0),
            oxygen: r.f32().unwrap_or(0.0),
            uses: r.u32().unwrap_or(0),
            is_active: r.bool().unwrap_or(false),
            color: r.bytes::<4>().unwrap_or(WHITE),
            vehicle_inventory_id: r.i32().unwrap_or(0),
            is_surpressed: r.bool().unwrap_or(false),
        }
    }

    fn encode(&self, w: &mut Writer) {
        w.u32(self.item);
        w.f32(self.oxygen);
        w.u32(self.uses);
        w.bool(self.is_active);
        w.raw(&self.color);
        w.i32(self.vehicle_inventory_id);
        w.bool(self.is_surpressed);
    }
}

impl Default for Item {
    fn default() -> Self {
        Item::EMPTY
    }
}

/// A character's inventory (`sub_1401937A0`, 224 bytes): the selected slot
/// and slots 1 to 10. Slot 1 looks like the large item, 10 like the outfit.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Inventory {
    /// The game's reader resets values of 11 and above to 0.
    pub active_item_index: i32,
    pub items: [Item; 10],
}

impl Inventory {
    /// What a new player carries (`sub_1401934E0`): item 15 with a value of
    /// 100.0 in slot 2 and item 6 in slot 3.
    pub fn new_player() -> Self {
        let mut inventory = Inventory::default();
        inventory.items[1] = Item { item: 15, oxygen: 100.0, ..Item::EMPTY };
        inventory.items[2] = Item { item: 6, ..Item::EMPTY };
        inventory
    }

    fn decode(r: &mut Reader) -> Self {
        Inventory { active_item_index: r.i32().unwrap_or(0), items: std::array::from_fn(|_| Item::decode(r)) }
    }

    fn encode(&self, w: &mut Writer) {
        w.i32(self.active_item_index);
        self.items.iter().for_each(|item| item.encode(w));
    }
}

/// The block only characters have (393 bytes and the name).
#[derive(Debug, Clone, PartialEq)]
pub struct Character {
    pub outfit: u32,
    pub color_seed: i32,
    pub tail_offset: [f32; 3],
    pub visual: VisualData,
    pub orientation: [f32; 2],
    /// 0 for players' characters.
    pub char_type: u32,
    pub inventory: Inventory,
    pub render_mode: u32,
    pub is_parachute_open: bool,
    pub is_parachute_active: bool,
    pub parachute_factor: f32,
    pub is_flashlight: bool,
    /// The player's name, for a player's character.
    pub network_name: WireString,
    pub is_ai: bool,
    pub survivor_discovered: bool,
    pub fishing_float_movable_id: i32,
    pub fishing_hook_movable_id: i32,
    pub ai_team: i32,
    pub ai_target_teams: i32,
}

impl Character {
    fn decode(r: &mut Reader) -> Self {
        Character {
            outfit: r.u32().unwrap_or(0),
            color_seed: r.i32().unwrap_or(0),
            tail_offset: r.vec3f().unwrap_or_default(),
            visual: VisualData::decode(r),
            orientation: r.f32_pair().unwrap_or_default(),
            char_type: r.u32().unwrap_or(0),
            inventory: Inventory::decode(r),
            render_mode: r.u32().unwrap_or(0),
            is_parachute_open: r.bool().unwrap_or(false),
            is_parachute_active: r.bool().unwrap_or(false),
            parachute_factor: r.f32().unwrap_or(0.0),
            is_flashlight: r.bool().unwrap_or(false),
            network_name: r.string(),
            is_ai: r.bool().unwrap_or(false),
            survivor_discovered: r.bool().unwrap_or(false),
            fishing_float_movable_id: r.i32().unwrap_or(0),
            fishing_hook_movable_id: r.i32().unwrap_or(0),
            ai_team: r.i32().unwrap_or(0),
            ai_target_teams: r.i32().unwrap_or(0),
        }
    }

    fn encode(&self, w: &mut Writer) -> Result<(), EncodeError> {
        w.u32(self.outfit);
        w.i32(self.color_seed);
        w.vec3f(self.tail_offset);
        self.visual.encode(w);
        self.orientation.iter().for_each(|v| w.f32(*v));
        w.u32(self.char_type);
        self.inventory.encode(w);
        w.u32(self.render_mode);
        w.bool(self.is_parachute_open);
        w.bool(self.is_parachute_active);
        w.f32(self.parachute_factor);
        w.bool(self.is_flashlight);
        w.string(&self.network_name)?;
        w.bool(self.is_ai);
        w.bool(self.survivor_discovered);
        w.i32(self.fishing_float_movable_id);
        w.i32(self.fishing_hook_movable_id);
        w.i32(self.ai_team);
        w.i32(self.ai_target_teams);
        Ok(())
    }
}

/// The block only type 66 has, after its [`Item`] (37 bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bomb {
    pub vehicle_id: i32,
    pub body_id: i32,
    pub unique_id: i32,
    pub body_offset: [f32; 3],
    pub component: bool,
    pub component_voxel: [i32; 3],
}

/// The part of an object that depends on its type.
#[derive(Debug, Clone, PartialEq)]
pub enum Body {
    /// A type with no block of its own. The value is the type id; it must not
    /// be one of those in [`kind`], or the game would read a block that was
    /// not written.
    Other(u32),
    /// Type 1.
    Character { vitals: Vitals, character: Character },
    /// Type 24.
    Loot { loot_type: u32 },
    /// Type 59.
    Animal { vitals: Vitals, animal_type: u32, scale: f32, is_perch: bool },
    /// Type 64.
    Cartridge { cartridge_type: u32, spent: bool },
    /// Type 65.
    Item(Item),
    /// Type 66.
    Bomb { item: Item, bomb: Bomb },
    /// Type 72.
    Creature { vitals: Vitals, creature_type: u32, scale: f32 },
    /// Type 73.
    Drill { segments: i32 },
}

impl Body {
    /// The object's type id.
    pub fn kind(&self) -> u32 {
        match self {
            Body::Other(k) => *k,
            Body::Character { .. } => kind::CHARACTER,
            Body::Loot { .. } => kind::LOOT,
            Body::Animal { .. } => kind::ANIMAL,
            Body::Cartridge { .. } => kind::CARTRIDGE,
            Body::Item(_) => kind::ITEM,
            Body::Bomb { .. } => kind::BOMB,
            Body::Creature { .. } => kind::CREATURE,
            Body::Drill { .. } => kind::DRILL,
        }
    }

    /// Reads the block for type `k`, in the order of the original: living
    /// things first, then the blocks of the other types.
    fn decode(k: u32, r: &mut Reader) -> Self {
        match k {
            kind::CHARACTER => Body::Character { vitals: Vitals::decode(r), character: Character::decode(r) },
            kind::ANIMAL => Body::Animal {
                vitals: Vitals::decode(r),
                animal_type: r.u32().unwrap_or(0),
                scale: r.f32().unwrap_or(0.0),
                is_perch: r.bool().unwrap_or(false),
            },
            kind::CREATURE => Body::Creature {
                vitals: Vitals::decode(r),
                creature_type: r.u32().unwrap_or(0),
                scale: r.f32().unwrap_or(0.0),
            },
            kind::LOOT => Body::Loot { loot_type: r.u32().unwrap_or(0) },
            kind::ITEM => Body::Item(Item::decode(r)),
            kind::CARTRIDGE => {
                Body::Cartridge { cartridge_type: r.u32().unwrap_or(0), spent: r.bool().unwrap_or(false) }
            }
            kind::BOMB => Body::Bomb {
                item: Item::decode(r),
                bomb: Bomb {
                    vehicle_id: r.i32().unwrap_or(0),
                    body_id: r.i32().unwrap_or(0),
                    unique_id: r.i32().unwrap_or(0),
                    body_offset: r.vec3f().unwrap_or_default(),
                    component: r.bool().unwrap_or(false),
                    component_voxel: std::array::from_fn(|_| r.i32().unwrap_or(0)),
                },
            },
            kind::DRILL => Body::Drill { segments: r.i32().unwrap_or(0) },
            other => Body::Other(other),
        }
    }

    fn encode(&self, w: &mut Writer) -> Result<(), EncodeError> {
        match self {
            Body::Other(_) => {}
            Body::Character { vitals, character } => {
                vitals.encode(w);
                character.encode(w)?;
            }
            Body::Loot { loot_type } => w.u32(*loot_type),
            Body::Animal { vitals, animal_type, scale, is_perch } => {
                vitals.encode(w);
                w.u32(*animal_type);
                w.f32(*scale);
                w.bool(*is_perch);
            }
            Body::Cartridge { cartridge_type, spent } => {
                w.u32(*cartridge_type);
                w.bool(*spent);
            }
            Body::Item(item) => item.encode(w),
            Body::Bomb { item, bomb } => {
                item.encode(w);
                w.i32(bomb.vehicle_id);
                w.i32(bomb.body_id);
                w.i32(bomb.unique_id);
                w.vec3f(bomb.body_offset);
                w.bool(bomb.component);
                bomb.component_voxel.iter().for_each(|v| w.i32(*v));
            }
            Body::Creature { vitals, creature_type, scale } => {
                vitals.encode(w);
                w.u32(*creature_type);
                w.f32(*scale);
            }
            Body::Drill { segments } => w.i32(*segments),
        }
        Ok(())
    }
}

/// A 4x4 matrix with no rotation that moves to `position`. The original
/// keeps the translation in elements 12, 13 and 14.
pub fn translation(position: [f64; 3]) -> [f64; 16] {
    let mut m = [0.0; 16];
    m[0] = 1.0;
    m[5] = 1.0;
    m[10] = 1.0;
    m[15] = 1.0;
    m[12..15].copy_from_slice(&position);
    m
}

const IDENTITY_F32: [f32; 16] =
    [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

#[derive(Debug, Clone, PartialEq)]
pub struct Object {
    pub id: i32,
    /// Peer whose character this is; 0xFFFF for everything else.
    pub char_network_peer_id: u16,
    /// Minimum and maximum corner. Kept as `f64` by the game, sent as `f32`.
    pub bounds: [f32; 6],
    pub is_mission: bool,
    /// Steam account whose character this is; all ones for everything else.
    pub char_steam_id: u64,
    pub parent_mission_path: WireString,
    pub parent_mission_component_id: i32,
    pub is_discard: bool,
    pub body: Body,
    /// Position and rotation; see [`translation`] for the element order.
    pub transform: [f64; 16],
    pub on_map: bool,
    pub fire_size: f32,
    pub fire_magnitude: f32,
    pub flare_color: Rgba,
    pub flare_smoke: bool,
    pub flare_parachute: bool,
    pub flare_infrared: bool,
    pub flare_state: u32,
    pub is_fire_lit: bool,
    pub is_explosion: bool,
    pub fire_vehicle_parent_id: i32,
    pub parent_relative_transform: [f32; 16],
    pub explosion_ignition_point: f32,
    pub is_explosion_detonated: bool,
    pub explosion_magnitude: f32,
    pub time_alive: i32,
    pub lifespan: i32,
    pub movable_scale: f32,
    pub movable_velocity: [f32; 3],
}

impl Object {
    /// An object as the original's constructor (`sub_140443120`) leaves it.
    pub fn new(id: i32, body: Body, transform: [f64; 16]) -> Self {
        Object {
            id,
            char_network_peer_id: 0xFFFF,
            bounds: [0.0; 6],
            is_mission: false,
            char_steam_id: u64::MAX,
            parent_mission_path: Vec::new(),
            parent_mission_component_id: -1,
            is_discard: false,
            body,
            transform,
            on_map: false,
            fire_size: 1.0,
            fire_magnitude: 0.0,
            flare_color: [0xFF, 0x00, 0x00, 0xFF],
            flare_smoke: true,
            flare_parachute: false,
            flare_infrared: false,
            flare_state: 2,
            is_fire_lit: true,
            is_explosion: false,
            fire_vehicle_parent_id: 0,
            parent_relative_transform: IDENTITY_F32,
            explosion_ignition_point: 1.0,
            is_explosion_detonated: false,
            explosion_magnitude: 1.0,
            time_alive: 0,
            lifespan: 0,
            movable_scale: 1.0,
            movable_velocity: [0.0; 3],
        }
    }

    /// The character the original creates for a player who has none yet
    /// (`sub_1404F9B60`): standing at `position`, full health, a default look
    /// and the starting items. The original picks `is_male` at random.
    pub fn new_player(
        id: i32,
        peer_id: u16,
        steam_id: u64,
        name: &[u8],
        position: [f64; 3],
        is_male: bool,
    ) -> Self {
        let character = Character {
            outfit: 2,
            color_seed: 0,
            tail_offset: [0.0, 0.0, -1.0],
            visual: VisualData::new_character(is_male),
            orientation: [0.0, 0.0],
            char_type: 0,
            inventory: Inventory::new_player(),
            render_mode: 1,
            is_parachute_open: false,
            is_parachute_active: false,
            parachute_factor: 0.0,
            is_flashlight: false,
            network_name: name.to_vec(),
            is_ai: false,
            survivor_discovered: false,
            fishing_float_movable_id: -1,
            fishing_hook_movable_id: -1,
            ai_team: 0,
            ai_target_teams: 0,
        };
        Object {
            char_network_peer_id: peer_id,
            char_steam_id: steam_id,
            ..Object::new(id, Body::Character { vitals: Vitals::default(), character }, translation(position))
        }
    }

    /// The object's type id.
    pub fn kind(&self) -> u32 {
        self.body.kind()
    }

    /// Where the object is: the translation of its transform.
    pub fn position(&self) -> [f64; 3] {
        [self.transform[12], self.transform[13], self.transform[14]]
    }

    /// Reads an object from the blob of `spawn_player` or `add_object`.
    /// `None` when the blob is cut short or longer than its type calls for.
    pub fn decode(blob: &[u8]) -> Option<Object> {
        let mut r = Reader::new(blob);
        let object = Object::read(&mut r);
        (!r.truncated() && r.remaining() == 0).then_some(object)
    }

    fn read(r: &mut Reader) -> Object {
        let k = r.u32().unwrap_or(0);
        Object {
            id: r.i32().unwrap_or(0),
            char_network_peer_id: r.u16().unwrap_or(0xFFFF),
            // Two blocks of three, each read only if all of it is there.
            bounds: {
                let (min, max) = (r.vec3f().unwrap_or_default(), r.vec3f().unwrap_or_default());
                [min[0], min[1], min[2], max[0], max[1], max[2]]
            },
            is_mission: r.bool().unwrap_or(false),
            char_steam_id: r.u64().unwrap_or(0),
            parent_mission_path: r.string(),
            parent_mission_component_id: r.i32().unwrap_or(-1),
            is_discard: r.bool().unwrap_or(false),
            body: Body::decode(k, r),
            transform: r
                .bytes::<128>()
                .map(|b| std::array::from_fn(|i| f64::from_le_bytes(b[i * 8..i * 8 + 8].try_into().unwrap())))
                .unwrap_or_else(|| translation([0.0; 3])),
            on_map: r.bool().unwrap_or(false),
            fire_size: r.f32().unwrap_or(0.0),
            fire_magnitude: r.f32().unwrap_or(0.0),
            flare_color: r.bytes::<4>().unwrap_or(WHITE),
            flare_smoke: r.bool().unwrap_or(false),
            flare_parachute: r.bool().unwrap_or(false),
            flare_infrared: r.bool().unwrap_or(false),
            flare_state: r.u32().unwrap_or(0),
            is_fire_lit: r.bool().unwrap_or(false),
            is_explosion: r.bool().unwrap_or(false),
            fire_vehicle_parent_id: r.i32().unwrap_or(0),
            parent_relative_transform: r
                .bytes::<64>()
                .map(|b| std::array::from_fn(|i| f32::from_le_bytes(b[i * 4..i * 4 + 4].try_into().unwrap())))
                .unwrap_or(IDENTITY_F32),
            explosion_ignition_point: r.f32().unwrap_or(0.0),
            is_explosion_detonated: r.bool().unwrap_or(false),
            explosion_magnitude: r.f32().unwrap_or(0.0),
            time_alive: r.i32().unwrap_or(0),
            lifespan: r.i32().unwrap_or(0),
            movable_scale: r.f32().unwrap_or(0.0),
            movable_velocity: r.vec3f().unwrap_or_default(),
        }
    }

    /// Writes the object as the blob of `spawn_player` or `add_object`.
    pub fn encode(&self) -> Result<Vec<u8>, EncodeError> {
        let mut w = Writer::new();
        w.u32(self.kind());
        w.i32(self.id);
        w.u16(self.char_network_peer_id);
        self.bounds.iter().for_each(|v| w.f32(*v));
        w.bool(self.is_mission);
        w.u64(self.char_steam_id);
        w.string(&self.parent_mission_path)?;
        w.i32(self.parent_mission_component_id);
        w.bool(self.is_discard);
        self.body.encode(&mut w)?;
        self.transform.iter().for_each(|v| w.f64(*v));
        w.bool(self.on_map);
        w.f32(self.fire_size);
        w.f32(self.fire_magnitude);
        w.raw(&self.flare_color);
        w.bool(self.flare_smoke);
        w.bool(self.flare_parachute);
        w.bool(self.flare_infrared);
        w.u32(self.flare_state);
        w.bool(self.is_fire_lit);
        w.bool(self.is_explosion);
        w.i32(self.fire_vehicle_parent_id);
        self.parent_relative_transform.iter().for_each(|v| w.f32(*v));
        w.f32(self.explosion_ignition_point);
        w.bool(self.is_explosion_detonated);
        w.f32(self.explosion_magnitude);
        w.i32(self.time_alive);
        w.i32(self.lifespan);
        w.f32(self.movable_scale);
        w.vec3f(self.movable_velocity);
        Ok(w.into_bytes())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        let s: String = s.chars().filter(|c| !c.is_whitespace()).collect();
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    /// The character the original server created for a newly joined player,
    /// as recorded in its `spawn_player`, with the player's name replaced by
    /// "player" and the Steam id by 76561198000000001.
    fn recorded_character() -> Vec<u8> {
        hex("010000003c0c0000010000000000000000000000000000000000000000000000000000014c5e02010010010000ffffff
             ff000000c8420000c842000000000000c8420000c842000000000000a040a08c00000000000000000000000000000000
             000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000
             000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000
             00000000000000000000000000000002000000000000000000000000000000000080bf00f7bb94fff7bb94fff7bb94ff
             f7bb94fff7bb94fffffffffff7bb94fff7bb94ff454545fffedb97ff454545ff454545ff454545ff0100000001000000
             000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000
             0000000000000000000000000000000000000000000000000000ffffffff00000000000f0000000000c8420000000000
             ffffffff000000000006000000000000000000000000ffffffff000000000000000000000000000000000000ffffffff
             000000000000000000000000000000000000ffffffff000000000000000000000000000000000000ffffffff00000000
             0000000000000000000000000000ffffffff000000000000000000000000000000000000ffffffff0000000000000000
             00000000000000000000ffffffff000000000000000000000000000000000000ffffffff000000000001000000000000
             000000000600706c617965720000ffffffffffffffff0000000000000000000000000000f03f00000000000000000000
             00000000000000000000000000000000000000000000000000000000f03f000000000000000000000000000000000000
             0000000000000000000000000000000000000000f03f0000000000000000df15c1ff56484cc0d0effb372ff23840aa9e
             cc3ffaa6e0bf000000000000f03f000000803f00000000ff0000ff010000020000000100000000000000803f00000000
             0000000000000000000000000000803f000000000000000000000000000000000000803f000000000000000000000000
             000000000000803f0000803f000000803f00000000000000000000803f000000000000000000000000")
    }

    /// An object of the starting island as the original sent it in
    /// `add_object` (type 14, which has no block of its own).
    fn recorded_plain_object() -> Vec<u8> {
        hex("0e00000002000000ffff00000000000000000000000000000000000000000000000000ffffffffffffffff0000ffffff
             ff000adcba9ba73aeb3f00000000000000006d54a70359cfe03f00000000000000000000000000000000000000000000
             f03f000000000000000000000000000000006d54a70359cfe0bf00000000000000000adcba9ba73aeb3f000000000000
             000018b14f00c5a84dc0e0d6dd3cd5f13840f20703cfbd07f6bf000000000000f03f000000803f00000000ff0000ff01
             0000020000000100000000000000803f000000000000000000000000000000000000803f000000000000000000000000
             000000000000803f000000000000000000000000000000000000803f0000803f000000803f0000000000000000000080
             3f000000000000000000000000")
    }

    #[test]
    fn a_recorded_character_decodes_and_encodes_back() {
        let blob = recorded_character();
        assert_eq!(blob.len(), 851 + "player".len());
        let object = Object::decode(&blob).expect("whole blob");
        assert_eq!((object.kind(), object.id, object.char_network_peer_id), (kind::CHARACTER, 3132, 1));
        assert_eq!(object.char_steam_id, 76561198000000001);
        let Body::Character { vitals, character } = &object.body else { panic!("not a character") };
        assert_eq!((vitals.health, vitals.oxygen, vitals.temperature), (100.0, 100.0, 5.0));
        assert_eq!(character.network_name, b"player");
        assert_eq!((character.inventory.items[1].item, character.inventory.items[2].item), (15, 6));
        let [x, y, z] = object.position();
        assert!((x + 56.565).abs() < 0.001 && (y - 24.946).abs() < 0.001 && (z + 0.520).abs() < 0.001);
        assert_eq!(object.encode().unwrap(), blob);
    }

    #[test]
    fn a_new_player_is_what_the_original_creates() {
        let blob = recorded_character();
        let recorded = Object::decode(&blob).unwrap();
        let built = Object::new_player(3132, 1, 76561198000000001, b"player", recorded.position(), false);
        assert_eq!(built, recorded);
        assert_eq!(built.encode().unwrap(), blob);
    }

    #[test]
    fn looks_cross_the_wire_as_106_bytes() {
        let mut looks = VisualData::new_character(true);
        looks.color_mesh_hair = [1, 2, 3, 255];
        looks.hat_mesh = 17;
        looks.clothing_mesh = 158;
        looks.is_generated = true;
        looks.hat_mesh_override = 5;
        let block = looks.to_wire();
        assert_eq!(block.len(), VisualData::SIZE);
        assert_eq!(VisualData::from_wire(&block), Some(looks));
        // They are the same bytes a character carries them in.
        let Body::Character { character, .. } = Object::decode(&recorded_character()).unwrap().body else { panic!() };
        let at = recorded_character().windows(VisualData::SIZE).position(|w| w == &character.visual.to_wire()[..]);
        assert!(at.is_some());
        // Another size is not a set of looks; meshes the game lacks are reset.
        assert_eq!(VisualData::from_wire(&block[..105]), None);
        assert_eq!(VisualData::from_wire(&[&block[..], &[0]].concat()), None);
        looks.hat_mesh = 103;
        looks.clothing_mesh = 159;
        let read = VisualData::from_wire(&looks.to_wire()).unwrap();
        assert_eq!((read.hat_mesh, read.clothing_mesh), (0, 0));
    }

    #[test]
    fn a_recorded_plain_object_decodes_and_encodes_back() {
        let blob = recorded_plain_object();
        assert_eq!(blob.len(), 301);
        let object = Object::decode(&blob).expect("whole blob");
        assert_eq!((object.kind(), object.id), (14, 2));
        assert_eq!(object.body, Body::Other(14));
        // Apart from where it is, it is as the constructor leaves it.
        assert_eq!(object, Object::new(2, Body::Other(14), object.transform));
        assert_eq!(object.encode().unwrap(), blob);
    }

    #[test]
    fn every_type_block_has_its_documented_size() {
        let at = translation([1.0, 2.0, 3.0]);
        let bomb = Bomb {
            vehicle_id: -1,
            body_id: -1,
            unique_id: -1,
            body_offset: [0.0; 3],
            component: false,
            component_voxel: [0; 3],
        };
        let cases = [
            (Body::Other(22), 301),
            (Body::Loot { loot_type: 3 }, 305),
            (Body::Drill { segments: 1 }, 305),
            (Body::Cartridge { cartridge_type: 7, spent: true }, 306),
            (Body::Item(Item { item: 9, ..Item::EMPTY }), 323),
            (Body::Bomb { item: Item::EMPTY, bomb }, 360),
            (Body::Creature { vitals: Vitals::default(), creature_type: 28, scale: 1.0 }, 466),
            (Body::Animal { vitals: Vitals::default(), animal_type: 2, scale: 1.5, is_perch: true }, 467),
        ];
        for (body, size) in cases {
            let object = Object::new(7, body, at);
            let blob = object.encode().unwrap();
            assert_eq!(blob.len(), size, "type {}", object.kind());
            assert_eq!(Object::decode(&blob).as_ref(), Some(&object), "type {}", object.kind());
        }
    }

    #[test]
    fn blobs_of_the_wrong_length_are_refused() {
        let blob = recorded_plain_object();
        assert!(Object::decode(&blob[..blob.len() - 1]).is_none());
        let mut longer = blob.clone();
        longer.push(0);
        assert!(Object::decode(&longer).is_none());
        assert!(Object::decode(&[]).is_none());
    }

    #[test]
    fn the_mission_path_and_the_name_are_the_only_variable_parts() {
        let mut object = Object::new_player(1, 2, 3, b"abc", [0.0; 3], true);
        assert_eq!(object.encode().unwrap().len(), 851 + 3);
        object.parent_mission_path = b"data/missions/x".to_vec();
        let blob = object.encode().unwrap();
        assert_eq!(blob.len(), 851 + 3 + 15);
        assert_eq!(Object::decode(&blob), Some(object));
    }
}
