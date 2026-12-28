//! Loose objects as physics bodies: the original's "physics movable"
//! (`c_scene_object_movable`, an object's entity `H[3]`;
//! `reference/notes/read_characters_objects.md` 3).
//!
//! Made by `sub_140441C80` -> `sub_1404010D0` for the object types that
//! have one (`sub_140446830`, v1.15.33 `sub_14049A440`): a casing (64) of
//! the type its ammunition and whether it is spent give ([`of_casing`]), a
//! dropped item (65) of its item's type ([`of_item`]), a piece of coal or
//! ore (69, or item 28) of its kind's ([`of_piece`]), a bomb (66, type 99),
//! a grenade (67, type 110), the flares (57, 62, 63), chaff (68) and a
//! glowstick (71), a loot crate ([`of_loot`]) and the props ([`of_prop`]).
//! Its size is the
//! type's ([`size`]) times the object's `movable_scale` (1 for an item),
//! its mass the type's density ([`density`]) times the scale cubed
//! (`sub_140408130`). The body (`sub_1404012F0`) is a box of those
//! sizes (a cylinder for type 163, the drill rods: `space::rods`), in
//! group 33 meeting everything (all but the characters, `!0x120`, for
//! types 52, 167, 169), with continuous collision when a side is under
//! 0.25 m: a motion threshold of 0.08 and a swept sphere of the size's
//! length plus 0.1. It is put where the object is, turned as it is, and
//! given the object's `movable_velocity` when that is not nought.
//!
//! Each tick the host gives it the water's push and drag
//! (`sub_140405430`, [`water`]).

/// The turn (x, y, z, w) whose axes are the game's rows of a matrix.
pub fn turn_of_rows(rows: [[f64; 3]; 3]) -> [f64; 4] {
    use rapier3d_f64::prelude::{Matrix, Rotation, Vector};
    let axes = rows.map(|r| Vector::new(r[0], r[1], r[2]));
    let turn = Rotation::from_mat3(&Matrix::from_cols(axes[0], axes[1], axes[2])).normalize();
    [turn.x, turn.y, turn.z, turn.w]
}

/// The game's rows (the turned X, Y, Z axes) of a turn (x, y, z, w).
pub fn rows_of_turn(q: [f64; 4]) -> [[f64; 3]; 3] {
    use rapier3d_f64::prelude::{Rotation, Vector};
    let turn = Rotation::from_xyzw(q[0], q[1], q[2], q[3]);
    [Vector::X, Vector::Y, Vector::Z].map(|a| {
        let v = turn * a;
        [v.x, v.y, v.z]
    })
}

/// The movable type of a casing (object 64, `sub_140446830`): by its
/// ammunition (`+224`) and whether it is spent (`+228`).
pub fn of_casing(ammo: u32, spent: bool) -> u32 {
    let s = u32::from(spent);
    match ammo {
        6 => 143 + s,
        7 => if spent { 62 } else { 56 },
        8 => if spent { 63 } else { 57 },
        9 => if spent { 64 } else { 58 },
        12 => if spent { 65 } else { 59 },
        13 => if spent { 66 } else { 60 },
        14 => if spent { 67 } else { 61 },
        _ => 56,
    }
}

/// The movable type of a bomb (object 66) and of a grenade (67).
pub const BOMB: u32 = 99;
pub const GRENADE: u32 = 110;
/// A flare launcher's chaff (`sub_140446830` case 68), as its flares are
/// (case 63).
pub const CHAFF: u32 = 53;
/// A hand flare, a flare gun's flare with smoke and a glowstick (v1.15.33
/// `sub_14049A440` cases 57, 62 and 71: all at scale 1).
pub const FLARE: u32 = 51;
pub const FLARE_CARTRIDGE: u32 = 52;
pub const GLOWSTICK: u32 = 146;

/// A drill rod (object 73): its body is `space::rods`'.
pub const ROD: u32 = 163;

/// The movable type of a piece of coal or ore (`sub_140496840`): object 69,
/// or a dropped item 28, by the item's `uses` (`+200`).
pub fn of_piece(uses: u32) -> u32 {
    match uses {
        0 => 98,
        1..=11 => 151 + uses,
        12 => 166,
        80 => 176,
        _ => 0,
    }
}

/// The movable type of an object without a block of its own (the last
/// switch of `sub_14049A440`): the crates, barrels, pallets and other
/// props. The types that are made otherwise are not looked at here.
pub fn of_prop(object_type: u32) -> u32 {
    match object_type {
        3 | 7 | 8 | 12 => 1,
        4 => 2,
        5 => 3,
        6 | 25 => 19,
        9..=11 => object_type - 5,
        13..=23 => object_type - 6,
        26..=56 => object_type - 6,
        70 => 145,
        74 => 167,
        75 => 169,
        _ => 0,
    }
}

/// The movable type of a loot crate (object 24) by its `loot_type`
/// (`+188`).
pub fn of_loot(loot_type: u32) -> u32 {
    if loot_type == 1 {
        55
    } else {
        18
    }
}

/// The collision group and mask of a movable (`sub_1404012F0`, the host).
pub fn groups(kind: u32) -> (i32, i32) {
    if matches!(kind, 52 | 167 | 169) {
        (33, -289)
    } else {
        (33, -1)
    }
}

/// What a movable's body is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Shape {
    /// `+872..+880`: the sizes (a box's sides).
    pub size: [f32; 3],
    /// `+884`.
    pub mass: f32,
    /// The swept sphere's radius of its continuous collision, when a side
    /// is under 0.25 m.
    pub ccd: Option<f32>,
}

/// The motion threshold of a movable's continuous collision
/// (`sub_1400F1BC0`: 0.08 as `f32`).
pub const CCD_THRESHOLD: f32 = 0.08;

/// `sub_140408130` and the test of `sub_1404012F0`: the shape of a
/// movable of this type at this scale.
pub fn shape(kind: u32, scale: f32) -> Shape {
    let s = size(kind);
    let size = [scale * s[0], scale * s[1], scale * s[2]];
    let mass = ((density(kind) * scale) * scale) * scale;
    let ccd = (size[0] < 0.25 || size[1] < 0.25 || size[2] < 0.25).then(|| {
        let l = ((size[0] * size[0]) + (size[1] * size[1])) + (size[2] * size[2]);
        l.sqrt() + 0.1
    });
    Shape { size, mass, ccd }
}

/// How much of its lift a movable of this type takes (`sub_140405430`).
pub fn lift_factor(kind: u32) -> f32 {
    match kind {
        0x37 | 0x62 | 0x98..=0xA2 | 0xA6 | 0xB0 => 0.1,
        0x92 => 0.55,
        0xA3 | 0xA9 => 0.0,
        0xA7 => 5.0,
        _ => 1.0,
    }
}

/// What a movable keeps of the water between ticks.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Wet {
    /// `+932`: how far under water, 0..1.
    pub submerged: f32,
    /// `+928`: ticks out of the water.
    pub dry: u32,
    /// `+936`: it splashed this tick.
    pub splash: bool,
}

/// What the water does to a movable in a tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Soak {
    /// A force (N) for the whole tick at a point given from the body's
    /// centre, when there is one.
    pub force: Option<([f32; 3], [f64; 3])>,
    /// The damping set again: linear, angular (Bullet's).
    pub damping: (f32, f32),
}

/// `sub_140405430` for a movable out of any tile's water volume: the
/// body's turn as its rows (`m[r]` the game's axes), its centre, its
/// velocity as its wrapper keeps it (`f32`), the ocean's height and
/// velocity at its point (`sub_1401D2B30`), its own linear damping
/// (`+624`).
pub fn water(kind: u32, size: [f32; 3], mass: f32, damping: f32, rows: [[f64; 3]; 3], centre: [f64; 3], velocity: [f32; 3], sea: (f32, [f32; 3]), wet: &mut Wet) -> Soak {
    let k5 = if kind == 167 { 0.050000001f64 } else { 0.0 };
    let m = rows;
    // The point `(0, k5, 0)` of the body, in the order of the original.
    let off = [
        (k5 * m[1][0] + m[0][0] * 0.0) + m[2][0] * 0.0,
        (k5 * m[1][1] + m[0][1] * 0.0) + m[2][1] * 0.0,
        (k5 * m[1][2] + m[0][2] * 0.0) + m[2][2] * 0.0,
    ];
    let y = off[1] + centre[1];
    let half = size[0].min(size[1].min(size[2])) * 0.5;
    let (height, flow) = sea;
    let dv = [flow[0] - velocity[0], flow[1] - velocity[1], flow[2] - velocity[2]];
    let depth = y - f64::from(height);
    let k = ((-((depth as f32) - half) / (half + half)).max(0.0)).min(1.0);
    wet.submerged = k;
    let m02 = mass * 0.2;
    let m03 = mass * 0.30000001;
    let drag = [(dv[0] * k) * m02, (k * dv[1]) * m02, (dv[2] * k) * m02];
    let lift = lift_factor(kind);
    let mut force = None;
    if ((drag[0] * drag[0]) + (drag[1] * drag[1])) + (drag[2] * drag[2]) > 0.0000099999997 {
        let side = ((k * 0.0) * m03) * lift;
        let f = [(side + drag[0]) * 60.0, (((k * m03) * lift) + drag[1]) * 60.0, (side + drag[2]) * 60.0];
        let at = off.map(|v| f64::from(v as f32));
        force = Some((f, at));
    }
    wet.splash = wet.submerged > 0.0 && dv[1] > 2.0 && wet.dry > 30;
    let linear = if matches!(kind, 167 | 169) && wet.submerged > 0.0 { 0.99998999 } else { damping };
    let angular = (wet.submerged * 0.80000001) + 0.050000001;
    if wet.submerged <= 0.0 {
        wet.dry += 1;
    } else {
        wet.dry = 0;
    }
    Soak { force, damping: (linear, angular) }
}

/// `sub_1404075B0`: the size of a movable type at scale 1 (x, y, z).
pub fn size(kind: u32) -> [f32; 3] {
    match kind {
        1 | 18 | 55 => [1.0, 1.0, 1.0],
        2 => [0.55, 0.55, 0.55],
        3 => [1.25, 1.0, 0.8],
        4 => [0.5, 1.0, 0.5],
        5 => [0.45, 0.85, 0.85],
        6 => [0.75, 0.8, 0.45],
        7 => [1.1, 1.45, 1.0],
        8 | 70 | 170 => [0.4, 0.25, 0.35],
        9 | 15 => [0.4, 0.25, 0.25],
        10 => [0.8, 0.25, 0.6],
        11 | 29 | 35 | 37 | 42 | 44 | 48 | 62 | 73 | 75 | 78 | 79 | 80 | 81 | 82 | 84 | 85 | 86 | 88 | 90 | 91 | 92 | 93 | 95 | 97 | 98 | 99 | 100 | 103 | 104 | 105 | 107 | 109 | 110 | 111 | 112 | 113 | 114 | 115 | 141 | 142 | 143 | 144 | 152 | 153 | 154 | 155 | 156 | 157 | 158 | 159 | 160 | 161 | 162 | 166 | 168 | 176 => [0.25, 0.25, 0.25],
        12 => [0.3, 0.25, 0.3],
        13 => [0.7, 0.6, 0.6],
        14 => [0.35, 0.25, 0.25],
        16 => [0.4, 0.5, 0.4],
        17 => [0.3, 0.25, 0.4],
        19 => [0.75, 1.0, 0.8],
        20 => [1.0, 1.0, 0.3],
        21 => [1.4, 1.3, 1.5],
        22 => [0.75, 1.35, 1.15],
        23 => [1.6, 0.3, 1.6],
        24 => [0.8, 0.8, 1.5],
        25 => [0.35, 0.85, 0.25],
        26 => [2.25, 1.05, 1.2],
        27 | 46 | 56 | 167 => [0.25, 0.3, 0.25],
        28 => [0.7, 1.1, 0.85],
        30 => [0.75, 0.5, 0.85],
        31 => [0.4, 0.25, 0.45],
        32 => [0.85, 0.45, 0.55],
        33 => [1.0, 0.65, 0.75],
        34 => [0.3, 0.7, 0.45],
        36 => [0.35, 0.25, 0.5],
        38 => [0.35, 0.65, 0.4],
        39 => [0.35, 0.6, 0.3],
        40 => [0.35, 0.25, 0.4],
        41 | 51 | 146 => [0.3, 0.25, 0.25],
        43 => [0.3, 0.35, 0.25],
        45 | 65 | 66 | 67 => [0.25, 0.45, 0.25],
        47 | 63 | 76 => [0.25, 0.35, 0.25],
        49 => [0.45, 0.4, 0.4],
        50 => [0.75, 1.0, 0.65],
        52 | 53 => [0.3, 0.3, 0.4],
        57 | 116 | 117 | 118 | 119 | 120 | 121 | 122 | 123 | 124 | 125 | 126 | 127 | 128 | 129 | 130 | 169 => [0.25, 0.4, 0.25],
        58 | 77 => [0.25, 0.65, 0.25],
        59 | 60 | 61 => [0.25, 0.7, 0.25],
        64 | 74 | 83 | 89 | 94 => [0.25, 0.55, 0.25],
        68 | 69 | 72 | 96 | 164 | 165 => [0.35, 0.25, 0.35],
        71 | 147 | 148 | 149 | 150 | 151 => [0.45, 0.25, 0.55],
        87 => [0.35, 0.6, 0.25],
        101 | 131 | 132 | 133 | 134 | 135 => [0.25, 0.75, 0.25],
        102 => [0.25, 0.6, 0.25],
        106 => [0.25, 0.75, 0.35],
        108 => [0.25, 1.0, 0.35],
        136 | 137 | 138 | 139 | 140 => [0.25, 1.0, 0.25],
        145 => [25.0, 25.0, 25.0],
        163 => [0.25, 0.25, 10.0],
        171 | 172 | 173 | 174 | 175 => [0.5, 0.5, 0.25],
        // "33s?" three times.
        _ => [0.95, 0.95, 0.95],
    }
}

/// `sub_140407320`: the density of a movable type (its mass is this
/// times the scale cubed).
pub fn density(kind: u32) -> f32 {
    match kind {
        1 | 18 | 55 => 400.0,
        2 | 8 | 9 | 11 | 17 | 27 | 29 | 57 => 2.0,
        3 | 7 => 60.0,
        4 | 43 => 30.0,
        10 => 6.0,
        12 | 38 | 39 | 48 | 49 | 52 => 10.0,
        14 | 15 | 34 | 51 | 59 | 146 => 5.0,
        16 | 20 | 32 => 20.0,
        19 => 80.0,
        21 | 22 | 50 | 116 | 117 | 118 | 119 | 120 | 163 => 100.0,
        23 | 30 | 74 | 76 | 83 | 87 | 89 | 93 | 94 | 101 | 102 | 111 | 112 | 113 | 114 | 115 => 50.0,
        24 => 300.0,
        25 => 35.0,
        26 => 175.0,
        28 => 125.0,
        31 | 35 | 36 | 37 | 40 | 41 | 42 | 44 | 45 | 46 | 58 => 3.0,
        33 | 47 => 15.0,
        53 | 73 | 75 | 78 | 79 | 80 | 81 | 82 | 84 | 85 | 86 | 88 | 90 | 91 | 92 | 95 | 97 | 98 | 99 | 100 | 103 | 104 | 105 | 106 | 107 | 108 | 109 | 110 | 141 | 142 | 152 | 153 | 154 | 155 | 156 | 157 | 158 | 159 | 160 | 161 | 162 | 166 | 168 | 176 => 25.0,
        56 | 65 | 143 | 144 => 1.0,
        60 => 7.5,
        62 => 0.2,
        63 => 0.4,
        64 => 0.6,
        66 => 1.5,
        67 => 4.0,
        68 | 69 | 70 | 71 | 72 | 77 | 96 | 147 | 148 | 149 | 150 | 151 | 164 | 165 | 170 => 75.0,
        121 | 122 | 123 | 124 | 125 | 126 | 127 | 128 | 129 | 130 | 131 | 132 | 133 | 134 | 135 => 150.0,
        136 | 137 | 138 | 139 | 140 => 250.0,
        145 => 1000.0,
        167 | 169 => 0.5,
        171 | 172 | 173 | 174 | 175 => 200.0,
        _ => 40.0,
    }
}

/// `sub_140407CF0`: the movable type of a dropped item (object type 65),
/// by its id; `uses` is the item's `+8`.
pub fn of_item(item: u32, uses: i32) -> u32 {
    match item {
        1 => 68,
        2 => 69,
        3 => 70,
        4 => 71,
        5 => 72,
        7 => 74,
        8 => 75,
        9 => 76,
        10 => 77,
        11 => 78,
        12 => 79,
        13 => 80,
        14 => 82,
        15 => 81,
        16 => 83,
        17 => 84,
        18 => 85,
        19 => 86,
        20 => 87,
        21 => 88,
        22 => 89,
        23 => 90,
        24 => 91,
        25 => 92,
        26 => 93,
        27 => 94,
        28 => 95,
        29 => 96,
        30 => 97,
        31 => 99,
        32 => 100,
        33 => u32::from(uses <= 0) + 101,
        34 => 103,
        35 => 104,
        36 => 105,
        37 => 106,
        38 => 107,
        39 => 108,
        40 => 109,
        41 => 110,
        42 => 111,
        43 => 112,
        44 => 113,
        45 => 114,
        46 => 115,
        47 => 116,
        48 => 117,
        49 => 118,
        50 => 119,
        51 => 120,
        52 => 121,
        53 => 122,
        54 => 123,
        55 => 124,
        56 => 125,
        57 => 126,
        58 => 127,
        59 => 128,
        60 => 129,
        61 => 130,
        62 => 131,
        63 => 132,
        64 => 133,
        65 => 134,
        66 => 135,
        67 => 136,
        68 => 137,
        69 => 138,
        70 => 139,
        71 => 140,
        72 => 141,
        73 => 142,
        74 => 147,
        75 => 148,
        76 => 149,
        77 => 150,
        78 => 151,
        79 => 164,
        80 => 165,
        81 => 168,
        149 => 170,
        150 => 171,
        151 => 172,
        152 => 173,
        153 => 174,
        154 => 175,
        _ => 73,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shapes_are_the_types_size_and_density_by_the_scale() {
        // A spent casing of ammunition 8 is of type 63, a fresh one of 6 of
        // 143 (0.25 m a side); at half scale its sides are under 0.25 m and
        // it gets continuous collision.
        assert_eq!(of_casing(8, true), 63);
        assert_eq!(of_casing(6, false), 143);
        let s = shape(143, 0.5);
        assert_eq!(s.size, [0.125, 0.125, 0.125]);
        assert_eq!(s.mass, ((density(143) * 0.5) * 0.5) * 0.5);
        assert_eq!(s.ccd, Some((((0.125f32 * 0.125) + (0.125 * 0.125)) + (0.125 * 0.125)).sqrt() + 0.1));
        assert_eq!(shape(110, 1.0).ccd, None);
        // Item 33 by whether it has uses left.
        assert_eq!((of_item(33, 0), of_item(33, 1)), (102, 101));
        assert_eq!(of_item(1, 0), 68);
        assert_eq!(size(9999), [0.95, 0.95, 0.95]);
        assert_eq!(groups(167), (33, -289));
        // The props: a crate, a barrel, the last of the run, one the switch
        // does not name; coal and the ores.
        assert_eq!([3, 4, 9, 11, 13, 23, 25, 26, 28, 56, 70, 2].map(of_prop), [1, 2, 4, 6, 7, 17, 19, 20, 22, 50, 145, 0]);
        assert_eq!([0, 1, 11, 12, 13, 80].map(of_piece), [98, 152, 162, 166, 0, 176]);
        assert_eq!((of_loot(0), of_loot(1)), (18, 55));
    }

    /// Half under water and sinking at 1 m/s through still water: the
    /// drag `0.2 m k dv` and the lift `0.3 m k`, both times 60.
    #[test]
    fn the_water_pushes_up_and_drags() {
        let mut wet = Wet::default();
        let rows = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let soak = water(110, [0.25; 3], 50.0, 0.0, rows, [0.0, 0.0, 0.0], [0.0, -1.0, 0.0], (0.0, [0.0; 3]), &mut wet);
        assert_eq!(wet.submerged, 0.5);
        let (f, at) = soak.force.unwrap();
        assert_eq!(at, [0.0; 3]);
        assert_eq!(f[1], (((0.5 * (50.0 * 0.30000001f32)) * 1.0) + (0.5 * 1.0) * (50.0 * 0.2)) * 60.0);
        assert_eq!(soak.damping, (0.0, 0.5 * 0.80000001 + 0.050000001));
        // At rest in the water nothing pushes: the drag is under the
        // original's threshold, and the lift goes with it.
        let soak = water(110, [0.25; 3], 50.0, 0.0, rows, [0.0, 0.0, 0.0], [0.0; 3], (0.0, [0.0; 3]), &mut wet);
        assert!(soak.force.is_none());
    }
}
