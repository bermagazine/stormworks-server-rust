//! The world's fish: the original's `c_scene_wildlife_manager` (vtable
//! 0x1409350C8, the scene's `+3032`, built by `sub_140497130`), its 67
//! kinds of fish, crabs and lobsters (the table at 0x140AB1550 that the
//! initialiser `sub_140085150` fills, 256 bytes a kind) and the three
//! questions components ask it: which fish are near a place (vt+0
//! `sub_140499F50`, the fish finder's), where one fish is (vt+8
//! `sub_14049A080`) and which crab a lobster pot catches at a place (vt+16
//! `sub_14049A110`). `reference/notes/fish.md` has what was read.
//!
//! The manager's host-side population step (the spawn and despawn of
//! `sub_14049A740`) is [`Wildlife::populate`]; the fish's own swimming
//! (`sub_140425080`, `sub_1404277C0`, `sub_1404267E0`) moves a physics
//! body of each fish and is not ported: a fish stays where it was made.

use std::sync::atomic::{AtomicU32, Ordering};

/// How many kinds there are (`0x43`).
pub const KINDS: usize = 67;
/// The first kind a lobster pot catches: kinds 43 to 66 are the crabs and
/// lobsters (`sub_140497130` 0x140497940: `edi = 0x2B` to `0x42`).
pub const FIRST_CRAB: u32 = 43;
/// The kind no fish is: the hotspot path skips a spawn of it
/// (`sub_14049A740` LABEL_23).
pub const NO_KIND: u32 = 67;

/// One kind, as its 256-byte entry has it. The names of the fields that
/// nothing on the server's paths reads are their offsets.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Species {
    /// +4.
    pub k4: u32,
    /// +8: the item a caught one is (`sub_140604CF0`, `sub_140605680`).
    pub item: u32,
    /// +12.
    pub k12: u32,
    /// +32, +36, +40: the size of the body of a crab (box) or of a fish
    /// (+36 the capsule's length, `sub_140424810`).
    pub size: [f32; 3],
    /// +44: a scale of the body (`sub_140424810`, `sub_1404277C0`).
    pub f44: f32,
    /// +48, as its bits (a float for the fish, 0 for the crabs).
    pub w48: u32,
    /// +52.
    pub f52: f32,
    /// +56.
    pub d56: u32,
    /// +60: how it moves: 0 swims (`sub_140425080`), 1 and 2 walk the floor
    /// (`sub_1404267E0`, a box body, `sub_140424810`).
    pub motion: u32,
    /// +64, +68: where it lives: the band of `z` (`(z + 25000) / 50000`) and
    /// of depth (`1 - (y + 300) / 300`), each 0..1 (`sub_140497130`).
    pub band: [f32; 2],
    /// +72, +73.
    pub b72: u8,
    pub b73: u8,
}

/// The kinds' names as `server.getFishData` gives them: the default
/// (English) text of each kind's string id `k12` (2416 + kind), registered
/// in `sub_14012E5F0` (0x14013D204 on: `"Anchovy"` for id 0x970). A
/// language file loaded over them is not looked at.
pub const NAMES: [&str; KINDS] = [
    "Anchovy", "Anglerfish", "Arctic Char", "Ballan Lizardfish", "Ballan Wrasse", "Barreleye Fish", "Black Bream", "Black Dragonfish", "Clownfish", "Cod", "Dolphinfish", "Gulper Eel", "Haddock", "Hake", "Herring", "John Dory", "Labrus", "Lanternfish", "Mackerel", "Midshipman", "Perch", "Pike", "Pinecone Fish", "Pollock", "Red Mullet", "Rockfish", "Sablefish", "Salmon", "Sardine", "Scad", "Sea Bream", "Sea Halibut", "Sea Piranha", "Seabass", "Slimehead", "Snapper", "Golden Snapper", "Snook", "Spadefish", "Trout", "Tubeshoulders Fish", "Viperfish", "Yellowfin Tuna", "Blue Crab", "Brown Box Crab", "Coconut Crab", "Dungeness Crab", "Furry Lobster", "Atlantic Lobster", "Common Lobster", "Horseshoe Crab", "Red Rock Lobster", "Cape Rock Lobster", "Jonah Crab", "King Crab", "Mud Crab", "Munida Lobster", "Ornate Rock Lobster", "Panulirus Interruptus", "Red King Crab", "Reef Lobster", "Slipper Lobster", "Snow Crab", "Southern Rock Lobster", "Spider Crab", "Spiny Lobster", "Stone Crab",
];

/// The 67 kinds, by kind, from `sub_140085150` (the first 34 written in
/// place, the rest through `sub_1401F0A30`) and its constants in `.rdata`
/// (each entry's first 16 bytes: kind, `k4`, item, `k12`).
pub static SPECIES: [Species; KINDS] = [
    //  0 anchovie
    Species { k4: 13, item: 82, k12: 2416, size: [0.0, 0.25, 0.0], f44: 2.0, w48: 0x00000000, f52: 125.0, d56: 0, motion: 0, band: [0.3, 1.0], b72: 0, b73: 0 },
    //  1 anglerfish
    Species { k4: 14, item: 83, k12: 2417, size: [0.0, 0.83, 0.0], f44: 0.3, w48: 0x3F000000, f52: 300.0, d56: 1, motion: 0, band: [0.5, 1.0], b72: 1, b73: 1 },
    //  2 arctic_char
    Species { k4: 15, item: 84, k12: 2418, size: [0.0, 0.73, 0.0], f44: 0.5, w48: 0x3E4CCCCD, f52: 50.0, d56: 4, motion: 0, band: [0.9, 0.0], b72: 0, b73: 1 },
    //  3 ballan_lizardfish
    Species { k4: 16, item: 85, k12: 2419, size: [0.0, 1.15, 0.0], f44: 0.6, w48: 0x3E99999A, f52: 200.0, d56: 1, motion: 0, band: [0.5, 0.5], b72: 1, b73: 1 },
    //  4 ballan_wrasse
    Species { k4: 17, item: 86, k12: 2420, size: [0.0, 0.7, 0.0], f44: 1.0, w48: 0x3ECCCCCD, f52: 150.0, d56: 1, motion: 0, band: [0.4, 0.3], b72: 0, b73: 1 },
    //  5 barreleye_fish
    Species { k4: 18, item: 87, k12: 2421, size: [0.0, 0.25, 0.0], f44: 2.0, w48: 0x3DCCCCCD, f52: 400.0, d56: 0, motion: 0, band: [0.3, 0.8], b72: 1, b73: 0 },
    //  6 black_bream
    Species { k4: 19, item: 88, k12: 2422, size: [0.0, 0.3, 0.0], f44: 1.3, w48: 0x3F333333, f52: 100.0, d56: 3, motion: 0, band: [0.5, 0.5], b72: 0, b73: 1 },
    //  7 black_dragonfish
    Species { k4: 20, item: 89, k12: 2423, size: [0.0, 0.51, 0.0], f44: 1.0, w48: 0x3E4CCCCD, f52: 300.0, d56: 1, motion: 0, band: [0.5, 1.0], b72: 1, b73: 1 },
    //  8 clown_fish
    Species { k4: 21, item: 90, k12: 2424, size: [0.0, 0.25, 0.0], f44: 1.0, w48: 0x00000000, f52: 200.0, d56: 0, motion: 0, band: [0.0, 0.2], b72: 0, b73: 0 },
    //  9 cod
    Species { k4: 22, item: 91, k12: 2425, size: [0.0, 1.0, 0.0], f44: 0.7, w48: 0x3ECCCCCD, f52: 100.0, d56: 3, motion: 0, band: [1.0, 0.4], b72: 0, b73: 1 },
    // 10 dolphinfish
    Species { k4: 23, item: 92, k12: 2426, size: [0.0, 0.65, 0.0], f44: 1.4, w48: 0x3F000000, f52: 75.0, d56: 3, motion: 0, band: [0.0, 0.3], b72: 0, b73: 1 },
    // 11 gulper_eel
    Species { k4: 24, item: 93, k12: 2427, size: [0.0, 3.0, 0.0], f44: 0.3, w48: 0x3E99999A, f52: 300.0, d56: 1, motion: 0, band: [0.5, 0.7], b72: 1, b73: 1 },
    // 12 haddock
    Species { k4: 25, item: 94, k12: 2428, size: [0.0, 0.32, 0.0], f44: 1.3, w48: 0x3F333333, f52: 75.0, d56: 2, motion: 0, band: [0.5, 0.4], b72: 0, b73: 1 },
    // 13 hake
    Species { k4: 26, item: 95, k12: 2429, size: [0.0, 0.28, 0.0], f44: 2.0, w48: 0x3F4CCCCD, f52: 100.0, d56: 3, motion: 0, band: [0.3, 0.7], b72: 0, b73: 1 },
    // 14 herring
    Species { k4: 27, item: 96, k12: 2430, size: [0.0, 0.25, 0.0], f44: 1.0, w48: 0x3E4CCCCD, f52: 150.0, d56: 0, motion: 0, band: [0.4, 0.3], b72: 0, b73: 0 },
    // 15 john_dory
    Species { k4: 28, item: 97, k12: 2431, size: [0.0, 0.66, 0.0], f44: 0.7, w48: 0x3E99999A, f52: 250.0, d56: 1, motion: 0, band: [0.1, 0.1], b72: 0, b73: 1 },
    // 16 labrus
    Species { k4: 29, item: 98, k12: 2432, size: [0.0, 0.3, 0.0], f44: 1.2, w48: 0x3E4CCCCD, f52: 250.0, d56: 2, motion: 0, band: [0.0, 0.2], b72: 0, b73: 1 },
    // 17 lanternfish
    Species { k4: 30, item: 99, k12: 2433, size: [0.0, 0.25, 0.0], f44: 1.0, w48: 0x00000000, f52: 100.0, d56: 0, motion: 0, band: [0.5, 0.3], b72: 1, b73: 0 },
    // 18 mackerel
    Species { k4: 31, item: 100, k12: 2434, size: [0.0, 0.29, 0.0], f44: 1.2, w48: 0x3ECCCCCD, f52: 50.0, d56: 2, motion: 0, band: [0.2, 0.2], b72: 0, b73: 1 },
    // 19 midshipman
    Species { k4: 32, item: 101, k12: 2435, size: [0.0, 0.37, 0.0], f44: 1.0, w48: 0x3E4CCCCD, f52: 250.0, d56: 1, motion: 0, band: [0.5, 0.5], b72: 1, b73: 1 },
    // 20 perch
    Species { k4: 33, item: 102, k12: 2436, size: [0.0, 0.51, 0.0], f44: 1.0, w48: 0x3ECCCCCD, f52: 100.0, d56: 2, motion: 0, band: [0.5, 0.1], b72: 0, b73: 1 },
    // 21 pike
    Species { k4: 34, item: 103, k12: 2437, size: [0.0, 1.01, 0.0], f44: 0.7, w48: 0x3F000000, f52: 150.0, d56: 2, motion: 0, band: [0.5, 0.0], b72: 0, b73: 1 },
    // 22 pinecone_fish
    Species { k4: 35, item: 104, k12: 2438, size: [0.0, 0.25, 0.0], f44: 1.6, w48: 0x00000000, f52: 175.0, d56: 0, motion: 0, band: [0.2, 0.3], b72: 1, b73: 0 },
    // 23 pollack
    Species { k4: 36, item: 105, k12: 2439, size: [0.0, 0.61, 0.0], f44: 1.0, w48: 0x3E99999A, f52: 50.0, d56: 2, motion: 0, band: [0.5, 0.3], b72: 0, b73: 1 },
    // 24 red_mullet
    Species { k4: 37, item: 106, k12: 2440, size: [0.0, 0.3, 0.0], f44: 1.0, w48: 0x3E4CCCCD, f52: 75.0, d56: 2, motion: 0, band: [0.4, 0.1], b72: 0, b73: 1 },
    // 25 rockfish
    Species { k4: 38, item: 107, k12: 2441, size: [0.0, 0.52, 0.0], f44: 1.1, w48: 0x3ECCCCCD, f52: 125.0, d56: 1, motion: 0, band: [0.6, 0.3], b72: 0, b73: 1 },
    // 26 sablefish
    Species { k4: 39, item: 108, k12: 2442, size: [0.0, 0.84, 0.0], f44: 0.7, w48: 0x3ECCCCCD, f52: 125.0, d56: 3, motion: 0, band: [1.0, 0.9], b72: 0, b73: 1 },
    // 27 salmon
    Species { k4: 40, item: 109, k12: 2443, size: [0.0, 1.2, 0.0], f44: 0.5, w48: 0x3ECCCCCD, f52: 100.0, d56: 2, motion: 0, band: [0.7, 0.0], b72: 0, b73: 1 },
    // 28 sardine
    Species { k4: 41, item: 110, k12: 2444, size: [0.0, 0.15, 0.0], f44: 1.0, w48: 0x00000000, f52: 125.0, d56: 0, motion: 0, band: [0.1, 0.1], b72: 0, b73: 0 },
    // 29 scad
    Species { k4: 42, item: 111, k12: 2445, size: [0.0, 0.27, 0.0], f44: 1.0, w48: 0x3DCCCCCD, f52: 125.0, d56: 0, motion: 0, band: [0.4, 0.4], b72: 0, b73: 0 },
    // 30 sea_bream
    Species { k4: 43, item: 112, k12: 2446, size: [0.0, 0.34, 0.0], f44: 0.9, w48: 0x3E4CCCCD, f52: 100.0, d56: 3, motion: 0, band: [0.5, 0.0], b72: 0, b73: 1 },
    // 31 sea_halibut
    Species { k4: 44, item: 113, k12: 2447, size: [0.0, 1.31, 0.0], f44: 0.6, w48: 0x3F19999A, f52: 250.0, d56: 3, motion: 0, band: [0.8, 0.1], b72: 0, b73: 1 },
    // 32 sea_piranha
    Species { k4: 45, item: 114, k12: 2448, size: [0.0, 0.42, 0.0], f44: 1.0, w48: 0x3E4CCCCD, f52: 100.0, d56: 2, motion: 0, band: [0.1, 1.0], b72: 0, b73: 1 },
    // 33 seabass
    Species { k4: 46, item: 115, k12: 2449, size: [0.0, 0.69, 0.0], f44: 1.0, w48: 0x3ECCCCCD, f52: 75.0, d56: 2, motion: 0, band: [0.3, 0.2], b72: 0, b73: 1 },
    // 34 slimehead
    Species { k4: 47, item: 116, k12: 2450, size: [0.0, 0.6, 0.0], f44: 0.7, w48: 0x3E99999A, f52: 200.0, d56: 1, motion: 0, band: [0.2, 1.0], b72: 1, b73: 1 },
    // 35 snapper
    Species { k4: 48, item: 117, k12: 2451, size: [0.0, 0.42, 0.0], f44: 1.0, w48: 0x3F19999A, f52: 100.0, d56: 2, motion: 0, band: [0.2, 0.3], b72: 0, b73: 1 },
    // 36 snapper_gold
    Species { k4: 49, item: 118, k12: 2452, size: [0.0, 0.6, 0.0], f44: 1.0, w48: 0x3F4CCCCD, f52: 150.0, d56: 1, motion: 0, band: [0.2, 0.3], b72: 0, b73: 1 },
    // 37 snook
    Species { k4: 50, item: 119, k12: 2453, size: [0.0, 0.78, 0.0], f44: 1.0, w48: 0x3F000000, f52: 75.0, d56: 3, motion: 0, band: [0.3, 0.1], b72: 0, b73: 1 },
    // 38 spadefish
    Species { k4: 51, item: 120, k12: 2454, size: [0.0, 0.84, 0.0], f44: 0.6, w48: 0x3ECCCCCD, f52: 150.0, d56: 1, motion: 0, band: [0.1, 0.1], b72: 0, b73: 1 },
    // 39 trout
    Species { k4: 52, item: 121, k12: 2455, size: [0.0, 0.23, 0.0], f44: 2.0, w48: 0x3E99999A, f52: 75.0, d56: 2, motion: 0, band: [0.6, 0.2], b72: 0, b73: 1 },
    // 40 tubeshoulders_fish
    Species { k4: 53, item: 122, k12: 2456, size: [0.0, 0.3, 0.0], f44: 0.8, w48: 0x3E4CCCCD, f52: 300.0, d56: 0, motion: 0, band: [0.5, 0.6], b72: 1, b73: 0 },
    // 41 viperfish
    Species { k4: 54, item: 123, k12: 2457, size: [0.0, 0.27, 0.0], f44: 0.8, w48: 0x3DCCCCCD, f52: 400.0, d56: 0, motion: 0, band: [0.2, 1.0], b72: 1, b73: 0 },
    // 42 yellowfin_tuna
    Species { k4: 55, item: 124, k12: 2458, size: [0.0, 0.81, 0.0], f44: 1.2, w48: 0x3F800000, f52: 100.0, d56: 2, motion: 0, band: [0.2, 0.5], b72: 0, b73: 1 },
    // 43 blue_crab
    Species { k4: 56, item: 125, k12: 2459, size: [0.53, 0.63, 0.43], f44: 0.3, w48: 0x00000000, f52: 500.0, d56: 0, motion: 1, band: [0.4, 0.9], b72: 0, b73: 0 },
    // 44 brown_box_crab
    Species { k4: 57, item: 126, k12: 2460, size: [0.53, 0.67, 0.43], f44: 0.3, w48: 0x00000000, f52: 300.0, d56: 0, motion: 1, band: [0.6, 0.9], b72: 0, b73: 0 },
    // 45 coconut_crab
    Species { k4: 58, item: 127, k12: 2461, size: [0.48, 0.57, 0.34], f44: 0.8, w48: 0x00000000, f52: 300.0, d56: 0, motion: 1, band: [0.1, 0.9], b72: 0, b73: 0 },
    // 46 dungeness_crab
    Species { k4: 59, item: 128, k12: 2462, size: [0.37, 0.46, 0.25], f44: 0.5, w48: 0x00000000, f52: 400.0, d56: 0, motion: 1, band: [0.5, 0.9], b72: 0, b73: 0 },
    // 47 furry_lobster
    Species { k4: 60, item: 129, k12: 2463, size: [0.31, 0.31, 0.25], f44: 0.7, w48: 0x00000000, f52: 300.0, d56: 0, motion: 2, band: [0.2, 0.9], b72: 0, b73: 0 },
    // 48 homarus_americanus
    Species { k4: 61, item: 130, k12: 2464, size: [0.31, 0.31, 0.25], f44: 0.7, w48: 0x00000000, f52: 300.0, d56: 0, motion: 2, band: [0.6, 0.9], b72: 0, b73: 0 },
    // 49 homarus_gammarus
    Species { k4: 62, item: 131, k12: 2465, size: [0.31, 0.31, 0.25], f44: 0.7, w48: 0x00000000, f52: 300.0, d56: 0, motion: 2, band: [0.6, 0.9], b72: 0, b73: 0 },
    // 50 horseshoe_crab
    Species { k4: 63, item: 132, k12: 2466, size: [0.8, 1.41, 0.61], f44: 0.2, w48: 0x00000000, f52: 400.0, d56: 0, motion: 2, band: [0.2, 0.9], b72: 0, b73: 0 },
    // 51 jasus_edwardsii
    Species { k4: 64, item: 133, k12: 2467, size: [0.36, 0.4, 0.25], f44: 0.7, w48: 0x00000000, f52: 400.0, d56: 0, motion: 2, band: [0.4, 0.9], b72: 0, b73: 0 },
    // 52 jasus_lalandii
    Species { k4: 65, item: 134, k12: 2468, size: [0.4, 0.4, 0.25], f44: 0.7, w48: 0x00000000, f52: 500.0, d56: 0, motion: 2, band: [0.3, 0.9], b72: 0, b73: 0 },
    // 53 jonah_crab
    Species { k4: 66, item: 135, k12: 2469, size: [0.37, 0.54, 0.25], f44: 0.5, w48: 0x00000000, f52: 500.0, d56: 0, motion: 1, band: [0.4, 0.9], b72: 0, b73: 0 },
    // 54 king_crab
    Species { k4: 67, item: 136, k12: 2470, size: [0.37, 0.71, 0.31], f44: 0.8, w48: 0x00000000, f52: 300.0, d56: 0, motion: 1, band: [0.8, 0.9], b72: 0, b73: 0 },
    // 55 mud_crab
    Species { k4: 68, item: 137, k12: 2471, size: [0.42, 0.43, 0.25], f44: 0.5, w48: 0x00000000, f52: 600.0, d56: 0, motion: 1, band: [0.0, 0.9], b72: 0, b73: 0 },
    // 56 munida_lobster
    Species { k4: 69, item: 138, k12: 2472, size: [0.5, 0.48, 0.25], f44: 0.7, w48: 0x00000000, f52: 500.0, d56: 0, motion: 2, band: [0.5, 0.9], b72: 0, b73: 0 },
    // 57 ornate_rock_lobster
    Species { k4: 70, item: 139, k12: 2473, size: [0.43, 0.45, 0.25], f44: 0.7, w48: 0x00000000, f52: 700.0, d56: 0, motion: 2, band: [0.3, 0.9], b72: 0, b73: 0 },
    // 58 panulirus_interruptus
    Species { k4: 71, item: 140, k12: 2474, size: [0.41, 0.45, 0.25], f44: 0.7, w48: 0x00000000, f52: 500.0, d56: 0, motion: 2, band: [0.4, 0.9], b72: 0, b73: 0 },
    // 59 red_king_crab
    Species { k4: 72, item: 141, k12: 2475, size: [0.36, 0.51, 0.25], f44: 0.7, w48: 0x00000000, f52: 300.0, d56: 0, motion: 1, band: [0.8, 0.9], b72: 0, b73: 0 },
    // 60 reef_lobster
    Species { k4: 73, item: 142, k12: 2476, size: [0.4, 0.38, 0.25], f44: 0.7, w48: 0x00000000, f52: 600.0, d56: 0, motion: 2, band: [0.0, 0.9], b72: 0, b73: 0 },
    // 61 slipper_lobster
    Species { k4: 74, item: 143, k12: 2477, size: [0.34, 0.41, 0.25], f44: 0.7, w48: 0x00000000, f52: 500.0, d56: 0, motion: 2, band: [0.4, 0.9], b72: 0, b73: 0 },
    // 62 snow_crab
    Species { k4: 75, item: 144, k12: 2478, size: [0.33, 0.41, 0.25], f44: 0.7, w48: 0x00000000, f52: 600.0, d56: 0, motion: 1, band: [0.9, 0.9], b72: 0, b73: 0 },
    // 63 southern_rock_lobster
    Species { k4: 76, item: 145, k12: 2479, size: [0.41, 0.45, 0.25], f44: 0.7, w48: 0x00000000, f52: 500.0, d56: 0, motion: 2, band: [0.4, 0.9], b72: 0, b73: 0 },
    // 64 spider_crab
    Species { k4: 77, item: 146, k12: 2480, size: [0.48, 0.59, 0.36], f44: 1.4, w48: 0x00000000, f52: 700.0, d56: 0, motion: 1, band: [0.5, 0.9], b72: 0, b73: 0 },
    // 65 spiny_lobster
    Species { k4: 78, item: 147, k12: 2481, size: [0.41, 0.41, 0.25], f44: 0.7, w48: 0x00000000, f52: 500.0, d56: 0, motion: 2, band: [0.3, 0.9], b72: 0, b73: 0 },
    // 66 stone_crab
    Species { k4: 79, item: 148, k12: 2482, size: [0.31, 0.39, 0.25], f44: 0.5, w48: 0x00000000, f52: 300.0, d56: 0, motion: 1, band: [0.2, 0.9], b72: 0, b73: 0 },
];

/// The kind a fish item is (`sub_1401F0C70`): items 83 to 148 are kinds 1
/// to 66; anything else is kind 0 (item 82 among them).
pub fn kind_of_item(item: u32) -> u32 {
    if (83..=148).contains(&item) {
        item - 82
    } else {
        0
    }
}

/// The item a fish of a kind is, once caught (`+8` of its entry).
pub fn item_of_kind(kind: u32) -> Option<u32> {
    SPECIES.get(kind as usize).map(|s| s.item)
}

/// Whether a kind walks the floor (`+60` is 1 or 2: `(motion - 1) <= 1`).
pub fn walks(kind: u32) -> bool {
    SPECIES.get(kind as usize).is_some_and(|s| s.motion.wrapping_sub(1) <= 1)
}

/// The state of the C runtime's `rand` the original draws from in the
/// component ticks (MSVC: `s = 214013 s + 2531011`, `(s >> 16) & 0x7FFF`,
/// seed 1). The original shares one `rand` with everything it draws; here
/// whoever draws through [`crt_rand`] shares this one.
static CRT: AtomicU32 = AtomicU32::new(1);

/// `rand()`.
pub fn crt_rand() -> u32 {
    // In its turn when vehicles are ticked side by side (`sw_script::turn`).
    sw_script::turn::ordered(crt_rand_now)
}

fn crt_rand_now() -> u32 {
    let mut state = CRT.load(Ordering::Relaxed);
    state = state.wrapping_mul(214_013).wrapping_add(2_531_011);
    CRT.store(state, Ordering::Relaxed);
    (state >> 16) & 0x7FFF
}

/// Sets the state of [`crt_rand`] (`srand`), for tests.
pub fn crt_seed(seed: u32) {
    CRT.store(seed, Ordering::Relaxed);
}

/// The manager's own generator (`+1856`, the same recurrence, seed 0).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Lcg(pub u32);

impl Lcg {
    /// The next 15 bits.
    pub fn next(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(214_013).wrapping_add(2_531_011);
        (self.0 >> 16) & 0x7FFF
    }

    /// `r / 32767` as the original works it out (`float`).
    pub fn unit(&mut self) -> f32 {
        self.next() as f32 / 32767.0
    }
}

/// The rotation `sub_1400C9F60(m, a, b, c)` makes, its nine floats in the
/// order it stores them (column-major: `m[6..9]` is where the z axis goes).
pub fn euler(a: f32, b: f32, c: f32) -> [f32; 9] {
    let (ca, cb, cc, sa, sb, sc) = (a.cos(), b.cos(), c.cos(), a.sin(), b.sin(), c.sin());
    [
        cc * cb,
        sc * cb,
        -sb,
        ((sa * cc) * sb) - (sc * ca),
        ((sc * sa) * sb) + (cc * ca),
        sa * cb,
        ((cc * ca) * sb) + (sc * sa),
        ((sc * ca) * sb) - (sa * cc),
        cb * ca,
    ]
}

/// The kinds of fish of each cell of `z` band (0..9) by depth band (0..9)
/// (`qword_140AB0E40[10 z + d]`, made by `sub_140497130`): bit `k` for
/// kind `k` (0..42), the count in the top six bits.
pub fn sea_cells() -> [[u64; 10]; 10] {
    let mut cells = [[0u64; 10]; 10];
    for (z, row) in cells.iter_mut().enumerate() {
        let zf = z as f32 / 10.0;
        for (d, cell) in row.iter_mut().enumerate() {
            let df = d as f32 / 10.0;
            let (mut bits, mut count) = (0u64, 0u64);
            for (kind, s) in SPECIES.iter().enumerate().take(FIRST_CRAB as usize) {
                if (zf - s.band[0]).abs() < 0.5 && (df - s.band[1]).abs() < 0.2 {
                    bits |= 1 << kind;
                    count += 1;
                }
            }
            *cell = bits | (count << 58);
        }
    }
    cells
}

/// The crabs and lobsters of each `z` band (the ten lists at `+1832`, made
/// by `sub_140497130` 0x140497920): kinds 43..66 whose `z` band is within
/// 0.1 of the band's, in kind order.
pub fn crab_bands() -> [Vec<u32>; 10] {
    std::array::from_fn(|band| {
        let b = band as f32 / 10.0;
        (FIRST_CRAB..KINDS as u32)
            .filter(|&kind| {
                let at = SPECIES[kind as usize].band[0];
                b >= at - 0.1 && at + 0.1 >= b
            })
            .collect()
    })
}

/// Which crab a lobster pot catches at `z` (vt+16 `sub_14049A110`): the
/// band of `(z + 32000) / 128000` (folded back above 1), then one of the
/// band's kinds at random - but never the last of the list
/// (`rand() % (u16)(count - 1)`). A band of one kind would divide by zero
/// in the original; none has fewer than two.
pub fn crab_kind(bands: &[Vec<u32>; 10], z: f64, rand: u32) -> Option<u32> {
    let mut v = ((z - -32000.0) / 128000.0) as f32;
    if v > 1.0 {
        v = (v - 1.0) - 1.0;
    }
    let band = ((v.abs() * 10.0) as i64 as i32 as u32).min(9) as usize;
    let list = &bands[band];
    let count = list.len() as u32;
    let divisor = u32::from((count.wrapping_sub(1)) as u16);
    if divisor == 0 {
        return None;
    }
    let pick = u32::from(((rand as i32) % divisor as i32) as u16);
    list.get((pick % count) as usize).copied()
}

/// The crab lists of the manager, the same for every world.
pub fn bands() -> &'static [Vec<u32>; 10] {
    static BANDS: std::sync::OnceLock<[Vec<u32>; 10]> = std::sync::OnceLock::new();
    BANDS.get_or_init(crab_bands)
}

/// Which crab a lobster pot catches at `z`, drawing from [`crt_rand`]
/// (vt+16 as the pot calls it: `xmm1` is the pot's `z`, 0x14036C352).
pub fn crab_kind_at(z: f64) -> Option<u32> {
    crab_kind(bands(), z, crt_rand())
}

/// The ids of the fish within `radius` of a place, in the order given
/// (`sub_140499F50`: `radius^2 > d^2`, the square in `float`, the distance
/// in `double`).
pub fn within(fish: impl Iterator<Item = (u32, [f64; 3])>, at: [f64; 3], radius: f32) -> Vec<u32> {
    let r2 = f64::from(radius * radius);
    fish.filter(|(_, p)| r2 > (at[1] - p[1]) * (at[1] - p[1]) + (at[0] - p[0]) * (at[0] - p[0]) + (at[2] - p[2]) * (at[2] - p[2]))
        .map(|(id, _)| id)
        .collect()
}

/// A fishing hotspot (`+1808`, 40 bytes; sent and saved as
/// `fishing_hotspots`): `{3 x f64, f32, f32, f32, u32}`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hotspot {
    pub at: [f64; 3],
    /// +24: how many fish it stands for (24 x this around a player in it).
    pub weight: f32,
    /// +28.
    pub radius: f32,
    /// +32: how far above and below `at.y` its fish are.
    pub depth: f32,
    /// +36: the kind of its fish.
    pub kind: u32,
}

impl Hotspot {
    /// The 40 bytes of the wire and the saves.
    pub fn read(b: &[u8]) -> Option<Hotspot> {
        let f64_at = |i: usize| Some(f64::from_le_bytes(b.get(i..i + 8)?.try_into().ok()?));
        let u32_at = |i: usize| Some(u32::from_le_bytes(b.get(i..i + 4)?.try_into().ok()?));
        Some(Hotspot {
            at: [f64_at(0)?, f64_at(8)?, f64_at(16)?],
            weight: f32::from_bits(u32_at(24)?),
            radius: f32::from_bits(u32_at(28)?),
            depth: f32::from_bits(u32_at(32)?),
            kind: u32_at(36)?,
        })
    }

    pub fn write(&self, out: &mut Vec<u8>) {
        for v in self.at {
            out.extend_from_slice(&v.to_le_bytes());
        }
        for v in [self.weight, self.radius, self.depth] {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.extend_from_slice(&self.kind.to_le_bytes());
    }

    /// Whether it covers a place on the water (x and z only), the
    /// differences taken in `double` (`sub_14049A4D0`, `sub_140499970`).
    fn covers(&self, x: f64, z: f64) -> bool {
        let (dx, dz) = ((x - self.at[0]) as f32, (z - self.at[2]) as f32);
        self.radius * self.radius >= (dx * dx) + (dz * dz)
    }

    /// The same with both places first made `float` (`sub_14049A740`).
    fn covers_f32(&self, x: f64, z: f64) -> bool {
        let (dx, dz) = ((x as f32) - (self.at[0] as f32), (z as f32) - (self.at[2] as f32));
        self.radius * self.radius >= (dz * dz) + (dx * dx)
    }
}

/// One fish (`sub_14049B9C0` makes it, `sub_140498D60` fills it).
#[derive(Debug, Clone, PartialEq)]
pub struct Fish {
    /// +136, the manager's count (`+1848`) when it was made.
    pub id: u32,
    /// +0.
    pub kind: u32,
    /// +4: 0 swims, 1 flees, 2 out of water, 3 caught.
    pub state: u32,
    /// +8: its transform, a 4x4 of `f64`, column-major; the place is
    /// `transform[12..15]` (`+104`).
    pub transform: [f64; 16],
    /// +140 `state_ticks`.
    pub state_ticks: i32,
    /// +144 `scare_timer`, +148 `jump_timer`, +152 `out_of_water_timer`.
    pub timers: [i32; 3],
    /// +156 `scale`.
    pub scale: f32,
    /// +160 `turn_factor`, +164 `door_stuck`: the steering terms of
    /// event 106.
    pub steer: [f32; 2],
    /// +168 `target_heading`.
    pub heading: [f32; 3],
    /// +192 `despawn_ticks`: ticks in a row it was far from every player.
    pub despawn_ticks: u32,
}

impl Fish {
    /// Where it is (`+104`).
    pub fn position(&self) -> [f64; 3] {
        [self.transform[12], self.transform[13], self.transform[14]]
    }

    /// Its 332 bytes in the binary form of `sub_140423F90`: `fish_type`,
    /// the state, `transform` (16 `f64`), the id, `state_ticks`, the three
    /// timers, `scale`, `turn_factor`, `door_stuck`, `target_heading`,
    /// `flee_heading` (3 `f32` each), `despawn_ticks`, `tranform_last` (16
    /// `f64`), `current_anim`, `previous_anim`. A fish of the rewrite does
    /// not move: its last transform is its transform, it flees along its
    /// constructor's (0, 0, 1), and its animations are 0 (UNVERIFIED: what
    /// `sub_140427540` sets them to was not read).
    pub fn write(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(&self.kind.to_le_bytes());
        out.extend_from_slice(&self.state.to_le_bytes());
        for v in self.transform {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.extend_from_slice(&self.id.to_le_bytes());
        out.extend_from_slice(&self.state_ticks.to_le_bytes());
        for t in self.timers {
            out.extend_from_slice(&t.to_le_bytes());
        }
        for v in [self.scale, self.steer[0], self.steer[1]] {
            out.extend_from_slice(&v.to_le_bytes());
        }
        for v in self.heading.into_iter().chain([0.0f32, 0.0, 1.0]) {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.extend_from_slice(&self.despawn_ticks.to_le_bytes());
        for v in self.transform {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.extend_from_slice(&0i32.to_le_bytes());
        out.extend_from_slice(&0i32.to_le_bytes());
    }
}

/// What the population step asks of the world.
pub trait Sea {
    /// The height of the sea's surface over a place (the `*a5` of
    /// `sub_1401D2B30`).
    fn surface(&self, at: [f64; 3]) -> f32;
    /// The height of the sea floor (`sub_1401D8DA0`).
    fn floor(&self, x: f64, z: f64) -> f32;
}

/// What the population step did, for the clients to be told.
#[derive(Debug, Clone, PartialEq)]
pub enum Change {
    /// Event 104 `spawn_fish` to each peer with its own heading (in the
    /// order of `headings`; the server's own fish takes the first):
    /// kind, state 0, the place and scale 1.
    Spawned { kind: u32, at: [f64; 3], headings: Vec<[f32; 3]> },
    /// Event 105 `despawn_fish` to every peer but the host.
    Despawned { id: u32 },
}

/// The manager.
#[derive(Debug, Clone, PartialEq)]
pub struct Wildlife {
    /// `+32`: the fish, in the order they were made.
    pub fish: Vec<Fish>,
    /// `+1808`.
    pub hotspots: Vec<Hotspot>,
    /// `+1848`: the id the next fish gets (`fish_uid`).
    pub next_id: u32,
    /// `+1852`: which fish event 106 is about next.
    pub round_robin: u32,
    /// `+1856`.
    pub rng: Lcg,
    /// `+1860`: whether the world has wildlife at all (the setting; the
    /// manager's tick `sub_1404992E0` does nothing without it).
    pub enabled: bool,
    cells: [[u64; 10]; 10],
    bands: [Vec<u32>; 10],
}

impl Default for Wildlife {
    fn default() -> Wildlife {
        Wildlife::new()
    }
}

/// The squared distance (x and z) within which a later player's fish are
/// counted for an earlier one (`sub_140499970`: `< 1000000.0`).
const SHARED: f32 = 1_000_000.0;
/// Fish farther than this (x and z, squared) from every player count
/// towards their despawn (`< 22500.0`, 150 m).
const NEAR: f32 = 22_500.0;
/// Ticks far from everyone before a fish goes (`0x12C`).
const DESPAWN_TICKS: u32 = 300;
/// What a player counts for, out of a hotspot (`* 24.0`).
const PER_PLAYER: f32 = 24.0;

impl Wildlife {
    pub fn new() -> Wildlife {
        Wildlife {
            fish: Vec::new(),
            hotspots: Vec::new(),
            next_id: 0,
            round_robin: 0,
            rng: Lcg(0),
            enabled: false,
            cells: sea_cells(),
            bands: crab_bands(),
        }
    }

    /// The crab lists by band (`+1832`).
    pub fn bands(&self) -> &[Vec<u32>; 10] {
        &self.bands
    }

    /// The ids of the fish within `radius` of a place, in list order (vt+0
    /// `sub_140499F50`: `radius^2 > d^2`, the square in `float`, the
    /// distance in `double`).
    pub fn near(&self, at: [f64; 3], radius: f32) -> Vec<u32> {
        within(self.fish.iter().map(|f| (f.id, f.position())), at, radius)
    }

    /// Where a fish is (vt+8 `sub_14049A080`).
    pub fn position(&self, id: u32) -> Option<[f64; 3]> {
        self.get(id).map(Fish::position)
    }

    /// A fish by id (`sub_140499290`).
    pub fn get(&self, id: u32) -> Option<&Fish> {
        self.fish.iter().find(|f| f.id == id)
    }

    /// Which crab a lobster pot catches at `z` (vt+16), drawing from the
    /// shared `rand`.
    pub fn crab_kind(&self, z: f64) -> Option<u32> {
        crab_kind(&self.bands, z, crt_rand())
    }

    /// A fish as the host's apply of its own event 104 makes it
    /// (`sub_140498D60`): the next id, kind, state, place, heading and
    /// scale; turned by `sub_1400C9F60(-pi/2, pi, 0)` then by the heading
    /// (`sub_1400CA7C0`, `sub_1400CA430`). Returns its id.
    pub fn add(&mut self, kind: u32, state: u32, at: [f64; 3], heading: [f32; 3], scale: f32) -> u32 {
        let id = self.next_id;
        self.next_id = self.next_id.wrapping_add(1);
        let mut transform = [0.0f64; 16];
        let turn = facing(heading);
        for col in 0..3 {
            for row in 0..3 {
                transform[col * 4 + row] = f64::from(turn[col * 3 + row]);
            }
        }
        transform[12..15].copy_from_slice(&at);
        transform[15] = 1.0;
        self.fish.push(Fish {
            id,
            kind,
            state,
            transform,
            state_ticks: 0,
            timers: [300, 180, 2000],
            scale,
            steer: [0.0, 0.0],
            heading,
            despawn_ticks: 0,
        });
        id
    }

    /// Takes a fish out of the world (`sub_1404990C0`; also the apply of
    /// event 105, `sub_1405F93B0`). Whether there was one.
    pub fn remove(&mut self, id: u32) -> bool {
        let before = self.fish.len();
        self.fish.retain(|f| f.id != id);
        self.fish.len() != before
    }

    /// The host's population step at the start of the manager's tick
    /// (`sub_14049A740`, the part under `byte_140AB0E39`). `players` are
    /// the characters of the peers in the order of the peer list, `peers`
    /// how many headings each spawn draws (one per peer of the list, the
    /// host's own included).
    pub fn populate(&mut self, players: &[[f64; 3]], peers: usize, sea: &dyn Sea) -> Vec<Change> {
        let mut changes = Vec::new();
        // Characters below 100 m.
        let players: Vec<[f64; 3]> = players.iter().copied().filter(|p| p[1] < 100.0).collect();
        if players.is_empty() {
            // No one: the last fish goes, one a tick.
            if let Some(last) = self.fish.last().map(|f| f.id) {
                changes.push(Change::Despawned { id: last });
                self.remove(last);
            }
            return changes;
        }
        let pick = self.pick_player(&players);
        let wanted = self.wanted(&players);
        let keep = wanted + 32;
        if let Some(pick) = pick {
            let player = players[pick];
            let angle = self.rng.unit() * 6.283_185_5 - std::f32::consts::PI;
            let (cos, sin) = (angle.cos(), angle.sin());
            let (fx, fz) = ((sin * 0.0) + cos, (cos * 0.0) - sin);
            let distance = self.rng.unit() * 90.0 + 50.0;
            let at_x = f64::from(fx * distance) + player[0];
            let at_y = f64::from(distance * 0.0) + player[1];
            let at_z = f64::from(fz * distance) + player[2];
            if (self.fish.len() as u32) < wanted {
                let hotspot = self.hotspots.iter().copied().find(|h| h.covers_f32(player[0], player[2]));
                let floor = sea.floor(at_x, at_z);
                let mut chosen = None;
                let mut height = 0.0f64;
                let from_hotspot = hotspot.filter(|h| {
                    let r = self.rng.unit() * (h.weight - 0.0) + 0.0;
                    r > 1.0
                });
                if let Some(h) = from_hotspot {
                    let low = ((h.at[1] as f32) - h.depth).max(-300.0);
                    let high = (h.depth + h.at[1] as f32).min(0.0);
                    height = f64::from(self.rng.unit() * (high - low) + low);
                    chosen = Some(h.kind);
                } else {
                    let surface = sea.surface([at_x, at_y, at_z]);
                    height = f64::from(self.rng.unit() * (surface - floor) + floor);
                    let z_band = ((at_z - -25000.0) / 50000.0).clamp(0.0, 1.0);
                    let z_cell = ((z_band * 10.0) as f32).floor() as i32;
                    let depth = ((height - -300.0) / 300.0).clamp(0.0, 1.0);
                    let d_cell = ((1.0 - depth as f32) * 10.0) as i32;
                    let (zc, dc) = (z_cell.min(8) as usize, d_cell.min(8) as usize);
                    let four = [self.cells[zc][dc], self.cells[zc][dc + 1], self.cells[zc + 1][dc], self.cells[zc + 1][dc + 1]];
                    let counts = four.map(|c| (c >> 58) as u32);
                    let total: u32 = counts.iter().sum();
                    if total != 0 {
                        let mut r = (self.rng.next() as i32 % total as i32) as u32;
                        let mut which = 0;
                        while which < 4 {
                            if r < counts[which] {
                                break;
                            }
                            r -= counts[which];
                            which += 1;
                        }
                        let bits = four.get(which).copied().unwrap_or(0);
                        let mut seen = 0;
                        for kind in 0..=0x2Au32 {
                            if (bits >> kind) & 1 != 0 {
                                if seen == r {
                                    chosen = Some(kind);
                                    break;
                                }
                                seen += 1;
                            }
                        }
                    }
                }
                if let Some(kind) = chosen.filter(|&k| k != NO_KIND) {
                    let at = [at_x, height, at_z];
                    let headings = (0..peers)
                        .map(|_| {
                            let u = self.rng.unit();
                            let turn = (u + u) - 1.0;
                            let (c, s) = (turn.cos(), turn.sin());
                            [(-fx * c) + (s * -fz), -0.0, (c * -fz) - (-fx * s)]
                        })
                        .collect::<Vec<_>>();
                    changes.push(Change::Spawned { kind, at, headings });
                }
            }
        }
        // Fish far from every player count towards their despawn; the
        // first `count - keep` of the list count anyway.
        let first_kept = (self.fish.len() as i64 - i64::from(keep)).max(0) as usize;
        let mut index = 0;
        while index < self.fish.len() {
            let p = self.fish[index].position();
            let near = index >= first_kept
                && players.iter().any(|q| {
                    let (dx, dz) = ((p[0] as f32) - (q[0] as f32), (p[2] as f32) - (q[2] as f32));
                    dx * dx + dz * dz < NEAR
                });
            if !near {
                self.fish[index].despawn_ticks += 1;
            }
            if self.fish[index].despawn_ticks < DESPAWN_TICKS {
                index += 1;
            } else {
                let id = self.fish[index].id;
                changes.push(Change::Despawned { id });
                self.fish.remove(index);
            }
        }
        changes
    }

    /// The player new fish come near (`sub_14049A4D0`): each weighs as the
    /// first hotspot it is in, 1 out of all; one at random by weight.
    fn pick_player(&mut self, players: &[[f64; 3]]) -> Option<usize> {
        let weights: Vec<f32> = players.iter().map(|p| self.weight(*p)).collect();
        let total: f32 = weights.iter().fold(0.0, |a, w| a + w);
        let r = self.rng.unit() * (total - 0.0) + 0.0;
        let mut sum = 0.0f32;
        for (i, w) in weights.iter().enumerate() {
            sum += w;
            if sum >= r {
                return Some(i);
            }
        }
        None
    }

    fn weight(&self, p: [f64; 3]) -> f32 {
        if p[1] >= 100.0 {
            return 0.0;
        }
        self.hotspots.iter().find(|h| h.covers(p[0], p[2])).map_or(1.0, |h| h.weight)
    }

    /// How many fish the players want (`sub_140499970`): 24 x the weight
    /// of each player that no later player is within 1000 m of.
    fn wanted(&self, players: &[[f64; 3]]) -> u32 {
        let mut sum = 0i32;
        for (i, p) in players.iter().enumerate() {
            let shared = players[i + 1..].iter().any(|q| {
                let (dx, dz) = ((q[0] - p[0]) as f32, (q[2] - p[2]) as f32);
                (dz * dz) + (dx * dx) < SHARED
            });
            if !shared {
                sum += if p[1] < 100.0 { (self.weight(*p) * PER_PLAYER) as i32 } else { 0 };
            }
        }
        sum as u32
    }

    /// The manager in the binary form of its saver, the third blob of event
    /// 65: `u32 fish_uid` (`game+78704`), `u16` fish and each fish
    /// (`sub_1407375B0`, `sub_140423F90`), `u16` hotspots and each, 40
    /// bytes (`sub_140737AF0`).
    pub fn write_blob(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(8 + 332 * self.fish.len() + 40 * self.hotspots.len());
        out.extend_from_slice(&self.next_id.to_le_bytes());
        out.extend_from_slice(&(self.fish.len() as u16).to_le_bytes());
        for f in &self.fish {
            f.write(&mut out);
        }
        out.extend_from_slice(&(self.hotspots.len() as u16).to_le_bytes());
        for h in &self.hotspots {
            h.write(&mut out);
        }
        out
    }

    /// What of the per-fish update (`sub_140425080`) does not need the
    /// fish's body: the scare timer counts down and the state's ticks up.
    pub fn age(&mut self) {
        for f in &mut self.fish {
            if f.timers[0] > 0 {
                f.timers[0] -= 1;
            }
            f.state_ticks = f.state_ticks.wrapping_add(1);
        }
    }

    /// The fish event 106 is about this tick, round robin (`+1852`; the
    /// end of `sub_14049A740`), and the manager moves on to the next.
    pub fn next_synced(&mut self) -> Option<&Fish> {
        if self.fish.is_empty() {
            return None;
        }
        if self.round_robin as usize >= self.fish.len() {
            self.round_robin = 0;
        }
        let at = self.round_robin as usize;
        self.round_robin += 1;
        self.fish.get(at)
    }
}

/// The turn `sub_140498D60` gives a new fish: the turn that takes the z
/// axis onto `heading` (`sub_1400CA7C0`) times `sub_1400C9F60(-pi/2, pi,
/// 0)` (`sub_1400CA430`).
fn facing(heading: [f32; 3]) -> [f32; 9] {
    let base = euler(-std::f32::consts::FRAC_PI_2, std::f32::consts::PI, 0.0);
    mul3(&onto_z(heading), &base)
}

/// `sub_1400CA7C0`: the turn of the z axis onto `d` (not normalised; its
/// z is the cosine): about `normalise(-y, x, 0)` by `acos(z)`, by pi about
/// y when `z` is exactly -1 and none when exactly 1.
fn onto_z(d: [f32; 3]) -> [f32; 9] {
    let [x, y, z] = d;
    let x0 = x * 0.0;
    let dot = (x0 + (y * 0.0)) + z;
    if dot.abs() == 1.0 {
        if dot <= 0.0 {
            let (c, s) = (std::f32::consts::PI.cos(), std::f32::consts::PI.sin());
            return [c, 0.0, -s, 0.0, 1.0, 0.0, s, 0.0, c];
        }
        return [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    }
    let z0 = z * 0.0;
    let axis = normalise([z0 - y, x - z0, (y * 0.0) - x0]);
    axis_angle(dot.clamp(-1.0, 1.0).acos(), axis)
}

/// `sub_1400C8770`.
fn normalise(v: [f32; 3]) -> [f32; 3] {
    let len = ((v[0] * v[0]) + (v[1] * v[1]) + (v[2] * v[2])).sqrt();
    if len <= 0.0 {
        [1.0, 0.0, 0.0]
    } else {
        [v[0] / len, v[1] / len, v[2] / len]
    }
}

/// `sub_1400CA0B0`: the turn by `angle` about `axis`, column-major.
fn axis_angle(angle: f32, axis: [f32; 3]) -> [f32; 9] {
    let (c, s) = (angle.cos(), angle.sin());
    let [x, y, z] = axis;
    let (ys, xs) = (y * s, x * s);
    let tx = x * (1.0 - c);
    let ty = y * (1.0 - c);
    let tz = z * (1.0 - c);
    [
        (tx * x) + c,
        (tx * y) + (z * s),
        (tx * z) - ys,
        (ty * x) - (z * s),
        (ty * y) + c,
        (ty * z) + xs,
        (tz * x) + ys,
        (tz * y) - xs,
        (tz * z) + c,
    ]
}

/// `sub_1400CA430(a, b)`: `a * b`, column-major, each term summed as the
/// original does.
fn mul3(a: &[f32; 9], b: &[f32; 9]) -> [f32; 9] {
    let mut m = [0.0f32; 9];
    for col in 0..3 {
        for row in 0..3 {
            m[col * 3 + row] = ((b[col * 3 + 1] * a[3 + row]) + (b[col * 3] * a[row])) + (b[col * 3 + 2] * a[6 + row]);
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_holds_the_items_and_bands_the_original_writes() {
        assert_eq!(SPECIES.len(), 67);
        for (kind, s) in SPECIES.iter().enumerate() {
            assert_eq!(s.item, kind as u32 + 82);
            assert_eq!(s.k4, kind as u32 + 13);
            assert_eq!(s.k12, kind as u32 + 2416);
            assert_eq!(walks(kind as u32), kind >= 43, "kind {kind}");
        }
        assert_eq!(SPECIES[1].band, [0.5, 1.0]);
        assert_eq!(SPECIES[43].size, [0.53, 0.63, 0.43]);
        assert_eq!(kind_of_item(82), 0);
        assert_eq!(kind_of_item(125), 43);
        assert_eq!(kind_of_item(148), 66);
        assert_eq!(kind_of_item(149), 0);
        assert_eq!(item_of_kind(66), Some(148));
    }

    #[test]
    fn every_crab_band_has_at_least_two_kinds_and_the_last_is_never_caught() {
        let bands = crab_bands();
        for band in &bands {
            assert!(band.len() >= 2, "{band:?}");
        }
        // z = -32000 is band 0; rand % (count - 1) never reaches the last.
        let last = *bands[0].last().unwrap();
        for r in 0..200 {
            assert_ne!(crab_kind(&bands, -32000.0, r), Some(last));
        }
        assert_eq!(crab_kind(&bands, -32000.0, 0), Some(bands[0][0]));
        // Far beyond 96000 the band folds back.
        assert_eq!(crab_kind(&bands, 96000.0 + 128000.0 * 0.05, 0), crab_kind(&bands, -32000.0 + 128000.0 * 0.95, 0));
    }

    #[test]
    fn the_sea_cells_count_their_kinds_in_the_top_six_bits() {
        let cells = sea_cells();
        for row in &cells {
            for &cell in row {
                assert_eq!((cell >> 58) as u32, (cell & ((1 << 58) - 1)).count_ones());
            }
        }
        // The anchovie (0.3, 1.0) lives in z band 0..7 at the deepest cell.
        assert_ne!(cells[3][9] & 1, 0);
        assert_eq!(cells[3][5] & 1, 0);
    }

    #[test]
    fn near_and_position_answer_from_the_list() {
        let mut w = Wildlife::new();
        let a = w.add(3, 0, [10.0, -5.0, 0.0], [0.0, 0.0, 1.0], 1.0);
        let b = w.add(4, 0, [100.0, -5.0, 0.0], [1.0, 0.0, 0.0], 1.0);
        assert_eq!((a, b), (0, 1));
        assert_eq!(w.near([0.0, -5.0, 0.0], 50.0), vec![0]);
        assert_eq!(w.near([0.0, -5.0, 0.0], 10.0), Vec::<u32>::new(), "strictly inside");
        assert_eq!(w.position(1), Some([100.0, -5.0, 0.0]));
        assert!(w.remove(0));
        assert_eq!(w.position(0), None);
        assert_eq!(w.get(1).unwrap().timers, [300, 180, 2000]);
    }

    struct Flat;
    impl Sea for Flat {
        fn surface(&self, _at: [f64; 3]) -> f32 {
            0.0
        }
        fn floor(&self, _x: f64, _z: f64) -> f32 {
            -100.0
        }
    }

    #[test]
    fn one_player_wants_24_fish_spawned_50_to_140_m_away_one_a_tick() {
        let mut w = Wildlife::new();
        let player = [0.0, 0.0, 0.0];
        let mut spawned = 0;
        for _ in 0..40 {
            for change in w.populate(&[player], 2, &Flat) {
                if let Change::Spawned { kind, at, headings } = change {
                    let d = (at[0] * at[0] + at[2] * at[2]).sqrt();
                    assert!((50.0..=140.01).contains(&d), "{d}");
                    assert!((-100.0..=0.0).contains(&at[1]), "{at:?}");
                    assert!(kind < FIRST_CRAB);
                    assert_eq!(headings.len(), 2);
                    w.add(kind, 0, at, headings[0], 1.0);
                    spawned += 1;
                }
            }
        }
        assert_eq!(w.fish.len(), 24);
        assert!(spawned == 24);
    }

    #[test]
    fn a_fish_far_from_everyone_goes_after_300_ticks() {
        let mut w = Wildlife::new();
        w.add(0, 0, [1000.0, -5.0, 0.0], [0.0, 0.0, 1.0], 1.0);
        let mut gone = None;
        for t in 0..400 {
            for c in w.populate(&[[0.0, 0.0, 0.0]], 1, &Flat) {
                if c == (Change::Despawned { id: 0 }) {
                    gone = Some(t);
                }
            }
        }
        assert_eq!(gone, Some(299));
    }

    #[test]
    fn without_players_the_last_fish_goes_each_tick() {
        let mut w = Wildlife::new();
        w.add(0, 0, [0.0; 3], [0.0, 0.0, 1.0], 1.0);
        w.add(1, 0, [0.0; 3], [0.0, 0.0, 1.0], 1.0);
        assert_eq!(w.populate(&[], 1, &Flat), vec![Change::Despawned { id: 1 }]);
        assert_eq!(w.populate(&[[0.0, 200.0, 0.0]], 1, &Flat), vec![Change::Despawned { id: 0 }], "a player above 100 m is no one");
    }

    #[test]
    fn the_blob_holds_the_uid_the_fish_and_the_hotspots() {
        let mut w = Wildlife::new();
        w.next_id = 5;
        w.add(2, 0, [1.0, -2.0, 3.0], [0.0, 0.0, 1.0], 1.0);
        w.hotspots.push(Hotspot { at: [0.0; 3], weight: 4.0, radius: 2000.0, depth: 60.0, kind: 1 });
        let blob = w.write_blob();
        assert_eq!(blob.len(), 4 + 2 + 332 + 2 + 40);
        assert_eq!(&blob[0..4], &6u32.to_le_bytes());
        assert_eq!(&blob[4..6], &1u16.to_le_bytes());
        // fish_type, state, then the transform's place at its 13th double.
        assert_eq!(&blob[6..10], &2u32.to_le_bytes());
        assert_eq!(&blob[14 + 96..14 + 104], &1.0f64.to_le_bytes());
        assert_eq!(&blob[142..146], &5u32.to_le_bytes(), "the id");
    }

    #[test]
    fn the_round_robin_wraps() {
        let mut w = Wildlife::new();
        for _ in 0..3 {
            w.add(0, 0, [0.0; 3], [0.0, 0.0, 1.0], 1.0);
        }
        let ids: Vec<u32> = (0..5).map(|_| w.next_synced().unwrap().id).collect();
        assert_eq!(ids, [0, 1, 2, 0, 1]);
    }

    #[test]
    fn euler_matches_the_turn_of_a_new_fish() {
        let m = euler(-std::f32::consts::FRAC_PI_2, std::f32::consts::PI, 0.0);
        // m[2] = -sin(pi), m[8] = cos(pi) cos(-pi/2).
        assert!((m[2] - -std::f32::consts::PI.sin()).abs() < 1e-6);
        assert!(m[8].abs() < 1e-6);
    }
}
