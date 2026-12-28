//! What the server has to know and work out about vehicles to run them.
//!
//! A game client shows vehicles and does not simulate them: whatever is to
//! move one - gravity, the ground, water, wheels - has to happen on the
//! server (`reference/notes/physics_overview.md` is the map of what the
//! original does). This crate is where that is built, from the data
//! upwards:
//!
//! * [`xml`] - reading the game's documents;
//! * [`definition`] - the game's component definitions: mass and voxels;
//! * [`blueprint`] - a vehicle's bodies and where their components are;
//! * [`mass`] - a body's mass, centre of mass and solid cells;
//! * [`binary`] - the form a vehicle comes in from a workbench, and its
//!   translation into the form clients are given;
//! * [`logic`] - a vehicle's buttons, links and lamps, and [`chip`] - the
//!   microprocessors among them, with what runs inside one;
//! * [`state`] - a vehicle's state as clients are sent it, and [`item`] -
//!   the equipment its holders start with.

//!
//! and the simulation itself: [`hull`] (a vehicle's weight, shape and
//! volume), [`buoyancy`] (how much of that volume is under water),
//! [`joint`] (the pivots and pistons that join a vehicle's bodies),
//! [`ground`] (the collision meshes of the game's tiles) and [`space`]
//! (the world all of it moves in).

pub mod animal;
pub mod creature;
pub mod binary;
pub mod blueprint;
pub mod brought;
pub mod buoyancy;
pub mod carry;
pub mod caught;
pub mod cells;
pub mod chip;
pub mod classes;
pub mod clouds;
pub mod constants;
pub mod cut;
pub mod custom_door;
pub mod damage;
pub mod definition;
pub mod door;
pub mod explosion;
pub mod fire;
pub mod drive;
pub mod fish;
pub mod flare;
pub mod flight;
pub mod fluid;
pub mod forest;
pub mod ground;
pub mod gunman;
pub mod hash;
pub mod hazards;
pub mod hull;
pub mod item;
pub mod joint;
pub mod logic;
pub mod mass;
pub mod par;
pub mod minerals;
pub mod mods;
pub mod movable;
pub mod prof;
pub mod projectile;
pub mod region;
pub mod rope;
pub mod shape;
pub mod skeleton;
pub mod skin;
// What only Bullet's side reads (`space/no_bullet.rs`) is unused without it.
#[cfg_attr(not(feature = "bullet"), allow(dead_code))]
pub mod space;
pub mod spray;
pub mod state;
pub mod tile_scene;
pub mod tornado;
pub mod steam;
pub mod nuclear;
pub mod oil;
pub mod oil_spill;
pub mod path_graph;
pub mod rail;
pub mod vitals;
pub mod volcano;
pub mod waves;
pub mod weather;
pub mod workers;
pub mod world_fire;
pub mod worldgen;
pub mod xml;
