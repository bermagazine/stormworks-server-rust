//! Stormworks dedicated server, a rewrite in Rust.
//!
//! [`server`] ties the connections (`sw-net`), the fixed-rate loop
//! ([`tick`]) and the players' sessions ([`session`]) together; [`world`]
//! holds what stands in the world, [`physics`] moves it. The world itself
//! is made from the seed ([`generate`]) or taken from a recording of the
//! original server ([`replay`]).

pub mod character;
#[cfg(test)]
mod spawn_tests;
#[cfg(test)]
mod tick_bench;
#[cfg(test)]
mod original_addon_tests;
#[cfg(test)]
mod scene_tests;
#[cfg(test)]
mod restart_tests;
pub mod component_files;
pub mod config;
#[cfg(test)]
mod drive_trace;
#[cfg(test)]
mod engine_tests;
#[cfg(test)]
mod groundtruth;
#[cfg(test)]
mod player_files;
#[cfg(test)]
mod aircraft_files;
#[cfg(test)]
mod flood_tests;
#[cfg(test)]
mod fluid_tests;
#[cfg(test)]
mod lab_tests;
pub mod generate;
pub mod handshake;
pub mod http;
pub mod log;
mod mod_files;
pub mod motion;
pub mod physics;
pub mod platform;
pub mod playlist;
pub mod prepare;
pub mod record;
pub mod relay;
pub mod replay;
pub mod save;
pub mod seat;
pub mod server;
pub mod sensing;
pub mod session;
pub mod alias;
#[cfg(test)]
mod soak;
pub mod sparse;
pub mod streamer;
pub mod tick;
pub mod tiles;
pub mod vehicle;
pub mod weather;
pub mod world;

#[cfg(feature = "steam")]
pub mod steam;
