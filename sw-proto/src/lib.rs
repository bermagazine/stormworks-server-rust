//! Stormworks multiplayer wire protocol (game version `v1.15.33`).
//!
//! Covers the buffer primitives, packet framing, the 18 top-level messages,
//! the first few of the nested request types ([`request`]), and of the event
//! types ([`event`]) those that carry the world to a joining client. The bulk
//! of those two catalogs is not ported yet.

pub mod buffer;
pub mod damage;
pub mod delta;
pub mod event;
pub mod message;
pub mod motion;
pub mod object;
pub mod pack;
pub mod packet;
pub mod pool;
pub mod request;
pub mod ropes;
pub mod world;

pub use buffer::{EncodeError, Reader, Writer};
pub use event::Event;
pub use object::Object;
pub use message::{
    ClientHandshake, ClientRequest, FailHandshake, FailReason, Message, ModFileDownload,
    NamedValue, PlayerEntry, RequestSpawnVehicle, ServerHandshake, SetVehicleData, Transform,
    Update, UseWorkbench, WireString,
};
pub use motion::{TransformStream, VehicleMotion};
pub use packet::{decode, decode_old, encode, Decoded, Stop};
pub use pool::{Pool, PoolItem};
pub use request::{Request, Requests, UndecodedRest};

/// Version string the server compares the client's handshake against and
/// sends back in `s2c_fail_handshake`.
pub const PROTOCOL_VERSION: &str = "v1.15.33";
