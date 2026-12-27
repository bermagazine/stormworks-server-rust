//! Message 18, `server_to_client_transform_stream` (since v1.15.28): where
//! the bodies of the vehicles around a player are. It took the place of
//! event 129, `set_vehicle_body_motion_state`.
//!
//! The message is a tick and a blob (class serializer `sub_1401BEC00` of
//! v1.15.33); the blob is written by `sub_14061B0B0`, a vehicle in it by
//! `sub_14061ACE0`:
//!
//! ```text
//! u32 tick                          the message's tick again
//! for each vehicle:
//!   u8  1
//!   u32 vehicle id
//!   u16 interval                    ticks until the next one is due
//!   u8  resting                     told at rest before, and still is
//!   u16 bodies
//!   u16 reference                   index of the reference body
//!   quat f32, position f64          the reference body in the world
//!   (bodies - 1) * { quat f32, position f32 }
//!                                   the others in order, in its frame
//! u8 0
//! ```
//!
//! Wheels and other parts that move by themselves are no longer told: a
//! client works them out.

use crate::buffer::{EncodeError, Reader, Writer};

/// Room the original keeps for one player's blob; a vehicle that would not
/// fit any more ([`VehicleMotion::room`]) waits for a later tick.
pub const STREAM_ROOM: usize = 0x40000;

/// Message 18.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TransformStream {
    pub tick: u32,
    pub vehicles: Vec<VehicleMotion>,
}

/// Where one vehicle's bodies are.
#[derive(Debug, Clone, PartialEq)]
pub struct VehicleMotion {
    pub vehicle_id: u32,
    /// Ticks until the vehicle is told again.
    pub interval: u16,
    /// The vehicle was at rest when it was last told, and still is.
    pub resting: bool,
    /// Index of the reference body in the vehicle's own order.
    pub reference: u16,
    /// The reference body in the world: rotation (x, y, z, w) and position.
    pub place: ([f32; 4], [f64; 3]),
    /// Every other body in the vehicle's own order, in the frame of the
    /// reference body.
    pub others: Vec<([f32; 4], [f32; 3])>,
}

impl VehicleMotion {
    /// How many bodies the vehicle has.
    pub fn bodies(&self) -> usize {
        self.others.len() + 1
    }

    /// The bytes the original wants free before it writes a vehicle of
    /// `bodies` bodies.
    pub fn room(bodies: usize) -> usize {
        (bodies + 16) * 64
    }

    fn encode(&self, w: &mut Writer) -> Result<(), EncodeError> {
        w.u8(1);
        w.u32(self.vehicle_id);
        w.u16(self.interval);
        w.bool(self.resting);
        w.u16(u16::try_from(self.bodies()).map_err(|_| EncodeError::TooLarge(self.bodies()))?);
        w.u16(self.reference);
        w.quat(self.place.0);
        w.vec3d(self.place.1);
        for (rotation, position) in &self.others {
            w.quat(*rotation);
            w.vec3f(*position);
        }
        Ok(())
    }

    fn decode(r: &mut Reader) -> Option<VehicleMotion> {
        let (vehicle_id, interval, resting) = (r.u32()?, r.u16()?, r.bool()?);
        let (bodies, reference) = (r.u16()?, r.u16()?);
        let place = (r.quat()?, r.vec3d()?);
        let mut others = Vec::new();
        for _ in 1..bodies {
            others.push((r.quat()?, r.vec3f()?));
        }
        Some(VehicleMotion { vehicle_id, interval, resting, reference, place, others })
    }
}

impl TransformStream {
    pub(crate) fn encode_body(&self, w: &mut Writer) -> Result<(), EncodeError> {
        let mut blob = Writer::new();
        blob.u32(self.tick);
        for vehicle in &self.vehicles {
            vehicle.encode(&mut blob)?;
        }
        blob.u8(0);
        w.u32(self.tick);
        w.blob(&blob.into_bytes())
    }

    /// `None` when the blob is not what it should be.
    pub(crate) fn decode_body(r: &mut Reader) -> Option<TransformStream> {
        let tick = r.u32()?;
        let blob = r.blob();
        let mut b = Reader::new(&blob);
        b.u32()?;
        let mut vehicles = Vec::new();
        while b.u8()? == 1 {
            vehicles.push(VehicleMotion::decode(&mut b)?);
        }
        Some(TransformStream { tick, vehicles })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{decode, encode, Message};

    #[test]
    fn a_stream_is_laid_out_as_the_original_writes_it() {
        let one = VehicleMotion {
            vehicle_id: 7,
            interval: 5,
            resting: false,
            reference: 1,
            place: ([0.0, 0.0, 0.0, 1.0], [1.0, 2.0, 3.0]),
            others: vec![([0.0, 1.0, 0.0, 0.0], [0.5, 0.0, -0.5])],
        };
        let message = Message::TransformStream(TransformStream { tick: 900, vehicles: vec![one] });
        let bytes = encode(std::slice::from_ref(&message)).unwrap();
        // One message of id 18, the tick, the blob's length, the tick again.
        assert_eq!(&bytes[..20], &[1u32, 18, 900, 85, 900].iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<_>>()[..]);
        // The vehicle's head: kind, id, interval, flag, two bodies, the
        // second the reference.
        assert_eq!(&bytes[20..32], &[1, 7, 0, 0, 0, 5, 0, 0, 2, 0, 1, 0]);
        assert_eq!(bytes.len(), 20 + 12 + 40 + 28 + 1);
        assert_eq!(bytes.last(), Some(&0));
        let back = decode(&bytes);
        assert!(back.is_clean());
        assert_eq!(back.messages, [message]);
    }

    #[test]
    fn a_cut_stream_ends_the_packet() {
        let message = Message::TransformStream(TransformStream { tick: 1, vehicles: Vec::new() });
        let mut bytes = encode(&[message]).unwrap();
        assert!(decode(&bytes).is_clean());
        *bytes.last_mut().unwrap() = 1;
        assert!(!decode(&bytes).is_clean());
    }
}
