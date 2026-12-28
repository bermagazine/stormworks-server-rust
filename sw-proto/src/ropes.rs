//! What clients are told of ropes, nets and sails beside events 184 and
//! 185: a net's and a sail's four corners (events 187, 188, 191, 192), a
//! rope that goes (186), and the second blob of event 65 `load_env_state`,
//! which gives who joins every rope, net and sail there is (v1.15.33
//! `sub_14047FE20`).

use crate::buffer::{EncodeError, Reader, Writer};

/// What a rope, net or sail hangs from (`sub_14047BDE0`): the vehicle, the
/// `unique_id` of the body and the cell of the rope node.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct Corner {
    pub vehicle: u32,
    pub body: u32,
    pub voxel: [i32; 3],
}

impl Corner {
    pub fn write(&self, w: &mut Writer) {
        w.u32(self.vehicle);
        w.u32(self.body);
        self.voxel.iter().for_each(|v| w.i32(*v));
    }

    pub fn read(r: &mut Reader) -> Option<Corner> {
        Some(Corner { vehicle: r.u32()?, body: r.u32()?, voxel: [r.i32()?, r.i32()?, r.i32()?] })
    }

    /// Four of them as an event has them; what is missing reads as zeros.
    pub(crate) fn four(r: &mut Reader) -> [Corner; 4] {
        std::array::from_fn(|_| Corner::read(r).unwrap_or_default())
    }
}

/// A rope of the blob (`sub_14047BF70`, 97 bytes). What the constructor
/// (`sub_140494C40`) gives and this server does not keep is written as it
/// leaves it: white, no `deferred_destroy_flag`.
#[derive(Debug, Clone, PartialEq)]
pub struct RopeRecord {
    /// `rope_type` (`+120`).
    pub kind: u32,
    /// `auto_spool` (`+124`): its length follows its span and the slack
    /// (`spool_slack`, `+132`).
    pub auto_spool: bool,
    pub slack: f32,
    /// `+136`; 10 in a fresh record.
    pub length: f32,
    /// The lowest and the highest place of its nodes (`+144`).
    pub bounds: [f32; 6],
    pub color: [u8; 4],
    pub deferred_destroy: bool,
    /// `is_winch`, `is_pulley`, `is_pulley_hose`, `is_pulley_cable`.
    pub flags: [bool; 4],
    /// The player that holds its second end; 0xFFFF for none.
    pub character_peer_id: u16,
    pub movables: [i32; 2],
    pub ends: [Corner; 2],
    /// `set_length` (`+320`): fresh, its length is to be the distance of its
    /// ends once both are there.
    pub set_length: bool,
}

impl Default for RopeRecord {
    fn default() -> Self {
        RopeRecord {
            kind: 0,
            auto_spool: false,
            slack: 0.35,
            length: 10.0,
            bounds: [0.0; 6],
            color: [0xFF; 4],
            deferred_destroy: false,
            flags: [false; 4],
            character_peer_id: 0xFFFF,
            movables: [-1; 2],
            ends: [Corner::default(); 2],
            set_length: false,
        }
    }
}

impl RopeRecord {
    fn write(&self, w: &mut Writer) {
        w.u32(self.kind);
        w.bool(self.auto_spool);
        w.f32(self.slack);
        w.f32(self.length);
        self.bounds.iter().for_each(|v| w.f32(*v));
        w.raw(&self.color);
        w.bool(self.deferred_destroy);
        self.flags.iter().for_each(|f| w.bool(*f));
        w.u16(self.character_peer_id);
        self.movables.iter().for_each(|m| w.i32(*m));
        self.ends.iter().for_each(|e| e.write(w));
        w.bool(self.set_length);
    }

    fn read(r: &mut Reader) -> Option<RopeRecord> {
        Some(RopeRecord {
            kind: r.u32()?,
            auto_spool: r.bool()?,
            slack: r.f32()?,
            length: r.f32()?,
            bounds: [r.f32()?, r.f32()?, r.f32()?, r.f32()?, r.f32()?, r.f32()?],
            color: r.bytes()?,
            deferred_destroy: r.bool()?,
            flags: [r.bool()?, r.bool()?, r.bool()?, r.bool()?],
            character_peer_id: r.u16()?,
            movables: [r.i32()?, r.i32()?],
            ends: [Corner::read(r)?, Corner::read(r)?],
            set_length: r.bool()?,
        })
    }
}

/// A net of the blob (`sub_14047D770`), with nothing caught in it.
#[derive(Debug, Clone, PartialEq)]
pub struct NetRecord {
    pub corners: [Corner; 4],
    /// The sides' lengths (`+304..+316`) and `extend_factor` (`+320`).
    pub lengths: [f32; 4],
    pub spread: f32,
    /// `fish_capacity` (`+360`): 512 as made (`sub_140494D60`).
    pub capacity: u32,
    pub set_length: bool,
}

impl NetRecord {
    fn write(&self, w: &mut Writer) {
        self.corners.iter().for_each(|c| c.write(w));
        self.lengths.iter().for_each(|v| w.f32(*v));
        w.f32(self.spread);
        w.u32(self.capacity);
        w.bool(self.set_length);
        // `fishes`: the list of what it holds.
        w.u16(0);
    }

    fn read(r: &mut Reader) -> Option<NetRecord> {
        let net = NetRecord {
            corners: [Corner::read(r)?, Corner::read(r)?, Corner::read(r)?, Corner::read(r)?],
            lengths: [r.f32()?, r.f32()?, r.f32()?, r.f32()?],
            spread: r.f32()?,
            capacity: r.u32()?,
            set_length: r.bool()?,
        };
        // The layout of a caught fish is not known here.
        (r.u16()? == 0).then_some(net)
    }
}

/// A sail of the blob (`sub_14047EA00`, 101 bytes).
#[derive(Debug, Clone, PartialEq)]
pub struct SailRecord {
    pub corners: [Corner; 4],
    pub lengths: [f32; 4],
    pub color: [u8; 4],
    pub set_length: bool,
}

impl SailRecord {
    fn write(&self, w: &mut Writer) {
        self.corners.iter().for_each(|c| c.write(w));
        self.lengths.iter().for_each(|v| w.f32(*v));
        w.raw(&self.color);
        w.bool(self.set_length);
    }

    fn read(r: &mut Reader) -> Option<SailRecord> {
        Some(SailRecord {
            corners: [Corner::read(r)?, Corner::read(r)?, Corner::read(r)?, Corner::read(r)?],
            lengths: [r.f32()?, r.f32()?, r.f32()?, r.f32()?],
            color: r.bytes()?,
            set_length: r.bool()?,
        })
    }
}

/// The second blob of event 65 (`sub_14047FE20`): of the ropes, the nets
/// and the sails first those whose ends are not all in the world, then
/// those that are made. A client takes all of them as not made and makes
/// each when its vehicles have come.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RopesBlob {
    pub ropes: [Vec<RopeRecord>; 2],
    pub nets: [Vec<NetRecord>; 2],
    pub sails: [Vec<SailRecord>; 2],
}

fn write_list<T>(w: &mut Writer, list: &[T], write: impl Fn(&T, &mut Writer)) -> Result<(), EncodeError> {
    w.list_len(list.len())?;
    list.iter().for_each(|item| write(item, w));
    Ok(())
}

fn read_list<T>(r: &mut Reader, read: impl Fn(&mut Reader) -> Option<T>) -> Option<Vec<T>> {
    let count = r.list_len();
    (0..count).map(|_| read(r)).collect()
}

impl RopesBlob {
    pub fn is_empty(&self) -> bool {
        self.ropes.iter().all(Vec::is_empty) && self.nets.iter().all(Vec::is_empty) && self.sails.iter().all(Vec::is_empty)
    }

    pub fn encode(&self) -> Result<Vec<u8>, EncodeError> {
        let mut w = Writer::new();
        for list in &self.ropes {
            write_list(&mut w, list, RopeRecord::write)?;
        }
        for list in &self.nets {
            write_list(&mut w, list, NetRecord::write)?;
        }
        for list in &self.sails {
            write_list(&mut w, list, SailRecord::write)?;
        }
        Ok(w.into_bytes())
    }

    /// `None` for a blob that is not of this form, or with something caught
    /// in a net.
    pub fn decode(bytes: &[u8]) -> Option<RopesBlob> {
        let mut r = Reader::new(bytes);
        let blob = RopesBlob {
            ropes: [read_list(&mut r, RopeRecord::read)?, read_list(&mut r, RopeRecord::read)?],
            nets: [read_list(&mut r, NetRecord::read)?, read_list(&mut r, NetRecord::read)?],
            sails: [read_list(&mut r, SailRecord::read)?, read_list(&mut r, SailRecord::read)?],
        };
        (r.remaining() == 0 && !r.truncated()).then_some(blob)
    }

    /// Adds the ropes, nets and sails of `other`.
    pub fn extend(&mut self, other: RopesBlob) {
        self.ropes.iter_mut().zip(other.ropes).for_each(|(a, b)| a.extend(b));
        self.nets.iter_mut().zip(other.nets).for_each(|(a, b)| a.extend(b));
        self.sails.iter_mut().zip(other.sails).for_each(|(a, b)| a.extend(b));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The sizes are those of the original's readers.
    #[test]
    fn the_blob_of_ropes_nets_and_sails_is_read_back() {
        assert_eq!(RopesBlob::default().encode().unwrap(), [0; 12]);
        assert!(RopesBlob::decode(&[0; 12]).unwrap().is_empty());
        let corner = |k: i32| Corner { vehicle: 7 + k as u32, body: 100 + k as u32, voxel: [k, -k, 2 * k] };
        let corners = [corner(0), corner(1), corner(2), corner(3)];
        let rope = RopeRecord { kind: 1, length: 2.5, flags: [true, false, false, false], ends: [corner(1), corner(2)], set_length: true, ..Default::default() };
        let net = NetRecord { corners, lengths: [1.0, 2.0, 3.0, 4.0], spread: 0.5, capacity: 512, set_length: false };
        let sail = SailRecord { corners, lengths: [4.0, 3.0, 2.0, 1.0], color: [0xA0, 0x40, 0, 0xFF], set_length: false };
        let blob = RopesBlob { ropes: [vec![rope.clone()], vec![]], nets: [vec![], vec![net]], sails: [vec![], vec![sail]] };
        let bytes = blob.encode().unwrap();
        assert_eq!(bytes.len(), 12 + 97 + 107 + 101);
        assert_eq!(RopesBlob::decode(&bytes).unwrap(), blob);
        assert_eq!(RopesBlob::decode(&bytes[..bytes.len() - 1]), None);
        let mut both = blob.clone();
        both.extend(RopesBlob { ropes: [vec![], vec![rope]], ..Default::default() });
        assert_eq!((both.ropes[0].len(), both.ropes[1].len(), both.sails[1].len()), (1, 1, 1));
    }
}
