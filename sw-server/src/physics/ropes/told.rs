//! What a client that joins is told of the ropes, nets and sails there are:
//! the second blob of event 65 (v1.15.33 `sub_14047FE20`), with the records
//! that wait for a vehicle and those that are made. The ones already in the
//! game are told of each at the spawn (events 184, 187, 191) and of their
//! lengths after each sync of a vehicle (185, 188, 192).

use sw_core::space::Space;
use sw_proto::ropes::{RopeRecord, RopesBlob};

use super::{Rope, Ropes, Waiting};

impl Ropes {
    /// `peer_of` gives the player of a character by its object id.
    pub(in crate::physics) fn blob(&self, space: &Space, peer_of: impl Fn(u32) -> Option<u16>) -> RopesBlob {
        RopesBlob {
            ropes: [self.waiting.iter().map(waiting).collect(), self.ropes.iter().map(|r| made(r, space, &peer_of)).collect()],
            nets: self.nets.records(),
            sails: self.sails.records(),
        }
    }
}

/// Where a rope that waits is (`+144`): anywhere.
const ANYWHERE: [f32; 6] = [-50_000.0, -1000.0, -50_000.0, 50_000.0, 1000.0, 50_000.0];

fn waiting(w: &Waiting) -> RopeRecord {
    RopeRecord {
        kind: w.kind,
        auto_spool: w.free,
        length: w.length,
        bounds: ANYWHERE,
        flags: w.flags,
        ends: w.ends,
        set_length: w.as_apart,
        ..RopeRecord::default()
    }
}

fn made(r: &Rope, space: &Space, peer_of: impl Fn(u32) -> Option<u16>) -> RopeRecord {
    let nodes = space.soft_rope_nodes(r.body);
    let mut bounds = [0.0; 6];
    if let Some(first) = nodes.first() {
        for k in 0..3 {
            let low_high = nodes.iter().fold((first[k], first[k]), |(l, h), n| (l.min(n[k]), h.max(n[k])));
            (bounds[k], bounds[k + 3]) = (low_high.0 as f32, low_high.1 as f32);
        }
    }
    RopeRecord {
        kind: r.kind,
        auto_spool: r.free,
        length: r.length,
        bounds,
        flags: [r.winch, r.pulley, r.hose, r.cable],
        character_peer_id: r.character.and_then(peer_of).unwrap_or(0xFFFF),
        ends: r.corners(),
        ..RopeRecord::default()
    }
}
