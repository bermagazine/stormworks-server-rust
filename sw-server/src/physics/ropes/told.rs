//! What a client that joins is told of the ropes, nets and sails there are,
//! and what a save has of them: the second blob of event 65 (v1.15.33 `sub_14047FE20`), with the records
//! that wait for a vehicle and those that are made. The ones already in the
//! game are told of each at the spawn (events 184, 187, 191) and of their
//! lengths after each sync of a vehicle (185, 188, 192).

use sw_core::space::Space;
use sw_proto::ropes::{Corner, RopeRecord, RopesBlob};

use super::{Rope, Ropes, Waiting};
use crate::save::KeptRopes;
use crate::vehicle::Vehicle;

impl Ropes {
    /// `peer_of` gives the player of a character by its object id.
    pub(in crate::physics) fn blob(&self, space: &Space, peer_of: impl Fn(u32) -> Option<u16>) -> RopesBlob {
        RopesBlob {
            ropes: [self.waiting.iter().map(waiting).collect(), self.ropes.iter().map(|r| made(r, space, &peer_of)).collect()],
            nets: self.nets.records(),
            sails: self.sails.records(),
        }
    }

    /// What a save has of them, without those of the vehicles `leave_out`
    /// and those in somebody's hand; `vehicles` are the world's.
    pub(in crate::physics) fn to_keep<'v>(&self, space: &Space, vehicles: impl Iterator<Item = &'v Vehicle>, leave_out: &[u32]) -> Option<KeptRopes> {
        let mut blob = self.blob(space, |_| None);
        let stays = |ends: &[Corner]| ends.iter().all(|e| !leave_out.contains(&e.vehicle));
        blob.ropes[1] = self.ropes.iter().filter(|r| r.character.is_none()).map(|r| made(r, space, |_| None)).collect();
        blob.ropes.iter_mut().for_each(|list| list.retain(|r| stays(&r.ends)));
        blob.nets.iter_mut().for_each(|list| list.retain(|n| stays(&n.corners)));
        blob.sails.iter_mut().for_each(|list| list.retain(|s| stays(&s.corners)));
        let seen = |v: u32, cells: &[[i32; 3]; 2]| self.told_of.iter().any(|[a, b]| *a == (v, cells[0]) && b.1 == cells[1]);
        let open = vehicles.filter(|v| !self.spawned.contains(&v.id) && v.definition.rope_links.iter().any(|cells| !seen(v.id, cells)));
        Some(KeptRopes { open: open.map(|v| v.id).collect(), records: blob.encode().ok()? })
    }

    /// Puts those of a save back, before its `vehicles` come into the
    /// world: all of them wait, the made ones too (the end of
    /// `sub_14047FE20` when it reads), and are made as long as they were
    /// when their vehicles are there. The links in the vehicles' documents
    /// are those of their spawn, which is over. How many; `None` when they
    /// do not read.
    pub(in crate::physics) fn restore(&mut self, kept: &KeptRopes, vehicles: impl Iterator<Item = u32>) -> Option<usize> {
        let RopesBlob { ropes, nets, sails } = RopesBlob::decode(&kept.records)?;
        self.spawned.extend(vehicles.filter(|v| !kept.open.contains(v)));
        let count = ropes.iter().map(Vec::len).sum::<usize>() + nets.iter().map(Vec::len).sum::<usize>() + sails.iter().map(Vec::len).sum::<usize>();
        for r in ropes.into_iter().flatten() {
            self.told_of.insert(r.ends.map(|e| (e.vehicle, e.voxel)));
            self.waiting.push(Waiting { ends: r.ends, kind: r.kind, flags: r.flags, free: r.auto_spool, length: r.length, as_apart: r.set_length, variant: 0, away: false });
        }
        self.nets.restore(nets.into_iter().flatten());
        self.sails.restore(sails.into_iter().flatten());
        Some(count)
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
