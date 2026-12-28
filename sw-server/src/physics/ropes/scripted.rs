//! Ropes an addon hangs: `server.spawnVehicleRope` (`sub_140609990`,
//! 1.15.33). Between two vehicles in the world the rope is hung at once as
//! one a character hangs (`sub_140484460`), but whether the hooks take its
//! type is not asked, and clients are not told of it. Else a record waits
//! until both are in the world, and clients are told (event 184, by the
//! caller) of the record.

use sw_core::space::Space;

use super::{make_across, End, Holder, Ropes};
use crate::vehicle::Vehicle;

/// A record that waits: the two vehicles with the cells given, the type.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Scripted {
    ends: [(u32, [i32; 3]); 2],
    kind: u32,
}

impl Ropes {
    fn is_known(&self, vehicle: u32) -> bool {
        self.known.iter().any(|k| k.vehicle == vehicle)
    }

    /// A hook of a vehicle as a rope's end: at its rope node in the cell
    /// `node`, else at its first.
    fn end_of(&self, vehicle: u32, hook: u32, node: [i32; 3]) -> Option<End> {
        let known = self.known.iter().find(|k| k.vehicle == vehicle)?;
        let mut nodes = known.anchors.iter().map(|a| a.end).filter(|e| matches!(e.holder, Holder::Hook { hook: h, .. } if h == hook));
        let first = nodes.next()?;
        Some(if first.node == node { first } else { nodes.find(|e| e.node == node).unwrap_or(first) })
    }

    /// A rope between the hooks whose own cells these are; whether both
    /// vehicles are in the world (else the record waits).
    pub(in crate::physics) fn script(&mut self, ends: [(u32, [i32; 3]); 2], length: f32, kind: u32, vehicles: &mut [Vehicle], space: &mut Space) -> bool {
        if !ends.iter().all(|(vehicle, _)| self.is_known(*vehicle)) {
            self.scripted.push(Scripted { ends, kind });
            return false;
        }
        let [a, b] = ends.map(|(vehicle, cell)| {
            let logic = vehicles.iter().find(|v| v.id == vehicle)?.logic.as_ref()?;
            let hook = logic.hooks().iter().position(|h| h.voxel == cell)?;
            self.end_of(vehicle, hook as u32, cell)
        });
        if let (Some(a), Some(b)) = (a, b) {
            self.hang_between(a, b, kind, length, vehicles, space);
        }
        true
    }

    /// The records of a vehicle that is no more: nothing they wait for.
    pub(in crate::physics) fn forget_scripted(&mut self, vehicle: u32) {
        self.scripted.retain(|s| s.ends.iter().all(|(of, _)| *of != vehicle));
    }

    /// The records whose vehicles are both in the world now: a rope as
    /// long as its anchors are apart, between the hooks that have the
    /// cells (in any of theirs); one without such a hook is dropped.
    pub(super) fn resolve_scripted(&mut self, vehicles: &mut [Vehicle], space: &mut Space) {
        let (ready, waiting) = std::mem::take(&mut self.scripted).into_iter().partition(|s| s.ends.iter().all(|(vehicle, _)| self.is_known(*vehicle)));
        self.scripted = waiting;
        let ready: Vec<Scripted> = ready;
        for s in ready {
            let [a, b] = s.ends.map(|(vehicle, cell)| {
                let v = vehicles.iter().find(|v| v.id == vehicle)?;
                let logic = v.logic.as_ref()?;
                let hook = (0..v.definition.component_plans.len() as u32).find_map(|body| logic.rope_hook_at(body, cell))?;
                self.end_of(vehicle, hook, cell)
            });
            if let (Some(a), Some(b)) = (a, b) {
                make_across(self, s.kind, a, b, space, vehicles);
            }
        }
    }
}
