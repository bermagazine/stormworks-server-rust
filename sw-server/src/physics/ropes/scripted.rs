//! Ropes an addon hangs: `server.spawnVehicleRope` (`sub_140609990`,
//! 1.15.33). Between two vehicles in the world the rope is hung at once as
//! one a character hangs (`sub_140484460`), but whether the hooks take its
//! type is not asked, and clients are not told of it. Else a record waits
//! as a spawn's does until both are in the world, and clients are told
//! (event 184, by the caller) of the record. It names no bodies, and is no
//! winch's or pulley's rope whatever its hooks are.

use sw_core::space::Space;
use sw_proto::ropes::Corner;

use super::{End, Holder, Ropes, Waiting};
use crate::vehicle::Vehicle;

impl Ropes {
    pub(super) fn is_known(&self, vehicle: u32) -> bool {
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

    /// What a waiting record's end is: the component at its cell
    /// (`sub_140420670`), which a script may give as any of a hook's.
    pub(super) fn end_at(&self, vehicle: &Vehicle, cell: [i32; 3]) -> Option<End> {
        self.find(vehicle.id, cell).or_else(|| {
            let logic = vehicle.logic.as_ref()?;
            let hook = (0..vehicle.definition.component_plans.len() as u32).find_map(|body| logic.rope_hook_at(body, cell))?;
            self.end_of(vehicle.id, hook, cell)
        })
    }

    /// A rope between the hooks whose own cells these are; whether both
    /// vehicles are in the world (else the record waits).
    pub(in crate::physics) fn script(&mut self, ends: [(u32, [i32; 3]); 2], length: f32, kind: u32, vehicles: &mut [Vehicle], space: &mut Space) -> bool {
        if !ends.iter().all(|(vehicle, _)| self.is_known(*vehicle)) {
            let ends = ends.map(|(vehicle, voxel)| Corner { vehicle, body: 0, voxel });
            self.waiting.push(Waiting { ends, kind, flags: [false; 4], free: false, length, as_apart: true, variant: 0, away: false });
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
}
