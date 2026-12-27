//! The host's tick of the custom doors (`sw_core::custom_door`,
//! `sub_1403AD3B0`): whether each panel sits shut in its frame, the weld
//! while the controller's input is on, and event 132 to everyone on each
//! change.
//!
//! The original runs it in each body's tick after step C
//! (`sub_1403AAAE0`, 0x1403AAD1E); here it runs once a tick for every
//! vehicle after the logic ticked, so the controllers' inputs of this tick
//! are seen in it [I: the original's order against step B was not read].
//! A panel on the same piece as its frame (bodies the rewrite holds as
//! one) is always where it was built, and its weld is not made: nothing
//! is there to hold.

use sw_core::custom_door::{Bodies, Weld};
use sw_core::space::{BondSpec, Space};
use sw_proto::Event;

use super::{Body, Physics};
use crate::vehicle::{rotate, Vehicle};

/// The bodies of a vehicle's document where their pieces are.
pub(super) struct Placing<'a> {
    pub(super) space: &'a Space,
    pub(super) body: &'a Body,
    pub(super) centres: &'a [[f32; 3]],
}

impl Placing<'_> {
    pub(super) fn piece(&self, body: u32) -> Option<&super::Piece> {
        self.body.pieces.get(*self.body.piece_of.get(body as usize)?)
    }

    /// A point given from a body's centre of mass, from its piece's.
    pub(super) fn from_piece(&self, body: u32, local: [f64; 3]) -> [f64; 3] {
        let (Some(piece), Some(c)) = (self.piece(body), self.centres.get(body as usize)) else { return local };
        [0, 1, 2].map(|i| local[i] + f64::from(c[i]) - piece.centre[i])
    }
}

impl Bodies for Placing<'_> {
    fn point(&self, body: u32, local: [f32; 3]) -> [f64; 3] {
        let Some(f) = self.piece(body).and_then(|p| self.space.frame(p.id)) else { return [0.0; 3] };
        let turned = rotate(f.rotation, self.from_piece(body, local.map(f64::from)));
        [0, 1, 2].map(|i| f.centre[i] + turned[i])
    }

    fn turn(&self, body: u32, direction: [f32; 3]) -> [f32; 3] {
        let Some(f) = self.piece(body).and_then(|p| self.space.frame(p.id)) else { return direction };
        rotate(f.rotation, direction.map(f64::from)).map(|v| v as f32)
    }

    fn centre(&self, body: u32) -> [f32; 3] {
        self.centres.get(body as usize).copied().unwrap_or([0.0; 3])
    }
}

impl Physics {
    /// One vehicle's custom doors this tick; what everyone is to be told.
    pub(super) fn weld_doors(&mut self, at: usize, vehicle: &mut Vehicle) -> Vec<Event> {
        let mut told = Vec::new();
        let Some(logic) = vehicle.logic.as_mut() else { return told };
        let seals = &mut logic.misc_mut().seals;
        if seals.iter().all(|s| s.panel.is_none()) {
            return told;
        }
        let body = &mut self.bodies[at];
        body.welds.resize(seals.len(), None);
        let mut welds = std::mem::take(&mut body.welds);
        for (index, seal) in seals.iter_mut().enumerate() {
            let Some((panel_body, _)) = seal.panel else { continue };
            let placing = Placing { space: &self.space, body: &self.bodies[at], centres: &vehicle.definition.centres };
            let (changes, weld) = seal.tick(&placing, welds[index].is_some());
            match weld {
                Some(Weld::Make { origins }) => {
                    let (a, b) = (placing.piece(seal.body).map(|p| p.id), placing.piece(panel_body).map(|p| p.id));
                    if let (Some(a), Some(b)) = (a, b) {
                        if a != b {
                            let origins = [placing.from_piece(seal.body, origins[0]), placing.from_piece(panel_body, origins[1])];
                            welds[index] = self.space.add_bond(a, b, &BondSpec::Weld { origins });
                        }
                    }
                }
                Some(Weld::Break) => {
                    if let Some(joint) = welds[index].take() {
                        self.space.remove_joint(joint);
                    }
                }
                None => {}
            }
            // `sub_1402E9360`, once per change, as each left it.
            let body_id = vehicle.definition.body_ids.get(seal.body as usize).copied().unwrap_or(0);
            told.extend(changes.into_iter().map(|(welded, open)| Event::UpdateDoorSealState { door: seal.index, vehicle_id: vehicle.id, body_id, welded, open }));
        }
        self.bodies[at].welds = welds;
        told
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sw_proto::Transform;

}
