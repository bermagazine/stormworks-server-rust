//! What a damaged lamp does: with damage 1 it flickers, with more it is
//! dark. The lights (`sub_140300000`, `sub_140301EB0`), the colour lights
//! (`sub_140307230` from its line 487) and the indicators (`sub_14034CA80`,
//! which flicker the same way but come on again above 1) all count the
//! same: `damage_counter` goes up a tick while the damage is 1, over a
//! cycle of the component's phase, `(7 x + 11 y + 13 z + 31744) % 30` of
//! its voxel (`sub_1402FF320` and the others' binds).
//!
//! A counter is kept only for a lamp that has flickered: a whole vehicle
//! costs nothing here.

use super::{Kind, Logic};
use crate::damage::Damage;
use crate::hash::HashMap;

/// The counters (`damage_counter`) by the place of the part in the
/// logic's list.
#[derive(Debug, Clone, PartialEq, Default)]
pub(super) struct Flickers(HashMap<u32, u32>);

impl Flickers {
    /// One tick of a lamp whose component has damage 1: whether its
    /// flicker lets it shine (`count <= phase + 5`).
    fn count(&mut self, part: u32, voxel: [i32; 3]) -> bool {
        let phase = super::gate::flicker_phase(voxel);
        let counter = self.0.entry(part).or_insert(0);
        let count = counter.wrapping_add(1);
        *counter = if count > phase + 4 * (phase % 5 + 2) + phase % 5 + 2 { 0 } else { count };
        count <= phase + 5
    }

    /// Whether a light or colour light of this `damage` shines this tick
    /// when it is switched on.
    pub(super) fn light(&mut self, part: u32, damages: &Damage, at: (u32, u32), damage: u32) -> bool {
        match damage {
            0 => true,
            1 => self.count(part, damages.place(at.0, at.1).unwrap_or_default()),
            _ => false,
        }
    }

    /// The same of an indicator: only damage 1 keeps it dark
    /// (`sub_14034CA80`, lines 111..131).
    pub(super) fn indicator(&mut self, part: u32, damages: &Damage, at: (u32, u32), damage: u32) -> bool {
        damage != 1 || self.count(part, damages.place(at.0, at.1).unwrap_or_default())
    }
}

impl Logic {
    /// The `damage_counter` of the lamps that have flickered, at its place
    /// in each class's state (`classes.in`): the last four bytes, before a
    /// turning light's two angles and its pivot.
    pub(super) fn write_flickers(&self, places: &[(usize, usize)], block: &mut [u8]) {
        for (&part, counter) in &self.flickers.0 {
            let (Some(p), Some(&(at, len))) = (self.parts.get(part as usize), places.get(part as usize)) else { continue };
            let end = match p.kind {
                Kind::LightDynamic(_) => len.saturating_sub(12),
                _ => len,
            };
            if let Some(field) = end.checked_sub(4).and_then(|from| block.get_mut(at + from..at + end)) {
                field.copy_from_slice(&counter.to_le_bytes());
            }
        }
    }

    /// The other way about: the lamps whose count a state has.
    pub(super) fn read_flickers(&mut self, places: &[(usize, usize)], block: &[u8]) {
        self.flickers.0.clear();
        for (part, (p, &(at, len))) in self.parts.iter().zip(places).enumerate() {
            let end = match p.kind {
                Kind::LightDynamic(_) => len.saturating_sub(12),
                Kind::Light { .. } | Kind::ColourLight(_) | Kind::Indicator { .. } => len,
                _ => continue,
            };
            let count = end.checked_sub(4).and_then(|from| block.get(at + from..at + end)).map_or(0, |field| crate::state::u32_at(field, 0));
            if count != 0 {
                self.flickers.0.insert(part as u32, count);
            }
        }
    }
}
