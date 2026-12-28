//! The bodies of the world's fish on the host (`sub_140478660`): made at
//! the manager's tick for each that has none, swum by
//! [`sw_core::fish::swim`], gone with the fish. Addresses are those of
//! v1.15.33.

use sw_core::animal::Water;
use sw_core::fish::swim::{Lure, Scare, Word};
use sw_core::fish::Fish;

use super::animals::FEELS;
use super::Physics;
use crate::vehicle::Vehicle;

impl Physics {
    /// The fish are where their bodies went in the last step.
    pub(crate) fn fish_moved(&self, fish: &mut [Fish]) {
        for f in fish {
            if let Some(body) = self.fishes.get(&f.id).and_then(|b| self.space.npc_body(*b)) {
                f.transform = body.matrix();
            }
        }
    }

    /// The per-fish part of the manager's tick (`sub_1404EE9B0`), in the
    /// order of its list: what the host has to tell of them.
    pub(crate) fn fish_swim(&mut self, vehicles: &[Vehicle], fish: &mut [Fish], scares: &[Scare], lures: &mut [Lure]) -> Vec<(u32, Word)> {
        let space = &mut self.space;
        // Some are gone.
        if fish.iter().filter(|f| self.fishes.contains_key(&f.id)).count() < self.fishes.len() {
            let there: sw_core::hash::IdMap<()> = fish.iter().map(|f| (f.id, ())).collect();
            self.fishes.retain(|id, body| {
                let keep = there.contains_key(id);
                if !keep {
                    space.remove(*body);
                }
                keep
            });
        }
        let mut told = Vec::new();
        let rooms = if fish.is_empty() { Default::default() } else { self.rooms(vehicles) };
        for f in fish {
            let at = f.position();
            let body = match self.fishes.get(&f.id) {
                Some(body) => *body,
                None => {
                    self.want_ground(at);
                    let body = self.space.add_fish(f.body(), &f.transform);
                    // Where its fins stood at first (`F+612`).
                    sw_core::fish::crt_rand();
                    self.fishes.insert(f.id, body);
                    body
                }
            };
            let velocity = self.space.npc_body(body).map_or([0.0; 3], |b| b.velocity.map(|v| v as f32));
            let (water, _) = self.water_in(vehicles, &rooms, at);
            let mut words = Vec::new();
            let mut below = |from: [f64; 3], to: [f64; 3]| !self.space.ray_all(from, to, FEELS.0, FEELS.1).is_empty();
            let strokes = f.tick(velocity, water, scares, lures, &mut below, &mut words);
            for p in strokes.pushes {
                self.space.npc_push_at(body, p.force, p.at);
            }
            self.space.npc_damping(body, strokes.damping[0], strokes.damping[1]);
            told.extend(words.into_iter().map(|w| (f.id, w)));
        }
        told
    }

    /// A fish on the hook (`sub_1404A35C0`): it is where the event says,
    /// its mouth on the hook's body. Whether both have one.
    pub(crate) fn hang_fish(&mut self, fish: &Fish, hook: u32) -> bool {
        let (Some(body), Some(on)) = (self.fishes.get(&fish.id).copied(), self.movable_body(hook)) else { return false };
        let length = fish.body().map_or(0.0, |(_, length)| length);
        self.space.place_ragdoll_bone(body, &fish.transform);
        self.space.npc_rouse(body);
        self.space.npc_rouse(on);
        self.space.hang_fish(body, on, [[0.0, -0.2, 0.0], [0.0, f64::from(length) * 0.45, 0.0]]);
        true
    }

    /// `sub_1404A45C0`.
    pub(crate) fn unhang_fish(&mut self, id: u32) {
        if let Some(body) = self.fishes.get(&id) {
            self.space.untie_animal(*body);
        }
    }

    /// The sea at a place (`sub_140225050`).
    pub(super) fn sea_at(&self, at: [f64; 3]) -> Water {
        match self.space.sea() {
            Some(ocean) => {
                let w = ocean.water(at);
                Water { height: w.height as f32, flow: w.velocity }
            }
            None => Water { height: 0.0, flow: [0.0; 3] },
        }
    }

    /// The loose objects that splashed into the water this tick
    /// (`+936`).
    pub(crate) fn splashes(&self) -> impl Iterator<Item = u32> + '_ {
        self.movables.list.iter().filter(|l| l.wet.splash).map(|l| l.id)
    }
}
