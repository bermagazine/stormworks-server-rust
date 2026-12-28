//! What of the vehicles heats and irradiates the places around it
//! ([`sw_core::hazards`]), collected before the vehicles' ticks: the fuel
//! rods, and every 16th tick, when the parts look at the temperature, or
//! while there is somebody of the host's to feel it, the heaters, the
//! fireboxes, the scripts of mods' parts and the cells that burn. The
//! world's fires are the session's.

use sw_core::hazards::Burning;

use super::Physics;
use crate::vehicle::Vehicle;

impl Physics {
    pub(super) fn collect_hazards(&mut self, vehicles: &mut [Vehicle], tick: u32) {
        self.board.hazards.turn();
        for (at, amount) in self.board.leaked.get_mut().drain(..) {
            self.board.hazards.contaminate(at, amount);
        }
        let looked = self.board.clock.elapsed & 0xF == 0 || self.somebody_feels(tick);
        let mut next = 0;
        for vehicle in vehicles.iter_mut() {
            let id = vehicle.id;
            let Some(logic) = vehicle.logic.as_mut() else { continue };
            if looked {
                self.board.hazards.scripts.extend(logic.script_heat());
            }
            let burns = looked && logic.fires().any();
            let warms = looked && logic.has_stoves();
            if !burns && !warms && !logic.has_nuclear() {
                continue;
            }
            let Some(at) = self.body_of(next, id) else { continue };
            next = at + 1;
            let frames = self.body_frames(at);
            let frame = |body: u32| frames.get(body as usize).unwrap_or(&frames[0]);
            if logic.has_nuclear() {
                self.board.hazards.take_rods(id, logic.nuclear_mut(), frame);
            }
            if warms {
                self.board.hazards.take_stoves(id, logic, frame);
            }
            if burns {
                for body in 0..frames.len() as u32 {
                    let Some(fire) = logic.fires().body(body).filter(|f| f.count() > 0) else { continue };
                    self.board.hazards.burning.push(Burning { frame: *frame(body), cells: fire.cells().map(|(_, cell)| cell).collect() });
                }
            }
            self.frames = frames;
        }
        // The rods that lie about or are carried in another vehicle: of the
        // compartment they are in. One gone cold is no source.
        if self.board.hazards.sources.iter().any(|s| s.loose) {
            let rooms = self.rooms(vehicles);
            for source in self.board.hazards.sources.iter_mut().filter(|s| s.loose) {
                source.room = rooms.place(vehicles, source.at).map(|p| (p.vehicle, p.index as u32));
            }
        }
    }

    /// Whether somebody of the host's feels the heat this tick: an NPC does
    /// each tick (0x140634760), a creature every 64th (0x140631D90).
    fn somebody_feels(&self, tick: u32) -> bool {
        self.npc_places().next().is_some() || self.creatures.iter().any(|c| (c.id ^ tick) & 0x3F == 0)
    }
}
