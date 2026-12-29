//! What the original does once every vehicle's components have ticked:
//! the laser point sensors look at the laser spots of the same tick (step
//! C, v1.15.33 0x140330300), so do the laser seekers (`seekers`), and the
//! radios' records are matched (0x1404AD7C0), the players' handheld ones
//! among them. A tick without any of them costs a look at two flags of
//! each vehicle.

use sw_core::logic::signal::match_radios;

use super::Physics;
use crate::sensing::Looking;
use crate::vehicle::Vehicle;

impl Physics {
    pub(super) fn late_pass(&mut self, vehicles: &mut [Vehicle]) {
        let has = |what: fn(&sw_core::logic::Logic) -> bool| vehicles.iter().any(|v| v.logic.as_ref().is_some_and(what));
        let (lasers, radios) = (has(|l| l.has_laser_points()), has(|l| l.has_radios()));
        if lasers {
            self.look_late(vehicles);
        }
        self.seekers_tick(vehicles);
        // After the links from the parts of step C, as the original.
        self.board.heard.clear();
        self.board.put_on_air();
        if radios || !self.board.on_foot.is_empty() {
            let records = self.board.radios.get_mut();
            let mut rest = &mut records[..];
            for vehicle in vehicles.iter() {
                let count = rest.iter().take_while(|r| r.key.0 == vehicle.id).count();
                if count > 0 {
                    let (own, after) = std::mem::take(&mut rest).split_at_mut(count);
                    rest = after;
                    if let Some(logic) = &vehicle.logic {
                        logic.fill_radios(own);
                    }
                }
            }
            // The handheld ones are as the players' last tick left them.
            records.append(&mut self.board.on_foot);
            match_radios(records, &mut self.board.heard, &mut self.board.matching);
            for vehicle in vehicles.iter_mut() {
                if let Some(logic) = vehicle.logic.as_mut().filter(|l| l.has_radios()) {
                    logic.hear_radios(vehicle.id, &self.board.heard);
                }
            }
        }
    }

    fn look_late(&mut self, vehicles: &mut [Vehicle]) {
        self.board.spots.clone_from(self.board.next_spots.get_mut());
        let mut next = 0;
        for vehicle in vehicles.iter_mut() {
            let id = vehicle.id;
            let Some(logic) = vehicle.logic.as_mut().filter(|l| l.has_laser_points()) else { continue };
            let Some(at) = self.body_of(next, id) else { continue };
            next = at + 1;
            if vehicle.circles.is_some() {
                continue;
            }
            let frames = self.body_frames(at);
            let body = &self.bodies[at];
            let looking = Looking { space: &self.space, board: &self.board, own: &body.ids, piece_of: &body.piece_of, vehicle: id, wind_seen: Default::default(), out: Default::default() };
            logic.look_late(&frames, &looking);
            self.frames = frames;
        }
    }
}
