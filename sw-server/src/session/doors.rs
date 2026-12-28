//! Doors opened by hand: request 86 `set_manual_door`
//! (`reference/notes/relay_events.md`, "86 set_manual_door"). The original
//! relays it to everybody as event 145 (done by `relay`), and every
//! process, the server's too, sets the door's `is_open` (`comp+800`,
//! `joints.md` 2.7); here the simulated vehicle's door is set, and its
//! leaf moves on the vehicle's next tick (`sw_core::door`).
//!
//! And the doors of the world's tiles: request 5 `use_interactable` and
//! the tiles' tick (`crate::tiles`, `sw_core::tile_scene`).

use super::*;

impl Sessions {
    /// `u32` vehicle, `u32` body index, three `u32` voxel, `bool` open,
    /// `bool` sliding.
    pub(super) fn set_manual_door(&mut self, body: &[u8]) {
        if body.len() < 22 {
            return;
        }
        let word = |at: usize| u32::from_le_bytes(body[at..at + 4].try_into().expect("4 bytes"));
        let (vehicle_id, index) = (word(0), word(4));
        let voxel = [word(8) as i32, word(12) as i32, word(16) as i32];
        let open = body[20] != 0;
        let logic = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == vehicle_id)).and_then(|v| v.logic.as_mut());
        let found = logic.map(|logic| logic.set_manual_door(index, voxel, open));
        if found == Some(false) {
            self.info(format!("vehicle {vehicle_id}: no door moved by hand at ({}, {}, {}) of body {index}", voxel[0], voxel[1], voxel[2]));
        }
    }

    /// Request 5 `use_interactable`: `u32` interactable, `bool` pressed.
    /// The original relays it as event 22 (done by `relay`) and its own
    /// peer applies that event as clients do (`sub_1405F2F60`): on the tile
    /// the sender's character stands on, the interactable of that number
    /// passes being used on to its target - a door, a switch of hangar
    /// doors (`crate::tiles`). Nothing without a character.
    pub(super) fn use_interactable(&mut self, index: usize, body: &[u8]) {
        // sub_1401531C0: the number when there are 4 bytes for it, the flag
        // true only for a byte of 1 (UNVERIFIED: 0 for what is missing, as
        // the request is made); the event carries both on (sub_14015D7B0)
        // and its apply branches on the flag being nonzero.
        let number = body.get(..4).map_or(0, |b| u32::from_le_bytes(b.try_into().expect("4 bytes")));
        let press = body.get(4) == Some(&1);
        let p = &self.peers[index];
        let Some(character) = &p.character else { return };
        // Where the server's copy of the sender's character is (peer +152,
        // x at +112, z at +128 of it). UNVERIFIED how the original keeps
        // that copy while the character sits in a vehicle: ours stays where
        // it was last set.
        let at = character.position();
        let label = p.label();
        let Some(tiles) = &mut self.tiles else { return };
        let (x, y) = crate::tiles::tile_of(at);
        let found = tiles.use_interactable(at, number, press);
        if !found {
            self.info(format!("{label}: no interactable {number} on tile ({x}, {y}), or the tile is not loaded"));
        }
        self.tile_notes();
    }

    /// The world's tiles from the world: its tiles and the state it has of
    /// each, those discovered, under the season's flags; the game's files
    /// read from `rom` (without them the tiles are streamed but not run).
    pub(super) fn make_tiles(&mut self, rom: Option<std::path::PathBuf>) {
        let Some(world) = &self.world else { return };
        let mut tiles = crate::tiles::Tiles::new(rom, world.tiles(), world.tile_states(), world.discovered_tiles(), self.event_flags);
        tiles.set_owned(&self.owned);
        self.tiles = Some(tiles);
    }

    /// One tick of the tile streamer (`crate::tiles`): the players in the
    /// game and where they are, what clients are told of it; what the
    /// active tiles' doors moved of the ground put where it now is; the
    /// tiles let go kept in the world, the newly discovered too, and the
    /// records made for the open sea.
    pub(super) fn tiles_step(&mut self) {
        if self.tiles.is_none() {
            return;
        }
        let viewers: Vec<crate::tiles::Viewer> = self
            .peers
            .iter()
            .map(|p| crate::tiles::Viewer {
                peer_id: p.peer_id,
                in_game: p.state == PeerState::Loaded && p.update_at.is_some() && p.character.is_some(),
                // Peer +64 (sub_140492620 reads +64..+80).
                at: p.view_or_character(),
            })
            .collect();
        // The loaded keep-active vehicles (`S+73`: loaded, `L+670`), where
        // their first body is (`L+496`).
        let keepers: Vec<(u32, [f64; 3])> =
            self.world.as_ref().map_or_else(Vec::new, |w| w.spawned().iter().filter(|v| v.definition.no_sleep).map(|v| (v.id, v.pose(0).0)).collect());
        let wind = self.physics.as_ref().and_then(crate::physics::Physics::sea_wind);
        let Some(tiles) = &mut self.tiles else { return };
        // The ocean's wind, which turns what turns with it.
        if let Some(wind) = wind {
            tiles.set_wind(wind);
        }
        let told = tiles.step(&viewers, &keepers);
        let moved = tiles.take_moved();
        let let_go = tiles.take_let_go();
        let ground = tiles.take_ground_changes();
        let made = tiles.take_made();
        let activated = tiles.take_activated();
        if let Some(physics) = &mut self.physics {
            for ((x, y), offsets) in moved {
                physics.place_ground_pieces(x, y, &offsets);
            }
            // The ground of the tiles around the players read ahead, as
            // the original loads their collision with them; let go with
            // them unless a vehicle took it.
            for ((x, y), wanted) in ground {
                if wanted {
                    physics.tile_near(x, y);
                } else {
                    physics.tile_gone(x, y);
                }
            }
        }
        let mut found = Vec::new();
        let (mut added, mut removed) = (0, 0);
        for t in &told {
            match t {
                crate::tiles::Told::All(event) => {
                    match event {
                        Event::RevealTile { x, y } => found.push((*x, *y)),
                        Event::AddTile { .. } => added += 1,
                        Event::RemoveTile { .. } => removed += 1,
                        _ => {}
                    }
                    self.tell_everyone(event);
                }
                crate::tiles::Told::Peer(peer, event) => {
                    if let Some(p) = self.peers.iter_mut().find(|p| p.peer_id == *peer && p.update_at.is_some()) {
                        send_event(p, event, &mut self.log);
                    }
                }
            }
        }
        if let Some(world) = &mut self.world {
            world.add_met(&found, &made);
            for ((x, y), data) in let_go {
                world.set_tile_state(x, y, data);
            }
        }
        for &(x, y) in &activated {
            self.put_tile_vehicles(x, y);
        }
        if added + removed > 0 {
            self.info(format!("tiles: {added} wanted, {removed} no longer"));
        }
        self.sea_life(&activated);
        self.place_new_ground();
        self.trade_fluids();
    }

    /// The ground the physics read since last asked: its pieces that hang
    /// on doors put where the doors have them.
    pub(super) fn place_new_ground(&mut self) {
        let (Some(tiles), Some(physics)) = (&mut self.tiles, &mut self.physics) else { return };
        for (x, y) in physics.take_new_ground() {
            let pieces = tiles.pieces(x, y);
            physics.place_ground_pieces(x, y, &pieces);
        }
        self.tile_notes();
    }

    fn tile_notes(&mut self) {
        let notes = self.tiles.as_mut().map_or_else(Vec::new, |t| t.take_notes());
        for (warning, text) in notes {
            if warning {
                self.warn(text);
            } else {
                self.info(text);
            }
        }
    }
}
