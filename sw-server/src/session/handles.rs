//! Hands on handles: request 16 `attach_to_handle`
//! (`reference/notes/relay_events.md`, "16 attach_to_handle"). The original
//! relays it to everybody as event 17 (done by `relay`), and every process,
//! the server's too, applies the event: the server's net tick
//! `sub_1406AC6E0` calls the event handler `sub_1406A2AD0` at 0x1406ACED3
//! (the other caller, `sub_1406AF050`, is the client's frame), whose case
//! calls `sub_1405F63D0` at 0x1406A40CE with the event's `+40` (which
//! hand), `+41` (attach) and `+42` (a flag) as its last three arguments
//! (bytes at 0x1406A4093..0x1406A40A9). A hand takes what a hand can take
//! at a cell of a vehicle's body - a handle, a connector or a Mag-All
//! (`sw_core::logic::misc::Hold`) - letting go of what it held
//! (`sub_14044CBC0`, `sub_14044CD90`), or lets go (`sub_14044CD10`,
//! `sub_14044CEE0`). A handle's output is on while any hand holds it
//! (`sub_1402E2A90`). The flag is also stored at the character's `+610` /
//! `+611`, which nothing here reads (its reader was not found).

use super::*;

impl Sessions {
    /// `u32` vehicle, `u32` body index, three `u32` voxel, `bool` attach,
    /// `bool` flag (the character's `+610` / `+611`), `bool` first hand.
    pub(super) fn attach_to_handle(&mut self, index: usize, body: &[u8]) {
        // The event is applied only for a peer with a character.
        if body.len() < 23 || self.peers[index].character.is_none() {
            return;
        }
        let peer = self.peers[index].peer_id;
        let word = |at: usize| u32::from_le_bytes(body[at..at + 4].try_into().expect("4 bytes"));
        let (vehicle_id, at) = (word(0), word(4));
        let voxel = [word(8) as i32, word(12) as i32, word(16) as i32];
        let (attach, flag, first) = (body[20] != 0, body[21] != 0, body[22] != 0);
        let Some(world) = self.world.as_mut() else { return };
        // Taking: nothing happens unless a hand can take something there.
        if attach && !world.spawned().iter().any(|v| v.id == vehicle_id && v.logic.as_ref().is_some_and(|l| l.has_handle(at, voxel))) {
            return;
        }
        for vehicle in world.spawned_mut() {
            if let Some(logic) = vehicle.logic.as_mut() {
                logic.let_go(peer, Some(first));
                if attach && vehicle.id == vehicle_id {
                    logic.grab(at, voxel, peer, first, flag);
                }
            }
        }
    }
}
