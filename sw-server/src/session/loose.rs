//! Where in the list of the loaded objects each is: they are asked for by
//! their ids many times a tick, and the list changes in many places, so
//! what is known is looked at again each time.

use super::*;
use std::cell::RefCell;
use sw_core::hash::IdMap;

#[derive(Debug, Default)]
pub(super) struct LooseAt(RefCell<IdMap<usize>>);

impl LooseAt {
    pub fn find(&self, loose: &[Object], id: u32) -> Option<usize> {
        let known = self.0.borrow().get(&id).copied();
        if known.is_some_and(|i| loose.get(i).is_some_and(|o| o.id as u32 == id)) {
            return known;
        }
        let found = loose.iter().position(|o| o.id as u32 == id)?;
        *self.0.borrow_mut() = loose.iter().enumerate().map(|(i, o)| (o.id as u32, i)).collect();
        Some(found)
    }
}

impl Sessions {
    /// A loaded object that is no player's.
    pub(super) fn loose_ref(&self, id: u32) -> Option<&Object> {
        self.loose_at.find(&self.loose, id).map(|i| &self.loose[i])
    }

    /// The same, or the character of a player in the game.
    pub(super) fn loaded_object(&self, id: u32) -> Option<&Object> {
        let players = self.peers.iter().filter(|p| p.state == PeerState::Loaded).filter_map(|p| p.character.as_ref());
        players.into_iter().find(|o| o.id as u32 == id).or_else(|| self.loose_ref(id))
    }

    pub(super) fn loose_mut(&mut self, id: u32) -> Option<&mut Object> {
        self.loose_at.find(&self.loose, id).map(|i| &mut self.loose[i])
    }
}
