//! A list of things the game numbers, and where each is in it: they are
//! walked in the order they came and looked up by their id many times a
//! tick.

use std::ops::{Deref, DerefMut};

use sw_core::hash::IdMap;

pub(crate) trait Numbered {
    fn number(&self) -> u32;
}

#[derive(Debug, Clone)]
pub(crate) struct ById<T> {
    list: Vec<T>,
    at: IdMap<usize>,
}

impl<T> Default for ById<T> {
    fn default() -> ById<T> {
        ById { list: Vec::new(), at: IdMap::default() }
    }
}

impl<T: Numbered> ById<T> {
    pub fn place(&self, id: u32) -> Option<usize> {
        self.at.get(&id).copied()
    }

    pub fn of(&self, id: u32) -> Option<&T> {
        self.place(id).map(|i| &self.list[i])
    }

    pub fn of_mut(&mut self, id: u32) -> Option<&mut T> {
        self.place(id).map(|i| &mut self.list[i])
    }

    pub fn push(&mut self, thing: T) {
        self.at.insert(thing.number(), self.list.len());
        self.list.push(thing);
    }

    /// Those that `keep` are kept, each in its order.
    pub fn retain(&mut self, keep: impl FnMut(&T) -> bool) {
        let before = self.list.len();
        self.list.retain(keep);
        if self.list.len() != before {
            self.at = self.list.iter().enumerate().map(|(i, t)| (t.number(), i)).collect();
        }
    }
}

impl<T> Deref for ById<T> {
    type Target = [T];

    fn deref(&self) -> &[T] {
        &self.list
    }
}

impl<T> DerefMut for ById<T> {
    fn deref_mut(&mut self) -> &mut [T] {
        &mut self.list
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    impl Numbered for (u32, char) {
        fn number(&self) -> u32 {
            self.0
        }
    }

    #[test]
    fn things_are_found_after_others_go() {
        let mut list = ById::default();
        for thing in [(7, 'a'), (3, 'b'), (9, 'c')] {
            list.push(thing);
        }
        list.retain(|t| t.0 != 3);
        assert_eq!((list.of(9), list.of(3), list.place(9), list.len()), (Some(&(9, 'c')), None, Some(1), 2));
        list.of_mut(7).unwrap().1 = 'd';
        assert_eq!(list[..], [(7, 'd'), (9, 'c')]);
    }
}
