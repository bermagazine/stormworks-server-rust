//! Pieces of the ground that move: the collision meshes of a tile that hang
//! on a door or a shutter (`crate::tile_scene`). The original's are static
//! bodies of their own that it puts elsewhere as their door moves, with
//! nothing of a velocity (`sub_1401C2A60` -> `sub_1400F1C00`): so are these.

use rapier3d_f64::prelude::*;

use super::{Space, FRICTION};

/// A piece of ground that moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct GroundPiece(pub(super) ColliderHandle);

impl Space {
    /// Adds a piece of ground: triangles, three corners each, in the world
    /// where they stand at first. `None` when there is none.
    pub fn add_ground_piece(&mut self, corners: &[[f64; 3]]) -> Option<GroundPiece> {
        self.add_ground_piece_with(corners, FRICTION)
    }

    /// [`Space::add_ground_piece`] with this friction (a tile's physics
    /// mesh: [`crate::ground::MeshKey::friction`]).
    /// It is made first ([`super::GroundMade::piece`]), as on another
    /// thread, then put in ([`Space::add_ground_piece_made`]).
    pub fn add_ground_piece_with(&mut self, corners: &[[f64; 3]], friction: f64) -> Option<GroundPiece> {
        let made = super::GroundMade::piece(corners, friction, self.is_bullet());
        self.add_ground_piece_made(made)
    }

    /// Puts a piece of ground elsewhere: turned by `rotation` (x, y, z, w)
    /// about the world's origin and moved by `translation`, from where its
    /// triangles were when it was added.
    pub fn place_ground_piece(&mut self, piece: GroundPiece, rotation: [f64; 4], translation: [f64; 3]) {
        let turn = Rotation::from_xyzw(rotation[0], rotation[1], rotation[2], rotation[3]).normalize();
        let pose = Pose::from_parts(Vector::new(translation[0], translation[1], translation[2]), turn);
        if let Some(collider) = self.world.colliders.get_mut(piece.0) {
            collider.set_position(pose);
        }
        self.ground_seen(piece.0);
        if self.bullet.is_some() {
            self.bullet_place_ground_piece(piece.0, rotation, translation);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wall of ground that a ray meets, put out of the way, is not met;
    /// put back, it is.
    #[test]
    fn a_piece_of_ground_is_met_where_it_was_put() {
        let mut space = Space::new();
        let wall = [[0.0, 0.0, 5.0], [0.0, 10.0, 5.0], [10.0, 0.0, 5.0], [10.0, 0.0, 5.0], [0.0, 10.0, 5.0], [10.0, 10.0, 5.0]];
        let piece = space.add_ground_piece(&wall).unwrap();
        space.step();
        let hit = |space: &Space| space.cast_ray_past([2.0, 2.0, 0.0], [0.0, 0.0, 1.0], 20.0, &[]).map(|h| h.distance);
        assert!(hit(&space).is_some_and(|d| (d - 5.0).abs() < 1e-6), "{:?}", hit(&space));
        // Up by 20 m: the ray passes under it.
        space.place_ground_piece(piece, [0.0, 0.0, 0.0, 1.0], [0.0, 20.0, 0.0]);
        space.step();
        assert_eq!(hit(&space), None);
        // A quarter turn about the vertical through the origin and moved
        // back along x: the wall now stands across x at x = 5 + 0.
        space.place_ground_piece(piece, [0.0, std::f64::consts::FRAC_1_SQRT_2, 0.0, std::f64::consts::FRAC_1_SQRT_2], [0.0, 0.0, 0.0]);
        space.step();
        let across = space.cast_ray_past([0.0, 2.0, -2.0], [1.0, 0.0, 0.0], 20.0, &[]).map(|h| h.distance);
        assert!(across.is_some_and(|d| (d - 5.0).abs() < 1e-6), "{across:?}");
        assert!(space.add_ground_piece(&[]).is_none());
    }
}
