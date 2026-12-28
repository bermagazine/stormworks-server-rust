//! The ground's objects made ahead (`perf_plan.md` 7): rapier's triangle
//! mesh and its tree, and Bullet's `btBvhTriangleMeshShape`s, built on any
//! thread from a tile's triangles, so that the tick that first wants the
//! tile only puts them into the worlds. What [`Space::add_ground_made`]
//! and [`Space::add_ground_piece_made`] put in is what the space's own
//! `add_ground_*` would have made of the same triangles, made the same way
//! and put in in the same order: those are now these two steps in one.

use rapier3d_f64::prelude::*;

use super::{mesh_made, GroundPiece, MeshMade, Space, GROUND_EDGES_FIXED, GROUND_FRONT};

/// A frame of the ground: its origin and its x, y and z in the world.
type Frame = ([f64; 3], [[f64; 3]; 3]);

/// How a made object goes into the space.
#[derive(Debug)]
enum How {
    /// One object (`Space::add_ground_as`): Bullet's of all the triangles
    /// in the world, with `frame` for what the wheels hold on to, its
    /// contacts turned to the triangles' front or not.
    Object { frame: Option<Frame>, front: bool },
    /// A tile's mesh of sub-meshes (`Space::add_ground_meshes`): Bullet's
    /// one object per sub-mesh, each at `frame`.
    SubMeshes { frame: Frame },
    /// A piece that moves (`Space::add_ground_piece_with`).
    Piece,
}

/// One object of the ground, made: what the space puts into its worlds.
#[derive(Debug)]
pub struct GroundMade {
    /// Made for a space that Bullet steps.
    bullet: bool,
    /// How many triangles it takes (what the space's `add_ground_*` tell).
    count: usize,
    /// Rapier's mesh; none when there is nothing to put in (no triangle,
    /// or one the library would not take).
    rapier: Option<SharedShape>,
    /// Bullet's objects in their order, each its triangles made (none: no
    /// triangle of it kept); none at all for rapier alone.
    meshes: Vec<Option<MeshMade>>,
    how: How,
    friction: f64,
}

/// Rapier's mesh of the first whole triangles of `corners`.
fn rapier_mesh(corners: &[[f64; 3]]) -> Option<SharedShape> {
    let count = corners.len() / 3;
    let vertices: Vec<Vector> = corners[..count * 3].iter().map(|c| Vector::new(c[0], c[1], c[2])).collect();
    let indices: Vec<[u32; 3]> = (0..count as u32).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect();
    // Plain triangles, as the original's ([`GROUND_EDGES_FIXED`]).
    let flags = if GROUND_EDGES_FIXED { TriMeshFlags::FIX_INTERNAL_EDGES | TriMeshFlags::DELETE_DEGENERATE_TRIANGLES } else { TriMeshFlags::DELETE_DEGENERATE_TRIANGLES };
    SharedShape::trimesh_with_flags(vertices, indices, flags).ok()
}

impl GroundMade {
    /// What [`Space::add_ground_as`] puts in, for a space Bullet steps or
    /// not (`bullet`): triangles, three corners each, in the world.
    pub fn object(corners: &[[f64; 3]], frame: Option<Frame>, front: bool, friction: f64, bullet: bool) -> GroundMade {
        let count = corners.len() / 3;
        let rapier = if count == 0 { None } else { rapier_mesh(corners) };
        let meshes = if bullet && rapier.is_some() { vec![mesh_made(&corners[..count * 3], true)] } else { Vec::new() };
        GroundMade { bullet, count, rapier, meshes, how: How::Object { frame, front }, friction }
    }

    /// What [`Space::add_ground_meshes`] puts in: `corners` all the
    /// triangles in the world (rapier's one mesh), `sub_meshes` each in the
    /// mesh's own frame, which `frame` puts in the world (Bullet's).
    pub fn meshes(corners: &[[f64; 3]], sub_meshes: &[Vec<[f64; 3]>], frame: Frame, friction: f64, bullet: bool) -> GroundMade {
        if !bullet || sub_meshes.is_empty() {
            return GroundMade::object(corners, Some(frame), false, friction, bullet);
        }
        let count = corners.len() / 3;
        let rapier = if count == 0 { None } else { rapier_mesh(corners) };
        let meshes = if rapier.is_some() { sub_meshes.iter().map(|sub| mesh_made(sub, false)).collect() } else { Vec::new() };
        GroundMade { bullet, count, rapier, meshes, how: How::SubMeshes { frame }, friction }
    }

    /// What [`Space::add_ground_piece_with`] puts in: triangles in the
    /// world where they stand at first.
    pub fn piece(corners: &[[f64; 3]], friction: f64, bullet: bool) -> GroundMade {
        let count = corners.len() / 3;
        let rapier = if count == 0 { None } else { rapier_mesh(corners) };
        let meshes = if bullet && rapier.is_some() { vec![mesh_made(&corners[..count * 3], true)] } else { Vec::new() };
        GroundMade { bullet, count, rapier, meshes, how: How::Piece, friction }
    }

    /// Whether it was made for a space Bullet steps.
    pub fn for_bullet(&self) -> bool {
        self.bullet
    }

    /// How many triangles it takes.
    pub fn triangles(&self) -> usize {
        self.count
    }
}

impl Space {
    /// Puts a made object of the ground ([`GroundMade::object`],
    /// [`GroundMade::meshes`]) into the worlds. Returns how many triangles
    /// were taken. One made for the other backend is not put in (0).
    pub fn add_ground_made(&mut self, made: GroundMade) -> usize {
        let GroundMade { bullet, count, rapier, meshes, how, friction } = made;
        if bullet != self.is_bullet() {
            debug_assert!(false, "ground made for the other backend");
            return 0;
        }
        let Some(shape) = rapier else { return 0 };
        match how {
            How::Object { frame, front } => {
                let mesh = ColliderBuilder::new(shape).friction(friction).friction_combine_rule(CoefficientCombineRule::Multiply);
                let mesh = if front { mesh.user_data(GROUND_FRONT).active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS) } else { mesh };
                let handle = self.world.insert_collider(mesh, None);
                self.ground_seen(handle);
                if self.bullet.is_some() {
                    self.bullet_ground(meshes.into_iter().next().flatten(), frame, front, friction);
                }
            }
            How::SubMeshes { frame } => {
                let mesh = ColliderBuilder::new(shape).friction(friction).friction_combine_rule(CoefficientCombineRule::Multiply);
                let handle = self.world.insert_collider(mesh, None);
                self.ground_seen(handle);
                for mesh in meshes {
                    self.bullet_ground_at(mesh, frame, friction);
                }
            }
            How::Piece => {
                debug_assert!(false, "a piece goes in by add_ground_piece_made");
                return 0;
            }
        }
        count
    }

    /// Puts a made piece of the ground that moves ([`GroundMade::piece`])
    /// into the worlds. `None` when there is none.
    pub fn add_ground_piece_made(&mut self, made: GroundMade) -> Option<GroundPiece> {
        let GroundMade { bullet, rapier, meshes, how, friction, .. } = made;
        if bullet != self.is_bullet() || !matches!(how, How::Piece) {
            debug_assert!(false, "a piece made for the other backend, or not a piece");
            return None;
        }
        let mesh = ColliderBuilder::new(rapier?).friction(friction).friction_combine_rule(CoefficientCombineRule::Multiply);
        let handle = self.world.insert_collider(mesh, None);
        self.ground_seen(handle);
        if self.bullet.is_some() {
            self.bullet_ground_piece(handle, meshes.into_iter().next().flatten(), friction);
        }
        Some(GroundPiece(handle))
    }
}
