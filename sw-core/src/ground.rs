//! The ground: what the game's tiles are made of for the physics.
//!
//! The world is a grid of tiles, a kilometre square each, and a tile's file
//! (`rom/data/tiles/<name>.xml`) lists the collision meshes that stand on
//! it, each a `.phys` file with a place on the tile
//! (`reference/notes/physics_overview.md`, section 3).

use std::path::Path;

use crate::xml;

/// The side of a tile in metres.
pub const TILE: f64 = 1000.0;

/// A collision mesh on a tile.
#[derive(Debug, Clone, PartialEq)]
pub struct MeshPlace {
    /// The mesh file, as the tile names it: a path under `rom`.
    pub file: String,
    /// Where it stands on the tile: rows are the axes, the fourth row is
    /// the place, from the middle of the tile.
    pub transform: [f64; 16],
    /// Which it is of the tile's collision meshes ([`MeshKey`]).
    pub key: MeshKey,
    /// It hangs on another object of the tile (its `parent_id` names one)
    /// and moves with it: a door's leaf, a shutter ([`crate::tile_scene`]).
    pub attached: bool,
}

/// A collision mesh of a tile: in `physics_meshes` (else in
/// `physics_objects`), and its place in that list, seasonal ones not
/// counted - the order [`crate::tile_scene`] has them in.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct MeshKey {
    pub in_meshes: bool,
    pub index: usize,
}

/// The friction of a tile's `physics_meshes`: Bullet's construction
/// default 0.5 (`sub_1400EC950` builds every body from the constant at
/// 0x1409AE7A0, `(0.5, 0.0)`: friction and rolling friction). Their
/// activation (`sub_1404704B0` -> `sub_1401C2B30`, second loop over the
/// scene's `+64` list) gives each sub-mesh its transform and collision
/// flags 1 and no `set_friction`; the create's own `|= 0x28`
/// (`sub_1400F0940`) is overwritten by those flags, queued after it on the
/// same command list (`PS+48`), so these meshes get no contact callback
/// either. The `set_friction(0.8)` loop of `sub_1404797B0` (0x140479C91)
/// walks `tile+2288`, a list nothing in this build fills.
pub const MESH_FRICTION: f64 = 0.5;
/// The friction of a tile's `physics_objects`: `set_friction(0.8)` in the
/// first loop of `sub_1401C2B30`. They are compounds of
/// convex hulls in the original (`event_create_convex_mesh`, shape
/// `sub_1400EE280`), flags 1 | 0x20 (`sub_1400F0750`): no callback.
pub const OBJECT_FRICTION: f64 = 0.8;
/// The sea floor's patches: flags 1 and no `set_friction` (the patch loop of
/// `sub_1404797B0`): the default 0.5.
pub const SEA_FLOOR_FRICTION: f64 = 0.5;

impl MeshKey {
    /// The friction the original gives this mesh's bodies.
    pub fn friction(&self) -> f64 {
        if self.in_meshes { MESH_FRICTION } else { OBJECT_FRICTION }
    }
}

const IDENTITY: [f64; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// Whether the properties for sale are taken as bought: the original then
/// moves everything that hangs on a tile's purchase interactable
/// (`interact_type` 3 - the "for sale" sign) 1000 m down when the tile is
/// activated (`sub_1404797B0` -> `sub_14047A140`, under the settings byte
/// `+9` of `sub_1401B2F70`). Recorded on the starting base: the original's
/// vehicles dropped there fall past where the sign would stand.
/// UNVERIFIED which setting byte `+9` is, and whether a world with
/// properties left for sale keeps the sign.
pub const PROPERTIES_BOUGHT: bool = true;
/// `interact_type` of an interactable that buys the tile.
const INTERACT_PURCHASE: &str = "3";

/// The season's flags: dword `+260` of the settings (`sub_1401B2F70`),
/// which the original works out once from the date it starts on and sends
/// to clients with the settings (`sw_server::config::event_flags`). One
/// value for the whole process, as the original's; 0 (no season) until
/// [`set_season`].
static SEASON: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// Sets the season's flags the tiles are read under ([`out_of_season`]).
pub fn set_season(flags: u32) {
    SEASON.store(flags, std::sync::atomic::Ordering::Relaxed);
}

/// The season's flags the tiles are read under.
pub fn season() -> u32 {
    SEASON.load(std::sync::atomic::Ordering::Relaxed)
}

/// Whether an object of a tile is left out as seasonal, under the season
/// set ([`set_season`]).
pub fn out_of_season(flags: Option<&str>) -> bool {
    out_of_season_in(flags, season())
}

/// Whether an object of a tile is left out as seasonal: the original keeps
/// an object whose `seasonal_flags` is 0 or shares a bit with the season's
/// (`sub_140471C30`, every list: `!flags || (flags & settings+260) != 0`),
/// and drops the rest. The flags are a whole number of the file
/// (`sub_140709450`: `_atoi64`, kept to 32 bits). The recordings of 16
/// November were made outside every season (0): every seasonal object
/// gone (the layout of the tiles' state matches only so, `tile_scene`).
pub fn out_of_season_in(flags: Option<&str>, season: u32) -> bool {
    let flags = flags.map_or(0, |f| crate::tile_scene::atoi64(f) as u32);
    flags != 0 && flags & season == 0
}

/// The collision meshes a tile's file lists, seasonal ones left out and,
/// with [`PROPERTIES_BOUGHT`], those of a "for sale" sign. Those that hang
/// on another object of the tile are marked [`MeshPlace::attached`]: they
/// are where they are written only until what they hang on moves.
pub fn tile_meshes(text: &str) -> Result<Vec<MeshPlace>, String> {
    let mut meshes: Vec<MeshPlace> = Vec::new();
    let mut parents: Vec<Option<String>> = Vec::new();
    let mut for_sale: Vec<String> = Vec::new();
    let mut ids: crate::hash::HashSet<String> = crate::hash::HashSet::default();
    let mut counts = [0usize; 2];
    let mut skipped = false;
    xml::walk(text, |path, tag| {
        match (path, tag.name) {
            ([], "definition") => {}
            ([], other) => return Err(format!("the root element is <{other}>, not <definition>")),
            (["definition", section], _) => {
                skipped = out_of_season(tag.get("seasonal_flags"));
                if skipped {
                    return Ok(());
                }
                ids.extend(tag.get("id").map(str::to_owned));
                let in_meshes = match (*section, tag.name) {
                    ("physics_meshes", "physics_mesh") => true,
                    ("physics_objects", "physics_object") => false,
                    ("interactables", "interactable") => {
                        if tag.get("interact_type") == Some(INTERACT_PURCHASE) {
                            for_sale.extend(tag.get("id").map(str::to_owned));
                        }
                        return Ok(());
                    }
                    _ => return Ok(()),
                };
                let file = tag.get("file_name").ok_or("a collision mesh of the tile has no file name")?;
                let index = &mut counts[usize::from(in_meshes)];
                meshes.push(MeshPlace { file: file.to_owned(), transform: IDENTITY, key: MeshKey { in_meshes, index: *index }, attached: false });
                *index += 1;
                parents.push(tag.get("parent_id").filter(|p| !p.is_empty()).map(str::to_owned));
            }
            (["definition", "physics_meshes" | "physics_objects", _], "transform") if !skipped => {
                let matrix = &mut meshes.last_mut().expect("inside a mesh").transform;
                for (name, value) in &tag.attributes {
                    let index = match name.as_bytes() {
                        [r @ b'0'..=b'3', c @ b'0'..=b'3'] => ((r - b'0') * 4 + (c - b'0')) as usize,
                        _ => return Err(format!("a mesh's transform has an attribute {name:?}")),
                    };
                    matrix[index] =
                        value.trim().parse().map_err(|_| format!("a mesh's transform has the value {value:?}"))?;
                }
            }
            _ => {}
        }
        Ok(())
    })?;
    for (mesh, parent) in meshes.iter_mut().zip(&parents) {
        mesh.attached = parent.as_ref().is_some_and(|p| ids.contains(p));
    }
    if PROPERTIES_BOUGHT {
        let mut parents = parents.into_iter();
        meshes.retain(|_| !parents.next().flatten().is_some_and(|parent| for_sale.contains(&parent)));
    }
    Ok(meshes)
}

/// The triangles of a `.phys` file, three corners each, in the mesh's own
/// frame. As the original builds them (`sub_1400EE7E0`): every three
/// vertices in a row are a triangle, the second and third swapped, and the
/// file's index list is not looked at.
pub fn phys_triangles(data: &[u8]) -> Result<Vec<[f32; 3]>, String> {
    Ok(phys_sub_meshes(data)?.concat())
}

/// [`phys_triangles`] sub-mesh by sub-mesh: the original makes one static
/// object of each (`sub_1401C2420`), with a BVH of its own.
pub fn phys_sub_meshes(data: &[u8]) -> Result<Vec<Vec<[f32; 3]>>, String> {
    const CUT: &str = "the mesh file ends early";
    let u16_at = |at: usize| data.get(at..at + 2).map(|b| u16::from_le_bytes([b[0], b[1]]) as usize).ok_or(CUT);
    if data.get(..4) != Some(b"phys") {
        return Err("the file is not a collision mesh".into());
    }
    let mut out = Vec::new();
    let mut at = 8;
    for _ in 0..u16_at(6)? {
        let vertices = u16_at(at)?;
        let bytes = data.get(at + 2..at + 2 + vertices * 12).ok_or(CUT)?;
        let vertex = |i: usize| -> [f32; 3] {
            [0, 1, 2].map(|k| f32::from_le_bytes(bytes[i * 12 + k * 4..i * 12 + k * 4 + 4].try_into().expect("4 bytes")))
        };
        let mut corners = Vec::new();
        for first in (0..vertices.saturating_sub(2)).step_by(3) {
            corners.extend([vertex(first), vertex(first + 2), vertex(first + 1)]);
        }
        out.push(corners);
        at += 2 + vertices * 12;
        at += 2 + u16_at(at)? * 4;
        if at > data.len() {
            return Err(CUT.into());
        }
    }
    Ok(out)
}

/// The triangles of everything that stands still on the tile `(x, y)` of
/// the grid, in the world: three corners each. `rom` is the game's `rom`
/// folder, `tile` the tile's file as the world names it
/// (`data/tiles/island12.xml`). A mesh that cannot be read is named in the
/// second list and left out. Those that hang on something are not among
/// them ([`tile_pieces`]).
pub fn tile_triangles(rom: &Path, tile: &str, x: i32, y: i32) -> Result<(Vec<[f64; 3]>, Vec<String>), String> {
    let (meshes, unread) = tile_objects(rom, tile, x, y)?;
    Ok((meshes.into_iter().flat_map(|m| m.corners).collect(), unread))
}

/// One collision mesh of the ground as the world has it: its triangles in
/// the world, three corners each, and the frame of its collision object
/// (`obj+24`: the mesh's transform on its tile, moved to the tile's place;
/// `sub_1404797B0` gives each its `set_transform`, `read_collisions.md` 6).
#[derive(Debug, Clone, PartialEq)]
pub struct GroundMesh {
    pub corners: Vec<[f64; 3]>,
    /// The same triangles sub-mesh by sub-mesh, in the mesh's own frame (as
    /// the file has them): the original's objects, one per sub-mesh, each
    /// put at the frame (`physics_overview.md` 3.1).
    pub sub_meshes: Vec<Vec<[f64; 3]>>,
    pub origin: [f64; 3],
    /// Its x, y and z in the world.
    pub axes: [[f64; 3]; 3],
    /// Its friction ([`MeshKey::friction`]). Contacts against it are taken
    /// as they come (flags 1: no contact callback, [`MESH_FRICTION`]).
    pub friction: f64,
}

/// [`tile_triangles`], mesh by mesh, each with its frame. Those that hang
/// on something are not among them ([`tile_pieces`]).
pub fn tile_objects(rom: &Path, tile: &str, x: i32, y: i32) -> Result<(Vec<GroundMesh>, Vec<String>), String> {
    let (meshes, unread) = placed_meshes(rom, tile, x, y, false)?;
    Ok((meshes.into_iter().map(|(_, mesh)| mesh).collect(), unread))
}

/// [`tile_objects`] and [`tile_pieces`] together, the tile's file read and
/// parsed once for both.
#[allow(clippy::type_complexity)]
pub fn tile_ground(rom: &Path, tile: &str, x: i32, y: i32) -> Result<((Vec<GroundMesh>, Vec<String>), (Vec<(MeshKey, Vec<[f64; 3]>)>, Vec<String>)), String> {
    let meshes = tile_mesh_places(rom, tile)?;
    let (objects, unread) = place_meshes(rom, &meshes, x, y, false);
    let (pieces, missing) = place_meshes(rom, &meshes, x, y, true);
    Ok((
        (objects.into_iter().map(|(_, mesh)| mesh).collect(), unread),
        (pieces.into_iter().map(|(key, mesh)| (key, mesh.corners)).collect(), missing),
    ))
}

/// The meshes of the tile `(x, y)` that hang on something
/// ([`MeshPlace::attached`]), each with its triangles in the world where
/// the tile's file puts them.
pub fn tile_pieces(rom: &Path, tile: &str, x: i32, y: i32) -> Result<(Vec<(MeshKey, Vec<[f64; 3]>)>, Vec<String>), String> {
    let (meshes, unread) = placed_meshes(rom, tile, x, y, true)?;
    Ok((meshes.into_iter().map(|(key, mesh)| (key, mesh.corners)).collect(), unread))
}

fn placed_meshes(rom: &Path, tile: &str, x: i32, y: i32, attached: bool) -> Result<(Vec<(MeshKey, GroundMesh)>, Vec<String>), String> {
    let meshes = tile_mesh_places(rom, tile)?;
    Ok(place_meshes(rom, &meshes, x, y, attached))
}

/// A file's name under the game's folder that leads nowhere else.
fn plain(name: &str) -> bool {
    !name.is_empty() && name.split(['/', '\\']).all(|part| !part.is_empty() && part != ".." && !part.contains(':'))
}

/// The meshes a tile's file places.
fn tile_mesh_places(rom: &Path, tile: &str) -> Result<Vec<MeshPlace>, String> {
    if !plain(tile) {
        return Err(format!("{tile:?} is not the name of a tile file"));
    }
    let path = crate::mods::file(rom, tile);
    let text = std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    tile_meshes(&String::from_utf8_lossy(&text)).map_err(|e| format!("{}: {e}", path.display()))
}

/// Those of `meshes` that hang on something or not, read and put in the
/// world at the tile `(x, y)`.
fn place_meshes(rom: &Path, meshes: &[MeshPlace], x: i32, y: i32, attached: bool) -> (Vec<(MeshKey, GroundMesh)>, Vec<String>) {
    let (mut out, mut unread) = (Vec::new(), Vec::new());
    for mesh in meshes.iter().filter(|m| m.attached == attached) {
        let read = match plain(&mesh.file) {
            false => Err("not a file name".to_owned()),
            true => std::fs::read(crate::mods::file(rom, &mesh.file)).map_err(|e| e.to_string()).and_then(|d| phys_sub_meshes(&d)),
        };
        let sub_meshes: Vec<Vec<[f64; 3]>> = match read {
            Ok(subs) => subs.iter().map(|s| s.iter().map(|c| c.map(f64::from)).collect()).collect(),
            Err(reason) => {
                unread.push(format!("{}: {reason}", mesh.file));
                continue;
            }
        };
        let m = &mesh.transform;
        let corners = sub_meshes
            .iter()
            .flatten()
            .map(|c| {
                let [px, py, pz] = *c;
                [
                    px * m[0] + py * m[4] + pz * m[8] + m[12] + TILE * f64::from(x),
                    px * m[1] + py * m[5] + pz * m[9] + m[13],
                    px * m[2] + py * m[6] + pz * m[10] + m[14] + TILE * f64::from(y),
                ]
            })
            .collect();
        let origin = [m[12] + TILE * f64::from(x), m[13], m[14] + TILE * f64::from(y)];
        let axes = [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]];
        out.push((mesh.key, GroundMesh { corners, sub_meshes, origin, axes, friction: mesh.key.friction() }));
    }
    (out, unread)
}

/// The floor of the sea away from the islands' own ground. The original
/// makes it up (`reference/notes/sea_floor.md`): heights on a grid of
/// 250 m, from a fixed wave pattern about 300 m down that is the same in
/// every world, pulled up towards the depth each island states for itself
/// within 4 km of the island's tile. Clients build what they draw and what
/// their players walk on from the same rule and the same islands, so a
/// vehicle that sinks comes to lie on the floor everybody sees.
pub mod sea_floor {
    /// Metres between the points the floor's height is worked out at.
    pub const GRID: f64 = 250.0;
    /// How deep the floor is at an island's tile that does not say.
    pub const DEFAULT_DEPTH: f32 = -6.0;
    /// How far an island reaches, in grid points.
    const REACH: f32 = 16.0;

    /// An island: its tile's place in the world's grid of tiles, and the
    /// height of the floor at the tile's middle.
    pub type Island = (i32, i32, f32);

    /// What a tile's file says of the sea floor: `None` for a tile that is
    /// no island and so does not shape it.
    pub fn island_depth(text: &str) -> Option<f32> {
        let tags = crate::xml::tags(text).ok()?;
        let root = tags.iter().find(|t| t.name == "definition")?;
        (root.get("is_island") == Some("true")).then(|| root.number("sea_floor_height", DEFAULT_DEPTH).unwrap_or(DEFAULT_DEPTH))
    }

    /// The wave pattern along one axis at a grid point: three waves, 32,
    /// 16 and 4 points long. The pattern at a point is this for its x plus
    /// this for its z.
    fn wave(point: i32) -> f32 {
        let g = |t: f32| t - t * t * t * (t * (6.0 * t - 15.0) + 10.0);
        let k = point.rem_euclid(32);
        25.6 * g(k as f32 / 32.0) + 14.4 * g((k % 16) as f32 / 16.0) + 4.8 * g((k % 4) as f32 / 4.0)
    }

    /// The height of the floor at a grid point (`sub_1401D86D0`). Point
    /// (0, 0) is the middle of tile (0, 0); a tile is four points wide.
    pub fn height(islands: &[Island], gx: i32, gz: i32) -> f32 {
        // How strongly each island near enough pulls, and to what height.
        let mut near: Vec<(f32, f32)> = Vec::new();
        let mut strongest = 0.0f32;
        for &(x, y, depth) in islands {
            let (dx, dz) = ((4 * x).wrapping_sub(gx) as f32, (4 * y).wrapping_sub(gz) as f32);
            let pull = (1.0 - ((dx * dx + dz * dz).sqrt() / REACH).powf(1.5)).clamp(0.0, 1.0);
            if pull > 0.0 {
                strongest = strongest.max(pull);
                near.push((pull, depth));
            }
        }
        // Each island's share: its pull, less where others pull too.
        let shares: Vec<f32> =
            (0..near.len()).map(|i| near.iter().enumerate().filter(|(j, _)| *j != i).fold(near[i].0, |s, (_, o)| s * (1.0 - o.0))).collect();
        let total: f32 = shares.iter().sum();
        let island: f32 = if total > 0.0 { shares.iter().zip(&near).map(|(s, n)| s / total * n.1).sum() } else { 0.0 };
        let waves = wave(gx) + wave(gz);
        (island + 300.0) * strongest + (10.0 * (1.0 - strongest)).min(1.0) * waves - 300.0
    }

    /// The original's truncating x86 float-to-i32 conversion: invalid values
    /// produce INT_MIN rather than Rust's saturating cast.
    fn cvtt_f32_to_i32(value: f32) -> i32 {
        if value.is_finite() && value >= i32::MIN as f32 && value < 2_147_483_648.0 {
            value as i32
        } else {
            i32::MIN
        }
    }

    fn cvtt_f64_to_i32(value: f64) -> i32 {
        if value.is_finite() && value >= i32::MIN as f64 && value < 2_147_483_648.0 {
            value as i32
        } else {
            i32::MIN
        }
    }

    /// sub_140120B00, evaluated at the sea-floor grid's integer points.
    /// Its hash input is multiplied by zero in this build, so all four
    /// lattice gradients are exactly (-1, -1).
    fn original_noise(period: i32, x: f32, z: f32) -> f32 {
        let p = period as f32;
        let x0 = cvtt_f32_to_i32((x / p).floor() * p);
        let z0 = cvtt_f32_to_i32((z / p).floor() * p);
        let x1 = x0.wrapping_add(period);
        let z1 = z0.wrapping_add(period);
        let dx0 = x0 as f32 - x;
        let dx1 = x1 as f32 - x;
        let dz0 = z0 as f32 - z;
        let dz1 = z1 as f32 - z;

        let n00 = -1.0f32 * dz0 + -1.0f32 * dx0;
        let n10 = -1.0f32 * dz0 + -1.0f32 * dx1;
        let n01 = -1.0f32 * dz1 + -1.0f32 * dx0;
        let n11 = -1.0f32 * dx1 + -1.0f32 * dz1;
        let tx = (x - x0 as f32) / p;
        let tz = (z - z0 as f32) / p;
        let u = (((tx * 6.0 - 15.0) * tx) + 10.0) * ((tx * tx) * tx);
        let v = (((tz * 6.0 - 15.0) * tz) + 10.0) * ((tz * tz) * tz);
        let a = (n10 - n00) * u + n00;
        let b = (n11 - n01) * u + n01;
        (b - a) * v + a
    }

    /// Builds one 3x3 patch as sub_1401D86D0 does, including the local
    /// heights and body offset used by both original floor queries.
    fn original_patch(islands: &[Island], a2: i32, a3: i32) -> ([f32; 9], f32) {
        let radius = 50.0f32.sqrt() + 16.0;
        let radius_squared = radius * radius;
        let a2f = a2 as f32;
        let a3f = a3 as f32;
        let kept: Vec<(f32, f32, f32)> = islands
            .iter()
            .map(|&(x, z, depth)| (x as f32 * 4.0, z as f32 * 4.0, depth))
            .filter(|&(x, z, _)| {
                let dx = x - a2f;
                let dz = z - a3f;
                radius_squared > dx * dx + dz * dz
            })
            .collect();

        let mut raw = [0.0f32; 9];
        let mut low = f32::INFINITY;
        let mut high = f32::NEG_INFINITY;
        for row in 0..3 {
            let z = a3.wrapping_add(row) as f32;
            for col in 0..3 {
                let x = a2.wrapping_add(col) as f32;
                let mut noise = original_noise(32, x, z) * 0.8;
                noise = noise + original_noise(16, x, z) * 0.9;
                noise = noise + original_noise(4, x, z) * 1.2;

                let mut weights = Vec::with_capacity(kept.len());
                let mut strongest = 0.0f32;
                for &(island_x, island_z, _) in &kept {
                    let dz = island_z - z;
                    let dx = island_x - x;
                    let squared = dz * dz + dx * dx;
                    let distance = squared.sqrt();
                    let weight = 1.0 - (distance * 0.0625).powf(1.5);
                    let weight = if weight > 0.0 {
                        if weight >= 1.0 { 1.0 } else { weight }
                    } else {
                        0.0
                    };
                    if strongest <= weight {
                        strongest = weight;
                    }
                    weights.push(weight);
                }

                let mut shares = vec![0.0f32; kept.len()];
                let mut total = 0.0f32;
                for i in 0..kept.len() {
                    let mut share = weights[i];
                    for (j, &weight) in weights.iter().enumerate() {
                        if i != j {
                            share = share * (1.0 - weight);
                        }
                    }
                    total = total + share;
                    shares[i] = share;
                }

                let blend = (1.0 - strongest) * 10.0;
                let blend = if blend < 1.0 { blend } else { 1.0 };
                let mut island = 0.0f32;
                if total > 0.0 {
                    for (i, &share) in shares.iter().enumerate() {
                        island = island + (share / total) * kept[i].2;
                    }
                }
                let index = 3 * row as usize + col as usize;
                let height = ((island + 300.0) * strongest + blend * noise) - 150.0;
                raw[index] = height;
                low = low.min(height);
                high = high.max(height);
            }
        }

        let mean = (low + high) * 0.5;
        let local = raw.map(|height| height - mean);
        (local, mean - 150.0)
    }

    /// sub_1401D8DA0 / sub_1404795B0: the ocean-floor height returned for
    /// a world position. A loaded tile reads its stored patch; an unloaded
    /// tile builds the same patch from event 67's island list. Both paths
    /// bilinearly interpolate the four grid points.
    pub fn height_at(islands: &[Island], x: f64, z: f64) -> f32 {
        let tile_x = cvtt_f64_to_i32((x / 1000.0 + 0.5).floor());
        let tile_z = cvtt_f64_to_i32((z / 1000.0 + 0.5).floor());
        let mut u = (x - f64::from(tile_x.wrapping_mul(1000)) + 500.0) / 1000.0;
        let mut v = (z - f64::from(tile_z.wrapping_mul(1000)) + 500.0) / 1000.0;
        u = if u > 0.0 { if u >= 1.0 { 1.0 } else { u } } else { 0.0 };
        v = if v > 0.0 { if v >= 1.0 { 1.0 } else { v } } else { 0.0 };

        let doubled_u = u + u;
        let doubled_v = v + v;
        let patch_x = cvtt_f64_to_i32(doubled_u.floor());
        let patch_z = cvtt_f64_to_i32(doubled_v.floor());
        let within_x = ((doubled_u - f64::from(patch_x as f32)) + doubled_u - f64::from(patch_x as f32)) as f32;
        let within_z = ((doubled_v - f64::from(patch_z as f32)) + doubled_v - f64::from(patch_z as f32)) as f32;
        let cell_x = cvtt_f32_to_i32(within_x.floor());
        let cell_z = cvtt_f32_to_i32(within_z.floor());
        let within_x = within_x % 1.0;
        let within_z = within_z % 1.0;
        let a2 = 4i32.wrapping_mul(tile_x).wrapping_sub(2).wrapping_add(2i32.wrapping_mul(patch_x));
        let a3 = 4i32.wrapping_mul(tile_z).wrapping_sub(2).wrapping_add(2i32.wrapping_mul(patch_z));
        let (local, base) = original_patch(islands, a2, a3);
        let i = 3 * cell_z as usize + cell_x as usize;
        let low = (local[i + 1] - local[i]) * within_x + local[i];
        let high = (local[i + 4] - local[i + 3]) * within_x + local[i + 3];
        (high - low) * within_z + low + base
    }

    /// The floor under a tile as triangles in the world, three corners
    /// each: four patches of two by two cells, each cell cut the way the
    /// original cuts it (`sub_1401D9070`).
    pub fn triangles(islands: &[Island], tile_x: i32, tile_y: i32) -> Vec<[f64; 3]> {
        triangles_of(&heights(islands, tile_x, tile_y), tile_x, tile_y)
    }

    /// The first grid point of a tile along one axis; a tile may be as far
    /// off as an int goes.
    fn first_point(tile: i32) -> i32 {
        4i32.wrapping_mul(tile).wrapping_sub(2)
    }

    /// The five by five grid points of a tile, by row (z) and column (x):
    /// each worked out once, over all the world's islands.
    fn heights(islands: &[Island], tile_x: i32, tile_y: i32) -> [[f32; 5]; 5] {
        let (gx0, gz0) = (first_point(tile_x), first_point(tile_y));
        let at = |row: usize, col: usize| height(islands, gx0 + col as i32, gz0 + row as i32);
        std::array::from_fn(|row| std::array::from_fn(|col| at(row, col)))
    }

    fn triangles_of(heights: &[[f32; 5]; 5], tile_x: i32, tile_y: i32) -> Vec<[f64; 3]> {
        let (gx0, gz0) = (first_point(tile_x), first_point(tile_y));
        let corner = |gx: i32, gz: i32| [f64::from(gx) * GRID, f64::from(heights[(gz - gz0) as usize][(gx - gx0) as usize]), f64::from(gz) * GRID];
        let mut out = Vec::with_capacity(4 * 4 * 2 * 3);
        for cell_z in 0..4 {
            for cell_x in 0..4 {
                let (x, z) = (gx0 + cell_x, gz0 + cell_z);
                // Corners in the order that makes the upper side the
                // outside (the original hands its physics the second and
                // third corner swapped for the same reason): what comes
                // down on the floor must meet its outside, or it is taken
                // to be inside the ground already and passes.
                out.extend([corner(x, z), corner(x, z + 1), corner(x + 1, z)]);
                out.extend([corner(x + 1, z), corner(x, z + 1), corner(x + 1, z + 1)]);
            }
        }
        out
    }

    /// The floor under a tile as the original's four objects (`tile+672`,
    /// `sub_1401D9070`): each patch of two by two cells - in [`triangles`]'
    /// order - with the place of its body, the middle grid point at the
    /// middle of its lowest and highest point (`sea_floor.md` 5: `mean =
    /// (min + max) / 2`, the body's y `(float)(mean - 150)`; here the
    /// heights already have the 150 taken off, and the rounding of the
    /// original's two steps is not repeated).
    pub fn patches(islands: &[Island], tile_x: i32, tile_y: i32) -> Vec<(Vec<[f64; 3]>, [f64; 3])> {
        let points = heights(islands, tile_x, tile_y);
        let all = triangles_of(&points, tile_x, tile_y);
        let (gx0, gz0) = (first_point(tile_x), first_point(tile_y));
        (0..4)
            .map(|k| {
                let (px, pz) = (k % 2, k / 2);
                let mut corners = Vec::with_capacity(4 * 6);
                for cell_z in 2 * pz..2 * pz + 2 {
                    for cell_x in 2 * px..2 * px + 2 {
                        let at = 6 * (cell_z * 4 + cell_x) as usize;
                        corners.extend_from_slice(&all[at..at + 6]);
                    }
                }
                let (a2, a3) = (gx0 + 2 * px, gz0 + 2 * pz);
                let of_patch = points[2 * pz as usize..].iter().take(3).flat_map(|row| &row[2 * px as usize..2 * px as usize + 3]);
                let (low, high) = of_patch.fold((f32::INFINITY, f32::NEG_INFINITY), |(l, h), v| (l.min(*v), h.max(*v)));
                let middle = (low + high) * 0.5;
                (corners, [f64::from(a2 + 1) * GRID, f64::from(middle), f64::from(a3 + 1) * GRID])
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ocean_floor_query_matches_the_original_bilinear_height_model() {
        let islands = [(0, 0, -6.0), (0, 8, -6.0)];
        assert_eq!(sea_floor::height_at(&islands, 0.0, 8000.0), -6.0);
        let between_grid_points = sea_floor::height_at(&islands, 125.0, 8125.0);
        assert!((between_grid_points + 9.7331).abs() < 2e-3, "{between_grid_points}");
        assert_eq!(sea_floor::height_at(&[], 20_000.0, 20_000.0), -300.0);
    }

    #[test]
    fn the_four_patches_of_the_sea_floor_are_its_triangles_at_their_middles() {
        use sea_floor::{height, patches, triangles};
        let islands = [(0, 0, -6.0), (0, 8, -6.0), (1, 9, -40.0)];
        for (x, y) in [(0, 8), (1, 8), (-3, 7)] {
            let all = triangles(&islands, x, y);
            for (k, (corners, origin)) in patches(&islands, x, y).into_iter().enumerate() {
                let (px, pz) = (k as i32 % 2, k as i32 / 2);
                let points = |gx: i32, gz: i32| height(&islands, 4 * x - 2 + 2 * px + gx, 4 * y - 2 + 2 * pz + gz);
                let heights: Vec<f32> = (0..9).map(|n| points(n % 3, n / 3)).collect();
                let (low, high) = (heights.iter().copied().fold(f32::MAX, f32::min), heights.iter().copied().fold(f32::MIN, f32::max));
                assert_eq!(origin[1], f64::from((low + high) * 0.5), "patch {k} of ({x}, {y})");
                assert_eq!(corners.len(), 24);
                assert!(corners.iter().all(|c| all.contains(c)));
                assert!(corners.iter().all(|c| (c[0] - origin[0]).abs() <= 250.0 && (c[2] - origin[2]).abs() <= 250.0));
            }
        }
    }

    #[test]
    fn the_sea_floor_is_the_originals() {
        use sea_floor::{height, island_depth, triangles};
        // The note's worked example: an island at tile (0, 0) and one at
        // (0, 8), neither saying how deep; the points of tile (0, 8).
        let islands = [(0, 0, -6.0), (0, 8, -6.0)];
        let rows = [
            [-32.4778, -24.2210, -20.3684, -21.7511, -27.8517],
            [-24.2210, -14.9680, -10.9631, -13.7257, -20.9692],
            [-20.3684, -10.9631, -6.0000, -10.2244, -17.6177],
            [-21.7511, -13.7257, -10.2244, -12.4835, -18.4993],
            [-27.8517, -20.9692, -17.6177, -18.4993, -23.2256],
        ];
        for (row, heights) in rows.iter().enumerate() {
            for (col, expected) in heights.iter().enumerate() {
                let got = height(&islands, -2 + col as i32, 30 + row as i32);
                assert!((got - expected).abs() < 2e-3, "point ({col}, {row}): {got} for {expected}");
            }
        }
        // The open sea, far from any island: grid (32, 120) of tile (8, 30).
        assert!((height(&islands, 32, 120) + 303.75).abs() < 1e-3);
        assert!((height(&[], 32, 120) + 303.75).abs() < 1e-3);
        // A tile's floor: 32 triangles from corner to corner of the tile,
        // meeting the next tile's along the edge.
        let floor = triangles(&islands, 0, 8);
        assert_eq!(floor.len(), 96);
        assert_eq!(floor[0], [-500.0, f64::from(height(&islands, -2, 30)), 7500.0]);
        // Every triangle faces up.
        for t in floor.chunks(3) {
            let (u, v) = ([0, 1, 2].map(|i| t[1][i] - t[0][i]), [0, 1, 2].map(|i| t[2][i] - t[0][i]));
            assert!(u[2] * v[0] - u[0] * v[2] > 0.0, "{t:?}");
        }
        assert!(floor.iter().all(|c| (-500.0..=500.0).contains(&c[0]) && (7500.0..=8500.0).contains(&c[2])));
        let east = triangles(&islands, 1, 8);
        let edge = |floor: &[[f64; 3]], x: f64| {
            let mut ys: Vec<(i64, i64)> = floor.iter().filter(|c| c[0] == x).map(|c| (c[2] as i64, (c[1] * 1e6) as i64)).collect();
            ys.sort_unstable();
            ys.dedup();
            ys
        };
        assert_eq!(edge(&floor, 500.0), edge(&east, 500.0));
        // What a tile's file says.
        assert_eq!(island_depth("<definition is_island=\"true\" sea_floor_height=\"-80\"><meshes/></definition>"), Some(-80.0));
        assert_eq!(island_depth("<definition is_island=\"true\"/>"), Some(-6.0));
        assert_eq!(island_depth("<definition/>"), None);
    }

    /// A mesh file of one sub-mesh.
    fn phys(vertices: &[[f32; 3]], indices: &[u32]) -> Vec<u8> {
        let mut d = b"phys".to_vec();
        d.extend([2, 0, 1, 0]);
        d.extend((vertices.len() as u16).to_le_bytes());
        d.extend(vertices.iter().flatten().flat_map(|v| v.to_le_bytes()));
        d.extend((indices.len() as u16).to_le_bytes());
        d.extend(indices.iter().flat_map(|v| v.to_le_bytes()));
        d
    }

    #[test]
    fn a_mesh_file_gives_its_triangles() {
        let a = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [5.0, 1.0, 5.0], [6.0, 1.0, 5.0], [5.0, 1.0, 6.0]];
        // Two triangles, each with its second and third corner swapped; a
        // vertex left over and the index list count for nothing.
        let mut seven = a.to_vec();
        seven.push([9.0; 3]);
        let corners = phys_triangles(&phys(&seven, &[0, 1, 2])).unwrap();
        assert_eq!(corners, [a[0], a[2], a[1], a[3], a[5], a[4]]);
        // Two sub-meshes are read one after the other.
        let mut two = phys(&a[..3], &[]);
        two[6] = 2;
        two.extend(&phys(&a[3..], &[7])[8..]);
        assert_eq!(phys_triangles(&two).unwrap(), corners);
        // Sub-mesh by sub-mesh: the original's one object each.
        assert_eq!(phys_sub_meshes(&two).unwrap(), [corners[..3].to_vec(), corners[3..].to_vec()]);
        assert_eq!(phys_triangles(b"mesh....").unwrap_err(), "the file is not a collision mesh");
        assert_eq!(phys_triangles(&two[..two.len() - 3]).unwrap_err(), "the mesh file ends early");
    }

    #[test]
    fn a_tile_lists_its_meshes_and_where_they_stand() {
        let text = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<definition is_island=\"true\">\n\t<meshes>\
            <mesh id=\"island_mesh\" file_name=\"meshes/island_12.mesh\"><transform 31=\"-6.5\"/></mesh></meshes>\n\
            <physics_objects><physics_object id=\"o\" file_name=\"meshes/crate.phys\"/></physics_objects>\
            <physics_meshes>\n\t\t<physics_mesh id=\"physics_mesh0\" file_name=\"meshes/island_12_phys.phys\">\n\
            \t\t\t<transform 31=\"-6.485474\"/>\n\t\t</physics_mesh>\
            <physics_mesh id=\"tree\" seasonal_flags=\"2\" file_name=\"meshes/xmas.phys\"><transform 30=\"1\"/></physics_mesh>\
            <physics_mesh id=\"shed\" parent_id=\"door\" file_name=\"meshes/shed.phys\">\
            <transform 00=\"0\" 02=\"-1\" 20=\"1\" 22=\"0\" 30=\"-32.5\" 31=\"3.25\" 32=\"2\"/></physics_mesh>\
            <physics_mesh id=\"sign\" parent_id=\"buy\" file_name=\"meshes/for_sale_sign_phys.phys\"><transform 30=\"4\"/></physics_mesh>            </physics_meshes><interactables><interactable id=\"buy\" label=\"use\" interact_type=\"3\"/></interactables></definition>";
        // The "for sale" sign is gone: the property is taken as bought.
        let meshes = tile_meshes(text).unwrap();
        assert!(!meshes.iter().any(|m| m.file.contains("for_sale")));
        let files: Vec<&str> = meshes.iter().map(|m| m.file.as_str()).collect();
        assert_eq!(files, ["meshes/crate.phys", "meshes/island_12_phys.phys", "meshes/shed.phys"]);
        assert_eq!(meshes[0].transform, IDENTITY);
        assert_eq!(meshes.iter().map(|m| m.key.in_meshes).collect::<Vec<_>>(), [false, true, true]);
        assert_eq!(meshes[1].transform[12..15], [0.0, -6.485474, 0.0]);
        assert_eq!(meshes[2].transform[..3], [0.0, 0.0, -1.0]);
        assert_eq!(meshes[2].transform[12..15], [-32.5, 3.25, 2.0]);
        assert_eq!(tile_meshes("<vehicle/>").unwrap_err(), "the root element is <vehicle>, not <definition>");
    }

    /// `!flags || (flags & season) != 0` keeps (`sub_140471C30`); the
    /// flags as `_atoi64` reads them.
    #[test]
    fn a_seasonal_object_is_kept_only_in_its_season() {
        assert!(!out_of_season_in(None, 0));
        assert!(!out_of_season_in(Some("0"), 0));
        assert!(!out_of_season_in(Some("x"), 0));
        assert!(out_of_season_in(Some("2"), 0));
        assert!(out_of_season_in(Some("2"), 1));
        assert!(!out_of_season_in(Some("2"), 2));
        assert!(!out_of_season_in(Some(" 3 "), 1));
        assert!(!out_of_season_in(Some("2"), 3));
        // Kept to 32 bits: 2^32 + 2 is 2.
        assert!(!out_of_season_in(Some("4294967298"), 2));
    }

    #[test]
    fn a_tiles_triangles_are_put_in_the_world() {
        let rom = std::env::temp_dir().join(format!("sw-ground-{}", std::process::id()));
        std::fs::create_dir_all(rom.join("data/tiles")).unwrap();
        std::fs::create_dir_all(rom.join("meshes")).unwrap();
        std::fs::write(rom.join("meshes/floor.phys"), phys(&[[0.0, 0.0, 0.0], [0.0, 0.0, 2.0], [2.0, 0.0, 0.0]], &[])).unwrap();
        // The mesh turned a quarter about the vertical (x to -z, z to x)
        // and moved; a mesh that is not there.
        std::fs::write(
            rom.join("data/tiles/t.xml"),
            "<definition><physics_meshes><physics_mesh file_name=\"meshes/floor.phys\">\
             <transform 00=\"0\" 02=\"-1\" 20=\"1\" 22=\"0\" 30=\"10\" 31=\"5\" 32=\"-20\"/></physics_mesh>\
             <physics_mesh file_name=\"meshes/gone.phys\"/></physics_meshes></definition>",
        )
        .unwrap();
        let (triangles, unread) = tile_triangles(&rom, "data/tiles/t.xml", 2, -1).unwrap();
        assert_eq!(triangles, [[2010.0, 5.0, -1020.0], [2010.0, 5.0, -1022.0], [2012.0, 5.0, -1020.0]]);
        assert_eq!(unread.len(), 1);
        assert!(unread[0].starts_with("meshes/gone.phys: "), "{unread:?}");
        assert!(tile_triangles(&rom, "../t.xml", 0, 0).unwrap_err().ends_with("is not the name of a tile file"));
        assert!(tile_triangles(&rom, "data/tiles/none.xml", 0, 0).is_err());
        std::fs::remove_dir_all(&rom).unwrap();
    }
}
