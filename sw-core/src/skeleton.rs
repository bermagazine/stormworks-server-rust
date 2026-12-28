//! A character's skeleton, its animations and the hit boxes of its bones
//! (`reference/notes/read_characters_objects.md` 7).
//!
//! The host loads `meshes/survivor_male.anim` or `survivor_female.anim`
//! (by the first byte of the character's looks, `sub_1403E44C0`) into the
//! entity's skeleton (`+3696`, `sub_1401B4FF0` -> `sub_1401B4790` reads
//! the file, `sub_1401B50D0` builds it). Only the bones, the animations
//! and the hit boxes are kept here: the meshes and the named poses are
//! read past. Without the file (a `rom` without the meshes) the skeleton
//! has no bones, and the character no hit boxes, as in the original.
//!
//! Matrices are 4 x 4, column by column (translation in 12..14), as the
//! game keeps them: `f32` for the skeleton (`sub_1400CB600` multiplies
//! them), `f64` for the world (`sub_1400CD240`).

/// A matrix of the skeleton, by columns.
pub type Mat = [f32; 16];
/// A matrix of the world, by columns.
pub type Mat64 = [f64; 16];

pub const IDENTITY: Mat = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
pub const IDENTITY64: Mat64 = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// A bone's hit box (a record of the file's last list, 140 bytes): a
/// capsule about the box's Y axis at `offset` from the bone (`bone+176`,
/// doubles), radius `+304`, height `+308`; the rest is for the ragdoll
/// (`+312..+388`).
#[derive(Debug, Clone, PartialEq)]
pub struct HitBox {
    pub offset: Mat64,
    pub radius: f32,
    pub height: f32,
    pub joint: [[f32; 9]; 2],
    pub limits: [f32; 2],
}

#[derive(Debug, Clone, PartialEq)]
pub struct Bone {
    pub name: String,
    /// The bone's own place under its parent (`bone+16`).
    pub local: Mat,
    /// `bone+144`: its parent's index (-1 for the root).
    pub parent: u32,
    /// `bone+152`: the bones under it.
    pub children: Vec<u32>,
    /// `bone+168` set: the bone has a hit box.
    pub hitbox: Option<HitBox>,
}

/// One bone's keys of an animation: places (`u16` time, 3 floats) and
/// turns (`u16` time, a quaternion x, y, z, w).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Channel {
    pub bone: u32,
    pub places: Vec<(u16, [f32; 3])>,
    pub turns: Vec<(u16, [f32; 4])>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Animation {
    pub name: String,
    pub channels: Vec<Channel>,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Skeleton {
    pub bones: Vec<Bone>,
    pub animations: Vec<Animation>,
}

/// The original's stream reader (`+8` the place, `+16` what is left): a
/// value that does not fit is not read.
struct Reader<'a> {
    data: &'a [u8],
    at: usize,
}

impl Reader<'_> {
    fn take(&mut self, n: usize) -> Option<&[u8]> {
        let s = self.data.get(self.at..self.at + n)?;
        self.at += n;
        Some(s)
    }
    fn u16(&mut self) -> Option<u16> {
        self.take(2).map(|b| u16::from_le_bytes([b[0], b[1]]))
    }
    fn u32(&mut self) -> Option<u32> {
        self.take(4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    fn f32s<const N: usize>(&mut self) -> Option<[f32; N]> {
        let b = self.take(4 * N)?;
        Some(std::array::from_fn(|i| f32::from_le_bytes([b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]])))
    }
    /// `sub_1400DA960`: a `u16` length, then that many bytes when the
    /// length is 1..=0x2000.
    fn string(&mut self) -> Option<String> {
        let n = self.u16()?;
        if n.wrapping_sub(1) > 0x1FFF {
            return Some(String::new());
        }
        Some(String::from_utf8_lossy(self.take(usize::from(n))?).into_owned())
    }
    /// A list's count (`u32`, at most 0x8000 read).
    fn count(&mut self) -> Option<usize> {
        let n = self.u32()?;
        (n <= 0x8000).then_some(n as usize)
    }
    /// `sub_1400DAEE0`: a `u32` length and the bytes.
    fn blob(&mut self) -> Option<()> {
        let n = self.u32()? as usize;
        self.take(n).map(|_| ())
    }
}

/// A 3 x 3 (by columns) and a translation as a matrix.
pub(crate) fn columns(rot: [f32; 9], at: [f32; 3]) -> Mat {
    [rot[0], rot[1], rot[2], 0.0, rot[3], rot[4], rot[5], 0.0, rot[6], rot[7], rot[8], 0.0, at[0], at[1], at[2], 1.0]
}

impl Skeleton {
    /// Reads an `.anim` file (`sub_1401B4790`, `sub_1401B50D0`). `None`
    /// when it is cut short.
    pub fn parse(data: &[u8]) -> Option<Skeleton> {
        let mut r = Reader { data, at: 0 };
        // Four bytes ("anim") and a version.
        r.take(8)?;
        // Meshes (`sub_140714190`): two words, a name, vertices, indices.
        for _ in 0..r.count()? {
            r.u32()?;
            r.u32()?;
            r.string()?;
            r.blob()?;
            r.blob()?;
        }
        // Bones (`sub_14074FA70`, 88 bytes each).
        let mut bones = Vec::new();
        for _ in 0..r.count()? {
            let name = r.string()?;
            let rot = r.f32s::<9>()?;
            let at = r.f32s::<3>()?;
            let parent = r.u32()?;
            let mut children = Vec::new();
            for _ in 0..r.count()? {
                children.push(r.u32()?);
            }
            bones.push(Bone { name, local: columns(rot, at), parent, children, hitbox: None });
        }
        // Named poses (`sub_140713900`): read past.
        for _ in 0..r.count()? {
            r.string()?;
            for _ in 0..r.count()? {
                r.f32s::<12>()?;
            }
        }
        // Animations (`sub_140714000`): each channel lands at the slot of
        // its bone (`sub_1401B50D0`: `channels[bone] = ...`).
        let mut animations = Vec::new();
        for _ in 0..r.count()? {
            let name = r.string()?;
            let n = r.count()?;
            let mut channels = vec![Channel::default(); n];
            for _ in 0..n {
                let bone = r.u32()?;
                let mut places = Vec::new();
                for _ in 0..r.count()? {
                    let t = r.u16()?;
                    places.push((t, r.f32s::<3>()?));
                }
                let mut turns = Vec::new();
                for _ in 0..r.count()? {
                    let t = r.u16()?;
                    turns.push((t, r.f32s::<4>()?));
                }
                if let Some(c) = channels.get_mut(bone as usize) {
                    *c = Channel { bone, places, turns };
                }
            }
            animations.push(Animation { name, channels });
        }
        // Hit boxes (`sub_1401B4530`, 140 bytes); each bone takes the last
        // record of its index.
        let mut boxes = Vec::new();
        for _ in 0..r.count()? {
            let bone = r.u32()?;
            let rot = r.f32s::<9>()?;
            let at = r.f32s::<3>()?;
            let [radius, height] = r.f32s::<2>()?;
            let a = r.f32s::<9>()?;
            let b = r.f32s::<9>()?;
            let limits = [f32::from_bits(r.u32()?), f32::from_bits(r.u32()?)];
            let offset = columns(rot, at).map(f64::from);
            boxes.push((bone, HitBox { offset, radius, height, joint: [a, b], limits }));
        }
        for (i, bone) in bones.iter_mut().enumerate() {
            for (b, hitbox) in &boxes {
                if *b as usize == i {
                    bone.hitbox = Some(hitbox.clone());
                }
            }
        }
        Some(Skeleton { bones, animations })
    }

    /// The index of a bone by its name (`sub_1401B60A0` / `sub_1401B6180`;
    /// 0 when there is none).
    pub fn bone(&self, name: &str) -> u32 {
        self.bones.iter().position(|b| b.name == name).unwrap_or(0) as u32
    }

    /// Each bone's place under its parent for two animations blended
    /// (`sub_1401B6690`): `prev` at `t_prev`, `next` at `t_next`, `blend`
    /// of the way to `next`.
    pub fn locals(&self, prev: u32, next: u32, blend: f32, t_prev: u16, t_next: u16) -> Vec<Mat> {
        let mut out: Vec<Mat> = self.bones.iter().map(|b| b.local).collect();
        let (Some(a), Some(b)) = (self.animations.get(prev as usize), self.animations.get(next as usize)) else { return out };
        if a.channels.len() != b.channels.len() {
            return out;
        }
        for (ca, cb) in a.channels.iter().zip(&b.channels) {
            let ma = sample(ca, t_prev);
            let mb = sample(cb, t_next);
            let m = if blend >= 0.999_000_01 || prev == next {
                mb
            } else {
                let q = slerp(quaternion(&ma), quaternion(&mb), blend);
                let r = rotation(q);
                let t = [0, 1, 2].map(|i| (mb[12 + i] - ma[12 + i]) * blend + ma[12 + i]);
                columns(r, t)
            };
            if let Some(local) = out.get_mut(ca.bone as usize) {
                *local = mul(local, &m);
            }
        }
        out
    }

    /// Each bone in the skeleton's frame (`sub_1401B6BE0` from bone 0 and
    /// the identity): its parent's times its own; a bone the walk from 0
    /// does not reach stays the identity.
    pub fn globals(&self, locals: &[Mat]) -> Vec<Mat> {
        let mut out = vec![IDENTITY; self.bones.len()];
        if !self.bones.is_empty() {
            self.walk(0, locals, &IDENTITY, &mut out, 0);
        }
        out
    }

    fn walk(&self, i: u32, locals: &[Mat], parent: &Mat, out: &mut [Mat], depth: usize) {
        let (Some(local), Some(bone)) = (locals.get(i as usize), self.bones.get(i as usize)) else { return };
        if depth > self.bones.len() {
            return;
        }
        let g = mul(parent, local);
        out[i as usize] = g;
        for &c in &bone.children {
            self.walk(c, locals, &g, out, depth + 1);
        }
    }
}

/// `a * b` by columns (`sub_1400CB600(out, a, b)`), in its order of
/// sums.
pub fn mul(a: &Mat, b: &Mat) -> Mat {
    std::array::from_fn(|k| {
        let (i, j) = (k / 4, k % 4);
        ((a[j] * b[4 * i] + a[4 + j] * b[4 * i + 1]) + a[8 + j] * b[4 * i + 2]) + a[12 + j] * b[4 * i + 3]
    })
}

/// The same in doubles (`sub_1400CD240`).
pub fn mul64(a: &Mat64, b: &Mat64) -> Mat64 {
    std::array::from_fn(|k| {
        let (i, j) = (k / 4, k % 4);
        ((a[j] * b[4 * i] + a[4 + j] * b[4 * i + 1]) + a[8 + j] * b[4 * i + 2]) + a[12 + j] * b[4 * i + 3]
    })
}

/// The inverse of a matrix in doubles (`sub_1400CBE20`: by cofactors, in
/// its order of sums).
pub fn inverse64(a: &Mat64) -> Mat64 {
    let (v2, v3, v4, v5, v6, v7, v8, v9, v10, v11, v12) = (a[11], a[15], a[12], a[5], a[8], a[14], a[13], a[10], a[9], a[6], a[7]);
    let v33 = v9 * v3 - v2 * v7;
    let v34 = v10 * v3 - v8 * v2;
    let v31 = v6 * v3 - v4 * v2;
    let v32 = v6 * v7 - v4 * v9;
    let v36 = v6 * v8 - v4 * v10;
    let v13 = v11 * v3 - v12 * v7;
    let v41 = v11 * v2 - v12 * v9;
    let v37 = v5 * v3 - v12 * v8;
    let v38 = v5 * v2 - v12 * v10;
    let v39 = v5 * v7 - v11 * v8;
    let v40 = v5 * v9 - v11 * v10;
    let v14 = a[4];
    let v35 = v10 * v7 - v8 * v9;
    let v15 = v14 * v3 - v12 * v4;
    let v16 = v14 * v2 - v12 * v6;
    let v42 = v14 * v7 - v11 * v4;
    let v18 = a[3];
    let v43 = v14 * v9 - v11 * v6;
    let v44 = v14 * v8 - v5 * v4;
    let v20 = a[0];
    let v45 = v14 * v10 - v5 * v6;
    let v21 = (v33 * v5 - v34 * v11) + v35 * v12;
    let v22 = (v34 * v14 - v31 * v5) + v36 * v12;
    let v23 = ((v35 * v14 - v32 * v5) + v36 * v11) * -1.0;
    let v25 = a[1];
    let v27 = a[2];
    let v28 = ((v33 * v14 - v31 * v11) + v32 * v12) * -1.0;
    let v29 = 1.0 / (((a[0] * v21 + v25 * v28) + v27 * v22) + v18 * v23);
    [
        v29 * v21,
        ((v33 * v25 - v34 * v27) + v35 * v18) * -1.0 * v29,
        ((v13 * v25 - v37 * v27) + v39 * v18) * v29,
        ((v41 * v25 - v38 * v27) + v40 * v18) * -1.0 * v29,
        v28 * v29,
        ((v33 * v20 - v31 * v27) + v32 * v18) * v29,
        ((v13 * v20 - v15 * v27) + v42 * v18) * -1.0 * v29,
        ((v41 * v20 - v16 * v27) + v18 * v43) * v29,
        v29 * v22,
        ((v34 * v20 - v31 * v25) + v36 * v18) * -1.0 * v29,
        ((v37 * v20 - v15 * v25) + v18 * v44) * v29,
        ((v38 * v20 - v16 * v25) + v18 * v45) * -1.0 * v29,
        v23 * v29,
        ((v35 * v20 - v32 * v25) + v36 * v27) * v29,
        ((v39 * v20 - v42 * v25) + v27 * v44) * -1.0 * v29,
        ((v40 * v20 - v25 * v43) + v27 * v45) * v29,
    ]
}

/// A channel at a time (`sub_1401B4C70`): the turn and the place of the
/// keys around it, interpolated; the turn of the first or last key past
/// either end; no keys: no turn, no place.
pub fn sample(c: &Channel, t: u16) -> Mat {
    let around = |times: &mut dyn Iterator<Item = u16>| -> (Option<usize>, Option<usize>) {
        let (mut before, mut after) = (None, None);
        for (k, time) in times.enumerate() {
            if time > t {
                after = Some(k);
                break;
            }
            before = Some(k);
        }
        (before, after)
    };
    let mut q = [0.0, 0.0, 0.0, 1.0];
    match around(&mut c.turns.iter().map(|k| k.0)) {
        (Some(a), Some(b)) => {
            let (ta, tb) = (c.turns[a].0, c.turns[b].0);
            let f = (i32::from(t) - i32::from(ta)) as f32 / (i32::from(tb) - i32::from(ta)) as f32;
            q = slerp(c.turns[a].1, c.turns[b].1, f);
        }
        (Some(a), None) => q = c.turns[a].1,
        (None, Some(b)) => q = c.turns[b].1,
        (None, None) => {}
    }
    let [x, y, z, w] = q;
    let mut m = IDENTITY;
    let (zy, wy, zx) = (z * y, w * y, z * x);
    let (zzxx, wx, yyxx) = (z * z + x * x, w * x, y * y + x * x);
    let wz_xy = w * z + x * y;
    let xy_wz = x * y - w * z;
    m[0] = 1.0 - ((z * z + y * y) + (z * z + y * y));
    m[1] = wz_xy + wz_xy;
    m[4] = xy_wz + xy_wz;
    m[2] = (zx - wy) + (zx - wy);
    m[8] = (wy + zx) + (wy + zx);
    m[5] = 1.0 - (zzxx + zzxx);
    m[6] = (wx + zy) + (wx + zy);
    m[9] = (zy - wx) + (zy - wx);
    m[10] = 1.0 - (yyxx + yyxx);
    match around(&mut c.places.iter().map(|k| k.0)) {
        (Some(a), Some(b)) => {
            let (ta, tb) = (c.places[a].0, c.places[b].0);
            let f = (i32::from(t) - i32::from(ta)) as f32 / (i32::from(tb) - i32::from(ta)) as f32;
            let (pa, pb) = (c.places[a].1, c.places[b].1);
            for i in 0..3 {
                m[12 + i] = (pb[i] - pa[i]) * f + pa[i];
            }
        }
        (Some(k), None) | (None, Some(k)) => m[12..15].copy_from_slice(&c.places[k].1),
        (None, None) => {}
    }
    m
}

/// `sub_1400CE060`: from `a` to `b` by `t` along the shorter way.
pub fn slerp(a: [f32; 4], b: [f32; 4], t: f32) -> [f32; 4] {
    let mut b = b;
    let mut d = ((b[0] * a[0] + b[1] * a[1]) + b[2] * a[2]) + b[3] * a[3];
    if d < 0.0 {
        d = -d;
        b = b.map(|v| -v);
    }
    let mut s = 1.0 - t;
    let mut u = t;
    if 1.0 - d > 0.000_099_999_997 {
        let o = d.acos();
        let so = o.sin();
        s = (s * o).sin() / so;
        u = (o * t).sin() / so;
    }
    [a[0] * s + u * b[0], u * b[1] + s * a[1], s * a[2] + u * b[2], s * a[3] + u * b[3]]
}

/// A matrix's turn as a quaternion (`sub_140708920`).
pub fn quaternion(m: &Mat) -> [f32; 4] {
    let (m0, m5, m10) = (m[0], m[5], m[10]);
    let x_ = (m0 - m5) - m10;
    let z_ = (m10 - m0) - m5;
    let mut big = (m5 + m0) + m10;
    let w_ = big;
    if x_ > big {
        big = x_;
    }
    let mut which = u8::from(x_ > w_);
    let y_ = (m5 - m0) - m10;
    if y_ > big {
        big = y_;
        which = 2;
    }
    let mut q = [0.0f32; 4];
    if z_ > big {
        let h = (z_ + 1.0).sqrt() * 0.5;
        let k = 0.25 / h;
        q[3] = (m[1] - m[4]) * k;
        q[0] = (m[8] + m[2]) * k;
        q[2] = h;
        q[1] = (m[9] + m[6]) * k;
        return q;
    }
    let h = (big + 1.0).sqrt() * 0.5;
    let k = 0.25 / h;
    match which {
        0 => {
            q[3] = h;
            q[0] = (m[6] - m[9]) * k;
            q[1] = (m[8] - m[2]) * k;
            q[2] = (m[1] - m[4]) * k;
        }
        1 => {
            q[0] = h;
            q[3] = (m[6] - m[9]) * k;
            q[1] = (m[4] + m[1]) * k;
            q[2] = (m[8] + m[2]) * k;
        }
        _ => {
            q[3] = (m[8] - m[2]) * k;
            q[1] = h;
            q[0] = (m[4] + m[1]) * k;
            q[2] = (m[9] + m[6]) * k;
        }
    }
    q
}

/// A quaternion's turn, 3 x 3 by columns (`sub_1400CDC70`).
pub fn rotation(q: [f32; 4]) -> [f32; 9] {
    let [x, y, z, w] = q;
    let (wy, zy, yy, wz, xx, zx, yx, wx) = (w * y, z * y, y * y, w * z, x * x, z * x, y * x, w * x);
    [
        1.0 - ((z * z + yy) + (z * z + yy)),
        (wz + yx) + (wz + yx),
        (zx - wy) + (zx - wy),
        (yx - wz) + (yx - wz),
        1.0 - ((z * z + xx) + (z * z + xx)),
        (wx + zy) + (wx + zy),
        (wy + zx) + (wy + zx),
        (zy - wx) + (zy - wx),
        1.0 - ((yy + xx) + (yy + xx)),
    ]
}

/// The skeleton's frame in the world for a character standing (the last
/// branch of `sub_1403E3910(entity, m, 1, 1)` for a character no client
/// of this peer moves): turned about Y by `yaw`, at the entity less 0.06
/// m in height.
pub fn root(position: [f64; 3], yaw: f32) -> Mat64 {
    let (c, s) = (yaw.cos(), yaw.sin());
    let mut m = IDENTITY64;
    m[0] = f64::from(c);
    m[2] = f64::from(-s);
    m[8] = f64::from(s);
    m[10] = f64::from(c);
    m[12] = position[0] + f64::from(s * 0.0 + (c * 0.0 + -0.0));
    m[13] = position[1] + f64::from(-0.06f32);
    m[14] = position[2] + f64::from((-s * 0.0 + -0.0) + c * 0.0);
    m
}

/// `sub_1400C83C0`: the turn from `a` to `b` (unit vectors of the plane):
/// `acos` of their dot, negative when turning `a` back by it comes at
/// least as near `b` as turning it forward.
pub fn angle(a: [f32; 2], b: [f32; 2]) -> f32 {
    let t = (a[0] * b[0] + a[1] * b[1]).clamp(-1.0, 1.0).acos();
    let turn = |p: f32| {
        let (c, s) = (p.cos(), p.sin());
        let r = [a[0] * c - a[1] * s, a[0] * s + a[1] * c];
        (b[0] - r[0]).abs() + (b[1] - r[1]).abs()
    };
    if turn(-t) <= turn(t) {
        -t
    } else {
        t
    }
}

/// `sub_1400C8770`: unit length, or (1, 0, 0) for nothing.
pub fn normalized(v: [f32; 3]) -> [f32; 3] {
    let l = ((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]).sqrt();
    if l <= 0.0 {
        return [1.0, 0.0, 0.0];
    }
    [v[0] / l, v[1] / l, v[2] / l]
}

fn flat(x: f32, z: f32) -> [f32; 2] {
    let l = (z * z + x * x).sqrt();
    if l <= 0.0 {
        [1.0, 0.0]
    } else {
        [x / l, z / l]
    }
}

/// The yaw of a facing (`sub_1403E6DD0`): of the way opposite it, from
/// (0, -1) in the plane.
pub fn yaw_of(facing: [f32; 3]) -> f32 {
    let mut d = facing.map(|v| -v);
    if (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2] > 0.000_009_999_999_7 {
        d = normalized(d);
    }
    angle(flat(d[0], d[2]), [0.0, -1.0])
}

/// Both outputs of `sub_1403E6DD0`: the yaw as [`yaw_of`], and the pitch
/// of the way opposite the facing, `-(acos(clamp(d.y, -1, 1)) - pi/2)`.
pub fn yaw_pitch_of(facing: [f32; 3]) -> (f32, f32) {
    let mut d = facing.map(|v| -v);
    if (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2] > 0.000_009_999_999_7 {
        d = normalized(d);
    }
    let y = (d[0] * 0.0 + d[1]) + d[2] * 0.0;
    let y = if y > -1.0 { y.min(1.0) } else { -1.0 };
    (yaw_of(facing), -(y.acos() - 1.570_796_4))
}

/// The entity tick's turn of the facing toward where the character looks
/// (`sub_1403E6FA0`, before `0x1403E7F6F`), for a character on its feet
/// (not seated nor on a ladder), no walk asked of it: the look is
/// `RotY(yaw) RotX(pitch)` (`sub_1403EB540` with `+9072`, `+9076`), and
/// the facing is turned back to within `lag` (`+9264`, 1 rad) of the way
/// the look points in the plane. Then it is made unit long, flat and 0.5
/// long when out of the water (`+1548` 0).
pub fn turn_facing(facing: [f32; 3], look: [f32; 2], lag: f32, dry: bool) -> [f32; 3] {
    let mut f = facing;
    let (sy, cy, sp, cp) = (look[0].sin(), look[0].cos(), look[1].sin(), look[1].cos());
    let l = [sy * cp, -sp, cy * cp];
    let fwd = flat(l[0], l[2]);
    let own = flat(f[0], f[2]);
    let mut k = angle([-fwd[0], -fwd[1]], own);
    while k >= std::f32::consts::PI {
        k += -6.283_185_5;
    }
    while k < -std::f32::consts::PI {
        k += 6.283_185_5;
    }
    let theta = if -lag > k {
        Some(k + lag)
    } else if k > lag {
        Some(k - lag)
    } else {
        None
    };
    if let Some(t) = theta {
        let (c, s) = (t.cos(), t.sin());
        let (x, y, z) = (f[0], f[1], f[2]);
        f = [(x * c + y * 0.0) + s * z, (x * 0.0 + y) + z * 0.0, (y * 0.0 - s * x) + z * c];
    }
    if (f[1] * f[1] + f[0] * f[0]) + f[2] * f[2] < 0.000_099_999_997 {
        f = [0.0, 1.0, 0.0];
    }
    let n = normalized(f);
    let (scale, y) = if dry { (0.5, 0.0) } else { (1.0, n[1]) };
    [scale * n[0], scale * y, scale * n[2]]
}

/// The clips of the animation controller (`entity+656`,
/// `sub_1401B7020`), each at its slot (the controller's offset), with its
/// animation's name and pace (`+4`, times 100 a tick).
pub const CLIPS: [(u16, &str, f32); 45] = [
    (112, "ground_idle", 3.0),
    (120, "ground_walk", 8.0),
    (128, "ground_jog", 18.0),
    (136, "ground_run", f32::NAN),
    (160, "ladder_move", 18.0),
    (240, "falling", 1.0),
    (248, "falling_jump", 3.0),
    (256, "jump", 30.0),
    (264, "jump_landing_idle", 30.0),
    (272, "jump_landing_jog", 30.0),
    (280, "climb_onto_surface", 6.6),
    (144, "crouch_idle", 3.0),
    (152, "crouch_move", 18.0),
    (296, "swimming_idle", 8.0),
    (312, "swimming_underwater", 10.0),
    (304, "swimming_surface", 10.0),
    (320, "carried", 1.0),
    (168, "seated_idle", 3.0),
    (176, "seated_idle_driver", 3.0),
    (184, "seated_standing", 3.0),
    (192, "seated_lying", 3.0),
    (200, "seated_hanging", 3.0),
    (208, "sitting_driver_wheel", 3.0),
    (216, "seated_standing_handle", 3.0),
    (224, "seated_space_pack", 3.0),
    (232, "seated_motorbike", 3.0),
    (288, "salute_idle", 5.5),
    (328, "carrying_mask", 1.0),
    (104, "take_on_me", 15.0),
    (40, "emote_wave_big", 4.0),
    (24, "emote_crash", 3.5),
    (32, "emote_wave", 6.0),
    (48, "emote_point", 6.0),
    (56, "emote_yes", 8.0),
    (64, "emote_no", 5.5),
    (72, "emote_facepalm", 4.5),
    (80, "emote_salute", 5.5),
    (88, "emote_point_aggressive", 6.0),
    (96, "take_on_me", 15.0),
    (336, "idle_emote_crossed_arms", 2.0),
    (344, "idle_emote_crossed_arms_anx1", 2.0),
    (352, "idle_emote_crossed_arms_anx2", 2.0),
    (360, "idle_emote_anx_scratch_head", 2.0),
    (368, "idle_emote_anx_arm", 3.0),
    (0, "", 0.0),
];

/// `entity+2168` as the constructor sets it (1.7): the run clip's pace is
/// 18 times it.
pub const RUN_FACTOR: f32 = 1.7;

/// A clip (48 bytes): the animation it plays, its pace, where it is, what
/// follows it and where it ends.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Clip {
    pub slot: u16,
    pub animation: u32,
    pub pace: f32,
    pub time: u16,
    pub next: Option<usize>,
    pub end: u16,
}

/// The animation controller of a character's entity (`entity+656`), as
/// far as the host's copy of a remote player goes: the client's event 12
/// says what state its character is in; the host picks the clips and
/// plays them.
#[derive(Debug, Clone, PartialEq)]
pub struct Animator {
    pub clips: Vec<Clip>,
    /// `+440` playing, `+448` blended toward, `+456` played once over
    /// them, `+464` the carrying mask.
    pub current: Option<usize>,
    pub target: Option<usize>,
    pub once: Option<usize>,
    pub mask: Option<usize>,
    /// The blend (`c_math_blend_value<float>` at `+376`): `+392` toward,
    /// `+396` now (the pose's blend, `entity+1052`), `+400` the tick count,
    /// `+404` over how many ticks, `+408` from, `+412` by.
    pub blend_to: f32,
    pub blend: f32,
    pub blend_tick: f32,
    pub blend_ticks: f32,
    pub blend_from: f32,
    pub blend_by: f32,
    /// `+432` (`entity+1088`): the pace's sign and size, eased toward 1.
    pub speed: f32,
    /// `+472` how it moves (`entity+1128`), `+476` its state (`+1132`),
    /// `+484` crouched (`+1140`), `+485` under water (`+1141`), `+486`
    /// the clips are bound.
    pub moving: u32,
    pub state: u32,
    pub crouched: bool,
    pub under: bool,
    pub bound: bool,
    /// `entity+1085` (on the ground) as event 12 sets it.
    pub grounded: bool,
}

impl Default for Animator {
    /// The constructor's (`sub_1403E1700`): state 4, nothing bound.
    fn default() -> Animator {
        Animator {
            clips: Vec::new(),
            current: None,
            target: None,
            once: None,
            mask: None,
            blend_to: 0.0,
            blend: 0.0,
            blend_tick: 0.0,
            blend_ticks: 15.0,
            blend_from: 0.0,
            blend_by: 0.0,
            speed: 0.0,
            moving: 0,
            state: 4,
            crouched: false,
            under: false,
            bound: false,
            grounded: false,
        }
    }
}

impl Animator {
    fn slot(&self, slot: u16) -> Option<usize> {
        self.clips.iter().position(|c| c.slot == slot)
    }

    fn animation_of(&self, clip: Option<usize>) -> Option<u32> {
        clip.and_then(|c| self.clips.get(c)).map(|c| c.animation)
    }

    /// `sub_1401B7020`: the clips made and bound to the skeleton's
    /// animations by name, letters compared as lower case (0 for a name
    /// not found); the salute runs into its idle (ending at 34000), the
    /// first `take_on_me` into the second; nothing playing; then a clip
    /// is picked.
    pub fn bind(&mut self, skeleton: &Skeleton, run_factor: f32) {
        self.clips.clear();
        for &(slot, name, pace) in CLIPS.iter().filter(|c| !c.1.is_empty()) {
            let pace = if slot == 136 { run_factor * 18.0 } else { pace };
            let animation = skeleton.animations.iter().position(|a| a.name.to_ascii_lowercase() == name.to_ascii_lowercase()).unwrap_or(0) as u32;
            self.clips.push(Clip { slot, animation, pace, time: 0, next: None, end: 0xFFFF });
        }
        let (salute, idle) = (self.slot(80), self.slot(288));
        if let Some(s) = salute {
            self.clips[s].next = idle;
            self.clips[s].end = 34000;
        }
        let (first, second) = (self.slot(96), self.slot(104));
        if let Some(f) = first {
            self.clips[f].next = second;
        }
        self.current = None;
        self.target = None;
        self.once = None;
        self.mask = None;
        self.bound = true;
        self.pick();
    }

    /// `sub_1401BA6B0`: the clip of the state; its time back to 0; a new
    /// one to blend toward restarts the blend.
    pub fn pick(&mut self) {
        let slot = if !self.bound {
            None
        } else {
            match self.state {
                0 => Some(168),
                1 => Some(176),
                2 => Some(240),
                3 => Some(248),
                4 if self.crouched => Some(if self.moving != 0 { 152 } else { 144 }),
                4 => [112, 120, 128, 136].get(self.moving as usize).copied(),
                5 => Some(160),
                6 if self.under => Some(312),
                6 => Some(if self.moving as i32 >= 2 { 304 } else { 296 }),
                7 => Some(320),
                8 => Some(104),
                9..=15 => Some([184, 192, 200, 208, 216, 224, 232][self.state as usize - 9]),
                _ => None,
            }
        };
        let clip = slot.and_then(|s| self.slot(s));
        if let Some(c) = clip {
            self.clips[c].time = 0;
        }
        if self.target != clip {
            self.target = clip;
            self.restart_blend();
        }
    }

    fn restart_blend(&mut self) {
        self.blend = 0.0;
        self.blend_tick = 0.0;
        self.blend_to = 1.0;
        self.blend_from = 0.0;
        self.blend_by = 1.0;
    }

    /// `sub_1401BA640`: a clip played once over the others; one that is
    /// none of the jump's and the climb's puts the idle under it.
    pub fn play_once(&mut self, clip: Option<usize>) {
        let Some(c) = clip else {
            self.once = None;
            return;
        };
        let a = self.clips[c].animation;
        let special = [256, 264, 272, 280].iter().any(|&s| self.slot(s).map(|k| self.clips[k].animation) == Some(a));
        if !special {
            let idle = self.slot(112);
            self.current = idle;
            self.target = idle;
        }
        self.once = Some(c);
        self.clips[c].time = 0;
    }

    /// Event 12 on the host's copy (case 0xC of `sub_1406A2AD0`), in its
    /// order: how it moves (`sub_1401BA460`), its state (`sub_1401BA4C0`:
    /// from 3 to 4 the landing is played once), the carrying mask
    /// (`sub_1401BA200`), crouched (`sub_1401BA480`), under water
    /// (`sub_1401BA4A0`), on the ground.
    pub fn hear(&mut self, state: u16, moving: u16, crouched: bool, under: bool, grounded: bool, carrying: bool) {
        let moving = u32::from(moving);
        if self.moving != moving {
            self.moving = moving;
            self.pick();
        }
        let state = u32::from(state);
        if self.state != state {
            if state == 4 && self.state == 3 {
                let landing = if self.moving != 0 { self.slot(272) } else { self.slot(264) };
                if self.bound {
                    self.play_once(landing);
                }
            }
            self.state = state;
            self.pick();
        }
        self.mask = if carrying { self.slot(328) } else { None };
        if self.crouched != crouched {
            self.crouched = crouched;
            self.pick();
        }
        if self.under != under {
            self.under = under;
            self.pick();
        }
        self.grounded = grounded;
    }

    /// `sub_1406EB740` for the linear blend (types 0, 0): `by` over
    /// `ticks`, counted from the second tick.
    fn blend_tick(&mut self) {
        if self.blend_by.abs() <= 0.001 || self.blend_ticks < self.blend_tick {
            let to = self.blend_to;
            self.blend = to;
            self.blend_from = to;
            self.blend_by = to - to;
            self.blend_tick = 0.0;
        } else {
            if self.blend_tick != 0.0 {
                self.blend = (self.blend_tick * self.blend_by) / self.blend_ticks + self.blend_from;
            }
            self.blend_tick += 1.0;
        }
    }

    /// The controller's tick (`sub_1401BA220`), `velocity` the standing
    /// capsule's: the blend lasts a tick out of a jump, else 15; at its
    /// end the clip blended toward is the one playing; a clip played once
    /// runs at its pace until it wraps or passes its end (then what
    /// follows it, if anything); else the playing clip runs at its pace
    /// times the speed (at least 0.1 either way), and swimming on the
    /// surface times the speed squared over 5 (0.2..1).
    pub fn tick(&mut self, velocity: [f32; 3]) {
        let playing = self.animation_of(self.once.or(self.current)).unwrap_or(0);
        let jump = self.animation_of(self.slot(256));
        self.blend_ticks = if self.bound && jump == Some(playing) { 1.0 } else { 15.0 };
        self.blend_tick();
        if self.blend == 1.0 {
            self.current = self.target;
        }
        if let Some(o) = self.once {
            let before = self.clips[o].time;
            let step = (self.clips[o].pace * 100.0) as i32;
            self.clips[o].time = (i32::from(before) + step) as u16;
            let now = self.clips[o].time;
            let next = self.clips[o].next;
            let ended = now > self.clips[o].end || (next.is_some() && now < before);
            if now < before || ended {
                if let Some(n) = next {
                    if ended {
                        self.current = Some(n);
                        self.target = Some(n);
                        self.once = None;
                        return;
                    }
                    self.clips[n].time = 0;
                    if self.target != Some(n) {
                        self.restart_blend();
                        self.target = Some(n);
                    }
                }
                self.once = None;
            }
        } else if let Some(c) = self.current {
            let mut scale = 1.0;
            if self.state == 6 && self.under {
                let v = ((velocity[0] * velocity[0] + velocity[1] * velocity[1]) + velocity[2] * velocity[2]) / 5.0;
                scale = if v > 0.2 { v.min(1.0) } else { 0.2 };
            }
            let mut speed = self.speed;
            if speed > -0.1 && speed < 0.1 {
                speed = if speed <= 0.0 { -0.1 } else { 0.1 };
            }
            let step = (((self.clips[c].pace * 100.0) * scale) * speed) as i32;
            self.clips[c].time = (i32::from(self.clips[c].time) + step) as u16;
        }
    }

    /// What the pose is made of (`sub_1403EBC50` before `sub_1401B6690`):
    /// the two animations (the one played once for both, or the one
    /// playing and the one blended toward, 0 for none), their times
    /// (`sub_1401BA580`, `sub_1401BA5E0`; state 5 times by the ladder's
    /// place, not kept here) and the blend.
    pub fn pose(&self) -> (u32, u32, f32, u16, u16) {
        let time = |c: Option<usize>| c.map_or(0, |c| self.clips[c].time);
        let (prev, next) = match self.once {
            Some(o) => (self.clips[o].animation, self.clips[o].animation),
            None => match (self.target, self.current) {
                (Some(t), Some(c)) => (self.clips[c].animation, self.clips[t].animation),
                (Some(t), None) => (0, self.clips[t].animation),
                (None, Some(c)) => (self.clips[c].animation, self.clips[c].animation),
                (None, None) => (0, 0),
            },
        };
        let t_prev = time(self.once.or(self.current));
        let t_next = time(self.once.or(self.target));
        (prev, next, self.blend, t_prev, t_next)
    }
}

/// Where each bone's hit box is in the world (`sub_1403EE2A0`,
/// `sub_1403EBC50`): the skeleton's frame times the bone's, times the
/// box's offset; with its radius (at least 0.125, `sub_14077D2C0`) and
/// height. By bone.
pub fn hitboxes(skeleton: &Skeleton, animator: &Animator, root: &Mat64) -> Vec<(usize, Mat64, f32, f32)> {
    let (prev, next, blend, t_prev, t_next) = animator.pose();
    let locals = skeleton.locals(prev, next, blend, t_prev, t_next);
    let globals = skeleton.globals(&locals);
    skeleton
        .bones
        .iter()
        .enumerate()
        .filter_map(|(i, b)| {
            let h = b.hitbox.as_ref()?;
            let g = globals[i].map(f64::from);
            let m = mul64(&mul64(root, &g), &h.offset);
            Some((i, m, h.radius.max(0.125), h.height))
        })
        .collect()
}

/// Where the bone `name` is in the world, posed as [`hitboxes`] are.
pub fn bone_at(skeleton: &Skeleton, animator: &Animator, root: &Mat64, name: &str) -> Option<Mat64> {
    let bone = skeleton.bones.iter().position(|b| b.name == name)?;
    let (prev, next, blend, t_prev, t_next) = animator.pose();
    let globals = skeleton.globals(&skeleton.locals(prev, next, blend, t_prev, t_next));
    Some(mul64(root, &globals[bone].map(f64::from)))
}

/// One body of a dead character's ragdoll (`sub_1403EE960`,
/// `sub_1403EEF40`): a capsule of the bone's hit box where the box is, and
/// for every one but the root's a cone twist to the body of the nearest
/// bone above it that has one.
#[derive(Debug, Clone, PartialEq)]
pub struct RagdollBone {
    pub bone: usize,
    /// The index in the list of the body it hangs from; none for the
    /// root's (the first).
    pub parent: Option<usize>,
    /// Where it is made (`sub_1403E3910(.., 1, 1) * bone * bone+176`).
    pub pose: Mat64,
    /// `max(0.125, +304)`, `+308`.
    pub radius: f32,
    pub height: f32,
    /// The cone twist's frames in its two bodies' own frames: on the
    /// parent `root * (bone * A * B)`, on this one `root * (bone * A)`
    /// (`A`, `B` the hit box's two 3 x 3 at `+312`, `+348`).
    pub frames: Option<[Mat64; 2]>,
    /// The cone's two spans (`+384` both) and the twist's (`+388 + +388`).
    pub swing: f32,
    pub twist: f32,
}

/// The bodies of a ragdoll in the original's order (`sub_1403EE960` makes
/// the root bone's, then `sub_1403EEF40` walks each bone's children in
/// their order, a child's whole branch before the next child): none when
/// the skeleton has no bones or bone 0 no hit box. The pose is the one the
/// controller plays now, the skeleton's frame `root`.
pub fn ragdoll(skeleton: &Skeleton, animator: &Animator, root: &Mat64) -> Vec<RagdollBone> {
    let (prev, next, blend, t_prev, t_next) = animator.pose();
    let locals = skeleton.locals(prev, next, blend, t_prev, t_next);
    let globals = skeleton.globals(&locals);
    let mut out = Vec::new();
    let Some(h) = skeleton.bones.first().and_then(|b| b.hitbox.as_ref()) else { return out };
    let pose = mul64(&mul64(root, &globals[0].map(f64::from)), &h.offset);
    out.push(RagdollBone { bone: 0, parent: None, pose, radius: h.radius.max(0.125), height: h.height, frames: None, swing: 0.0, twist: 0.0 });
    ragdoll_children(skeleton, &globals, root, 0, 0, &mut out, 0);
    out
}

/// `sub_1403EEF40(entity, world, bone, globals, body, ..)`: each child of
/// `bone` that has a hit box gets a body hung from `body`; its branch
/// hangs from that, a branch of a child without one from `body` still.
fn ragdoll_children(skeleton: &Skeleton, globals: &[Mat], root: &Mat64, bone: usize, body: usize, out: &mut Vec<RagdollBone>, depth: usize) {
    if depth > skeleton.bones.len() {
        return;
    }
    for &c in &skeleton.bones[bone].children {
        let c = c as usize;
        if c >= skeleton.bones.len() {
            continue;
        }
        let mut hangs = body;
        if let Some(h) = skeleton.bones[c].hitbox.as_ref() {
            let g = &globals[c];
            let pose = mul64(&mul64(root, &g.map(f64::from)), &h.offset);
            let a = columns(h.joint[0], [0.0; 3]);
            let b = columns(h.joint[1], [0.0; 3]);
            let ga = mul(g, &a);
            let gab = mul(&ga, &b);
            let parent = &out[body].pose;
            let on_parent = mul64(&mul64(&inverse64(parent), root), &gab.map(f64::from));
            let on_child = mul64(&mul64(&inverse64(&pose), root), &ga.map(f64::from));
            out.push(RagdollBone {
                bone: c,
                parent: Some(body),
                pose,
                radius: h.radius.max(0.125),
                height: h.height,
                frames: Some([on_parent, on_child]),
                swing: h.limits[0],
                twist: h.limits[1] + h.limits[1],
            });
            hangs = out.len() - 1;
        }
        ragdoll_children(skeleton, globals, root, c, hangs, out, depth + 1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A file the game's layout: no mesh, two bones, an animation, a hit
    /// box.
    fn small() -> Vec<u8> {
        let mut d = b"anim\x01\x00\x00\x00".to_vec();
        let u32s = |d: &mut Vec<u8>, v: u32| d.extend(v.to_le_bytes());
        let f = |d: &mut Vec<u8>, v: &[f32]| v.iter().for_each(|x| d.extend(x.to_le_bytes()));
        let s = |d: &mut Vec<u8>, t: &str| {
            d.extend((t.len() as u16).to_le_bytes());
            d.extend(t.as_bytes());
        };
        u32s(&mut d, 0);
        u32s(&mut d, 2);
        for (name, at, parent, children) in [("root", [0.0, 1.0, 0.0], u32::MAX, vec![1]), ("head", [0.0, 0.5, 0.0], 0, vec![])] {
            s(&mut d, name);
            f(&mut d, &[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
            f(&mut d, &at);
            u32s(&mut d, parent);
            u32s(&mut d, children.len() as u32);
            children.iter().for_each(|&c| u32s(&mut d, c));
        }
        u32s(&mut d, 0);
        u32s(&mut d, 2);
        s(&mut d, "Ground_Idle");
        u32s(&mut d, 2);
        for bone in [1u32, 0] {
            u32s(&mut d, bone);
            u32s(&mut d, 2);
            for t in [0u16, 65535] {
                d.extend(t.to_le_bytes());
                f(&mut d, &[0.0, if t == 0 { 0.0 } else { 1.0 }, 0.0]);
            }
            u32s(&mut d, 1);
            d.extend(0u16.to_le_bytes());
            f(&mut d, &[0.0, 0.0, 0.0, 1.0]);
        }
        // A second animation, so that the jump is not the idle (a clip
        // whose name the file lacks plays animation 0).
        s(&mut d, "jump");
        u32s(&mut d, 2);
        for bone in [0u32, 1] {
            u32s(&mut d, bone);
            u32s(&mut d, 0);
            u32s(&mut d, 0);
        }
        u32s(&mut d, 1);
        u32s(&mut d, 1);
        f(&mut d, &[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.1, 0.0, 0.07, 0.06]);
        f(&mut d, &[0.0; 18]);
        u32s(&mut d, 0);
        u32s(&mut d, 0);
        d
    }

    #[test]
    fn a_file_reads_into_bones_animations_and_hit_boxes() {
        let s = Skeleton::parse(&small()).unwrap();
        assert_eq!(s.bones.len(), 2);
        assert_eq!(s.bones[1].local[13], 0.5);
        assert!(s.bones[0].hitbox.is_none());
        let h = s.bones[1].hitbox.as_ref().unwrap();
        assert_eq!((h.radius, h.height, h.offset[13]), (0.07, 0.06, f64::from(0.1f32)));
        assert_eq!(s.animations[0].channels[1].bone, 1);
        assert_eq!(s.bone("head"), 1);
        // Halfway: the place keys give 0.5 more height to each bone, so
        // the head is 1 + 0.5 + 0.5 + 0.5 up.
        let g = s.globals(&s.locals(0, 0, 0.0, 32768, 32768));
        assert!((g[1][13] - 2.5).abs() < 1e-4, "{:?}", g[1]);
        // Bound by name whatever the case.
        let mut a = Animator::default();
        a.bind(&s, RUN_FACTOR);
        assert_eq!(a.target, a.slot(112));
        // A hit box at least 0.125 wide, at the root's frame.
        let boxes = hitboxes(&s, &a, &root([10.0, 0.0, 0.0], 0.0));
        assert_eq!(boxes.len(), 1);
        assert_eq!(boxes[0].2, 0.125);
        assert!((boxes[0].1[13] - (1.5 + 0.1 - 0.06)).abs() < 1e-6, "{:?}", boxes[0].1);
        assert!((boxes[0].1[12] - 10.0).abs() < 1e-9);
    }

    /// The blend starts on the tick after a new clip, by 1/15 a tick,
    /// and the clip blended toward plays from then on.
    #[test]
    fn a_new_state_blends_over_fifteen_ticks() {
        let s = Skeleton::parse(&small()).unwrap();
        let mut a = Animator::default();
        a.bind(&s, RUN_FACTOR);
        for _ in 0..17 {
            a.tick([0.0; 3]);
        }
        assert_eq!(a.blend, 1.0);
        assert_eq!(a.current, a.slot(112));
        a.hear(4, 1, false, false, true, false);
        assert_eq!(a.target, a.slot(120));
        a.tick([0.0; 3]);
        assert_eq!(a.blend, 0.0);
        a.tick([0.0; 3]);
        assert_eq!(a.blend, 1.0 / 15.0);
        // The idle plays at its pace times the least speed: a speed of 0
        // (the controller's own, `entity+1088` before the entity tick
        // eases it) counts as -0.1, so it runs back 30 a tick (the
        // original's); 0.5 runs it on 150.
        let t = a.clips[a.slot(112).unwrap()].time;
        a.tick([0.0; 3]);
        assert_eq!(a.clips[a.slot(112).unwrap()].time, t.wrapping_sub(30));
        a.speed = 0.5;
        a.tick([0.0; 3]);
        assert_eq!(a.clips[a.slot(112).unwrap()].time, t.wrapping_add(120));
    }

    /// A root and a child, both with hit boxes: two bodies, the child's
    /// hung from the root's by frames that put both ends of the joint at
    /// `root * bone * A` in the world; a skeleton whose root has no hit box
    /// has no ragdoll.
    #[test]
    fn a_ragdoll_hangs_each_bone_from_the_one_above() {
        assert!(ragdoll(&Skeleton::parse(&small()).unwrap(), &Animator::default(), &IDENTITY64).is_empty());
        let quarter = [0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        let hitbox = |offset_y: f32| HitBox {
            offset: columns([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], [0.0, offset_y, 0.0]).map(f64::from),
            radius: 0.1,
            height: 0.3,
            joint: [quarter, [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]],
            limits: [0.5, 0.3],
        };
        let bone = |name: &str, at: [f32; 3], parent: u32, children: Vec<u32>, offset_y: f32| Bone {
            name: name.into(),
            local: columns([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], at),
            parent,
            children,
            hitbox: Some(hitbox(offset_y)),
        };
        let s = Skeleton { bones: vec![bone("root", [0.0, 1.0, 0.0], u32::MAX, vec![1], 0.1), bone("spine", [0.0, 0.4, 0.0], 0, vec![], 0.2)], animations: Vec::new() };
        let root = super::root([5.0, 2.0, -3.0], 0.7);
        let r = ragdoll(&s, &Animator::default(), &root);
        assert_eq!(r.len(), 2);
        assert_eq!((r[0].parent, r[1].parent, r[1].bone), (None, Some(0), 1));
        assert_eq!((r[1].swing, r[1].twist, r[0].radius), (0.5, 0.6, 0.125));
        let [on_parent, on_child] = r[1].frames.unwrap();
        let a = mul64(&r[0].pose, &on_parent);
        let b = mul64(&r[1].pose, &on_child);
        let g = s.globals(&s.locals(0, 0, 0.0, 0, 0));
        let want = mul64(&root, &mul(&g[1], &columns(quarter, [0.0; 3])).map(f64::from));
        for k in 0..16 {
            assert!((a[k] - want[k]).abs() < 1e-9 && (b[k] - want[k]).abs() < 1e-9, "{k}: {a:?} {b:?} {want:?}");
        }
        let m = mul64(&root, &inverse64(&root));
        assert!(m.iter().zip(IDENTITY64).all(|(x, y)| (x - y).abs() < 1e-12), "{m:?}");
    }

    #[test]
    fn the_angle_and_the_yaw_are_the_games() {
        // The facing a player's character starts with, (0, 0, -1): the
        // turn from (0, 1) to (0, -1) is a half turn, the tie the negative.
        assert_eq!(yaw_of([0.0, 0.0, -1.0]), -std::f32::consts::PI);
        assert!((angle([1.0, 0.0], [0.0, 1.0]) - std::f32::consts::FRAC_PI_2).abs() < 1e-6);
        // Looking 2 rad to the side, the facing is turned to 1 rad of it.
        let f = turn_facing([0.0, 0.0, -0.5], [2.0, 0.0], 1.0, true);
        let fwd = [-(2.0f32.sin()), -(2.0f32.cos())];
        let own = flat(f[0], f[2]);
        assert!((angle(fwd, own).abs() - 1.0).abs() < 1e-5, "{f:?}");
        assert!(((f[0] * f[0] + f[2] * f[2]).sqrt() - 0.5).abs() < 1e-6);
    }

    /// The game's own skeleton when the game's files are at hand
    /// (`SW_GAME_ROM`): 19 bones, 44 animations, 11 hit boxes, the head's
    /// among them.
    #[test]
    fn the_survivor_skeleton_reads() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
        let Ok(data) = std::fs::read(std::path::Path::new(&rom).join("meshes/survivor_male.anim")) else { return };
        let s = Skeleton::parse(&data).unwrap();
        assert_eq!((s.bones.len(), s.animations.len()), (19, 44));
        assert_eq!(s.bones.iter().filter(|b| b.hitbox.is_some()).count(), 11);
        assert!(s.bones[s.bone("head") as usize].hitbox.is_some());
        let mut a = Animator::default();
        a.bind(&s, RUN_FACTOR);
        assert!(a.clips.iter().all(|c| (c.animation as usize) < s.animations.len()));
        let boxes = hitboxes(&s, &a, &root([0.0, 0.0, 0.0], -std::f32::consts::PI));
        let head = boxes.iter().find(|b| b.0 == s.bone("head") as usize).unwrap();
        println!("physics: skeleton: head hit box at {:?}", &head.1[12..15]);
        assert!(head.1[13] > 0.5 && head.1[13] < 0.9, "{:?}", head.1);
    }
}
