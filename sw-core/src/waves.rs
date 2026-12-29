//! The sea's surface: how high the water stands at a place and how it
//! moves there, as the original works it out (`reference/notes/
//! weather_waves.md`, 2 and 5.1). Clients compute the same from the same
//! seed (message 7), the network tick of each update, event 138 and the
//! islands of event 67 ([`WaveScale`]), so buoyancy has to use this to
//! float a hull where the players see the water.
//!
//! The original runs Tessendorf's FFT ocean: a 64 x 64 spectrum from a
//! Phillips law (the wind and an amplitude), turned into a 65 x 65 mesh
//! 250 m on a side that repeats over the world, every tick on a thread.
//! A height is a vertical ray down onto that mesh, the triangles sorted
//! into 32 x 32 buckets. A body asks at most 36 heights a tick for a
//! small patch over itself and interpolates in that ([`Patch`]).
//!
//! Here the mesh is built lazily: on the first question in a tick, so a
//! world with nothing in the water spends nothing on it. A build is three
//! 64 x 64 FFTs and the bucket sort (well under a millisecond); after the
//! first, it allocates nothing. While the sea is asked, the mesh of the
//! tick to come is built ahead ([`Ocean::prepare`], while the tick waits
//! for its physics step) and taken at the next [`Ocean::advance`]: the
//! same mesh, made earlier. Questions of a mesh that is built and of a
//! bucket that is filled only read, so bodies asked side by side do not
//! wait for each other.
//!
//! The rogue wave and the whirlpool ([`Special`]) add to the height when
//! one is running; nothing starts one here.


/// The mesh's side in metres (`O+49184`, 250.0).
pub const SIZE: f32 = 250.0;
/// Grid points a side of the spectrum.
const N: usize = 64;
/// Vertices a side of the mesh: one more, which repeats the first.
const V: usize = N + 1;
/// The spacing of the mesh's vertices (3.90625 = 250 / 64).
const SPACING: f32 = 3.906_25;
/// Bucket cells a side, and their size (7.8125).
const CELLS: usize = 32;
const CELL: f32 = 7.8125;
/// A bucket holds at most this many triangles, and a triangle goes into
/// at most this many buckets (`sub_1401CFC00`).
const BUCKET_MAX: usize = 256;
const CELLS_PER_TRIANGLE: usize = 16;
/// How many buckets make one walk over all triangles cheaper than a walk
/// round each of them.
const SORT_FROM: usize = 24;
/// Gravity in the dispersion and the Phillips law (`O+49152`, thread
/// +213372: 9.8, not the world's 10).
const G: f32 = 9.8;
/// The wave frequencies are rounded down to multiples of this, so the sea
/// repeats every 200 s (0.031415928).
const FREQUENCY_STEP: f32 = 0.031_415_928;
/// How far the displaced vertices are moved sideways (`O+49164`, 1.0).
const CHOPPINESS: f32 = 1.0;
/// A ray down onto the mesh starts this high (100.0).
const RAY_TOP: f64 = 100.0;
/// The wind the sea starts with (0, 5) and its amplitude (5e-5).
const START_WIND: [f32; 2] = [0.0, 5.0];
const START_AMPLITUDE: f32 = 5.0e-5;
/// Per tick the sea's wind moves toward its target by at most this, once
/// they differ by more than [`WIND_DEADBAND`]; the amplitude by at most
/// [`AMPLITUDE_STEP`].
const WIND_STEP: f32 = 0.1;
const WIND_DEADBAND: f32 = 0.01;
const AMPLITUDE_STEP: f32 = 0.01;
/// The scale of the waves where there is no map of it (`sub_1401D3580`
/// answers 1.0 when `O+522408` is null); the map ([`WaveScale`]) is never
/// more.
pub const WAVE_SCALE: f32 = 1.0;
/// The map's world-to-texture scale (`O+522416`, 0x3683126F: one texel a
/// kilometre over 256 km, set at 0x1404eee65).
const SCALE_TEXTURE: f32 = f32::from_bits(0x3683_126F);
/// Texels a side of the map of the waves' scale.
const SCALE_SIDE: usize = 256;
/// The water's motion fades out over this depth below the surface.
const VELOCITY_DEPTH: f32 = 10.0;
/// The tick counts in seconds (60 a second).
const TICKS_PER_SECOND: f32 = 60.0;

type C = [f32; 2];

/// How high the waves are over the world: a 256 x 256 map of bytes, one
/// texel a kilometre, 255 for the full height (`game+21480`, the buffer
/// `O+522408` points to; the ocean shader draws the same bytes as
/// `texture_wave_height_scale`, `sub_140485BD0`). Each island tile pulls
/// the waves down to a tenth within 6 km of its centre.
///
/// The host fills it from its tiles (`sub_140485E40`, after the world is
/// made or loaded); a client from the island list of event 67
/// (`sub_140485C70`, case 0x43 of `sub_1406A2AD0`). The two are the same
/// stamps; only the host's then lowers to 32 the texels below 76 that have
/// no neighbour above 76 (the middles of island groups), so there a
/// client draws the waves somewhat higher than the host floats bodies on:
/// the original's, kept.
#[derive(Clone, PartialEq, Eq)]
pub struct WaveScale {
    texels: Vec<u8>,
}

impl std::fmt::Debug for WaveScale {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let lowered = self.texels.iter().filter(|t| **t != 255).count();
        write!(f, "WaveScale({lowered} texels below the full height)")
    }
}

impl WaveScale {
    /// The host's map of a world whose island tiles are these
    /// (`sub_140485E40`): all 255, a stamp for each island tile of the
    /// grid -127 ..= 127 (x outer, z inner; the stamps take the least, so
    /// their order does not matter), then the middles of island groups
    /// lowered to 32.
    pub fn of_host(islands: impl IntoIterator<Item = (i32, i32)>) -> Self {
        let mut map = WaveScale { texels: vec![255; SCALE_SIDE * SCALE_SIDE] };
        for (x, z) in islands {
            if (-127..=127).contains(&x) && (-127..=127).contains(&z) {
                map.stamp(x, z);
            }
        }
        // Rows and columns 1 ..= 254, in place; a texel set to 32 is
        // still not above 76 for its neighbours.
        let t = &mut map.texels;
        for j in 1..SCALE_SIDE - 1 {
            for x in 1..SCALE_SIDE - 1 {
                if t[j * SCALE_SIDE + x] < 0x4C {
                    let open = (j - 1..=j + 1).any(|r| (x - 1..=x + 1).any(|c| t[r * SCALE_SIDE + c] > 0x4C));
                    if !open {
                        t[j * SCALE_SIDE + x] = 32;
                    }
                }
            }
        }
        map
    }

    /// A client's map from the island list of event 67 (`sub_140485C70`):
    /// all 255 and a stamp for each entry, nothing after.
    pub fn of_client(islands: impl IntoIterator<Item = (i32, i32)>) -> Self {
        let mut map = WaveScale { texels: vec![255; SCALE_SIDE * SCALE_SIDE] };
        for (x, z) in islands {
            map.stamp(x, z);
        }
        map
    }

    /// One island tile's stamp (`sub_140486060`): the 13 x 13 texels
    /// round the texel corner `(x + 128, z + 128)` (the tile's centre) take
    /// `(int)((0.1 + 0.9 min(1, d / 6)) * 255)` where that is less, `d` the
    /// distance in texels to the texel's middle. All in f32.
    fn stamp(&mut self, tx: i32, tz: i32) {
        let (cx, cz) = ((tx + 128) as f32, (tz + 128) as f32);
        for z in tz + 122..tz + 135 {
            for x in tx + 122..tx + 135 {
                if !(0..SCALE_SIDE as i32).contains(&x) || !(0..SCALE_SIDE as i32).contains(&z) {
                    continue;
                }
                let dx = cx - (x as f32 + 0.5);
                let dz = cz - (z as f32 + 0.5);
                let d = (dx * dx + dz * dz).sqrt();
                let s = (d / 6.0).min(1.0).clamp(0.0, 1.0);
                let value = ((s * 0.9 + 0.1) * 255.0) as i32;
                let at = x as usize + ((z as usize) << 8);
                self.texels[at] = (self.texels[at] as i32).min(value) as u8;
            }
        }
    }

    /// The scale at a place (`sub_1401D3580`): bilinear between the four
    /// texels round `u = (p * O+522416 + 0.5) * 256 - 0.5`; the lower
    /// texel is held at 0 and both at 255, the fractions are taken from
    /// the lower texel as held, so beyond the map's edges it is
    /// extrapolated, as compiled.
    pub fn at(&self, x: f64, z: f64) -> f32 {
        let s = f64::from(SCALE_TEXTURE);
        let u = (((s * x) as f32 + 0.5) * 256.0) - 0.5;
        let v = (((s * z) as f32 + 0.5) * 256.0) - 0.5;
        // `cvttss2si` makes the least int of what no int holds, which is
        // held at 0 (0x140225B2C, 0x140225B68).
        let whole = |v: f32| if v < 2_147_483_648.0 { (v as i32).max(0) } else { 0 };
        let x0 = whole((u.floor() + 0.5).floor());
        let z0 = whole((v.floor() + 0.5).floor());
        let fx = u - x0 as f32;
        let fz = v - z0 as f32;
        let (xa, xb) = (x0.min(255) as usize, (x0 + 1).min(255) as usize);
        let (za, zb) = (z0.min(255) as usize, (z0 + 1).min(255) as usize);
        let t = |x: usize, z: usize| f32::from(self.texels[(z << 8) + x]) / 255.0;
        ((t(xb, za) * fx) + (t(xa, za) * (1.0 - fx))) * (1.0 - fz) + ((t(xb, zb) * fx) + (t(xa, zb) * (1.0 - fx))) * fz
    }

    /// The byte of a texel (`x` + 256 `z`), for tests and comparisons.
    pub fn texel(&self, x: usize, z: usize) -> u8 {
        self.texels[(z << 8) + x]
    }
}

/// The motion of the water at a place.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Water {
    /// The surface's height there (the sea's level is 0).
    pub height: f32,
    /// How the water moves there, m/s, faded out over the first 10 m below
    /// the surface.
    pub velocity: [f32; 3],
}

/// MSVC's `rand` recurrence (`214013 s + 2531011`).
fn next(state: &mut u32) -> u32 {
    *state = state.wrapping_mul(214_013).wrapping_add(2_531_011);
    (*state >> 16) & 0x7FFF
}

/// A complex normal deviate by the polar method (`sub_1401D2130`).
fn gaussian(state: &mut u32) -> C {
    loop {
        let (a, b) = (next(state) as f32, next(state) as f32);
        let u = (a / 32767.0 + a / 32767.0) - 1.0;
        let v = (b / 32767.0 + b / 32767.0) - 1.0;
        let q = v * v + u * u;
        if q < 1.0 {
            let m = (q.ln() * -2.0 / q).sqrt();
            return [m * u, m * v];
        }
    }
}

/// The wave number of the spectrum's row `i` and column `j`: (x, z).
fn wave_number(i: usize, j: usize) -> (f32, f32) {
    let k = |n: usize| ((n as f32 - 32.0) * std::f32::consts::TAU) / SIZE;
    (k(j), k(i))
}

/// `sqrt(P(k) / 2)` of the Phillips law (`sub_1401D1F30`).
pub fn amplitude(kx: f32, kz: f32, wind: [f32; 2], a: f32) -> f32 {
    let k = (kz * kz + kx * kx).sqrt();
    let p = if k >= 1e-6 {
        let w = (wind[0] * wind[0] + wind[1] * wind[1]).sqrt();
        let (wx, wz) = (wind[0] / w, wind[1] / w);
        let l2 = (w * w / G) * (w * w / G);
        let k2 = k * k;
        let along = (wx * (kx / k) + wz * (kz / k)).max(0.0);
        let along2 = along * along;
        (-1.0 / (l2 * k2)).exp() / (k2 * k2) * a * (along2 * along2 * along2) * (l2 * 0.001 * 0.001 * -k2).exp()
    } else {
        0.0
    };
    (p * 0.5).sqrt()
}

/// The starting heights of the waves: h0 and h0' per grid point, row
/// major (`O+49208` records, +48 and +56).
#[derive(Debug, Clone, PartialEq)]
struct Spectrum {
    h0: Vec<[f32; 4]>,
}

/// The two deviates of every record of the 65 x 65 grid, in the order the
/// original draws them.
fn gaussians(seed: u32) -> Vec<[C; 2]> {
    let mut state = seed;
    (0..V * V).map(|_| [gaussian(&mut state), gaussian(&mut state)]).collect()
}

impl Spectrum {
    /// Whether it makes no waves at all.
    fn is_still(&self) -> bool {
        self.h0.iter().all(|h| *h == [0.0; 4])
    }

    /// The most any height of its mesh can be, either way: the sum of its
    /// amplitudes (a mesh height is a sum of these terms times signs and
    /// phases).
    fn reach(&self) -> f32 {
        self.h0.iter().map(|h| (h[0] * h[0] + h[1] * h[1]).sqrt() + (h[2] * h[2] + h[3] * h[3]).sqrt()).sum()
    }

    /// `sub_1401D2390` over the 64 x 64 that the FFT reads.
    fn build(&mut self, deviates: &[[C; 2]], wind: [f32; 2], a: f32) {
        self.h0.resize(N * N, [0.0; 4]);
        for i in 0..N {
            for j in 0..N {
                let (kx, kz) = wave_number(i, j);
                let [g1, g2] = deviates[V * i + j];
                let (here, there) = (amplitude(kx, kz, wind, a), amplitude(-kx, -kz, wind, a));
                self.h0[N * i + j] = [here * g1[0], g1[1] * here, g2[0] * there, -(g2[1] * there)];
            }
        }
    }
}

/// Where each of 64 points goes in the FFT's first shuffle: its index with
/// the six bits reversed.
const REVERSED: [u8; N] = {
    let mut table = [0u8; N];
    let mut n = 0;
    while n < N {
        table[n] = ((n as u32).reverse_bits() >> (32 - 6)) as u8;
        n += 1;
    }
    table
};

/// A forward FFT of 64 points (e^{-2 pi i k n / 64}, not normalised),
/// in place.
fn fft64(data: &mut [C; N], twiddles: &[C; N / 2]) {
    for n in 0..N {
        let r = REVERSED[n] as usize;
        if r > n {
            data.swap(n, r);
        }
    }
    let mut half = 1;
    while half < N {
        let step = N / (2 * half);
        for group in (0..N).step_by(2 * half) {
            for k in 0..half {
                let w = twiddles[k * step];
                let (p, q) = (group + k, group + k + half);
                let b = data[q];
                let t = [b[0] * w[0] - b[1] * w[1], b[0] * w[1] + b[1] * w[0]];
                let a = data[p];
                data[p] = [a[0] + t[0], a[1] + t[1]];
                data[q] = [a[0] - t[0], a[1] - t[1]];
            }
        }
        half *= 2;
    }
}

/// The 2D forward FFT of a 64 x 64 row-major grid (FFTS's
/// `ffts_init_nd(2, {64, 64}, -1)`; UNVERIFIED that FFTS's -1 is this
/// sign, and its rounding differs). The columns are copied out to be
/// worked on side by side in memory.
fn fft2(data: &mut [C], twiddles: &[C; N / 2]) {
    for row in data.chunks_exact_mut(N) {
        let row: &mut [C; N] = row.try_into().expect("rows of 64");
        fft64(row, twiddles);
    }
    let mut line = [[0.0f32; 2]; N];
    for column in 0..N {
        for (n, v) in line.iter_mut().enumerate() {
            *v = data[column + n * N];
        }
        fft64(&mut line, twiddles);
        for (n, v) in line.iter().enumerate() {
            data[column + n * N] = *v;
        }
    }
}

/// The mesh of one moment: its vertices and the buckets of its triangles.
#[derive(Debug)]
struct Mesh {
    /// The time it is of, in seconds, and the spectrum's version.
    time: f32,
    version: u64,
    built: bool,
    positions: Vec<[f64; 3]>,
    velocities: Vec<[f32; 3]>,
    /// Per bucket (z + 32 x), the triangles in it: index and the shift of
    /// whole meshes in x and z that brings it there.
    buckets: Vec<Vec<(u16, i8, i8)>>,
    /// Which buckets hold this mesh's triangles: a bucket is filled the
    /// first time it is asked ([`Mesh::fill`]).
    filled: Vec<bool>,
    /// Which buckets a question looked in since the mesh was built: those
    /// the mesh built ahead fills ([`Ocean::prepare`]). Questions that
    /// only read mark them, side by side.
    asked: Vec<std::sync::atomic::AtomicBool>,
    /// The most a vertex is moved sideways from its place in the grid, in
    /// x and in z, metres.
    moved: [f64; 2],
    /// Each vertex's cell in x and in z, once the mesh's first bucket is
    /// filled: six triangles share a vertex.
    cells: Vec<[f32; 2]>,
    celled: bool,
    scratch: [Vec<C>; 3],
    /// The positions of the moment before, for the velocities.
    before: Vec<[f64; 3]>,
    before_time: f32,
    before_version: u64,
    before_built: bool,
}

impl Default for Mesh {
    fn default() -> Self {
        Mesh {
            time: 0.0,
            version: 0,
            built: false,
            positions: vec![[0.0; 3]; V * V],
            velocities: vec![[0.0; 3]; V * V],
            buckets: vec![Vec::new(); CELLS * CELLS],
            filled: vec![false; CELLS * CELLS],
            asked: (0..CELLS * CELLS).map(|_| std::sync::atomic::AtomicBool::new(false)).collect(),
            moved: [0.0; 2],
            cells: vec![[0.0; 2]; V * V],
            celled: false,
            scratch: std::array::from_fn(|_| vec![[0.0; 2]; N * N]),
            before: vec![[0.0; 3]; V * V],
            before_time: 0.0,
            before_version: 0,
            before_built: false,
        }
    }
}

/// The triangles of the mesh, as vertex indices (`sub_1401CF470`): per
/// cell (r, c), ((r,c), (r+1,c+1), (r+1,c)) and ((r,c), (r,c+1),
/// (r+1,c+1)).
fn triangle(index: usize) -> [usize; 3] {
    let (cell, second) = (index / 2, index % 2 == 1);
    let (r, c) = (cell / N, cell % N);
    let v = |r: usize, c: usize| V * r + c;
    if second {
        [v(r, c), v(r, c + 1), v(r + 1, c + 1)]
    } else {
        [v(r, c), v(r + 1, c + 1), v(r + 1, c)]
    }
}

/// Where a vertical ray down from `(x, RAY_TOP, z)` meets a triangle
/// (`sub_1401CF030`, one sided): the barycentric weights of its second
/// and third corner.
fn hit(x: f64, z: f64, p: [[f64; 3]; 3]) -> Option<(f32, f32)> {
    let e1 = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
    let e2 = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
    // dir = (0, -1, 0): dir x e1 = (-e1.z, 0, e1.x).
    let pv = [-e1[2], 0.0, e1[0]];
    let det = (pv[1] * e2[1] + pv[0] * e2[0] + pv[2] * e2[2]) as f32;
    if det < 1e-7 {
        return None;
    }
    let inv = 1.0 / det;
    let t = [x - p[0][0], RAY_TOP - p[0][1], z - p[0][2]];
    let u = (t[1] * pv[1] + t[0] * pv[0] + t[2] * pv[2]) as f32 * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = [t[1] * e2[2] - t[2] * e2[1], t[2] * e2[0] - t[0] * e2[2], t[0] * e2[1] - t[1] * e2[0]];
    let v = (-q[1]) as f32 * inv;
    let distance = (q[1] * e1[1] + q[0] * e1[0] + q[2] * e1[2]) as f32 * inv;
    if v < 0.0 || u + v > 1.0 || distance < 0.0 {
        return None;
    }
    Some((v, u))
}

impl Mesh {
    /// The vertices at `time` from `spectrum` (`sub_1401CFC00`, its
    /// first half), into `out`.
    fn vertices(scratch: &mut [Vec<C>; 3], spectrum: &Spectrum, time: f32, twiddles: &[C; N / 2], out: &mut [[f64; 3]]) {
        let [h, dx, dz] = scratch;
        // The phase depends on the wave number only through the rounded
        // frequency's multiple of the step, of which there are about a
        // hundred: each one's sine and cosine once, the same numbers as
        // working them out for every point.
        let mut phases = [[f32::NAN; 2]; 256];
        // Per grid point what does not change: the frequency's multiple
        // and the way out along the wave number (both 0 at k = 0).
        static GRID: std::sync::OnceLock<Vec<[f32; 3]>> = std::sync::OnceLock::new();
        let grid = GRID.get_or_init(|| {
            (0..N * N)
                .map(|n| {
                    let (kx, kz) = wave_number(n / N, n % N);
                    let k = (kx * kx + kz * kz).sqrt();
                    let w = (k * G).sqrt();
                    let multiple = (w / FREQUENCY_STEP).floor();
                    if k >= 1e-6 {
                        [multiple, -kx / k, -kz / k]
                    } else {
                        [multiple, f32::NAN, f32::NAN]
                    }
                })
                .collect()
        });
        for i in 0..N {
            for j in 0..N {
                let n = N * i + j;
                let [multiple, px, pz] = grid[n];
                let (s, c) = match phases.get_mut(multiple as usize) {
                    Some(known) if !known[0].is_nan() => (known[0], known[1]),
                    Some(known) => {
                        let (s, c) = (multiple * FREQUENCY_STEP * time).sin_cos();
                        *known = [s, c];
                        (s, c)
                    }
                    None => (multiple * FREQUENCY_STEP * time).sin_cos(),
                };
                let [a, b, cc, d] = spectrum.h0[n];
                let re = (a * c - s * b) + (cc * c - d * -s);
                let im = (d * c + cc * -s) + (s * a + b * c);
                h[n] = [re, im];
                if !px.is_nan() {
                    dx[n] = [re * 0.0 - im * px, px * re + im * 0.0];
                    dz[n] = [re * 0.0 - pz * im, pz * re + im * 0.0];
                } else {
                    dx[n] = [0.0; 2];
                    dz[n] = [0.0; 2];
                }
            }
        }
        fft2(h, twiddles);
        fft2(dx, twiddles);
        fft2(dz, twiddles);
        for r in 0..V {
            for c in 0..V {
                let n = N * (r % N) + c % N;
                let sign = if (r + c) % 2 == 0 { 1.0 } else { -1.0 };
                let base = |m: usize| f64::from((m as f32 - 32.0) * SPACING);
                out[V * r + c] = [
                    f64::from(sign * dx[n][0] * CHOPPINESS) + base(c),
                    f64::from(h[n][0] * sign),
                    f64::from(sign * dz[n][0] * CHOPPINESS) + base(r),
                ];
            }
        }
    }

    /// Whether it is built, of this spectrum and these two moments.
    fn is_of(&self, version: u64, [before, time]: [f32; 2]) -> bool {
        self.built && self.time == time && self.before_time == before && self.version == version
    }

    /// The mesh at the second of `times` from `spectrum` (version
    /// `version`), velocities from the first, the moment a tick before.
    fn build(&mut self, spectrum: &Spectrum, version: u64, times: [f32; 2], twiddles: &[C; N / 2]) {
        self.build_after(None, spectrum, version, times, twiddles);
    }

    /// [`Mesh::build`], with `last` the mesh that is asked now: when that
    /// one is of the moment before, its positions are that moment's (the
    /// same numbers [`Mesh::vertices`] would give again).
    fn build_after(&mut self, last: Option<&Mesh>, spectrum: &Spectrum, version: u64, [earlier, time]: [f32; 2], twiddles: &[C; N / 2]) {
        if self.built && self.time == earlier && self.version == version {
            std::mem::swap(&mut self.before, &mut self.positions);
        } else if let Some(last) = last.filter(|m| m.built && m.time == earlier && m.version == version) {
            self.before.copy_from_slice(&last.positions);
        } else if !(self.before_built && self.before_time == earlier && self.before_version == version) {
            Mesh::vertices(&mut self.scratch, spectrum, earlier, twiddles, &mut self.before);
        }
        self.before_time = earlier;
        self.before_version = version;
        self.before_built = true;
        Mesh::vertices(&mut self.scratch, spectrum, time, twiddles, &mut self.positions);
        for (v, (now, then)) in self.velocities.iter_mut().zip(self.positions.iter().zip(&self.before)) {
            *v = std::array::from_fn(|i| ((now[i] - then[i]) * 60.0) as f32);
        }
        let base = |m: usize| f64::from((m as f32 - 32.0) * SPACING);
        self.moved = [0.0; 2];
        for r in 0..V {
            for c in 0..V {
                let p = self.positions[V * r + c];
                self.moved[0] = self.moved[0].max((p[0] - base(c)).abs());
                self.moved[1] = self.moved[1].max((p[2] - base(r)).abs());
            }
        }
        self.filled.iter_mut().for_each(|f| *f = false);
        self.asked.iter_mut().for_each(|a| *a.get_mut() = false);
        self.celled = false;
        self.time = time;
        self.version = version;
        self.built = true;
    }

    /// The cell each vertex is in.
    fn find_cells(&mut self) {
        let half = f64::from(SIZE * 0.5);
        for (cell, p) in self.cells.iter_mut().zip(&self.positions) {
            *cell = [p[0], p[2]].map(|v| ((half + v) / f64::from(CELL)).floor() as f32);
        }
        self.celled = true;
    }

    /// The cells a triangle goes into, x then z, both ends included
    /// (`sub_1401CFC00`, the end). The original takes `floor((low - 0.1) +
    /// 0.5)` and `floor((high + 0.1) + 0.5)`: of whole numbers, themselves.
    fn cells_of(&self, index: usize) -> ((i32, i32), (i32, i32)) {
        let corners = triangle(index).map(|v| self.cells[v]);
        let range = |axis: usize| {
            let c = corners.map(|cell| cell[axis]);
            let low = c[0].min(c[1].min(c[2].min(64.0)));
            let high = c[0].max(c[1].max(c[2].max(-64.0)));
            (low as i32, high as i32)
        };
        (range(0), range(1))
    }

    /// Puts triangle `index` into the buckets of `wanted` it goes into: the
    /// original's order of cells, at most 16 of them, at most 256 triangles
    /// a bucket.
    fn place(&mut self, index: usize, wanted: impl Fn(usize) -> bool) {
        let ((x0, x1), (z0, z1)) = self.cells_of(index);
        let mut taken = 0;
        for cx in x0..=x1 {
            for cz in z0..=z1 {
                if taken >= CELLS_PER_TRIANGLE {
                    continue;
                }
                taken += 1;
                let (wx, wz) = (cx.rem_euclid(CELLS as i32), cz.rem_euclid(CELLS as i32));
                let at = wz as usize + CELLS * wx as usize;
                if !wanted(at) {
                    continue;
                }
                let bucket = &mut self.buckets[at];
                if bucket.len() < BUCKET_MAX {
                    bucket.push((index as u16, (wx - cx) as i8, (wz - cz) as i8));
                }
            }
        }
    }

    /// Every triangle into its buckets, as the original does every tick, but
    /// only into the `wanted` ones.
    fn sort(&mut self, wanted: &[bool]) {
        self.find_cells();
        for (at, bucket) in self.buckets.iter_mut().enumerate().filter(|(at, _)| wanted[*at]) {
            bucket.clear();
            self.filled[at] = true;
        }
        for index in 0..2 * N * N {
            self.place(index, |at| wanted[at]);
        }
    }

    /// Fills the buckets that were asked of the mesh before this one.
    fn fill_as(&mut self, before: &Mesh) {
        let wanted: Vec<bool> = before.asked.iter().map(|a| a.load(std::sync::atomic::Ordering::Relaxed)).collect();
        let count = wanted.iter().filter(|w| **w).count();
        if count >= SORT_FROM {
            self.sort(&wanted);
        } else {
            (0..CELLS * CELLS).filter(|at| wanted[*at]).for_each(|at| self.fill(at));
        }
    }

    /// One bucket as [`Mesh::sort`] fills it - the same triangles in the
    /// same order - looking only at the triangles that can reach it: those
    /// whose place in the grid is within the most any vertex moved of the
    /// bucket's cells (a triangle's cells are those of its vertices).
    fn fill(&mut self, at: usize) {
        if self.filled[at] {
            return;
        }
        self.filled[at] = true;
        self.buckets[at].clear();
        if !self.celled {
            self.find_cells();
        }
        let (wx, wz) = ((at / CELLS) as i32, (at % CELLS) as i32);
        // In grid steps (half a cell): how far a vertex can be from its
        // own column or row's cell.
        let reach = |moved: f64| (moved / f64::from(SPACING)).ceil() as i32 + 2;
        let span = |w: i32, moved: f64| -> Vec<usize> {
            let r = reach(moved);
            let mut lines = Vec::new();
            // The cell w and its copies a mesh away either side: vertex
            // column c lies in cell c / 2 when not moved.
            for cell in [w - CELLS as i32, w, w + CELLS as i32] {
                let (from, to) = (2 * cell - r, 2 * cell + 1 + r);
                for line in from.max(0)..=to.min(N as i32 - 1) {
                    lines.push(line as usize);
                }
            }
            lines.sort_unstable();
            lines.dedup();
            lines
        };
        let (columns, rows) = (span(wx, self.moved[0]), span(wz, self.moved[1]));
        // Triangle 2 (64 r + c) and the next are the two of grid square
        // (r, c): in the order of their indices.
        for &r in &rows {
            for &c in &columns {
                let first = 2 * (N * r + c);
                self.place(first, |to| to == at);
                self.place(first + 1, |to| to == at);
            }
        }
    }

    /// The mesh's height and the water's velocity under (`x`, `z`), both
    /// already inside one 250 m square round the origin
    /// (`sub_1401D2B30`, the ray onto the buckets).
    fn under(&mut self, x: f32, z: f32) -> Option<(f64, [f32; 3])> {
        self.fill(Mesh::bucket_of(x, z));
        self.look(x, z)
    }

    /// The bucket (`x`, `z`) is in.
    fn bucket_of(x: f32, z: f32) -> usize {
        let cell = |v: f32| (((v + SIZE * 0.5) / CELL) as i32 & (CELLS as i32 - 1)) as usize;
        cell(z) + CELLS * cell(x)
    }

    /// [`Mesh::under`] when the bucket there is filled already (`None`
    /// when it is not): nothing is changed.
    fn under_filled(&self, x: f32, z: f32) -> Option<Option<(f64, [f32; 3])>> {
        self.filled[Mesh::bucket_of(x, z)].then(|| self.look(x, z))
    }

    /// The ray of [`Mesh::under`] onto the bucket there, which is filled.
    fn look(&self, x: f32, z: f32) -> Option<(f64, [f32; 3])> {
        let at = Mesh::bucket_of(x, z);
        // (Written once: its cache line is read by every thread that asks.)
        if !self.asked[at].load(std::sync::atomic::Ordering::Relaxed) {
            self.asked[at].store(true, std::sync::atomic::Ordering::Relaxed);
        }
        let bucket = &self.buckets[at];
        let (x, z) = (f64::from(x), f64::from(z));
        bucket.iter().find_map(|&(index, sx, sz)| {
            let corners = triangle(index as usize);
            let shift = [f64::from(sx) * f64::from(CELL), 0.0, f64::from(sz) * f64::from(CELL)];
            let p = corners.map(|v| {
                let q = self.positions[v];
                [q[0] + shift[0], q[1], q[2] + shift[2]]
            });
            let (b, c) = hit(x, z, p)?;
            let a = 1.0 - b - c;
            let y = f64::from(a) * p[0][1] + f64::from(c) * p[2][1] + f64::from(b) * p[1][1];
            let vel = corners.map(|v| self.velocities[v]);
            Some((y, std::array::from_fn(|i| c * vel[2][i] + a * vel[0][i] + b * vel[1][i])))
        })
    }
}

/// The two kinds of special wave (`O+736220`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Kind {
    /// A ring that runs outward from where it was started.
    #[default]
    Tsunami,
    Whirlpool,
}

/// The one rogue wave or whirlpool the sea has at a time (`O+736188`..,
/// `weather_waves.md` 5.1). Idle when its phase is 2 and its magnitude 0.
#[derive(Debug, Clone, PartialEq)]
pub struct Special {
    pub x: f32,
    pub z: f32,
    pub magnitude: f32,
    pub maximum: f32,
    pub timer: u32,
    /// 0 rising, 1 holding, 2 fading.
    pub phase: u32,
    pub spawned: u32,
    pub kind: Kind,
    /// The sea floor's height where it is (`O+738272`), which caps a
    /// whirlpool.
    pub depth: f32,
    /// E with E - 0.8 sin E = q for 512 q from -pi to pi (`sub_1401D1600`).
    table: Vec<f32>,
}

impl Default for Special {
    fn default() -> Self {
        let table = (0..512)
            .map(|i| {
                let q = (i as f32 * 0.001_953_125) * std::f32::consts::PI + (i as f32 * 0.001_953_125) * std::f32::consts::PI - std::f32::consts::PI;
                let mut e = q;
                let mut m = q - q.sin() * 0.8;
                while (m - q).abs() > 0.000_01 {
                    e += (q - m) * 0.2;
                    m = e - e.sin() * 0.8;
                }
                e
            })
            .collect();
        Special { x: 0.0, z: 0.0, magnitude: 0.0, maximum: 1.0, timer: 0, phase: 2, spawned: 0, kind: Kind::Tsunami, depth: 0.0, table }
    }
}

/// A special wave rises and falls by this much a tick (1/1800).
const SPECIAL_STEP: f32 = 0.000_555_555_57;

impl Special {
    /// Starts one (`sub_1405A4F60` / `sub_1405A5160`, without their walk
    /// to deep water): the magnitude it rises to is kept to 0.03 .. 1, it
    /// holds 18000 ticks.
    pub fn start(&mut self, kind: Kind, x: f32, z: f32, magnitude: f32, tick: u32) {
        self.kind = kind;
        self.x = x;
        self.z = z;
        self.magnitude = 0.0;
        self.maximum = if magnitude <= 0.03 {
            0.03
        } else if magnitude >= 1.0 {
            1.0
        } else {
            magnitude
        };
        self.timer = 18_000;
        self.phase = 0;
        self.spawned = tick;
    }

    /// Whether one of `magnitude` may be started now (`sub_1401D1A50`):
    /// none runs, or it is larger than the running one's most.
    pub fn may_start(&self, magnitude: f32) -> bool {
        self.magnitude == 0.0 && self.phase == 2 || magnitude > self.maximum
    }

    /// One as the original's handlers write it (`O+736188`..): at
    /// (`x`, `z`), now of `magnitude`, rising to `maximum`, holding 18000
    /// ticks once there, begun at the sea's tick `spawned`.
    pub fn set(&mut self, kind: Kind, x: f32, z: f32, magnitude: f32, maximum: f32, spawned: u32) {
        self.kind = kind;
        self.x = x;
        self.z = z;
        self.magnitude = magnitude;
        self.maximum = maximum;
        self.timer = 18_000;
        self.phase = 0;
        self.spawned = spawned;
    }

    /// Request 59: it fades from now.
    pub fn cancel(&mut self) {
        if self.magnitude != 0.0 || self.phase != 2 {
            self.timer = 0;
            self.phase = 2;
        }
    }

    /// One tick of it (`sub_1401D37D0`, its start).
    fn advance(&mut self, tick: u32) {
        let cap = -self.depth * 0.009;
        let mut phase = self.phase;
        match phase {
            0 => {
                self.magnitude = self.maximum.min(self.magnitude + SPECIAL_STEP);
                if self.magnitude == self.maximum || (self.kind == Kind::Whirlpool && f64::from(cap - self.magnitude) < 0.001) {
                    phase = 1;
                    self.phase = 1;
                }
            }
            1 => {
                if self.timer > 0 {
                    self.timer -= 1;
                } else {
                    phase = 2;
                    self.phase = 2;
                }
            }
            2 => {
                self.magnitude = (self.magnitude - SPECIAL_STEP).max(0.0);
                return;
            }
            _ => {}
        }
        if phase <= 1 && self.timer > 0 && self.kind == Kind::Whirlpool {
            self.magnitude = cap.min(if phase == 1 { self.maximum } else { self.magnitude });
            let a = tick as f32 * 0.0005;
            let (s, c) = a.sin_cos();
            self.x += c * 0.0 - s * 0.05;
            self.z += c * 0.05 + s * 0.0;
        }
    }

    /// What it adds at (`x`, `y`, `z`) (`sub_1401D2B30`, its start): the
    /// height, the water's velocity, and how the place is turned before
    /// the regular waves are looked up there. `tick` is the sea's tick.
    fn at(&self, x: f64, y: f64, z: f64, tick: u32) -> (f32, [f32; 3], [f32; 2]) {
        if self.magnitude <= 0.0 {
            return (0.0, [0.0; 3], [0.0; 2]);
        }
        let (dx, dz) = (x as f32 - self.x, z as f32 - self.z);
        let r = (dz * dz + dx * dx).sqrt();
        let (nx, nz) = if r <= 0.0 { (1.0, 0.0) } else { (dx / r, dz / r) };
        let m = self.magnitude;
        let along = (dz * nz + dx * nx) * 0.01;
        let (height, mut v, shift) = match self.kind {
            Kind::Tsunami => {
                let q = along - (tick.wrapping_sub(self.spawned) as i32 as f32 / 60.0) * 0.2;
                if !(q > -3.041_592_8 && q < 3.041_592_8) {
                    return (0.0, [0.0; 3], [0.0; 2]);
                }
                let at = ((q + std::f32::consts::PI) * 512.0) / std::f32::consts::TAU;
                let i = at as i32 as usize;
                let e0 = self.table[i];
                let e = ((at % 1.0) * (self.table[(i + 1) & 511] - e0) + e0).cos();
                let height = ((1.0 / (q * q + 1.0)) - 0.1) * 100.0 * m;
                let up = (q * 10.0).clamp(-1.0, 1.0);
                (height, [nx * (e + 1.0) * 12.0, (e + 1.0) * up * 12.0, nz * (e + 1.0) * 12.0], [0.0; 2])
            }
            Kind::Whirlpool => {
                let h = along * 0.5;
                if h <= -std::f32::consts::PI || h >= std::f32::consts::PI {
                    (0.0, [0.0; 3], [0.0; 2])
                } else {
                    let swirl = (((h.cos() + 1.0) * 0.5) * m * 500.0) / (r + 50.0);
                    let (s, c) = (-swirl).sin_cos();
                    let shift = [((nx * c - nz * s) * r) - dx, ((nx * s + nz * c) * r) - dz];
                    let a = (1.0 / (h * h + 0.35)).sin() - 0.1;
                    let dip = (0.33 / (along * along + 0.33)) - 0.033;
                    let mv = [-nx, -dip, -nz];
                    let l = (mv[0] * mv[0] + mv[1] * mv[1] + mv[2] * mv[2]).sqrt();
                    let mv = mv.map(|v| v / l);
                    let (rs, rc) = (1.570_796_4f32.sin(), 1.570_796_4f32.cos());
                    let turned = [nx * rc - nz * rs, nx * rs + nz * rc];
                    let mut v = [
                        turned[0] * a * m * 50.0 + mv[0] * a * m * 50.0,
                        mv[1] * a * m * 50.0 + a * 0.0 * m * 50.0,
                        turned[1] * a * m * 50.0 + mv[2] * a * m * 50.0,
                    ];
                    let mut height = 0.0;
                    if along > -std::f32::consts::PI && along < std::f32::consts::PI {
                        height = -dip * 100.0 * m;
                        v[1] -= ((0.01 / (along * along + 0.01)) - 0.001) * m * 500.0;
                    }
                    (height, v, shift)
                }
            }
        };
        let fade = ((y as f32 - (height - 100.0)) / 100.0).clamp(0.0, 1.0);
        for c in &mut v {
            *c *= fade;
        }
        (height, v, shift)
    }
}

/// The sea of a world: its spectrum, the wind it is driven by and the
/// mesh it is now (`O`, game+0x5800).
#[derive(Debug)]
pub struct Ocean {
    deviates: Vec<[C; 2]>,
    /// The spectrum the next mesh is of, and the one the mesh that is
    /// asked is of (a tick behind, as the original's thread is).
    spectrum: Spectrum,
    version: u64,
    active: Spectrum,
    active_version: u64,
    /// The active spectrum makes no waves: there is no mesh to build.
    still: bool,
    /// The most a height of the active spectrum's mesh can be.
    reach: f32,
    wind: [f32; 2],
    amplitude: f32,
    used: ([f32; 2], f32),
    target_wind: [f32; 2],
    target_amplitude: f32,
    /// The tick of the last [`Ocean::advance`] (`O+522420`), the time of
    /// the mesh that is asked and of the one after.
    tick: u32,
    time: f32,
    next_time: f32,
    /// The moments the velocities of those two meshes are taken from:
    /// that of the mesh of the tick before, built here or not, as the
    /// original takes the positions of its last job (`weather_waves.md`
    /// 2.4). Not a sixtieth of a second before `time`: after days of ticks
    /// an f32 of seconds steps by more than that, the time stands in some
    /// ticks and jumps in others, and only from mesh to mesh is the speed
    /// right on the average. Where the clock itself jumped (a new sea), a
    /// sixtieth before: the water would move by the whole jump in a tick.
    before: f32,
    next_before: f32,
    pub special: Special,
    /// The map of the waves' scale over the world (`O+522408`); none: 1.0
    /// everywhere.
    scale: Option<std::sync::Arc<WaveScale>>,
    twiddles: [C; N / 2],
    /// Built on the first question of a tick; a lock, for vehicles whose
    /// sensors ask side by side (the same mesh whoever builds it): read
    /// by every question the mesh as it is can answer, written by the one
    /// that builds it or fills a bucket.
    mesh: std::sync::RwLock<Mesh>,
    /// The mesh of the tick to come, when it was built ahead
    /// ([`Ocean::prepare`]); else the room for it.
    next: std::sync::Mutex<Mesh>,
}

impl Ocean {
    /// The sea of a world with this seed (the world's, `*(a4+552)`).
    pub fn new(seed: u32) -> Self {
        let deviates = gaussians(seed);
        let mut spectrum = Spectrum { h0: Vec::new() };
        spectrum.build(&deviates, START_WIND, START_AMPLITUDE);
        let twiddles = std::array::from_fn(|k| {
            let a = -std::f64::consts::TAU * k as f64 / N as f64;
            [a.cos() as f32, a.sin() as f32]
        });
        let reach = spectrum.reach();
        Ocean {
            deviates,
            reach,
            active: spectrum.clone(),
            spectrum,
            version: 1,
            active_version: 1,
            still: false,
            wind: START_WIND,
            amplitude: START_AMPLITUDE,
            used: (START_WIND, START_AMPLITUDE),
            target_wind: START_WIND,
            target_amplitude: START_AMPLITUDE,
            tick: 0,
            time: 0.0,
            next_time: 0.0,
            before: -1.0 / TICKS_PER_SECOND,
            next_before: -1.0 / TICKS_PER_SECOND,
            special: Special::default(),
            scale: None,
            twiddles,
            mesh: std::sync::RwLock::new(Mesh::default()),
            next: std::sync::Mutex::new(Mesh::default()),
        }
    }

    /// A sea of a single wave, for tests: the spectrum is `amplitude` at
    /// row `i`, column `j` (wave number `((j - 32), (i - 32)) * 2 pi / 250`)
    /// and nothing else, and it stays so while no weather is given to it
    /// ([`Ocean::set_params`]). The surface is then `amplitude` times a
    /// cosine along that wave number, moved sideways by as much.
    pub fn one_wave(i: usize, j: usize, amplitude: f32) -> Ocean {
        let mut ocean = Ocean::new(1);
        for spectrum in [&mut ocean.spectrum, &mut ocean.active] {
            spectrum.h0.iter_mut().for_each(|h| *h = [0.0; 4]);
            spectrum.h0[N * (i % N) + j % N] = [amplitude, 0.0, 0.0, 0.0];
        }
        ocean.version += 1;
        ocean.active_version = ocean.version;
        ocean.still = ocean.active.is_still();
        ocean.reach = ocean.active.reach();
        ocean
    }

    /// What the weather gives the waves: event 138's three values (`O+49188`
    /// .. = the first two times 60, the third).
    pub fn set_params(&mut self, params: [f32; 3]) {
        self.target_wind = [params[0] * crate::weather::WAVE_WIND_SCALE, params[1] * crate::weather::WAVE_WIND_SCALE];
        self.target_amplitude = params[2];
    }

    pub fn wind(&self) -> [f32; 2] {
        self.wind
    }

    /// Gives the sea the map of its waves' scale over the world (the
    /// host's, [`WaveScale::of_host`]), or takes it away.
    pub fn set_scale(&mut self, scale: Option<std::sync::Arc<WaveScale>>) {
        self.scale = scale;
    }

    /// The scale of the waves at a place (`sub_1401D3580`): the map's, 1.0
    /// without one.
    pub fn scale_at(&self, x: f64, z: f64) -> f32 {
        self.scale.as_ref().map_or(WAVE_SCALE, |map| map.at(x, z))
    }

    pub fn amplitude(&self) -> f32 {
        self.amplitude
    }

    /// No water stands higher than this, now: the most the waves can
    /// reach, and a rogue wave's or whirlpool's most. Above it a body needs
    /// no patch of the sea and builds no mesh.
    pub fn highest(&self) -> f64 {
        f64::from(self.reach * WAVE_SCALE.abs() + self.special.magnitude.abs() * 100.0)
    }

    /// The tick of the last [`Ocean::advance`] (`O+522420`).
    pub fn tick(&self) -> u32 {
        self.tick
    }

    /// The time in seconds of the waves that are asked this tick.
    pub fn time(&self) -> f32 {
        self.time
    }

    /// One tick (`sub_1401D37D0`): the special wave; the mesh that will
    /// be asked is the one started last tick; the wind and amplitude close
    /// in on the weather's, the spectrum follows them; the next mesh is of
    /// `tick` / 60 s.
    pub fn advance(&mut self, tick: u32) {
        self.special.advance(tick);
        self.time = self.next_time;
        self.before = self.next_before;
        if self.active_version != self.version {
            self.active.clone_from(&self.spectrum);
            self.active_version = self.version;
            self.still = self.active.is_still();
            self.reach = self.active.reach();
        }
        // The mesh built ahead for this tick, when there is one.
        let mesh = self.mesh.get_mut().unwrap_or_else(|e| e.into_inner());
        let next = self.next.get_mut().unwrap_or_else(|e| e.into_inner());
        if next.is_of(self.active_version, [self.before, self.time]) {
            std::mem::swap(mesh, next);
        }
        let follows = tick == self.tick.wrapping_add(1);
        self.tick = tick;
        let d = [self.target_wind[0] - self.wind[0], self.target_wind[1] - self.wind[1]];
        let gap = (d[0] * d[0] + d[1] * d[1]).sqrt();
        let a_gap = self.target_amplitude - self.amplitude;
        if gap > WIND_DEADBAND {
            let k = gap.clamp(0.0, WIND_STEP) / gap;
            self.wind = [k * d[0] + self.wind[0], k * d[1] + self.wind[1]];
        }
        self.amplitude += a_gap.clamp(-AMPLITUDE_STEP, AMPLITUDE_STEP);
        if (self.wind, self.amplitude) != self.used {
            self.used = (self.wind, self.amplitude);
            self.spectrum.build(&self.deviates, self.wind, self.amplitude);
            self.version += 1;
        }
        self.next_time = tick as f32 / TICKS_PER_SECOND;
        self.next_before = if follows { self.time } else { self.next_time - 1.0 / TICKS_PER_SECOND };
    }

    /// The mesh being asked, when it is this moment's: many places can be
    /// asked while it is held ([`Ocean::water_held`]).
    fn hold(&self) -> Option<std::sync::RwLockReadGuard<'_, Mesh>> {
        let mesh = self.mesh.read().unwrap_or_else(|e| e.into_inner());
        mesh.is_of(self.active_version, [self.before, self.time]).then_some(mesh)
    }

    /// The water at a place (`sub_1401D2B30`).
    pub fn water(&self, at: [f64; 3]) -> Water {
        self.water_held(&mut None, at)
    }

    /// [`Ocean::water`], with the mesh as it was held for the place asked
    /// before: the bodies' patches are asked side by side, and a lock for
    /// each of their 36 places would be passed from core to core.
    fn water_held<'a>(&'a self, held: &mut Option<std::sync::RwLockReadGuard<'a, Mesh>>, at: [f64; 3]) -> Water {
        let (extra, extra_velocity, shift) = self.special.at(at[0], at[1], at[2], self.tick);
        let x = (f64::from(shift[0]) + at[0]) as f32;
        let z = (f64::from(shift[1]) + at[2]) as f32;
        let wrap = |v: f32| ((v + SIZE * 0.5) - ((v + SIZE * 0.5) / SIZE).floor() * SIZE) + -(SIZE * 0.5);
        let (x, z) = (wrap(x), wrap(z));
        if self.still {
            // No waves (the weather gives the sea no amplitude): the mesh
            // would be flat at 0 and at rest, so it is not built. (The
            // original's first mesh after the waves died would still move,
            // from what was before it, for one tick.)
            return Water { height: extra, velocity: extra_velocity };
        }
        if held.is_none() {
            *held = self.hold();
        }
        let (y, velocity) = match held.as_ref().and_then(|mesh| mesh.under_filled(x, z)) {
            Some(found) => found,
            None => {
                // Not held while it is changed.
                *held = None;
                let mut mesh = self.mesh.write().unwrap_or_else(|e| e.into_inner());
                if !mesh.is_of(self.active_version, [self.before, self.time]) {
                    mesh.build(&self.active, self.active_version, [self.before, self.time], &self.twiddles);
                }
                mesh.under(x, z)
            }
        }
        .unwrap_or((0.0, [0.0; 3]));
        // `scale * y` (f32 by f64) and the special wave's height added in
        // f64, then stored as f32 (0x1401D2B30: `*a5 = v59 + *a5`).
        let height = (f64::from(self.scale_at(at[0], at[2])) * y + f64::from(extra)) as f32;
        let fade = ((at[1] as f32 - (height - VELOCITY_DEPTH)) / VELOCITY_DEPTH).clamp(0.0, 1.0);
        Water { height, velocity: std::array::from_fn(|i| velocity[i] * fade + extra_velocity[i]) }
    }

    /// How high the water stands at (`x`, `z`).
    pub fn height(&self, x: f64, z: f64) -> f64 {
        f64::from(self.water([x, 0.0, z]).height)
    }

    /// Builds the mesh the next tick will ask, when this tick's was asked:
    /// the next [`Ocean::advance`] makes it the mesh that is asked, with
    /// the buckets this tick's questions looked in filled already (only
    /// those: a bucket filled ahead and never asked is not carried on). It is the
    /// mesh the first question of that tick would build - of the spectrum
    /// as it is now and of the time `advance` set for it - only made while
    /// the tick has nothing else to do (its physics step is in the air).
    /// Nothing when nobody asked the sea this tick, it makes no waves, or
    /// the mesh is there already.
    pub fn prepare(&self) {
        // `SW_SEA_AHEAD=0`: not built ahead (for measuring what it saves).
        static AHEAD: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        if !*AHEAD.get_or_init(|| std::env::var("SW_SEA_AHEAD").map_or(true, |v| v != "0")) {
            return;
        }
        let now = self.mesh.read().unwrap_or_else(|e| e.into_inner());
        if !now.is_of(self.active_version, [self.before, self.time]) || self.spectrum.is_still() {
            return;
        }
        // A mesh made ahead is there without anybody having asked: that alone
        // would have the sea built for ever after its first question.
        if !now.asked.iter().any(|a| a.load(std::sync::atomic::Ordering::Relaxed)) {
            return;
        }
        let mut next = self.next.lock().unwrap_or_else(|e| e.into_inner());
        if next.is_of(self.version, [self.next_before, self.next_time]) {
            return;
        }
        next.build_after(Some(&now), &self.spectrum, self.version, [self.next_before, self.next_time], &self.twiddles);
        next.fill_as(&now);
    }

    /// The patch of a body whose box in the world is `low` .. `high`
    /// (`sub_140209C70`).
    pub fn patch(&self, low: [f64; 3], high: [f64; 3]) -> Patch {
        let x0 = ((low[0] as f32 - 0.25) / SPACING).floor() * SPACING;
        let z0 = ((low[2] as f32 - 0.25) / SPACING).floor() * SPACING;
        let count = |hi: f64, origin: f32| {
            let n = (((((hi as f32 + 0.25) / SPACING).ceil() * SPACING - origin) / SPACING) + 0.5).floor() as i32;
            let n = n.max(1) as u32;
            if n > PATCH_MAX {
                (PATCH_MAX, (n as f32 / PATCH_MAX as f32) * SPACING)
            } else {
                (n, SPACING)
            }
        };
        let ((nx, sx), (nz, sz)) = (count(high[0], x0), count(high[2], z0));
        let mut held = None;
        let mut patch = Patch { x0, z0, nx, nz, sx, sz, points: [[0.0; 3]; PATCH_POINTS], velocities: [[0.0; 3]; PATCH_POINTS], planes: [[0.0; 6]; PATCH_TRIANGLES], low: 0.0, high: 0.0 };
        for i in 0..=nx {
            for j in 0..=nz {
                let (x, z) = (f64::from(i as f32 * sx + x0), f64::from(j as f32 * sz + z0));
                let w = self.water_held(&mut held, [x, 0.0, z]);
                let n = (i * (nz + 1) + j) as usize;
                patch.points[n] = [x, f64::from(w.height), z];
                patch.velocities[n] = w.velocity;
                let h = w.height;
                if n == 0 {
                    (patch.low, patch.high) = (h, h);
                } else {
                    patch.low = patch.low.min(h);
                    patch.high = patch.high.max(h);
                }
            }
        }
        patch.fix();
        patch
    }
}

/// Cells a side of a body's patch, at most.
const PATCH_MAX: u32 = 5;
const PATCH_POINTS: usize = ((PATCH_MAX + 1) * (PATCH_MAX + 1)) as usize;
const PATCH_TRIANGLES: usize = (2 * PATCH_MAX * PATCH_MAX) as usize;

/// The water over a body's box, sampled at most 6 x 6 times
/// (`sub_140209C70`); heights in it by the plane of a triangle
/// (`sub_14020A530`). No allocation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Patch {
    x0: f32,
    z0: f32,
    nx: u32,
    nz: u32,
    sx: f32,
    sz: f32,
    points: [[f64; 3]; PATCH_POINTS],
    velocities: [[f32; 3]; PATCH_POINTS],
    /// Per triangle (2 per cell, as the lookup numbers them): a corner and
    /// the plane's normal, unscaled, worked out once.
    planes: [[f64; 6]; PATCH_TRIANGLES],
    /// The lowest and highest of the sampled heights.
    pub low: f32,
    pub high: f32,
}

impl Patch {
    /// Works out each triangle's plane from its corners (sub_14020A530's
    /// triangle 2 (j + i nz) + (fx <= fz)): T0 = (b, a+1, b+1), T1 = (a+1, b, a).
    fn fix(&mut self) {
        for i in 0..self.nx {
            for j in 0..self.nz {
                let a = (i * (self.nz + 1) + j) as usize;
                let b = a + self.nz as usize + 1;
                for (second, corners) in [(0, [b, a + 1, b + 1]), (1, [a + 1, b, a])] {
                    let p = corners.map(|n| self.points[n]);
                    let e1 = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
                    let e2 = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
                    let n = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
                    self.planes[2 * (j + i * self.nz) as usize + second] = [p[0][0], p[0][1], p[0][2], n[0], n[1], n[2]];
                }
            }
        }
    }

    /// The height of triangle 	riangle's plane at (x, z).
    #[inline]
    fn plane_height(&self, triangle: usize, x: f64, z: f64) -> f64 {
        let [px, py, pz, n0, n1, n2] = self.planes[triangle];
        py - (n0 * (x - px) + n2 * (z - pz)) / n1
    }

    /// The height of the water at (`x`, `z`) and how it moves there, or
    /// `None` outside the patch.
    pub fn water(&self, x: f64, z: f64) -> Option<(f64, [f32; 3])> {
        let (dx, dz) = (x - f64::from(self.x0), z - f64::from(self.z0));
        if !(dx > 0.0 && f64::from(self.nx as f32 * self.sx) > dx && dz > 0.0 && f64::from(self.nz as f32 * self.sz) > dz) {
            return None;
        }
        let (i, j) = ((dx / f64::from(self.sx)) as u32, (dz / f64::from(self.sz)) as u32);
        let fx = (dx - f64::from(i as f32 * self.sx)) as f32;
        let fz = (dz - f64::from(j as f32 * self.sz)) as f32;
        let a = (i * (self.nz + 1) + j) as usize;
        let b = a + self.nz as usize + 1;
        let second = fx <= fz;
        let corners = if second { [a + 1, b, a] } else { [b, a + 1, b + 1] };
        let height = self.plane_height(2 * (j + i * self.nz) as usize + usize::from(second), x, z);
        let v = corners.map(|n| self.velocities[n]);
        Some((height, std::array::from_fn(|k| (v[0][k] + v[1][k] + v[2][k]) / 3.0)))
    }

    /// The height of the water at (`x`, `z`); 0 outside, as the original.
    pub fn height(&self, x: f64, z: f64) -> f64 {
        self.water(x, z).map_or(0.0, |w| w.0)
    }

    /// The lookup the hull's skin makes (`sub_14020A530`, all its
    /// outputs): the height, the way the surface looks (the normal of the
    /// triangle the place falls in, of length one and upward [I: the
    /// original keeps it with the triangle, +120]) and how the water
    /// moves there. Outside the patch: height 0, no normal, no motion, as
    /// the original leaves its outputs.
    pub fn surface(&self, x: f64, z: f64) -> (f64, [f32; 3], [f32; 3]) {
        let (dx, dz) = (x - f64::from(self.x0), z - f64::from(self.z0));
        if !(dx > 0.0 && f64::from(self.nx as f32 * self.sx) > dx && dz > 0.0 && f64::from(self.nz as f32 * self.sz) > dz) {
            return (0.0, [0.0; 3], [0.0; 3]);
        }
        let (i, j) = ((dx / f64::from(self.sx)) as u32, (dz / f64::from(self.sz)) as u32);
        let fx = (dx - f64::from(i as f32 * self.sx)) as f32;
        let fz = (dz - f64::from(j as f32 * self.sz)) as f32;
        let a = (i * (self.nz + 1) + j) as usize;
        let b = a + self.nz as usize + 1;
        let second = fx <= fz;
        let corners = if second { [a + 1, b, a] } else { [b, a + 1, b + 1] };
        let plane = self.planes[2 * (j + i * self.nz) as usize + usize::from(second)];
        let n = [plane[3], plane[4], plane[5]];
        let height = self.plane_height(2 * (j + i * self.nz) as usize + usize::from(second), x, z);
        let size = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt() * n[1].signum();
        let normal = n.map(|v| (v / size) as f32);
        let v = corners.map(|n| self.velocities[n]);
        (height, normal, std::array::from_fn(|k| (v[0][k] + v[1][k] + v[2][k]) / 3.0))
    }
}

/// A body's patch is the water its buoyancy asks
/// (`crate::buoyancy::under`): the plane heights, and the range of the
/// sampled heights (what the original's "deep" test takes, `B+1944`..).
impl crate::buoyancy::Surface for Patch {
    fn height(&self, x: f64, z: f64) -> f64 {
        Patch::height(self, x, z)
    }

    /// The heights over the stretch from `lo` to `hi` (x, z): from the
    /// cells of the patch it touches. A height in a cell is on the plane of
    /// three of its corners, which the original may take beyond its
    /// triangle (see [`Patch::water`]): at most the corners' spread beyond
    /// them. Outside the patch the water is at 0.
    fn range(&self, lo: [f64; 2], hi: [f64; 2]) -> (f64, f64) {
        let (sx, sz) = (f64::from(self.sx), f64::from(self.sz));
        let (dx0, dx1) = (lo[0] - f64::from(self.x0), hi[0] - f64::from(self.x0));
        let (dz0, dz1) = (lo[1] - f64::from(self.z0), hi[1] - f64::from(self.z0));
        let (nx, nz) = (self.nx as i64, self.nz as i64);
        let (i0, i1) = ((dx0 / sx).floor() as i64, (dx1 / sx).floor() as i64);
        let (j0, j1) = ((dz0 / sz).floor() as i64, (dz1 / sz).floor() as i64);
        let (mut low, mut high) = (f64::MAX, f64::MIN);
        let (wide, deep) = (f64::from(self.nx as f32 * self.sx), f64::from(self.nz as f32 * self.sz));
        if dx0 <= 0.0 || dz0 <= 0.0 || dx1 >= wide || dz1 >= deep {
            (low, high) = (0.0, 0.0);
        }
        // In each cell the stretch covers, each of the cell's two planes
        // at the corners of the part of the stretch in the cell: a plane's
        // heights over a rectangle lie between those at its corners, and
        // the part where either plane is used lies within it.
        for i in i0.max(0)..=i1.min(nx - 1) {
            for j in j0.max(0)..=j1.min(nz - 1) {
                let (cx0, cz0) = (f64::from(self.x0) + i as f64 * sx, f64::from(self.z0) + j as f64 * sz);
                let xs = [lo[0].max(cx0), hi[0].min(cx0 + sx)];
                let zs = [lo[1].max(cz0), hi[1].min(cz0 + sz)];
                let cell = (j + i * nz) as usize;
                for triangle in [2 * cell, 2 * cell + 1] {
                    for x in xs {
                        for z in zs {
                            let h = self.plane_height(triangle, x, z);
                            low = low.min(h);
                            high = high.max(h);
                        }
                    }
                }
            }
        }
        if low > high {
            return (f64::from(self.low), f64::from(self.high));
        }
        // Room for the rounding of the same sums at other places.
        (low - 1e-9, high + 1e-9)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A place no int of the map's texels holds is looked up at its first
    /// one, as `cvttss2si` has it, on either side.
    #[test]
    fn the_map_of_the_waves_has_an_end() {
        let map = WaveScale::of_client([(0, 0)]);
        assert!(map.at(0.0, 0.0) < 0.5 && map.at(100_000.0, 0.0) == 1.0);
        for far in [1e9, 4.4e12, 5e12, 1e300, f64::INFINITY, f64::NAN] {
            for at in [[far, 0.0], [0.0, far], [-far, -far]] {
                map.at(at[0], at[1]);
            }
        }
    }

    /// The mesh built ahead ([`Ocean::prepare`]) is the mesh the first
    /// question of the next tick would build: two seas of one seed under a
    /// wind that changes, one asked as it comes, the other prepared after
    /// each tick's questions (and once asked again after preparing, as a
    /// part of the tick after its physics step would), answer every
    /// question with the same bits.
    #[test]
    fn a_mesh_built_ahead_answers_as_one_built_when_asked() {
        let (mut lazy, mut ahead) = (Ocean::new(7), Ocean::new(7));
        let places = [[3.0, 0.0, 4.0], [-110.5, 1.0, 17.25], [60.0, -2.0, -99.0], [124.9, 0.0, 124.9], [-0.1, 0.0, 300.0]];
        for tick in 1..=240u32 {
            // The weather turns and rises, dies away for a while, comes back.
            let params = match tick {
                0..=60 => [0.05, 0.02, 0.6],
                61..=120 => [-0.03, 0.08, 1.0],
                121..=170 => [0.0, 0.0, 0.0],
                _ => [0.04, -0.06, 0.8],
            };
            for sea in [&mut lazy, &mut ahead] {
                sea.set_params(params);
                sea.advance(tick);
            }
            // Some ticks the sea is not asked at all.
            if tick % 7 == 3 {
                continue;
            }
            for (k, at) in places.iter().enumerate() {
                let at = [at[0] + f64::from(tick) * 0.37, at[1], at[2] - f64::from(tick) * 0.11 * k as f64];
                let (a, b) = (lazy.water(at), ahead.water(at));
                assert_eq!((a.height.to_bits(), a.velocity.map(f32::to_bits)), (b.height.to_bits(), b.velocity.map(f32::to_bits)), "tick {tick} place {k}");
            }
            ahead.prepare();
            if tick % 5 == 0 {
                let at = [9.0 + f64::from(tick), 0.0, -31.0];
                let (a, b) = (lazy.water(at), ahead.water(at));
                assert_eq!((a.height.to_bits(), a.velocity.map(f32::to_bits)), (b.height.to_bits(), b.velocity.map(f32::to_bits)), "tick {tick}, after preparing");
            }
        }
    }

    /// What the sea answers does not depend on whether it was asked the tick
    /// before: one asked every tick and one asked now and then, at tick
    /// numbers a server reaches in an hour, give the same bits.
    #[test]
    fn the_seas_answers_do_not_depend_on_who_asked_before() {
        for start in [1u32, 17_000, 216_000, 5_000_000, 12_000_000, 20_000_000, 40_000_000] {
            let (mut always, mut seldom) = (Ocean::new(7), Ocean::new(7));
            for tick in start..start + 150 {
                for sea in [&mut always, &mut seldom] {
                    sea.set_params([0.05, 0.02, if tick < start + 60 { 0.6 } else { 0.9 }]);
                    sea.advance(tick);
                }
                let at = [3.0 + f64::from(tick % 97), 0.0, -8.0];
                let a = always.water(at);
                if tick % 5 != 2 && tick % 11 > 3 {
                    let b = seldom.water(at);
                    assert_eq!((a.height.to_bits(), a.velocity.map(f32::to_bits)), (b.height.to_bits(), b.velocity.map(f32::to_bits)), "tick {tick}");
                }
                always.prepare();
                seldom.prepare();
            }
        }
    }

    /// The water moves as fast after a week of ticks as after an hour: the
    /// speeds of a second, as large as they are together, stay what they
    /// were, though an f32 of seconds then stands for ticks and jumps.
    #[test]
    fn the_water_still_moves_after_a_week() {
        let speed = |start: u32| {
            let mut sea = Ocean::new(7);
            let mut sum = 0.0;
            for tick in start..start + 1200 {
                sea.set_params([0.05, 0.02, 0.6]);
                sea.advance(tick);
                if tick > start + 600 {
                    let v = sea.water([20.0, 0.0, 30.0]).velocity;
                    let w = sea.water([-60.0, 0.0, 10.0]).velocity;
                    sum += f64::from(v[1].abs() + w[1].abs());
                }
            }
            sum / 1200.0
        };
        let hour = speed(216_000);
        for days in [2u32, 4, 7] {
            let then = speed(days * 24 * 216_000);
            assert!((then / hour - 1.0).abs() < 0.35, "{days} days: {then} against {hour}");
        }
    }

    /// A sea nobody asks any more is not built any more: a mesh made ahead
    /// is taken at the next tick whether or not somebody then asks it, and
    /// is no reason for another one by itself.
    #[test]
    fn a_sea_that_is_no_longer_asked_is_not_built_ahead() {
        let mut sea = Ocean::new(7);
        for tick in 1..=30u32 {
            sea.set_params([0.05, 0.02, 0.6]);
            sea.advance(tick);
            if tick < 20 {
                sea.height(3.0, 4.0);
            }
            sea.prepare();
            let next = sea.next.lock().unwrap();
            assert_eq!(next.is_of(sea.version, [sea.next_before, sea.next_time]), tick < 20, "tick {tick}");
        }
    }

    /// One island at tile (0, 0): the four texels round the corner
    /// (128, 128) take (0.1 + 0.9 * 0.7071 / 6) * 255 = 52; 6.5 texels
    /// away the full 255; the world's (0, 0) is the middle of those four.
    #[test]
    fn an_island_pulls_the_waves_down_round_it() {
        let map = WaveScale::of_host([(0, 0)]);
        for (x, z) in [(127, 127), (128, 127), (127, 128), (128, 128)] {
            assert_eq!(map.texel(x, z), 52, "({x}, {z})");
        }
        // d = |(128 - 129.5, 128 - 128.5)| = 1.58: (0.1 + 0.9 * 0.2635) * 255 = 85.
        assert_eq!(map.texel(129, 128), 85);
        assert_eq!(map.texel(134, 128), 255);
        assert_eq!(map.texel(128, 121), 255);
        assert!((map.at(0.0, 0.0) - 52.0 / 255.0).abs() < 1e-6, "{}", map.at(0.0, 0.0));
        // Half way between texel middles 127 and 128 in x, on 128's in z.
        let x = 0.0;
        let z = ((128.0f64 + 0.5) / 256.0 - 0.5) / f64::from(SCALE_TEXTURE);
        assert!((map.at(x, z) - 52.0 / 255.0).abs() < 1e-5, "{}", map.at(x, z));
        // Far out at sea, and beyond the map's edge, the full waves.
        assert_eq!(map.at(60_000.0, -40_000.0), 1.0);
        assert_eq!(map.at(1.0e6, 1.0e6), 1.0);
        // The client's map of the same island is the same.
        assert_eq!(WaveScale::of_client([(0, 0)]), map);
    }

    /// Islands side by side: the host lowers the texels below 76 with no
    /// neighbour above 76 to 32 (`sub_140485E40`, the pass after the
    /// stamps); a client's map from event 67 keeps them.
    #[test]
    fn the_host_lowers_the_middles_of_island_groups() {
        let group: Vec<(i32, i32)> = (-1..=1).flat_map(|x| (-1..=1).map(move |z| (x, z))).collect();
        let host = WaveScale::of_host(group.iter().copied());
        let client = WaveScale::of_client(group.iter().copied());
        // Texel (128, 128): 0.71 from the corner of tile (0, 0): 52 on the
        // client; every neighbour is within 1.6 of some corner, not above 76.
        assert_eq!(client.texel(128, 128), 52);
        assert_eq!(host.texel(128, 128), 32);
        let lowered = (0..256).flat_map(|z| (0..256).map(move |x| (x, z))).filter(|&(x, z)| host.texel(x, z) != client.texel(x, z)).count();
        assert!(lowered > 0 && lowered < 40, "{lowered}");
        assert!((0..256).all(|z| (0..256).all(|x| host.texel(x, z) <= client.texel(x, z))));
        // An island beyond the host's grid of -127 ..= 127 is left out
        // there, not on a client.
        assert_eq!(WaveScale::of_host([(128, 0)]).texel(255, 128), 255);
        assert!(WaveScale::of_client([(128, 0)]).texel(255, 128) < 255);
    }

    /// The water's height is the mesh's times the map's scale at the place.
    #[test]
    fn the_waves_are_scaled_by_the_map() {
        let mut full = Ocean::new(29_718);
        let mut scaled = Ocean::new(29_718);
        scaled.set_scale(Some(std::sync::Arc::new(WaveScale::of_host([(0, 0)]))));
        for tick in 1..=120 {
            for sea in [&mut full, &mut scaled] {
                sea.set_params([0.1, 0.2, 5.0e-5]);
                sea.advance(tick);
            }
        }
        let mut most = 0.0f64;
        for (x, z) in [(0.0, 0.0), (300.0, -200.0), (1500.0, 700.0), (60_000.0, 0.0)] {
            let s = f64::from(scaled.scale_at(x, z));
            let (h, hs) = (full.height(x, z), scaled.height(x, z));
            assert!((hs - s * h).abs() < 1e-5 * (1.0 + h.abs()), "({x}, {z}): {hs} against {s} x {h}");
            most = most.max(h.abs());
        }
        assert!(most > 0.01, "the waves are there: {most}");
        assert_eq!(full.scale_at(0.0, 0.0), 1.0);
        assert!(scaled.scale_at(0.0, 0.0) < 0.21);
    }

    /// Rounding a whole number of cells as the original does gives that
    /// number ([`Mesh::cells_of`]), as far as f32 has halves; a vertex is
    /// never more than some cells off the mesh.
    #[test]
    fn whole_cells_round_to_themselves() {
        for cell in (-70_000..70_000).map(|c| c as f32).chain([1e6, 4_194_303.0, -1e6, -4_194_303.0]) {
            assert_eq!((((cell - 0.1) + 0.5).floor() as i32, ((cell + 0.1) + 0.5).floor() as i32), (cell as i32, cell as i32), "{cell}");
        }
    }

    /// What building a mesh costs, in its parts (for a release build's
    /// numbers: `remote-test.ps1 -Release`).
    #[test]
    fn what_a_mesh_costs() {
        let mut ocean = Ocean::new(29_718);
        ocean.set_params([0.0, 0.07, 5.0e-5]);
        for tick in 1..20 {
            ocean.advance(tick);
        }
        let mut mesh = Mesh::default();
        let rounds = 200u32;
        let started = std::time::Instant::now();
        for round in 0..rounds {
            Mesh::vertices(&mut mesh.scratch, &ocean.active, round as f32 / 60.0, &ocean.twiddles, &mut mesh.positions);
        }
        let vertices = started.elapsed();
        let started = std::time::Instant::now();
        for _ in 0..rounds {
            mesh.sort(&[true; CELLS * CELLS]);
        }
        let sorting = started.elapsed();
        // Each bucket filled by itself holds what sorting them all puts
        // in it, in the same order.
        let all = mesh.buckets.clone();
        let mut alone = Mesh { positions: mesh.positions.clone(), ..Mesh::default() };
        alone.moved = mesh.moved;
        let base = |m: usize| f64::from((m as f32 - 32.0) * SPACING);
        alone.moved = [0.0; 2];
        for r in 0..V {
            for c in 0..V {
                let p = alone.positions[V * r + c];
                alone.moved[0] = alone.moved[0].max((p[0] - base(c)).abs());
                alone.moved[1] = alone.moved[1].max((p[2] - base(r)).abs());
            }
        }
        for at in 0..CELLS * CELLS {
            alone.fill(at);
            assert_eq!(alone.buckets[at], all[at], "bucket {at}");
        }
        // And sorted only into some, those hold the same and no other is
        // touched.
        let wanted: Vec<bool> = (0..CELLS * CELLS).map(|at| at % 7 < 2).collect();
        let mut some = Mesh { positions: mesh.positions.clone(), ..Mesh::default() };
        some.sort(&wanted);
        for at in 0..CELLS * CELLS {
            assert_eq!(some.filled[at], wanted[at]);
            assert!(if wanted[at] { some.buckets[at] == all[at] } else { some.buckets[at].is_empty() }, "bucket {at}");
        }
        let started = std::time::Instant::now();
        for _ in 0..rounds {
            alone.filled.iter_mut().for_each(|f| *f = false);
            for at in [0, 33, 66, 99, 500, 501, 532, 533, 1000] {
                alone.fill(at);
            }
        }
        let nine = started.elapsed();
        println!("physics: nine buckets filled by themselves: {:.1} us (moved at most {:.2?} m)", nine.as_secs_f64() * 1e6 / f64::from(rounds), alone.moved);
        let started = std::time::Instant::now();
        let mut sum = 0.0;
        for tick in 20..20 + rounds {
            ocean.advance(tick);
            sum += ocean.height(3.0, 4.0);
        }
        let whole = started.elapsed();
        let us = |d: std::time::Duration| d.as_secs_f64() * 1e6 / f64::from(rounds);
        println!(
            "physics: a mesh of the waves: vertices (3 FFTs) {:.1} us, buckets {:.1} us; a tick of the sea with one height {:.1} us ({sum:.2})",
            us(vertices),
            us(sorting),
            us(whole)
        );
    }

    /// The ranges a patch gives for stretches of it let buoyancy skip
    /// groups of cells and still count what counting every cell does.
    #[test]
    fn a_patch_ranges_hold_its_heights() {
        let mut ocean = Ocean::new(29_718);
        ocean.set_params([0.0, 0.4, 5.0e-5]);
        for tick in 1..200 {
            ocean.advance(tick);
        }
        let voxel = f64::from(crate::definition::VOXEL);
        let mut cells = Vec::new();
        for x in 0..120 {
            for y in 0..12 {
                for z in 0..40 {
                    cells.push([x as f32 * 0.25, y as f32 * 0.25, z as f32 * 0.25]);
                }
            }
        }
        let tree = crate::buoyancy::CellTree::new(&cells);
        let turn = [[0.96, -0.28, 0.0], [0.28, 0.96, 0.0], [0.0, 0.0, 1.0]];
        let (origin, at) = ([15.0, 1.5, 5.0], [7.3, 0.1, -12.9]);
        let (low, high) = tree.world_box(origin, at, turn).unwrap();
        let patch = ocean.patch(low, high);
        let grouped = tree.under(origin, at, turn, &patch);
        let mut amount = 0.0;
        for c in &cells {
            let d = [0, 1, 2].map(|i| f64::from(c[i]) - origin[i]);
            let p = [0, 1, 2].map(|i| at[i] + turn[i][0] * d[0] + turn[i][1] * d[1] + turn[i][2] * d[2]);
            amount += ((voxel / 2.0 + patch.height(p[0], p[2]) - p[1]) / voxel).clamp(0.0, 1.0);
        }
        println!("physics: a hull of {} cells on waves {:.2} to {:.2} m: {:.3} cells under by groups ({} looked at one by one), {amount:.3} cell by cell", cells.len(), patch.low, patch.high, grouped.cells, grouped.visited);
        assert!((grouped.cells - amount).abs() < 1e-6 * amount.max(1.0) && grouped.visited < cells.len() && amount > 100.0);
        // Every stretch's range holds every height in it.
        use crate::buoyancy::Surface;
        for k in 0..400 {
            let x = low[0] + (high[0] - low[0]) * f64::from(k % 20) / 20.0;
            let z = low[2] + (high[2] - low[2]) * f64::from(k / 20) / 20.0;
            let (lo, hi) = patch.range([x - 0.7, z - 0.4], [x + 0.9, z + 1.1]);
            let h = patch.height(x, z);
            assert!(lo <= h && h <= hi, "{x} {z}: {h} not in {lo}..{hi}");
        }
    }

    #[test]
    fn a_patch_is_a_surface_for_buoyancy() {
        use crate::buoyancy::Surface;
        let ocean = Ocean::new(29_718);
        let patch = ocean.patch([-2.0, 0.0, -2.0], [2.0, 1.0, 2.0]);
        let (low, high) = patch.range([-2.0, -2.0], [2.0, 2.0]);
        assert!(low <= high && Surface::height(&patch, 0.5, 0.5) == patch.height(0.5, 0.5));
    }

    fn close(a: f64, b: f64, by: f64) -> bool {
        (a - b).abs() <= by
    }

    /// A sea whose spectrum is one wave: h0 = `a` at row `i`, column `j`.
    fn one_wave(i: usize, j: usize, a: f32) -> Ocean {
        let mut ocean = Ocean::new(1);
        ocean.active.h0.iter_mut().for_each(|h| *h = [0.0; 4]);
        ocean.active.h0[N * i + j] = [a, 0.0, 0.0, 0.0];
        ocean.active_version = 99;
        ocean
    }

    #[test]
    fn the_deviates_follow_msvc_rand() {
        // Worked out by hand from 214013 s + 2531011 and the polar method:
        // seed 29718 gives (-0.52023572, 0.12437329) then (1.37775815, 0.47178945).
        let g = gaussians(29_718);
        let want = [[-0.520_235_7, 0.124_373_29], [1.377_758_1, 0.471_789_45]];
        for (got, want) in g[0].iter().zip(want) {
            assert!(close(f64::from(got[0]), f64::from(want[0]), 1e-6) && close(f64::from(got[1]), f64::from(want[1]), 1e-6), "{:?}", g[0]);
        }
        assert_eq!(g.len(), 65 * 65);
    }

    #[test]
    fn the_phillips_law_by_hand() {
        // Wind 4.2 m/s along +z, k = 10 * 2pi/250 along it: l = 4.2^2/9.8,
        // P = 5e-5 exp(-1/(k l)^2) / k^4 = 9.461e-5, sqrt(P/2) = 0.0068779.
        let k = 10.0 * std::f32::consts::TAU / SIZE;
        let a = amplitude(0.0, k, [0.0, 4.2], 5.0e-5);
        assert!(close(f64::from(a), 0.006_877_9, 1e-6), "{a}");
        // Against the wind and across it: nothing; at k = 0 nothing.
        assert_eq!(amplitude(0.0, -k, [0.0, 4.2], 5.0e-5), 0.0);
        assert_eq!(amplitude(k, 0.0, [0.0, 4.2], 5.0e-5), 0.0);
        assert_eq!(amplitude(0.0, 0.0, [0.0, 4.2], 5.0e-5), 0.0);
    }

    #[test]
    fn one_wave_is_a_cosine_running_along_x() {
        // h0 = a at k = (2pi/250, 0) (row 32, column 33), nothing else.
        // The forward FFT e^{-2pi i (32 r + 33 c)/64} times the sign
        // (-1)^(r+c) is a e^{-2pi i c/64}: at the vertex of column c
        // (x = (c-32) 3.90625) y = a cos(2pi c/64 - phi) = -a cos(2pi x/250 - phi),
        // and Dx = -i a gives the sideways shift -a sin(2pi c/64 - phi).
        // phi = floor(sqrt(9.8 k)/0.031415928) * 0.031415928 * t = 15 * 0.031415928 at t = 1 s.
        let a = 0.01;
        let ocean = one_wave(32, 33, a);
        let mut mesh = Mesh::default();
        mesh.build(&ocean.active, 1, [-1.0 / TICKS_PER_SECOND, 0.0], &ocean.twiddles);
        let y = |mesh: &Mesh, c: usize| mesh.positions[V * 10 + c][1];
        assert!(close(y(&mesh, 32), -0.01, 1e-6), "{}", y(&mesh, 32));
        assert!(close(y(&mesh, 0), 0.01, 1e-6), "{}", y(&mesh, 0));
        assert!(close(y(&mesh, 48), 0.0, 1e-6), "{}", y(&mesh, 48));
        assert!(close(y(&mesh, 40), -0.01 * std::f64::consts::FRAC_1_SQRT_2, 1e-6), "{}", y(&mesh, 40));
        // x of column 48 (3/4 of a turn): base 62.5 plus -a sin(3pi/2).
        assert!(close(mesh.positions[V * 10 + 48][0], 62.5 + 0.01, 1e-6), "{:?}", mesh.positions[V * 10 + 48]);
        // The 65th column repeats the first, 250 m on.
        assert!(close(mesh.positions[V * 3 + 64][0] - mesh.positions[V * 3][0], 250.0, 1e-6));
        mesh.build(&ocean.active, 1, [1.0 - 1.0 / TICKS_PER_SECOND, 1.0], &ocean.twiddles);
        let phi = 15.0 * 0.031_415_928f64;
        assert!(close(y(&mesh, 32), -0.01 * phi.cos(), 1e-6), "{}", y(&mesh, 32));
    }

    #[test]
    fn the_height_is_a_ray_onto_the_mesh() {
        // The same wave in the sea: under x = 0 the trough, under x = 125
        // the crest, and so every 250 m and at any z; between vertices the
        // mesh is flat.
        let ocean = one_wave(32, 33, 0.01);
        let r = -0.01 * std::f64::consts::FRAC_1_SQRT_2;
        for (x, want) in [(0.0, -0.01), (62.5, 0.0), (125.0, 0.01), (250.0, -0.01), (-187.5, 0.0), (31.25, r)] {
            for z in [0.0, 17.3, -999.0] {
                let h = ocean.height(x, z);
                assert!(close(h, want, 2e-5), "at ({x}, {z}): {h}");
            }
        }
        // Halfway between the vertices of columns 32 and 33 (the mesh is
        // linear there): the mean of -0.01 and -0.01 cos(2pi/64).
        let h = ocean.height(3.906_25 / 2.0, 1.0);
        let want = -0.01 * (1.0 + (std::f64::consts::TAU / 64.0).cos()) / 2.0;
        assert!(close(h, want, 2e-5), "{h} {want}");
    }

    #[test]
    fn the_waves_are_a_tick_behind_and_follow_the_weather() {
        let mut ocean = Ocean::new(29_718);
        ocean.set_params([0.4, 0.0, 5.0e-5]);
        // From (0, 5) toward (24, 0): 0.1 m/s a tick along the gap.
        ocean.advance(1);
        let w = ocean.wind();
        assert!(close(f64::from(w[0]), 0.097_898, 1e-5) && close(f64::from(w[1]), 4.979_605, 1e-5), "{w:?}");
        // The mesh asked in tick 1 is the one started in tick 0.
        assert_eq!(ocean.time(), 0.0);
        ocean.advance(2);
        assert!(close(f64::from(ocean.time()), 1.0 / 60.0, 1e-9));
        // A calm sea starts with waves of the start's wind; they are small.
        let h = ocean.height(10.0, 20.0);
        assert!(h.abs() < 2.0, "{h}");
    }

    #[test]
    fn a_patch_agrees_with_the_sea_at_its_points_and_between() {
        let mut ocean = Ocean::new(29_718);
        ocean.set_params([0.07, 0.0, 5.0e-5]);
        for tick in 1..300 {
            ocean.advance(tick);
        }
        let patch = ocean.patch([-3.0, -1.0, 2.0], [9.0, 2.0, 30.0]);
        // x from floor(-3.25/3.90625) = -1 cell: -3.90625, 4 cells; z from
        // 0 by ceil(30.25/3.90625) = 8 cells, more than 5: 5 of 8/5 each.
        assert_eq!((patch.x0, patch.z0, patch.nx, patch.nz), (-3.906_25, 0.0, 4, 5));
        assert!(close(f64::from(patch.sz), 8.0 / 5.0 * 3.906_25, 1e-6));
        let sample = |x: f64, z: f64| ocean.height(x, z);
        // At a sample point the plane passes through it.
        let (x, z) = (-3.906_25 + 2.0 * 3.906_25, 2.0 * f64::from(patch.sz));
        assert!(close(patch.height(x + 1e-9, z + 1e-9), sample(x, z), 1e-4), "{} {}", patch.height(x + 1e-9, z + 1e-9), sample(x, z));
        // Between them the plane is only near the sea: 6.25 m apart the
        // samples miss the shorter waves, and the plane may be of the
        // triangle beside (`weather_waves.md` 2.7).
        let between = patch.height(1.1, 13.7);
        println!("physics: waves: 4.2 m/s, patch {between:.3} m against the sea's {:.3} m at (1.1, 13.7)", sample(1.1, 13.7));
        assert!(close(between, sample(1.1, 13.7), 0.25), "{between} {}", sample(1.1, 13.7));
        assert!(patch.low <= patch.high);
        // Outside: no water (0).
        assert_eq!(patch.water(-10.0, 5.0), None);
        assert_eq!(patch.height(-10.0, 5.0), 0.0);
    }

    #[test]
    fn a_patch_is_planes_through_three_points() {
        // A hand-made patch: one cell 2 x 2, heights 0 at (0,0), 1 at
        // (2,0), 2 at (0,2), 3 at (2,2). (0.5, 1.5) has fx <= fz: the plane
        // of (0,2), (2,0), (0,0), i.e. y = x/2 + z, = 1.75.
        let mut patch = Patch { x0: 0.0, z0: 0.0, nx: 1, nz: 1, sx: 2.0, sz: 2.0, points: [[0.0; 3]; PATCH_POINTS], velocities: [[0.0; 3]; PATCH_POINTS], planes: [[0.0; 6]; PATCH_TRIANGLES], low: 0.0, high: 3.0 };
        patch.points[0] = [0.0, 0.0, 0.0]; // a: (i 0, j 0)
        patch.points[1] = [0.0, 2.0, 2.0]; // a+1: (0, 1)
        patch.points[2] = [2.0, 1.0, 0.0]; // b: (1, 0)
        patch.points[3] = [2.0, 3.0, 2.0]; // b+1
        patch.fix();
        assert!(close(patch.height(0.5, 1.5), 1.75, 1e-9));
        // (1.5, 0.5): fx > fz, the plane of b (2, 1, 0), a+1 (0, 2, 2), b+1
        // (2, 3, 2): y = 1 + (x - 2)/2 + z, = 1.25.
        assert!(close(patch.height(1.5, 0.5), 1.25, 1e-9));
    }

    #[test]
    fn a_tsunami_rises_runs_and_falls() {
        let mut ocean = Ocean::new(1);
        ocean.special.start(Kind::Tsunami, 100.0, -50.0, 0.5, 0);
        assert_eq!((ocean.special.maximum, ocean.special.timer, ocean.special.phase), (0.5, 18_000, 0));
        for tick in 1..=910 {
            ocean.advance(tick);
        }
        // 900 ticks of 1/1800 (and a few to spare): the full half.
        assert!(close(f64::from(ocean.special.magnitude), 0.5, 1e-4) && ocean.special.phase == 1, "{:?}", (ocean.special.magnitude, ocean.special.phase));
        // At the tick it was started, at its centre: (1 - 0.1) * 100 * 0.5 = 45 m.
        let mut fresh = ocean.special.clone();
        fresh.spawned = ocean.tick;
        let (h, _, _) = fresh.at(100.0, 0.0, -50.0, ocean.tick);
        assert!(close(f64::from(h), 45.0, 1e-3), "{h}");
        // 15 s later the crest is 15 * 0.2 / 0.01 = 300 m out: there it is 45 again, at the centre less.
        let later = ocean.tick + 900;
        let (crest, _, _) = fresh.at(400.0, 0.0, -50.0, later);
        let (centre, _, _) = fresh.at(100.0, 0.0, -50.0, later);
        assert!(close(f64::from(crest), 45.0, 1e-2) && centre < 15.0, "{crest} {centre}");
        // Cancelled, it falls 1/1800 a tick to nothing.
        ocean.special.cancel();
        for tick in 911..=1910 {
            ocean.advance(tick);
        }
        assert_eq!(ocean.special.magnitude, 0.0);
        assert_eq!(ocean.special.at(100.0, 0.0, -50.0, ocean.tick).0, 0.0);
    }

    #[test]
    fn a_whirlpool_sinks_its_centre() {
        let mut special = Special::default();
        special.start(Kind::Whirlpool, 0.0, 0.0, 1.0, 0);
        special.magnitude = 0.5;
        // At its centre: -(0.33/0.33 - 0.033) * 100 * 0.5 = -48.35 m.
        let (h, v, _) = special.at(0.0, -48.35, 0.0, 0);
        assert!(close(f64::from(h), -48.35, 1e-3), "{h}");
        assert!(v.iter().all(|c| c.is_finite()));
        // A whirlpool over shallow water is capped by its depth: 0.009 per metre.
        special.depth = -20.0;
        special.phase = 1;
        special.advance(1);
        assert!(close(f64::from(special.magnitude), 0.18, 1e-6), "{}", special.magnitude);
    }

    #[test]
    fn a_kepler_table_entry_solves_its_equation() {
        let s = Special::default();
        for i in [0usize, 100, 256, 400, 511] {
            let q = (i as f32 / 512.0) * std::f32::consts::TAU - std::f32::consts::PI;
            let e = s.table[i];
            assert!((e - 0.8 * e.sin() - q).abs() < 1e-4, "{i}: {e} {q}");
        }
    }
}
