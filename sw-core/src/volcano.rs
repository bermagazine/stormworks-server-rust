//! The world's volcanoes (`game+767416`, 256 bytes each; addresses of
//! 1.15.33). They are made with the world and never move; one that is
//! triggered (event 115) rumbles for 1000 ticks and erupts
//! (`sub_1404C0EF0`), on the server and on every client alike. Who joins is
//! told of them as they are, in event 65's fourth blob (`sub_1404C06A0`).
//!
//! Not ported: what the cloud of an eruption does to the bodies in it
//! (`sub_1404C22F0`) and the rocks it throws (0x140547AD0).

/// One volcano.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Volcano {
    /// The tile it is on.
    pub tile: (i32, i32),
    pub position: [f64; 3],
    pub radius: f32,
    pub triggered: bool,
    pub erupting: bool,
    /// How far the eruption is, 0 to 1, a tick ago and now.
    pub progress: [f32; 2],
    pub heat: f32,
    pub rumble: f32,
    pub heightmap: Vec<u8>,
    pub heightmap_size: [u8; 12],
    pub eruption_radius: f32,
    /// Whether it can erupt at all.
    pub capable: bool,
    /// The particles over one that cannot: their kind, offset and size.
    pub particles: [u8; 20],
}

/// Reads what is left of a blob.
struct Bytes<'a>(&'a [u8]);

impl Bytes<'_> {
    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let (head, rest) = self.0.split_first_chunk::<N>()?;
        self.0 = rest;
        Some(*head)
    }

    fn f32(&mut self) -> Option<f32> {
        self.take().map(f32::from_le_bytes)
    }
}

impl Volcano {
    fn read(b: &mut Bytes) -> Option<Volcano> {
        let mut v = Volcano { tile: (i32::from_le_bytes(b.take()?), i32::from_le_bytes(b.take()?)), ..Volcano::default() };
        for axis in &mut v.position {
            *axis = f64::from_le_bytes(b.take()?);
        }
        v.radius = b.f32()?;
        v.triggered = b.take::<1>()?[0] != 0;
        v.erupting = b.take::<1>()?[0] != 0;
        v.progress = [b.f32()?, b.f32()?];
        v.heat = b.f32()?;
        v.rumble = b.f32()?;
        let length = u16::from_le_bytes(b.take()?) as usize;
        let (name, rest) = b.0.split_at_checked(length)?;
        v.heightmap = name.to_vec();
        b.0 = rest;
        v.heightmap_size = b.take()?;
        v.eruption_radius = b.f32()?;
        v.capable = b.take::<1>()?[0] != 0;
        v.particles = b.take()?;
        Some(v)
    }

    fn write(&self, out: &mut Vec<u8>) {
        out.extend(self.tile.0.to_le_bytes());
        out.extend(self.tile.1.to_le_bytes());
        self.position.iter().for_each(|v| out.extend(v.to_le_bytes()));
        out.extend(self.radius.to_le_bytes());
        out.extend([u8::from(self.triggered), u8::from(self.erupting)]);
        for v in [self.progress[0], self.progress[1], self.heat, self.rumble] {
            out.extend(v.to_le_bytes());
        }
        out.extend((self.heightmap.len() as u16).to_le_bytes());
        out.extend(&self.heightmap);
        out.extend(self.heightmap_size);
        out.extend(self.eruption_radius.to_le_bytes());
        out.push(u8::from(self.capable));
        out.extend(self.particles);
    }

    /// Event 115 on it: nothing for one that rumbles or erupts already.
    pub fn trigger(&mut self) {
        if !self.triggered && !self.erupting {
            self.triggered = true;
            self.progress[0] = 0.0;
        }
    }

    /// One tick (`sub_1404C0EF0`).
    pub fn tick(&mut self) {
        if !self.capable {
            self.heat = 0.2;
            return;
        }
        if self.triggered {
            self.rumble += 0.001;
            if self.rumble >= 1.0 {
                self.triggered = false;
                self.erupting = true;
            }
        } else if self.erupting {
            let now = self.progress[1];
            self.heat += now * 0.001;
            self.progress = [now, 0.640_000_05 / self.eruption_radius + now];
            if self.progress[1] > 1.0 {
                self.erupting = false;
                self.progress = [0.0; 2];
            }
            self.rumble = 1.0 - self.progress[1];
        } else {
            self.rumble -= 0.005;
        }
        self.rumble = self.rumble.max(0.0).min(1.0);
        if self.heat > 0.0 {
            self.heat = (self.heat - 0.000_01).max(0.0).min(1.0);
        }
    }

    /// The volcanoes of a world from event 65's fourth blob; `None` when it
    /// does not read.
    pub fn read_blob(blob: &[u8]) -> Option<Vec<Volcano>> {
        let mut b = Bytes(blob);
        let n = u16::from_le_bytes(b.take()?);
        let list = (0..n).map(|_| Volcano::read(&mut b)).collect::<Option<Vec<_>>>()?;
        b.0.is_empty().then_some(list)
    }

    pub fn write_blob(list: &[Volcano]) -> Vec<u8> {
        let mut out = (list.len() as u16).to_le_bytes().to_vec();
        list.iter().for_each(|v| v.write(&mut out));
        out
    }

    /// The nearest of them to a place, the first of those as near
    /// (`sub_1405F9AD0`).
    pub fn nearest(list: &[Volcano], at: [f64; 3]) -> Option<usize> {
        let mut best: Option<(f64, usize)> = None;
        for (k, v) in list.iter().enumerate() {
            let d: f64 = (0..3).map(|i| (v.position[i] - at[i]) * (v.position[i] - at[i])).sum();
            if best.is_none_or(|(least, _)| d < least) {
                best = Some((d, k));
            }
        }
        best.map(|(_, k)| k)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn volcano() -> Volcano {
        Volcano { tile: (3, -7), position: [3000.0, 120.0, -7000.0], radius: 80.0, heightmap: b"data/map.png".to_vec(), eruption_radius: 640.0, capable: true, ..Volcano::default() }
    }

    #[test]
    fn the_blob_reads_back() {
        let list = [volcano(), Volcano { particles: [7; 20], heightmap: Vec::new(), capable: false, ..volcano() }];
        let blob = Volcano::write_blob(&list);
        assert_eq!(blob.len(), 2 + 2 * 93 + 12);
        assert_eq!(Volcano::read_blob(&blob).unwrap(), list);
        assert_eq!(Volcano::read_blob(&blob[..blob.len() - 1]), None);
        assert_eq!(Volcano::read_blob(&[0, 0]), Some(Vec::new()));
    }

    /// A thousand ticks of rumble, an eruption as long as its radius over
    /// 0.64 m, and quiet again.
    #[test]
    fn a_triggered_volcano_rumbles_erupts_and_falls_silent() {
        let mut v = volcano();
        v.tick();
        assert_eq!((v.rumble, v.heat), (0.0, 0.0));
        v.trigger();
        let rumbling = (1..).find(|_| { v.tick(); v.erupting }).unwrap();
        assert!((999..=1001).contains(&rumbling), "{rumbling}");
        assert!(!v.triggered);
        v.trigger();
        assert!(!v.triggered, "one that erupts is not triggered");
        let erupting = (1..).find(|_| { v.tick(); !v.erupting }).unwrap();
        assert!((999..=1002).contains(&erupting), "{erupting}");
        assert_eq!(v.progress, [0.0, 0.0]);
        assert_eq!(v.rumble, 1.0);
        assert!(v.heat > 0.4 && v.heat < 0.6, "{}", v.heat);
        for _ in 0..201 {
            v.tick();
        }
        assert_eq!(v.rumble, 0.0);
    }

    #[test]
    fn one_that_cannot_erupt_is_only_warm() {
        let mut v = Volcano { capable: false, ..volcano() };
        v.trigger();
        v.tick();
        assert!(v.triggered && !v.erupting);
        assert_eq!((v.heat, v.rumble), (0.2, 0.0));
    }

    #[test]
    fn the_first_of_the_nearest_is_taken() {
        let at = |x: f64| Volcano { position: [x, 0.0, 0.0], ..volcano() };
        assert_eq!(Volcano::nearest(&[at(50.0), at(-10.0), at(10.0)], [0.0; 3]), Some(1));
        assert_eq!(Volcano::nearest(&[], [0.0; 3]), None);
    }
}
