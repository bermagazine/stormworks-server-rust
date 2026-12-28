//! The vehicle files of addons' components, read once each: a world's
//! environment locations and the addons' first spawns make hundreds of
//! records of a few dozen files.

use std::path::{Path, PathBuf};
use std::time::SystemTime;

use sw_core::definition::Catalog;

use crate::vehicle::{Definition, Stages};

/// How much text the files kept have between them; what was used longest
/// ago goes first.
const KEPT_BYTES: usize = 32 << 20;

/// What a file held when it was read: two of the same text are one vehicle
/// (the stock AI ships have a 7 MB one under three names).
#[derive(Debug)]
struct Kept {
    fixed: bool,
    len: u64,
    text: u64,
    /// The files that have it, with the time each was changed.
    files: Vec<(PathBuf, Option<SystemTime>)>,
    used: u64,
    definitions: Vec<Definition>,
}

/// The files read lately, as definitions to be shared
/// ([`Definition::shared`]).
#[derive(Debug, Default)]
pub struct ComponentFiles {
    kept: Vec<Kept>,
    uses: u64,
}

impl ComponentFiles {
    /// The vehicles of a file, the first fixed in place or not as `fixed`
    /// says. A file that was changed is read again.
    pub fn read(&mut self, path: &Path, fixed: bool, catalog: Option<&mut Catalog>) -> Result<Vec<Definition>, String> {
        let there = std::fs::metadata(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let (len, modified) = (there.len(), there.modified().ok());
        self.uses += 1;
        if let Some(k) = self.kept.iter_mut().find(|k| (k.fixed, k.len) == (fixed, len) && k.files.iter().any(|f| f.0 == path && f.1 == modified)) {
            k.used = self.uses;
            return Ok(k.definitions.clone());
        }
        self.kept.iter_mut().filter(|k| k.fixed == fixed).for_each(|k| k.files.retain(|f| f.0 != path));
        self.kept.retain(|k| !k.files.is_empty());
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let hash = {
            let mut hasher = std::hash::DefaultHasher::new();
            std::hash::Hasher::write(&mut hasher, text.as_bytes());
            std::hash::Hasher::finish(&hasher)
        };
        if let Some(k) = self.kept.iter_mut().find(|k| (k.fixed, k.len, k.text) == (fixed, text.len() as u64, hash)) {
            k.used = self.uses;
            k.files.push((path.to_owned(), modified));
            return Ok(k.definitions.clone());
        }
        let read = Definition::cut_fixed(&text, Some(fixed), catalog, &mut Stages::default()).map_err(|e| format!("{}: {e}", path.display()))?;
        // The record of such a vehicle has no authors (`V+168`), whatever
        // its document says (seen on 1.15.33).
        let definitions: Vec<Definition> = read
            .into_iter()
            .map(|mut d| {
                d.authors.clear();
                d.shared()
            })
            .collect();
        let files = vec![(path.to_owned(), modified)];
        self.kept.push(Kept { fixed, len: text.len() as u64, text: hash, files, used: self.uses, definitions: definitions.clone() });
        while self.kept.len() > 1 && self.kept.iter().map(|k| k.len as usize).sum::<usize>() > KEPT_BYTES {
            let oldest = (0..self.kept.len()).min_by_key(|&i| self.kept[i].used).expect("some are kept");
            self.kept.swap_remove(oldest);
        }
        Ok(definitions)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_file_is_read_once_until_it_changes() {
        let dir = std::env::temp_dir().join(format!("sw-component-files-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("vehicle_1.xml");
        let text = |n: usize| format!("<vehicle><bodies>{}</bodies></vehicle>", "<body unique_id=\"1\"><components/></body>".repeat(n));
        std::fs::write(&path, text(1)).unwrap();
        let mut files = ComponentFiles::default();
        let first = files.read(&path, true, None).unwrap();
        assert_eq!((first.len(), first[0].bodies.len(), first[0].is_static, first[0].structure), (1, 1, true, false));
        assert_eq!(files.read(&path, false, None).unwrap()[0].is_static, false, "as the component says");
        assert_eq!(files.kept.len(), 2);
        assert!(std::ptr::eq(files.read(&path, true, None).unwrap()[0].packed(), first[0].packed()), "the same document, not a copy");
        std::fs::write(&path, text(2)).unwrap();
        assert_eq!(files.read(&path, true, None).unwrap()[0].bodies.len(), 2);
        assert_eq!(files.kept.len(), 2);
        // Another file with the same text is the same vehicle, and stays it
        // when the first is changed.
        let other = dir.join("vehicle_2.xml");
        std::fs::write(&other, text(2)).unwrap();
        let of_both = files.read(&path, true, None).unwrap();
        assert!(std::ptr::eq(files.read(&other, true, None).unwrap()[0].packed(), of_both[0].packed()));
        assert_eq!(files.kept.len(), 2);
        std::fs::write(&path, text(3)).unwrap();
        assert_eq!(files.read(&path, true, None).unwrap()[0].bodies.len(), 3);
        assert!(std::ptr::eq(files.read(&other, true, None).unwrap()[0].packed(), of_both[0].packed()));
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(files.read(&path, true, None).unwrap_err().contains("vehicle_1.xml"));
    }

    /// `SW_READ_COST=FILE;FILE...`: what reading a vehicle file costs, stage
    /// by stage, on one thread and with helpers. Nothing without it.
    #[test]
    fn what_a_file_costs() {
        let (Ok(files), Ok(rom)) = (std::env::var("SW_READ_COST"), std::env::var("SW_GAME_ROM")) else { return };
        let mut catalog = Catalog::new(Path::new(&rom).join("data/definitions"));
        for file in files.split(';') {
            let text = std::fs::read_to_string(file).expect("the file");
            for (what, helped) in [("cold", false), ("one thread", false), ("helped", true)] {
                let _reading = helped.then(sw_core::par::reading);
                let mut stages = Stages::default();
                sw_core::prof::take();
                sw_core::prof::set_on(what == "one thread");
                let started = std::time::Instant::now();
                let read = Definition::cut_fixed(&text, Some(false), Some(&mut catalog), &mut stages).expect("read");
                let took = started.elapsed();
                sw_core::prof::set_on(false);
                println!("cost: {file}: {what}: {took:.1?} for {} bytes, {} vehicle(s): {}", text.len(), read.len(), stages.all());
                for (name, took, times) in sw_core::prof::take().iter().filter(|z| z.1.as_millis() >= 5) {
                    println!("cost:   {name}: {took:.1?} in {times}");
                }
            }
        }
    }
}
