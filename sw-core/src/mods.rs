//! The parts that component mods bring.
//!
//! The game's tool packs a mod's part - its definition and the files it
//! needs, a Lua script among them - into one file, which lies in the mod's
//! `data/components/` (`<name>.bin`), travels with the vehicles players
//! spawn and is sent to every client with such a vehicle. The file is a
//! u32 length and the pack (`sub_14027D750`); the pack
//! (`sub_14027DA00`, `sub_14076D0C0`; read in v1.15.33 and compared with
//! what the tool writes):
//!
//! ```text
//! u32 1, then the part's name as a C string
//! the definition's XML as a C string
//! u16 n (up to 0x8000), n times: the file's name as a C string,
//!     u32 length, the file
//! ```
//!
//! A pack without the leading 1 begins with the XML, and is named by its
//! hash: the MD5 of the pack in lower case hexadecimal (`sub_14027D830`),
//! by which the original tells packs apart.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, LazyLock, OnceLock};

use crate::definition::ComponentDefinition;

/// A part of a mod as it came: what clients are given of it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Pack {
    /// What vehicles name it by.
    pub name: String,
    pub hash: String,
    pub data: Arc<[u8]>,
}

/// The largest pack taken from a client, in bytes: a bound of this
/// server's, the tool's own is lower.
pub const MOST: usize = 32 << 20;

/// Takes a pack apart: what clients get of it and its definition, with the
/// script it names.
pub fn unpack(data: &[u8]) -> Result<(Pack, ComponentDefinition), String> {
    if data.len() > MOST {
        return Err(format!("a pack of {} bytes", data.len()));
    }
    let hash = hash(data);
    let mut rest = data;
    let mut name = hash.clone();
    if data.starts_with(&1u32.to_le_bytes()) {
        rest = &data[4..];
        let stated = c_string(&mut rest)?;
        // `lab.part.xml` is `lab.part`: what is before the last point.
        let end = stated.iter().rposition(|b| *b == b'.').unwrap_or(stated.len());
        name = String::from_utf8_lossy(&stated[..end]).into_owned();
    }
    let text = String::from_utf8_lossy(c_string(&mut rest)?).into_owned();
    let mut definition = ComponentDefinition::parse(&text)?;
    let count = take(&mut rest, 2).map_or(0, |b| u16::from_le_bytes([b[0], b[1]]));
    if count <= 0x8000 {
        for _ in 0..count {
            let Ok(file) = c_string(&mut rest) else { break };
            let Some(len) = take(&mut rest, 4) else { break };
            let len = u32::from_le_bytes([len[0], len[1], len[2], len[3]]) as usize;
            let Some(content) = take(&mut rest, len) else { break };
            // The first of that name (`sub_1402846E0`).
            if definition.script.is_none() && !file.is_empty() && file == definition.lua_filename.as_bytes() {
                definition.script = Some(content.into());
            }
        }
    }
    let pack = Pack { name, hash, data: data.into() };
    definition.pack = Some(Arc::new(pack.clone()));
    Ok((pack, definition))
}

/// What [`unpack`] names a pack, without reading the rest of it.
pub fn name(data: &[u8]) -> String {
    let stated = data.strip_prefix(&1u32.to_le_bytes()).and_then(|mut rest| c_string(&mut rest).ok());
    let Some(stated) = stated else { return hash(data) };
    let end = stated.iter().rposition(|b| *b == b'.').unwrap_or(stated.len());
    String::from_utf8_lossy(&stated[..end]).into_owned()
}

fn hash(data: &[u8]) -> String {
    md5(data).iter().map(|b| format!("{b:02x}")).collect()
}

/// A file of `data/components/`: the pack in it.
pub fn of_file(file: &[u8]) -> Result<&[u8], String> {
    let mut rest = file;
    let len = take(&mut rest, 4).ok_or("no length")?;
    let len = u32::from_le_bytes([len[0], len[1], len[2], len[3]]) as usize;
    take(&mut rest, len).ok_or_else(|| format!("{len} bytes announced, {} there", file.len() - 4))
}

/// The folders of the server's mods, one list for all that reads the game's
/// files, as the original's (`qword_140B21090`). Set once, at the start.
static FOLDERS: OnceLock<Vec<PathBuf>> = OnceLock::new();

/// Has [`file`] and [`file_names`] look into these mods too.
pub fn set_folders(mods: Vec<PathBuf>) {
    let _ = FOLDERS.set(mods);
}

fn folders() -> &'static [PathBuf] {
    FOLDERS.get().map_or(&[], Vec::as_slice)
}

/// A file of the game's data (`data/tiles/..`, `meshes/..`): the last mod's
/// that has it, else that in `rom` (`sub_1400E6250`, path kind 5).
pub fn file(rom: &Path, name: &str) -> PathBuf {
    last_file(folders(), rom, name)
}

fn last_file(mods: &[PathBuf], rom: &Path, name: &str) -> PathBuf {
    mods.iter().rev().map(|dir| dir.join(name)).find(|path| path.is_file()).unwrap_or_else(|| rom.join(name))
}

/// The names of the files in a folder of the game's data, `rom`'s and the
/// mods'.
pub fn file_names(rom: &Path, folder: &str) -> std::io::Result<Vec<String>> {
    let names = |dir: &Path| Ok::<_, std::io::Error>(std::fs::read_dir(dir.join(folder))?.flatten().filter_map(|f| f.file_name().into_string().ok()));
    let mut all: Vec<String> = names(rom)?.collect();
    all.extend(folders().iter().filter_map(|dir| names(dir).ok()).flatten());
    Ok(all)
}

/// Whether a client is given such a file of a mod: by what is after the
/// last point, in small letters only (`sub_140195DC0`).
fn is_given(name: &str) -> bool {
    let given = ["xml", "ogg", "mesh", "phys", "anim", "glslv", "glslf", "glslh", "txtr", "png", "txt", "bin"];
    name.rsplit_once('.').is_some_and(|(_, extension)| given.contains(&extension))
}

/// The files of a mod that clients download, each with its place under the
/// name they know it by (`sub_1406EB230` case 15): every folder is gone
/// through where it stands among the files (`sub_14017A020`), but for those
/// whose names begin with a point (`sub_14017A240`). `path` is the mod's as
/// the configuration has it: the place is what follows it, so one that ends
/// in `/` loses the `/` a client expects there, as in the original.
pub fn given_files(dir: &Path, path: &str) -> Vec<(String, PathBuf)> {
    fn walk(dir: &Path, place: &str, out: &mut Vec<(String, PathBuf)>) {
        let mut entries: Vec<(String, PathBuf)> =
            std::fs::read_dir(dir).into_iter().flatten().flatten().map(|f| (f.file_name().to_string_lossy().into_owned(), f.path())).collect();
        // As Windows lists a folder.
        entries.sort_by_cached_key(|(name, _)| name.to_uppercase());
        for (name, path) in entries {
            let place = format!("{place}{name}");
            if !path.is_dir() {
                if is_given(&place) {
                    out.push((place, path));
                }
            } else if !name.starts_with('.') {
                walk(&path, &format!("{place}/"), out);
            }
        }
    }
    let mut out = Vec::new();
    walk(dir, if path.ends_with('/') { "" } else { "/" }, &mut out);
    out
}

/// The files of a folder that end so, in the order of their names.
fn files(dir: PathBuf, extension: &str) -> Vec<PathBuf> {
    let mut files: Vec<PathBuf> = std::fs::read_dir(dir).into_iter().flatten().flatten().map(|f| f.path()).collect();
    files.retain(|f| f.extension().is_some_and(|e| e.eq_ignore_ascii_case(extension)));
    files.sort();
    files
}

/// Puts the parts of the server's mods into the catalog, as the original's
/// list of definitions has them (`sub_1403D2B40`; the first of a name is the
/// one vehicles get, `sub_1403D53F0`): the packs in `data/components/` of
/// every mod, then of the game's `rom` (`sub_1403D3CE0`); then each name in
/// the mods' `data/definitions/`, then the game's own. Such a definition is
/// read from the last mod that has a file of its name (`sub_1403D5810`,
/// `sub_1400E6250` in its mode 5: `rom` first, then every mod, the last file
/// there is), so it stands in the place of the game's. `kept` is a folder of
/// packs that players' vehicles brought ([`crate::brought`]), after all of
/// them; `told` as for [`crate::definition::Catalog::add_mod`]. The names
/// and flags of those of the mods that were taken, in the order of that
/// list, and what could not be read.
pub fn load(catalog: &mut crate::definition::Catalog, mods: &[PathBuf], rom: &Path, kept: Option<&Path>, told: bool) -> (Vec<(String, u64)>, Vec<String>) {
    let (mut taken, mut errors) = (Vec::new(), Vec::new());
    let mut packs: Vec<PathBuf> = Vec::new();
    for dir in mods.iter().map(PathBuf::as_path).chain([rom]) {
        packs.extend(files(dir.join("data").join("components"), "bin"));
    }
    // A script that its pack does not have, or that is empty there, is read
    // by its path, as every other file of the game's (`sub_1402846E0`, path
    // kind 5). Not for what players' vehicles bring: it would have a client
    // name a file of the server's.
    let with_script = |mut definition: ComponentDefinition| {
        if !definition.lua_filename.is_empty() && definition.script.as_ref().is_none_or(|s| s.is_empty()) {
            definition.script = std::fs::read(last_file(mods, rom, &definition.lua_filename)).ok().map(Into::into);
        }
        definition
    };
    let mut packed = Vec::new();
    for path in packs {
        let read = std::fs::read(&path).map_err(|e| e.to_string()).and_then(|file| catalog.add_mod(of_file(&file)?, told, with_script));
        match read {
            Ok((name, free)) => {
                packed.push(name.to_ascii_lowercase());
                if free {
                    let flags = catalog.get(&name).map_or(0, |d| d.flags);
                    taken.push((name, flags));
                }
            }
            Err(e) => errors.push(format!("{}: {e}", path.display())),
        }
    }
    let mut plain: BTreeMap<String, PathBuf> = BTreeMap::new();
    for path in mods.iter().flat_map(|dir| files(dir.join("data").join("definitions"), "xml")) {
        if let Some(name) = path.file_stem().and_then(|n| n.to_str()) {
            plain.insert(name.to_owned(), path);
        }
    }
    plain.retain(|name, _| !packed.contains(&name.to_ascii_lowercase()));
    for (name, path) in plain {
        let read = std::fs::read(&path).map_err(|e| e.to_string()).and_then(|text| ComponentDefinition::parse(&String::from_utf8_lossy(&text)));
        match read {
            Ok(definition) => {
                taken.push((name.clone(), definition.flags));
                catalog.insert(&name, with_script(definition));
            }
            Err(e) => errors.push(format!("{}: {e}", path.display())),
        }
    }
    if let Some(dir) = kept {
        let mut there = Vec::new();
        for path in files(dir.to_owned(), "bin") {
            let Ok(file) = std::fs::read(&path) else { continue };
            let Ok(pack) = of_file(&file) else { continue };
            let parts = catalog.unpack(0, &[&1u16.to_le_bytes()[..], &(pack.len() as u32).to_le_bytes(), pack].concat());
            if !parts.is_empty() && catalog.brought().bring(0, 0, parts).is_empty() {
                there.push(hash(pack));
            }
        }
        catalog.brought().keep_in(dir.to_owned(), there);
        catalog.see(0);
    }
    (taken, errors)
}

/// The packs that come with a vehicle a client spawns (the second blob of
/// its request, unpacked, `sub_14077B170`) and that a client is given with
/// a vehicle: `u16 n`, each a u32 length and the pack. What does not fit
/// ends the list.
pub fn list(mut data: &[u8]) -> Vec<&[u8]> {
    let count = take(&mut data, 2).map_or(0, |b| u16::from_le_bytes([b[0], b[1]]));
    let mut packs = Vec::new();
    for _ in 0..if count <= 0x8000 { count } else { 0 } {
        let Some(len) = take(&mut data, 4) else { break };
        let len = u32::from_le_bytes([len[0], len[1], len[2], len[3]]) as usize;
        let Some(pack) = take(&mut data, len) else { break };
        packs.push(pack);
    }
    packs
}

/// The other way round.
pub fn write_list(packs: &[Arc<Pack>]) -> Vec<u8> {
    let mut out = (packs.len() as u16).to_le_bytes().to_vec();
    for pack in packs {
        out.extend((pack.data.len() as u32).to_le_bytes());
        out.extend(&pack.data[..]);
    }
    out
}

fn take<'a>(rest: &mut &'a [u8], len: usize) -> Option<&'a [u8]> {
    if rest.len() < len {
        return None;
    }
    let (taken, after) = rest.split_at(len);
    *rest = after;
    Some(taken)
}

fn c_string<'a>(rest: &mut &'a [u8]) -> Result<&'a [u8], String> {
    let end = rest.iter().position(|b| *b == 0).ok_or("a text without an end")?;
    let text = &rest[..end];
    *rest = &rest[end + 1..];
    Ok(text)
}

/// MD5 (RFC 1321).
pub fn md5(data: &[u8]) -> [u8; 16] {
    const TURNS: [[u32; 4]; 4] = [[7, 12, 17, 22], [5, 9, 14, 20], [4, 11, 16, 23], [6, 10, 15, 21]];
    static ADDED: LazyLock<[u32; 64]> = LazyLock::new(|| std::array::from_fn(|i| (((i + 1) as f64).sin().abs() * 4_294_967_296.0) as u32));
    let added = &*ADDED;
    let mut state = [0x6745_2301u32, 0xEFCD_AB89, 0x98BA_DCFE, 0x1032_5476];
    let mut tail = data[data.len() / 64 * 64..].to_vec();
    tail.push(0x80);
    while tail.len() % 64 != 56 {
        tail.push(0);
    }
    tail.extend((data.len() as u64).wrapping_mul(8).to_le_bytes());
    for block in data.chunks_exact(64).chain(tail.chunks_exact(64)) {
        let word = |k: usize| u32::from_le_bytes([block[4 * k], block[4 * k + 1], block[4 * k + 2], block[4 * k + 3]]);
        let [mut a, mut b, mut c, mut d] = state;
        for i in 0..64usize {
            let (f, k) = match i / 16 {
                0 => ((b & c) | (!b & d), i),
                1 => ((d & b) | (!d & c), (5 * i + 1) % 16),
                2 => (b ^ c ^ d, (3 * i + 5) % 16),
                _ => (c ^ (b | !d), (7 * i) % 16),
            };
            let turned = a.wrapping_add(f).wrapping_add(added[i]).wrapping_add(word(k)).rotate_left(TURNS[i / 16][i % 4]);
            (a, d, c, b) = (d, c, b, b.wrapping_add(turned));
        }
        for (s, v) in state.iter_mut().zip([a, b, c, d]) {
            *s = s.wrapping_add(v);
        }
    }
    let mut out = [0; 16];
    for (at, s) in out.chunks_exact_mut(4).zip(state) {
        at.copy_from_slice(&s.to_le_bytes());
    }
    out
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A pack of a part with a script, as the game's tool writes it.
    pub(crate) fn pack(name: &str, definition: &str, script: &str) -> Vec<u8> {
        let mut out = 1u32.to_le_bytes().to_vec();
        out.extend(name.as_bytes());
        out.push(0);
        out.extend(definition.as_bytes());
        out.push(0);
        out.extend(1u16.to_le_bytes());
        out.extend(b"script.lua\0");
        out.extend((script.len() as u32).to_le_bytes());
        out.extend(script.as_bytes());
        out
    }

    const PART: &str = "<definition name=\"A part\" type=\"66\" mass=\"2\" lua_filename=\"script.lua\"><sfx_datas><sfx_data/><sfx_data/></sfx_datas><voxels><voxel flags=\"1\"><position/></voxel></voxels></definition>";

    #[test]
    fn a_digest_is_that_of_the_rfc() {
        let hex = |text: &str| md5(text.as_bytes()).iter().map(|b| format!("{b:02x}")).collect::<String>();
        assert_eq!(hex(""), "d41d8cd98f00b204e9800998ecf8427e");
        assert_eq!(hex("message digest"), "f96b697d7cb7938d525a2f31aaf161d0");
        let long = "12345678901234567890123456789012345678901234567890123456789012345678901234567890";
        assert_eq!(hex(long), "57edf4a22be3c955ac49da2e2107b67a");
    }

    #[test]
    fn a_mods_part_is_taken_out_of_its_pack() {
        let data = pack("some.part.xml", PART, "function onTick() end");
        let (pack, definition) = unpack(&data).unwrap();
        assert_eq!((pack.name.as_str(), pack.hash.len(), &pack.data[..]), ("some.part", 32, &data[..]));
        assert_eq!((definition.class, definition.mass, definition.sounds), (66, 2.0, 2));
        assert_eq!(definition.script.as_deref(), Some(&b"function onTick() end"[..]));
        // One of the older kind is named by its hash.
        let (old, _) = unpack(&[PART.as_bytes(), &[0]].concat()).unwrap();
        assert_eq!(old.name, old.hash);
        assert!(unpack(b"").is_err() && unpack(&data[..40]).is_err());
        // In a file, and in a list.
        let file = [&(data.len() as u32).to_le_bytes()[..], &data[..]].concat();
        assert_eq!(of_file(&file), Ok(&data[..]));
        assert!(of_file(&file[..50]).is_err());
        let packs = write_list(&[Arc::new(pack.clone()), Arc::new(old.clone())]);
        assert_eq!(list(&packs), [&pack.data[..], &old.data[..]]);
        assert_eq!(list(&packs[..packs.len() - 1]).len(), 1);
        assert!(list(&[]).is_empty() && list(&[0, 0]).is_empty());
        assert_eq!((name(&data), name(&old.data)), ("some.part".to_owned(), old.name));
    }

    /// Which definition a name gets of the many files that may have it.
    #[test]
    fn a_mods_definition_stands_in_the_place_of_the_games() {
        let root = std::env::temp_dir().join(format!("sw-mods-order-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let put = |at: &str, data: &[u8]| {
            let path = root.join(at);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, data).unwrap();
        };
        let plain = |mass: u32| format!("<definition mass=\"{mass}\"/>").into_bytes();
        let packed = |name: &str, mass: u32| {
            let data = pack(name, &format!("<definition mass=\"{mass}\"/>"), "");
            [&(data.len() as u32).to_le_bytes()[..], &data].concat()
        };
        for (name, mass) in [("game", 1), ("both", 2), ("packed", 3), ("all", 4)] {
            put(&format!("rom/data/definitions/{name}.xml"), &plain(mass));
        }
        put("rom/data/components/x.bin", &packed("all.xml", 5));
        put("one/data/definitions/both.xml", &plain(6));
        put("one/data/definitions/all.xml", &plain(7));
        put("one/data/definitions/new.xml", &plain(8));
        put("two/data/definitions/both.xml", &plain(9));
        put("two/data/definitions/packed.xml", &plain(10));
        put("one/data/components/a.bin", &packed("packed.xml", 11));
        put("two/data/components/a.bin", &packed("packed.xml", 12));
        put("kept/1.bin", &packed("both.xml", 13));
        put("kept/2.bin", &packed("brought.xml", 14));
        put("kept/3.bin", &packed("brought.xml", 15));
        let mut catalog = crate::definition::Catalog::new(root.join("rom/data/definitions"));
        // Read before, as the server reads one to see that they are there.
        assert_eq!(catalog.get("both").unwrap().mass, 2.0);
        let (taken, errors) = load(&mut catalog, &[root.join("one"), root.join("two")], &root.join("rom"), Some(&root.join("kept")), true);
        assert!(errors.is_empty(), "{errors:?}");
        let mass = |name: &str| catalog.clone().get(name).unwrap().mass;
        assert_eq!(["game", "both", "packed", "all", "new", "brought"].map(mass), [1.0, 9.0, 11.0, 5.0, 8.0, 14.0]);
        assert_eq!(taken.iter().map(|(name, _)| name.as_str()).collect::<Vec<_>>(), ["packed", "all", "both", "new"]);
        // Any other file of the game's is the last mod's that has it.
        let of = |name: &str| last_file(&[root.join("one"), root.join("two")], &root.join("rom"), name);
        let at = ["both", "all", "game", "none"].map(|name| of(&format!("data/definitions/{name}.xml")));
        assert_eq!(at, ["two", "one", "rom", "rom"].iter().zip(["both", "all", "game", "none"]).map(|(dir, name)| root.join(dir).join(format!("data/definitions/{name}.xml"))).collect::<Vec<_>>()[..]);
        std::fs::remove_dir_all(&root).unwrap();
    }

    /// A part's script that is not in its pack, and that of a part that is
    /// no pack, lie beside the game's files (`sub_1402846E0`).
    #[test]
    fn a_script_outside_a_pack_is_read_by_its_path() {
        let root = std::env::temp_dir().join(format!("sw-mods-script-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let put = |at: &str, data: &[u8]| {
            let path = root.join(at);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, data).unwrap();
        };
        let part = |script: &str| format!("<definition mass=\"1\" type=\"66\" lua_filename=\"{script}\"/>");
        let packed = |name: &str, script: &str, text: &str| {
            let data = pack(name, &part(script), text);
            [&(data.len() as u32).to_le_bytes()[..], &data].concat()
        };
        put("one/data/definitions/plain.xml", part("data/scripts/a.lua").as_bytes());
        put("one/data/definitions/gone.xml", part("data/scripts/gone.lua").as_bytes());
        put("one/data/components/own.bin", &packed("own.xml", "script.lua", "own"));
        put("one/data/components/other.bin", &packed("other.xml", "data/scripts/b.lua", "own"));
        put("one/data/components/empty.bin", &packed("empty.xml", "script.lua", ""));
        put("rom/data/scripts/a.lua", b"the game's a");
        put("rom/data/scripts/b.lua", b"the game's b");
        put("two/data/scripts/a.lua", b"the last mod's a");
        put("one/script.lua", b"beside");
        let mut catalog = crate::definition::Catalog::new(root.join("rom/data/definitions"));
        load(&mut catalog, &[root.join("one"), root.join("two")], &root.join("rom"), None, true);
        let mut script = |name: &str| catalog.get(name).unwrap().script.as_deref().map(|s| String::from_utf8_lossy(s).into_owned());
        assert_eq!(["plain", "gone", "own", "other", "empty"].map(|n| script(n).unwrap_or_default()), ["the last mod's a", "", "own", "the game's b", "beside"]);
        std::fs::remove_dir_all(&root).unwrap();
    }

    /// What a client gets of a mod's folder, and under which names
    /// (`sub_1406EB230` case 15, `sub_140195DC0`).
    #[test]
    fn clients_are_given_a_mods_files_of_the_games_kinds() {
        let root = std::env::temp_dir().join(format!("sw-mods-given-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        for at in ["mod.xml", "readme.md", "Thumb.PNG", "data/tiles/a.xml", "data/tiles/a.b.txtr", "data/z.lua", "meshes/x.phys", ".git/config.txt", ".hidden.txt", "noend"] {
            std::fs::create_dir_all(root.join(at).parent().unwrap()).unwrap();
            std::fs::write(root.join(at), at).unwrap();
        }
        let given = |path: &str| given_files(&root, path).into_iter().map(|(place, _)| place).collect::<Vec<_>>();
        assert_eq!(given("mods/a"), ["/.hidden.txt", "/data/tiles/a.b.txtr", "/data/tiles/a.xml", "/meshes/x.phys", "/mod.xml"]);
        assert_eq!(given("mods/a/")[1], "data/tiles/a.b.txtr");
        assert!(given_files(&root.join("gone"), "gone").is_empty());
        std::fs::remove_dir_all(&root).unwrap();
    }

    /// What a player's vehicle may not bring.
    #[test]
    fn a_part_out_of_all_measure_is_passed_over() {
        let catalog = || crate::definition::Catalog::empty();
        let weighing = |mass: &str, inner: &str| {
            let data = pack("part.xml", &format!("<definition mass=\"{mass}\" type=\"4\" {inner}</definition>"), "");
            catalog().unpack(1, &[&1u16.to_le_bytes()[..], &(data.len() as u32).to_le_bytes(), &data].concat()).len()
        };
        let read = |inner: &str| weighing("1", inner);
        // Heavy parts are the original's to have, up to what can be summed.
        assert_eq!(["0", "2000", "1e9"].map(|mass| weighing(mass, ">")), [1; 3]);
        assert_eq!(["1e10", "3e38", "nan"].map(|mass| weighing(mass, ">")), [0; 3]);
        for taken in ["wheel_radius=\"3\"><bb_physics_max x=\"60\"/>", "door_side_dist=\"7\"><voxels><voxel><position y=\"-255\"/></voxel></voxels>"] {
            assert_eq!(read(taken), 1, "{taken}");
        }
        for refused in [
            "><bb_physics_max x=\"1e9\"/>", "><bb_physics_min y=\"-65\"/>", "><bb_physics_min y=\"nan\"/>", "wheel_radius=\"100\">", "wheel_radius=\"1\" wheel_width=\"500\">",
            "force_emitter_blade_physics_length=\"500\">", "door_side_dist=\"4000000000\">", "><voxels><voxel><position z=\"256\"/></voxel></voxels>", "><door_size x=\"300\"/>",
        ] {
            assert_eq!(read(refused), 0, "{refused}");
        }
        // Whatever the game itself has would be taken.
        let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
        let dir = Path::new(&rom).join("data").join("definitions");
        let mut catalog = crate::definition::Catalog::new(&dir);
        for path in files(dir, "xml") {
            let name = path.file_stem().unwrap().to_str().unwrap();
            if let Ok(definition) = catalog.get(name) {
                assert_eq!(definition.check(), Ok(()), "{name}");
                assert!(definition.places() < 16_000, "{name}");
            }
        }
    }
}
