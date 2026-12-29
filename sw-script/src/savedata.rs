//! An addon's `g_savedata` kept with the world, as the original keeps it
//! in the save's XML (`sub_1404A57B0`; 1.15.27 addresses):
//!
//! * writing (`sub_1404A5FF0`): every pair of the table in `next`'s order;
//!   a key that is a number is kept as a number (kind 0), anything else as
//!   a string (kind 2), both as `lua_tolstring` writes them (a key that is
//!   neither a number nor a string as ""). A value that is a table is a
//!   table of its own; a number is kind 0 with its text (`%.14g` for a
//!   float), a string kind 2, a boolean kind 3 "true" / "false", and
//!   anything else (a function) kind 0 with no text;
//! * reading (`sub_1404A6540`, 0x1404A6614..0x1404A6773): first the plain
//!   values, then the tables; a kind-0 value is `atof` of its text cut to
//!   an `f32` (`cvtsd2ss`, 0x1404A662C) - no text is 0 -, a kind-3 one is
//!   whether its text is exactly "true"; a kind-0 key is `atoi` of its
//!   text (an integer key), any other `lua_setfield` by its text.
//!
//! So a function comes back as 0, every number as a float through an
//! `f32`, a key 1.5 as 1: the original's.
//!
//! The file is this server's own (`addons.bin` beside `world.bin`), an
//! entry for each addon (`sw_server::save`):
//!
//! ```text
//! entry: string addon path, table
//! table: u32 values x { u8 key kind, string key, u8 kind, string text },
//!        u32 tables x { u8 key kind, string key, table }
//! string: u32 length, bytes
//! ```

use mlua::{Lua, Table, Value};

const MAGIC_OLD: &[u8] = b"stormworks-rs g_savedata 1\n";

/// A key as written: a number (kind 0) or a string (2), and its text.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Key {
    pub number: bool,
    pub text: Vec<u8>,
}

/// A table of `g_savedata` as the save keeps it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Saved {
    /// Key, kind (0 number, 2 string, 3 boolean), text.
    pub values: Vec<(Key, u8, Vec<u8>)>,
    pub tables: Vec<(Key, Saved)>,
}

/// How deep tables are followed: the original recurses until its stack
/// gives out on a table that holds itself; here such a loop stops.
const DEEPEST: usize = 200;

fn text_of(lua: &Lua, value: &Value) -> Option<Vec<u8>> {
    match value {
        Value::String(s) => Some(s.as_bytes().to_vec()),
        Value::Integer(_) | Value::Number(_) => lua.coerce_string(value.clone()).ok().flatten().map(|s| s.as_bytes().to_vec()),
        _ => None,
    }
}

/// `sub_1404A5FF0`: the table as the save keeps it.
pub fn write(lua: &Lua, table: &Table) -> mlua::Result<Saved> {
    write_at(lua, table, 0)
}

fn write_at(lua: &Lua, table: &Table, depth: usize) -> mlua::Result<Saved> {
    let mut saved = Saved::default();
    for pair in table.clone().pairs::<Value, Value>() {
        let (key, value) = pair?;
        let key = Key { number: matches!(key, Value::Integer(_) | Value::Number(_)), text: text_of(lua, &key).unwrap_or_default() };
        match &value {
            Value::Table(inner) => {
                if depth < DEEPEST {
                    saved.tables.push((key, write_at(lua, inner, depth + 1)?));
                }
            }
            Value::Integer(_) | Value::Number(_) => saved.values.push((key, 0, text_of(lua, &value).unwrap_or_default())),
            Value::String(s) => saved.values.push((key, 2, s.as_bytes().to_vec())),
            Value::Boolean(b) => saved.values.push((key, 3, if *b { b"true".to_vec() } else { b"false".to_vec() })),
            _ => saved.values.push((key, 0, Vec::new())),
        }
    }
    Ok(saved)
}

/// C's `atof` of the leading number of a text (0 for none).
fn atof(text: &[u8]) -> f64 {
    let s = String::from_utf8_lossy(text);
    let s = s.trim_start();
    let mut end = 0;
    let mut best = 0.0;
    for (i, _) in s.char_indices().chain(std::iter::once((s.len(), ' '))) {
        if i == 0 {
            continue;
        }
        if let Ok(v) = s[..i].parse::<f64>() {
            best = v;
            end = i;
        }
    }
    if end == 0 {
        0.0
    } else {
        best
    }
}

/// C's `atoi`: an optional sign and the digits that follow, as an `i32`.
fn atoi(text: &[u8]) -> i32 {
    let s = String::from_utf8_lossy(text);
    let s = s.trim_start();
    let (negative, digits) = match s.as_bytes().first() {
        Some(b'-') => (true, &s[1..]),
        Some(b'+') => (false, &s[1..]),
        _ => (false, s),
    };
    let mut n: i64 = 0;
    for c in digits.bytes().take_while(u8::is_ascii_digit) {
        n = (n * 10 + i64::from(c - b'0')).min(i64::from(i32::MAX) + 1);
    }
    (if negative { -n } else { n }) as i32
}

/// `sub_1404A6540`: the table again.
pub fn read(lua: &Lua, saved: &Saved) -> mlua::Result<Table> {
    let table = lua.create_table()?;
    let put = |key: &Key, value: Value| -> mlua::Result<()> {
        if key.number {
            table.set(i64::from(atoi(&key.text)), value)
        } else {
            table.set(lua.create_string(&key.text)?, value)
        }
    };
    for (key, kind, text) in &saved.values {
        let value = match kind {
            2 => Value::String(lua.create_string(text)?),
            3 => Value::Boolean(text.as_slice() == b"true"),
            _ => Value::Number(if text.is_empty() { 0.0 } else { f64::from(atof(text) as f32) }),
        };
        put(key, value)?;
    }
    for (key, inner) in &saved.tables {
        put(key, Value::Table(read(lua, inner)?))?;
    }
    Ok(table)
}

struct Out(Vec<u8>);

impl Out {
    fn u32(&mut self, v: u32) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    fn bytes(&mut self, b: &[u8]) {
        self.u32(b.len() as u32);
        self.0.extend_from_slice(b);
    }
    fn key(&mut self, k: &Key) {
        self.0.push(if k.number { 0 } else { 2 });
        self.bytes(&k.text);
    }
    fn table(&mut self, t: &Saved) {
        self.u32(t.values.len() as u32);
        for (key, kind, text) in &t.values {
            self.key(key);
            self.0.push(*kind);
            self.bytes(text);
        }
        self.u32(t.tables.len() as u32);
        for (key, inner) in &t.tables {
            self.key(key);
            self.table(inner);
        }
    }
}

struct In<'a>(&'a [u8]);

impl In<'_> {
    fn take(&mut self, n: usize) -> Result<&[u8], String> {
        if self.0.len() < n {
            return Err("cut short".into());
        }
        let (a, b) = self.0.split_at(n);
        self.0 = b;
        Ok(a)
    }
    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
    }
    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().expect("4 bytes")))
    }
    fn bytes(&mut self) -> Result<Vec<u8>, String> {
        let n = self.u32()? as usize;
        Ok(self.take(n)?.to_vec())
    }
    fn key(&mut self) -> Result<Key, String> {
        let number = self.u8()? == 0;
        Ok(Key { number, text: self.bytes()? })
    }
    fn table(&mut self, depth: usize) -> Result<Saved, String> {
        if depth > DEEPEST {
            return Err("tables too deep".into());
        }
        let mut t = Saved::default();
        for _ in 0..self.u32()? {
            let key = self.key()?;
            let kind = self.u8()?;
            t.values.push((key, kind, self.bytes()?));
        }
        for _ in 0..self.u32()? {
            let key = self.key()?;
            t.tables.push((key, self.table(depth + 1)?));
        }
        Ok(t)
    }
    fn addon(&mut self) -> Result<(String, Saved), String> {
        Ok((String::from_utf8_lossy(&self.bytes()?).into_owned(), self.table(0)?))
    }
}

/// An addon's `g_savedata` with the addon's path, as an entry of a file.
pub fn encode((path, saved): &(String, Saved)) -> Vec<u8> {
    let mut out = Out(Vec::new());
    out.bytes(path.as_bytes());
    out.table(saved);
    out.0
}

/// Reads what [`encode`] made.
pub fn decode(entry: &[u8]) -> Result<(String, Saved), String> {
    let mut r = In(entry);
    let read = r.addon()?;
    if r.0.is_empty() { Ok(read) } else { Err("more than an addon's g_savedata".into()) }
}

/// Reads a file as it was before its entries had checksums: those before
/// what does not read, and how many are missing.
pub fn decode_old(data: &[u8]) -> Result<(Vec<(String, Saved)>, usize), String> {
    let rest = data.strip_prefix(MAGIC_OLD).ok_or("not a g_savedata file of this server")?;
    let mut r = In(rest);
    let count = (r.u32()? as usize).min(data.len());
    let mut list = Vec::new();
    while list.len() < count {
        let Ok(addon) = r.addon() else { break };
        list.push(addon);
    }
    let missing = count - list.len();
    Ok((list, missing.max(usize::from(!r.0.is_empty()))))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn g_savedata_comes_back_as_the_original_reads_it() {
        let lua = Lua::new();
        let t: Table = lua
            .load("return { n = 5, f = 0.1, big = 16777217, s = 'text', yes = true, no = false, fn = print, [1.5] = 'a', [3] = 'b', inner = { 7, { deep = 'x' } } }")
            .eval()
            .unwrap();
        let saved = write(&lua, &t).unwrap();
        let bytes = encode(&("missions/x".into(), saved));
        let back = decode(&bytes).unwrap();
        assert_eq!(back.0, "missions/x");
        let old = [MAGIC_OLD, &2u32.to_le_bytes(), &bytes, &bytes[..bytes.len() - 1]].concat();
        assert_eq!(decode_old(&old).unwrap(), (vec![back.clone()], 1), "the whole one of a file cut short");
        let r = read(&lua, &back.1).unwrap();
        // Numbers through an f32, as floats.
        assert_eq!(r.get::<Value>("n").unwrap(), Value::Number(5.0));
        assert_eq!(r.get::<f64>("f").unwrap(), f64::from(0.1f32));
        assert_eq!(r.get::<f64>("big").unwrap(), 16777216.0);
        assert_eq!(r.get::<String>("s").unwrap(), "text");
        assert_eq!((r.get::<bool>("yes").unwrap(), r.get::<bool>("no").unwrap()), (true, false));
        // A function is 0; the key 1.5 is 1.
        assert_eq!(r.get::<f64>("fn").unwrap(), 0.0);
        assert_eq!(r.get::<String>(1).unwrap(), "a");
        assert_eq!(r.get::<String>(3).unwrap(), "b");
        let inner: Table = r.get("inner").unwrap();
        assert_eq!(inner.get::<f64>(1).unwrap(), 7.0);
        assert_eq!(inner.get::<Table>(2).unwrap().get::<String>("deep").unwrap(), "x");
        assert_eq!((atoi(b"-12x"), atoi(b"1.5"), atof(b"2.5e1x"), atof(b"")), (-12, 1, 25.0, 0.0));
    }
}
