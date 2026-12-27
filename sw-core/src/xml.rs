//! Reading the game's documents.
//!
//! Vehicle files and component definitions look like XML but are not quite:
//! a matrix names its attributes by row and column (`02="0"`), and in XML a
//! name may not begin with a digit. So this reads tags the way the game's
//! own reader takes them - any run of characters is a name - and nothing
//! else of a document: text between tags, comments and declarations are
//! passed over.

use std::str::FromStr;

/// One tag of a document: `<name a="1">`, `<name/>` or `</name>`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Tag<'a> {
    pub name: &'a str,
    pub attributes: Vec<(&'a str, &'a str)>,
    /// Not a closing tag.
    pub opens: bool,
    /// A closing tag, or one that closes itself.
    pub closes: bool,
}

impl<'a> Tag<'a> {
    /// The value of an attribute, as written.
    pub fn get(&self, name: &str) -> Option<&'a str> {
        self.attributes.iter().find(|(n, _)| *n == name).map(|(_, v)| *v)
    }

    /// The value of an attribute as a number; `default` when the tag does
    /// not have it, which is how the game writes a value that is the
    /// default.
    pub fn number<T: FromStr>(&self, name: &str, default: T) -> Result<T, String> {
        match self.get(name) {
            None => Ok(default),
            Some(text) => {
                text.trim().parse().map_err(|_| format!("<{}> has {name}={text:?}, which is not a number", self.name))
            }
        }
    }

    /// The attributes `x`, `y` and `z`, each 0 when left out.
    pub fn xyz<T: FromStr + Default>(&self) -> Result<[T; 3], String> {
        Ok([self.number("x", T::default())?, self.number("y", T::default())?, self.number("z", T::default())?])
    }
}

/// The tags of a document in order. A long document is read in stretches
/// side by side when [`crate::par`] has threads to spare: the same tags,
/// and the same error.
pub fn tags(text: &str) -> Result<Vec<Tag<'_>>, String> {
    if text.len() >= SIDE_BY_SIDE && crate::par::limit() > 1 {
        if let Some(tags) = tags_side_by_side(text) {
            return tags;
        }
    }
    let mut tags = Vec::new();
    tags_in(text, 0, text.len(), &mut tags)?;
    Ok(tags)
}

/// From this many bytes on a document's tags are read side by side.
const SIDE_BY_SIDE: usize = 1 << 20;

/// [`tags`] in stretches, each from a `<` on, side by side; `None` when no
/// thread is to spare. Reading from a place outside any tag goes on from
/// the first `<` after it: a stretch read from its first `<` is what one
/// reading of the whole reads there, provided the stretch before ended
/// (its last tag) at or before that place - which it does unless that tag
/// runs on past it; then that stretch is read again from where the one
/// before really ended.
fn tags_side_by_side(text: &str) -> Option<Result<Vec<Tag<'_>>, String>> {
    let stretches = (crate::par::limit() * 4).min(text.len() / (SIDE_BY_SIDE / 8)).max(2);
    let size = text.len() / stretches;
    let mut starts = vec![0];
    for k in 1..stretches {
        let Some(at) = text.as_bytes()[k * size..].iter().position(|b| *b == b'<').map(|i| k * size + i) else { break };
        if at > *starts.last().expect("one") {
            starts.push(at);
        }
    }
    let ends: Vec<usize> = starts[1..].iter().copied().chain([text.len()]).collect();
    let read = crate::par::map_helped(&mut (), starts.len(), || (0..starts.len()).collect(), |_| (), |_, k| {
        let mut tags = Vec::new();
        tags_in(text, starts[k], ends[k], &mut tags).map(|stop| (tags, stop))
    })?;
    let mut tags = Vec::with_capacity(read.iter().map(|r| r.as_ref().map_or(0, |r| r.0.len())).sum());
    let mut at = 0;
    for (k, stretch) in read.into_iter().enumerate() {
        let done = if at <= starts[k] {
            stretch.map(|(mut read, stop)| {
                tags.append(&mut read);
                stop
            })
        } else {
            tags_in(text, at, ends[k], &mut tags)
        };
        match done {
            Ok(stop) => at = stop,
            Err(e) => return Some(Err(e)),
        }
    }
    Some(Ok(tags))
}

/// The tags of `text` whose `<` is in `from..to`, read from `from` (which
/// is outside any tag), put into `tags`; where it stopped: past the last
/// of them, with no `<` between there and `to`.
fn tags_in<'a>(text: &'a str, from: usize, to: usize, tags: &mut Vec<Tag<'a>>) -> Result<usize, String> {
    const CUT: &str = "the document ends inside a tag";
    let mut rest = &text[from..];
    while let Some(start) = rest.find('<') {
        if text.len() - rest.len() + start >= to {
            return Ok(text.len() - rest.len());
        }
        rest = &rest[start + 1..];
        // Declarations and comments.
        if let Some(inner) = rest.strip_prefix("!--") {
            rest = &inner[inner.find("-->").ok_or(CUT)? + 3..];
            continue;
        }
        if rest.starts_with(['?', '!']) {
            rest = &rest[rest.find('>').ok_or(CUT)? + 1..];
            continue;
        }
        let closing = rest.starts_with('/');
        rest = rest.strip_prefix('/').unwrap_or(rest);
        let name_len = rest.find(|c: char| c.is_whitespace() || c == '/' || c == '>').ok_or(CUT)?;
        let mut tag = Tag { name: &rest[..name_len], attributes: Vec::new(), opens: !closing, closes: closing };
        if tag.name.is_empty() {
            return Err("the document has a tag without a name".into());
        }
        rest = &rest[name_len..];
        loop {
            rest = rest.trim_start();
            if let Some(after) = rest.strip_prefix("/>") {
                tag.closes = true;
                rest = after;
                break;
            }
            if let Some(after) = rest.strip_prefix('>') {
                rest = after;
                break;
            }
            // name="value" or name='value'.
            let equals = rest.find('=').ok_or(CUT)?;
            let name = rest[..equals].trim_end();
            let value = rest[equals + 1..].trim_start();
            let quote = value.chars().next().filter(|c| matches!(c, '"' | '\'')).ok_or_else(|| {
                format!("the attribute {name:?} of <{}> has no quoted value", tag.name)
            })?;
            let end = value[1..].find(quote).ok_or(CUT)?;
            tag.attributes.push((name, &value[1..1 + end]));
            rest = &value[end + 2..];
        }
        tags.push(tag);
    }
    Ok(text.len())
}

/// Goes through the elements of a document in order, giving `visit` each
/// one's opening tag together with the names of the elements it is inside,
/// outermost first. Elements have to close in the order they opened.
pub fn walk<'a>(
    text: &'a str,
    mut visit: impl FnMut(&[&'a str], &Tag<'a>) -> Result<(), String>,
) -> Result<(), String> {
    let mut path: Vec<&str> = Vec::new();
    for tag in tags(text)? {
        if !tag.opens {
            if path.pop() != Some(tag.name) {
                return Err(format!("the document closes <{}> where it is not open", tag.name));
            }
            continue;
        }
        visit(&path, &tag)?;
        if !tag.closes {
            path.push(tag.name);
        }
    }
    match path.last() {
        Some(open) => Err(format!("the document ends with <{open}> still open")),
        None => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tags_are_read_as_the_game_reads_them() {
        // Comments and declarations are passed over, a quoted value may hold
        // anything, either quote will do, and a name may be made of digits.
        let text = "<?xml version='1.0'?><!-- a <body> in a comment --><vehicle is_static='true' note=\"a > b\">\
            <body unique_id = \"1\" ><local_transform 02=\"0\" 30=\"-1.5\"/></body>text</vehicle>";
        let tags = tags(text).unwrap();
        let names: Vec<(&str, bool, bool)> = tags.iter().map(|t| (t.name, t.opens, t.closes)).collect();
        assert_eq!(
            names,
            [
                ("vehicle", true, false),
                ("body", true, false),
                ("local_transform", true, true),
                ("body", false, true),
                ("vehicle", false, true)
            ]
        );
        assert_eq!(tags[0].get("note"), Some("a > b"));
        assert_eq!(tags[0].get("is_static"), Some("true"));
        assert_eq!(tags[1].number("unique_id", 0u32), Ok(1));
        assert_eq!(tags[2].number("30", 0.0f32), Ok(-1.5));
        // What is left out is the default; what is not a number is refused.
        assert_eq!(tags[2].number("31", 7.0f32), Ok(7.0));
        assert_eq!(tags[0].number("note", 0i32), Err("<vehicle> has note=\"a > b\", which is not a number".into()));
        assert_eq!(tags[2].xyz::<i32>(), Ok([0, 0, 0]));
    }

    /// A long document read in stretches side by side: the same tags, and
    /// the same error, wherever its comments and quoted values lie.
    #[test]
    fn a_long_document_reads_alike_side_by_side() {
        let piece = "<c d=\"01_block\"><o r=\"a > b <\" bc=\"1\"><vp x=\"1\"/></o></c><!-- a <c> in a comment -->\n";
        let text = format!("<vehicle><bodies><body>{}</body></bodies></vehicle>", piece.repeat(40_000));
        assert!(text.len() >= SIDE_BY_SIDE);
        let mut alone = Vec::new();
        tags_in(&text, 0, text.len(), &mut alone).unwrap();
        let _reading = crate::par::reading();
        crate::par::set_limit(8);
        let together = tags(&text);
        let broken = format!("{}<o r=\"{}", &text[..text.len() / 2], &text[text.len() / 2..]);
        let broken_together = tags(&broken);
        crate::par::set_limit(0);
        assert!(together.as_ref() == Ok(&alone));
        assert_eq!(alone.len(), 40_000 * 5 + 6);
        let mut broken_alone = Vec::new();
        assert_eq!(broken_together.map(|t| t.len()), tags_in(&broken, 0, broken.len(), &mut broken_alone).map(|_| broken_alone.len()));
    }

    #[test]
    fn a_walk_knows_where_each_element_is() {
        let mut seen = Vec::new();
        walk("<a><b x='1'/><c><b/></c></a>", |path, tag| {
            seen.push(format!("{}/{}", path.join("/"), tag.name));
            Ok(())
        })
        .unwrap();
        assert_eq!(seen, ["/a", "a/b", "a/c", "a/c/b"]);
    }

    #[test]
    fn documents_that_do_not_close_properly_are_refused() {
        let nothing = |_: &[&str], _: &Tag| Ok(());
        assert_eq!(walk("<a><b></a>", nothing), Err("the document closes <a> where it is not open".into()));
        assert_eq!(walk("<a><b/>", nothing), Err("the document ends with <a> still open".into()));
        assert_eq!(walk("<a x=1/>", nothing), Err("the attribute \"x\" of <a> has no quoted value".into()));
        assert_eq!(walk("<a x='1", nothing), Err("the document ends inside a tag".into()));
        assert_eq!(walk("< >", nothing), Err("the document has a tag without a name".into()));
        // What the visitor refuses stops the walk.
        assert_eq!(walk("<a><b/></a>", |_, tag| if tag.name == "b" { Err("no b".into()) } else { Ok(()) }), Err("no b".into()));
    }
}
