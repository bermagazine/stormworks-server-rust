//! The chat commands of the original's dedicated server (`sub_1406EF370`
//! case 2, 1.15.33). A line is cut at every single " " with the empty words
//! kept, and a command is one only with its own count of words and from
//! somebody who may give it: anything else - the same words from a player
//! who is no admin too - goes to the addons as a command of theirs, and
//! nobody is told of a refusal.

use super::{Event, Sessions, SERVER_NAME};
use sw_script::addon::Access;

/// The folder of a save without a name (`sub_140613750`).
pub const UNNAMED_SAVE: &str = "autosave_server";

/// What a save's name keeps of what was asked for (`sub_1400DF6C0`, the
/// letters given to it by `sub_1406EF370`), the spaces at its end cut.
fn save_name(asked: &str) -> String {
    let kept: String = asked.chars().filter(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | ' ')).collect();
    let kept = kept.trim_end_matches(' ');
    if kept.is_empty() { UNNAMED_SAVE } else { kept }.to_owned()
}

/// `strtoul(word, 0, 10)` of the original's runtime, whose `long` has 32
/// bits.
fn number(word: &str) -> u32 {
    let word = word.trim_start_matches([' ', '\t', '\n', '\x0b', '\x0c', '\r']);
    let (minus, digits) = match word.as_bytes().first() {
        Some(b'-') => (true, &word[1..]),
        Some(b'+') => (false, &word[1..]),
        _ => (false, word),
    };
    let mut value = 0u32;
    for digit in digits.bytes().take_while(u8::is_ascii_digit) {
        match value.checked_mul(10).and_then(|v| v.checked_add(u32::from(digit - b'0'))) {
            Some(v) => value = v,
            None => return u32::MAX,
        }
    }
    if minus { value.wrapping_neg() } else { value }
}

impl Sessions {
    /// Carries out `line` if it is a command of the original's that its
    /// sender may give; whether it was.
    pub(super) fn original_command(&mut self, index: usize, line: &str) -> bool {
        if !self.peers[index].is_admin {
            return false;
        }
        let words: Vec<&str> = line.split(' ').collect();
        let (change, id) = match words[..] {
            ["?kick", id] => (Access::Kick, id),
            ["?ban", id] => (Access::Ban, id),
            ["?save"] => {
                self.ask_for_save(None);
                return true;
            }
            ["?save", name] => {
                self.ask_for_save(Some(name));
                return true;
            }
            ["?add_admin", id] => (Access::AddAdmin, id),
            ["?remove_admin", id] => (Access::RemoveAdmin, id),
            ["?add_auth", id] => (Access::AddAuth, id),
            ["?remove_auth", id] => (Access::RemoveAuth, id),
            // The original saves the world to saves/autosave_server first,
            // for the scripts to get their `g_savedata` back from it, and
            // tells nobody (`sub_14065F1E0` case 3 -> `sub_140645FD0`; seen
            // on it). Here that is the server's own save, written after.
            ["?reload_scripts"] => {
                self.reload_asked = true;
                self.save_asked.get_or_insert(None);
                return true;
            }
            _ => return false,
        };
        // 0 is nobody; of the others the low 16 bits are the peer.
        match number(id) {
            0 => {}
            id => self.player_access(id as u16, change),
        }
        true
    }

    /// The save event (`sub_1407064B0`), carried out by the loop that runs
    /// the server after this tick: in the folder the configuration names,
    /// and in that of `name` too. Everybody is told (`sub_140613750`), here
    /// as it is asked for, there once it is done.
    pub(super) fn ask_for_save(&mut self, name: Option<&str>) {
        self.save_asked = Some(name.map(save_name));
        self.tell_everyone(&Event::ChatMessage { text: b"Saving Game..".to_vec(), sender: SERVER_NAME.to_vec() });
    }

    /// Whether an admin asked for the scripts anew (`?reload_scripts`)
    /// since the last call.
    pub fn take_reload_request(&mut self) -> bool {
        std::mem::take(&mut self.reload_asked)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_number_is_read_as_the_runtime_reads_it() {
        for (word, value) in [("", 0), ("x", 0), ("12", 12), (" 12x", 12), ("+3", 3), ("-1", u32::MAX), ("65538", 65_538), ("99999999999", u32::MAX), ("-", 0)] {
            assert_eq!(number(word), value, "{word:?}");
        }
    }

    #[test]
    fn a_saves_name_stays_in_the_folder_of_saves() {
        assert_eq!(save_name("../..\\up"), "up");
        assert_eq!(save_name("C:my-save_2.x"), "Cmy-save_2x");
        assert_eq!(save_name(""), UNNAMED_SAVE);
        assert_eq!(save_name("..."), UNNAMED_SAVE);
    }
}
