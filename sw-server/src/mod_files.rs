//! The files of the server's mods, for the clients that ask for them.
//!
//! A client told that the server has mods (`has_mods` of the reply to its
//! handshake) empties its `working/mods_temp` and asks once for all of
//! their files (message 15) before it loads the world. It gets each file as
//! a message 16 of its own - the mod's place in the list, the file's place
//! in the mod, the file packed as vehicles are - and message 17 after the
//! last (`sub_1406EB230` case 15), all on channel 1.
//!
//! The original reads, packs and queues everything within the tick. Here a
//! thread for each client does, a few files ahead of the connection.

use std::path::{Path, PathBuf};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender};

use sw_proto::{Message, ModFileDownload};

/// Files packed ahead of the connection.
const AHEAD: usize = 4;

/// A mod's folder, and its path as the configuration has it.
pub type Mod = (PathBuf, String);

/// The packets for one client, in their order; it has all of them when the
/// channel is closed.
pub fn start(mods: Vec<Mod>) -> std::io::Result<Receiver<Vec<u8>>> {
    let (to, from) = sync_channel(AHEAD);
    std::thread::Builder::new().name("mod-files".into()).spawn(move || {
        sw_core::par::lower_priority();
        // An error is a client that has left.
        let _ = send_all(&mods, &to);
    })?;
    Ok(from)
}

fn send_all(mods: &[Mod], to: &SyncSender<Vec<u8>>) -> Result<(), std::sync::mpsc::SendError<Vec<u8>>> {
    for (index, (dir, path)) in mods.iter().enumerate() {
        for (place, file) in sw_core::mods::given_files(dir, path) {
            match packet(index, place, &file) {
                Ok(Some(packet)) => to.send(packet)?,
                Ok(None) => {}
                Err(e) => crate::log_warn!("mods: {} is not sent to clients: {e}", file.display()),
            }
        }
    }
    to.send(complete())
}

/// The message with one file; none for an empty one (`sub_1406EB230`).
fn packet(index: usize, place: String, file: &Path) -> Result<Option<Vec<u8>>, String> {
    let data = std::fs::read(file).map_err(|e| e.to_string())?;
    if data.is_empty() {
        return Ok(None);
    }
    let message = ModFileDownload { name: index.to_string().into_bytes(), str_20: place.into_bytes(), data: sw_proto::pack::pack(&data) };
    let packet = sw_proto::encode(&[Message::ModFileDownload(message)]).map_err(|e| e.to_string())?;
    match packet.len() <= sw_net::frame::MAX_BUFFER_SIZE {
        true => Ok(Some(packet)),
        false => Err(format!("{} bytes are more than a client takes in one packet", packet.len())),
    }
}

/// Message 17, after the last file.
pub fn complete() -> Vec<u8> {
    sw_proto::encode(&[Message::DownloadsComplete]).unwrap_or_default()
}
