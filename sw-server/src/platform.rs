//! What the original tells Steam about the server (from `main`,
//! `sub_1406B35B0` and the handshake handler). Kept free of any Steam types so
//! it can be tested everywhere.

use crate::config::ServerConfig;
use crate::handshake::server_dlc_flags;
use sw_proto::PROTOCOL_VERSION;

/// Product, mod directory and game description all carry this string.
pub const PRODUCT: &str = "Stormworks";

/// Version string passed to the game-server init call. It is this constant,
/// not the game version; the game version travels in the tags.
pub const SERVER_VERSION: &str = "1.0.0.0";

/// Steam app id of the game the server belongs to.
pub const APP_ID: u32 = 573090;

/// Game port is the configured port; the query port is the next one. The
/// original prints `Please forward ports: <query port> & Steam P2P ports`.
pub fn query_port(cfg: &ServerConfig) -> u16 {
    (cfg.port as u16).wrapping_add(1)
}

/// Server browser tags: `<game version>-<dlc flags>-<tps>-<has mods>`.
///
/// The TPS is 0 when the server starts; the original's main loop
/// (`sub_14070A520` of v1.15.33) then sets the tags anew every
/// [`TAGS_EVERY`] passes with how many it made in the last second
/// ([`crate::tick::Passes`]), which the game's server list shows. That the
/// first number is the DLC flag set is read off the register it is loaded
/// from, not traced end to end. The last is whether the configuration
/// names a mod.
pub fn game_tags(cfg: &ServerConfig, tps: u32) -> String {
    format!("{PROTOCOL_VERSION}-{}-{tps}-{}", server_dlc_flags(cfg), u32::from(!cfg.mods.is_empty()))
}

/// How many passes of the loop there are between two settings of the tags.
pub const TAGS_EVERY: u64 = 60;

/// Map name shown in the server browser, refreshed every loop iteration.
pub fn map_name(cfg: &ServerConfig) -> &'static str {
    if cfg.infinite_money {
        "Custom"
    } else {
        "Career"
    }
}

pub fn password_protected(cfg: &ServerConfig) -> bool {
    !cfg.password.is_empty()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tags_and_ports() {
        let mut cfg = ServerConfig::default();
        assert_eq!(game_tags(&cfg, 0), "v1.15.33-0-0-0");
        cfg.dlc_weapons = true;
        cfg.dlc_space = true;
        cfg.mods.push("a_mod".into());
        assert_eq!(game_tags(&cfg, 62), "v1.15.33-5-62-1");
        assert_eq!(query_port(&cfg), 25565);
        assert_eq!(map_name(&cfg), "Career");
        cfg.infinite_money = true;
        assert_eq!(map_name(&cfg), "Custom");
        assert!(!password_protected(&cfg));
    }
}
