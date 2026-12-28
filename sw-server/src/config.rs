//! `server_config.xml`.
//!
//! Keys and defaults are those of the original's config (de)serializer
//! `sub_1401701B0`: scalar settings are attributes of the root `<server_data>`
//! element; id lists are `<admins><id value="..."/></admins>` (`sub_1407102F0`)
//! and path lists are `<playlists><path path="..."/></playlists>`
//! (`sub_1407106C0`).

use std::fmt::Write as _;
use std::path::Path;

use sw_proto::world::GameSettings;

pub const CONFIG_FILE_NAME: &str = "server_config.xml";
const ROOT: &str = "server_data";

#[derive(Debug)]
pub enum ConfigError {
    Io(std::io::Error),
    Xml(String),
    /// Root element is not `<server_data>`.
    WrongRoot(String),
    /// An attribute or list entry that does not parse as its type.
    BadValue { key: &'static str, value: String },
}

impl std::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ConfigError::Io(e) => write!(f, "{e}"),
            ConfigError::Xml(e) => write!(f, "invalid XML: {e}"),
            ConfigError::WrongRoot(r) => write!(f, "root element is <{r}>, expected <{ROOT}>"),
            ConfigError::BadValue { key, value } => write!(f, "bad value {value:?} for {key:?}"),
        }
    }
}

impl std::error::Error for ConfigError {}

impl From<std::io::Error> for ConfigError {
    fn from(e: std::io::Error) -> Self {
        ConfigError::Io(e)
    }
}

/// A scalar that lives in an XML attribute.
trait Attr: Sized {
    fn parse(s: &str) -> Option<Self>;
    fn format(&self) -> String;
}

impl Attr for bool {
    fn parse(s: &str) -> Option<Self> {
        match s.trim() {
            "true" | "1" => Some(true),
            "false" | "0" => Some(false),
            _ => None,
        }
    }
    fn format(&self) -> String {
        self.to_string()
    }
}

impl Attr for i32 {
    fn parse(s: &str) -> Option<Self> {
        s.trim().parse().ok()
    }
    fn format(&self) -> String {
        self.to_string()
    }
}

impl Attr for u32 {
    /// The seed is what the original reads of any text (`sub_14075F3F0`,
    /// `_atoi64` at 0x14087F700): as much of its start as is a number, 0
    /// for none, the low 32 bits of it.
    fn parse(s: &str) -> Option<Self> {
        Some(sw_core::tile_scene::atoi64(s) as u32)
    }
    fn format(&self) -> String {
        self.to_string()
    }
}

impl Attr for f32 {
    fn parse(s: &str) -> Option<Self> {
        s.trim().parse().ok()
    }
    fn format(&self) -> String {
        self.to_string()
    }
}

impl Attr for String {
    fn parse(s: &str) -> Option<Self> {
        Some(s.to_owned())
    }
    fn format(&self) -> String {
        self.clone()
    }
}

/// Declares the scalar settings once: struct fields, defaults, attribute
/// reading and attribute writing all come from this list, in the original's
/// order.
macro_rules! scalars {
    ( $( $field:ident : $ty:ty = $default:expr ; )* ) => {
        /// Server settings. Scalar fields map 1:1 to `<server_data>` attributes
        /// of the same name.
        #[derive(Debug, Clone, PartialEq)]
        pub struct ServerConfig {
            $( pub $field: $ty, )*
            /// `<admins>`: account ids.
            pub admins: Vec<u64>,
            /// `<authorized>`: account ids.
            pub authorized: Vec<u64>,
            /// `<blacklist>`: account ids refused at handshake.
            pub blacklist: Vec<u64>,
            /// `<whitelist>`: when non-empty, only these account ids may join.
            pub whitelist: Vec<u64>,
            /// `<playlists>`: mission/addon paths.
            pub playlists: Vec<String>,
            /// `<mods>`: mod paths.
            pub mods: Vec<String>,
        }

        impl Default for ServerConfig {
            fn default() -> Self {
                ServerConfig {
                    $( $field: $default, )*
                    admins: Vec::new(),
                    authorized: Vec::new(),
                    blacklist: Vec::new(),
                    whitelist: Vec::new(),
                    playlists: Vec::new(),
                    mods: Vec::new(),
                }
            }
        }

        impl ServerConfig {
            fn read_scalars(&mut self, root: roxmltree::Node) -> Result<(), ConfigError> {
                $(
                    if let Some(v) = root.attribute(stringify!($field)) {
                        self.$field = <$ty as Attr>::parse(v).ok_or_else(|| ConfigError::BadValue {
                            key: stringify!($field),
                            value: v.to_owned(),
                        })?;
                    }
                )*
                Ok(())
            }

            fn write_scalars(&self, out: &mut String) {
                $(
                    let _ = write!(out, " {}=\"{}\"", stringify!($field), escape(&Attr::format(&self.$field)));
                )*
            }
        }
    };
}

scalars! {
    port: i32 = 25564;
    name: String = "Stormworks-Server".to_owned();
    // The original defaults this to `rand()`; `from_xml` and `load_or_create`
    // substitute a random value when the attribute is absent.
    seed: u32 = 0;
    save_name: String = "autosave_server".to_owned();
    max_players: i32 = 32;
    password: String = String::new();
    day_length: i32 = 30;
    night_length: i32 = 30;
    infinite_money: bool = false;
    infinite_resources: bool = false;
    unlock_all_islands: bool = false;
    settings_menu: bool = false;
    base_island: String = "data/tiles/island12.xml".to_owned();
    settings_menu_lock: bool = true;
    infinite_batteries: bool = false;
    infinite_fuel: bool = false;
    engine_overheating: bool = true;
    ceasefire: bool = true;
    infinite_ammo: bool = true;
    no_clip: bool = false;
    map_teleport: bool = false;
    vehicle_spawn: bool = true;
    photo_mode: bool = true;
    respawning: bool = true;
    cleanup_vehicle: bool = false;
    clear_fow: bool = false;
    third_person: bool = true;
    third_person_vehicle: bool = true;
    vehicle_damage: bool = false;
    player_damage: bool = false;
    npc_damage: bool = false;
    sharks: bool = false;
    aggressive_animals: bool = false;
    megalodon: bool = false;
    sea_monsters: bool = false;
    lightning: bool = false;
    teleport_vehicle: bool = true;
    fast_travel: bool = true;
    auto_refuel: bool = false;
    starting_currency: i32 = 20000;
    despawn_on_leave: bool = false;
    map_show_players: bool = true;
    map_show_vehicles: bool = true;
    show_3d_waypoints: bool = true;
    show_name_plates: bool = true;
    override_weather: bool = false;
    override_time: bool = false;
    override_wind: bool = false;
    physics_timestep: f32 = 0.0;
    wildlife_enabled: bool = true;
    unlock_components: bool = true;
    component_mods: bool = true;
    dlc_weapons: bool = false;
    dlc_arid: bool = false;
    dlc_space: bool = false;
}

impl ServerConfig {
    /// Fixed physics sub-step rate; None keeps the original automatic rate.
    ///
    /// The original accepts only exactly 60, 120 or 180 and normalizes every
    /// other setting to 0 (automatic).
    pub fn physics_timestep_rate(&self) -> Option<u32> {
        match self.physics_timestep {
            60.0 => Some(60),
            120.0 => Some(120),
            180.0 => Some(180),
            _ => None,
        }
    }
}

fn escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            _ => out.push(c),
        }
    }
    out
}

fn child<'a>(root: roxmltree::Node<'a, 'a>, name: &str) -> Option<roxmltree::Node<'a, 'a>> {
    root.children().find(|n| n.is_element() && n.tag_name().name() == name)
}

fn read_ids(root: roxmltree::Node, list: &'static str) -> Result<Vec<u64>, ConfigError> {
    let Some(node) = child(root, list) else { return Ok(Vec::new()) };
    node.children()
        .filter(|n| n.is_element() && n.tag_name().name() == "id")
        .map(|n| {
            let v = n.attribute("value").unwrap_or("");
            v.trim().parse().map_err(|_| ConfigError::BadValue { key: list, value: v.to_owned() })
        })
        .collect()
}

fn read_paths(root: roxmltree::Node, list: &str) -> Vec<String> {
    let Some(node) = child(root, list) else { return Vec::new() };
    node.children()
        .filter(|n| n.is_element() && n.tag_name().name() == "path")
        .map(|n| n.attribute("path").unwrap_or("").to_owned())
        .collect()
}

fn write_ids(out: &mut String, list: &str, ids: &[u64]) {
    if ids.is_empty() {
        let _ = writeln!(out, "\t<{list}/>");
        return;
    }
    let _ = writeln!(out, "\t<{list}>");
    for id in ids {
        let _ = writeln!(out, "\t\t<id value=\"{id}\"/>");
    }
    let _ = writeln!(out, "\t</{list}>");
}

fn write_paths(out: &mut String, list: &str, paths: &[String]) {
    if paths.is_empty() {
        let _ = writeln!(out, "\t<{list}/>");
        return;
    }
    let _ = writeln!(out, "\t<{list}>");
    for p in paths {
        let _ = writeln!(out, "\t\t<path path=\"{}\"/>", escape(p));
    }
    let _ = writeln!(out, "\t</{list}>");
}

/// The money of a new career (0x1406B54F3..): a billion at most, as unsigned.
pub(crate) fn starting_money(starting_currency: i32) -> u32 {
    (starting_currency as u32).min(1_000_000_000)
}

impl ServerConfig {
    /// Parses a config document. Missing attributes keep their defaults;
    /// present but malformed ones are an error rather than a silent default
    /// (but for the seed, where any text gives the original's world).
    pub fn from_xml(text: &str) -> Result<Self, ConfigError> {
        let doc = roxmltree::Document::parse(text).map_err(|e| ConfigError::Xml(e.to_string()))?;
        let root = doc.root_element();
        if root.tag_name().name() != ROOT {
            return Err(ConfigError::WrongRoot(root.tag_name().name().to_owned()));
        }
        let mut cfg = ServerConfig::default();
        cfg.read_scalars(root)?;
        if root.attribute("seed").is_none() {
            cfg.seed = random_seed();
        }
        cfg.admins = read_ids(root, "admins")?;
        cfg.authorized = read_ids(root, "authorized")?;
        cfg.blacklist = read_ids(root, "blacklist")?;
        cfg.whitelist = read_ids(root, "whitelist")?;
        cfg.playlists = read_paths(root, "playlists");
        cfg.mods = read_paths(root, "mods");
        // Tail of sub_1401C08C0 (1.15.33): every whitelisted id that is
        // neither an admin's nor authorized (sub_1401BFE40) is appended to
        // the list at +264 ("authorized"), and written there with it.
        for id in cfg.whitelist.clone() {
            if !cfg.admins.contains(&id) && !cfg.authorized.contains(&id) {
                cfg.authorized.push(id);
            }
        }
        Ok(cfg)
    }

    /// An addon's admin function applied to the lists (`sub_1401737A0`
    /// bans: the account into the blacklist, `+696`; `sub_140173A20` /
    /// `sub_140173C30` the admins, `+672`; `sub_140173EE0` /
    /// `sub_140174160` the authorised, `+792`). Adding keeps one entry;
    /// removing takes every one. Whether that changed them.
    pub fn apply_access(&mut self, change: crate::session::AccessChange) -> bool {
        use crate::session::AccessChange::*;
        let add = |list: &mut Vec<u64>, id: u64| {
            if !list.contains(&id) {
                list.push(id);
            }
        };
        let ids = |c: &ServerConfig| c.admins.len() + c.authorized.len() + c.blacklist.len();
        let before = ids(self);
        match change {
            // The ban list is appended to without a look (`sub_1401737A0`).
            Ban(id) => self.blacklist.push(id),
            AddAdmin(id) => add(&mut self.admins, id),
            RemoveAdmin(id) => self.admins.retain(|a| *a != id),
            AddAuth(id) => add(&mut self.authorized, id),
            RemoveAuth(id) => self.authorized.retain(|a| *a != id),
        }
        ids(self) != before
    }

    /// `text`, a configuration, with this one's lists of accounts an admin
    /// changes in place of its own.
    pub fn access_lists_into(&self, text: &str) -> Result<String, ConfigError> {
        let doc = roxmltree::Document::parse(text).map_err(|e| ConfigError::Xml(e.to_string()))?;
        let root = doc.root_element();
        let mut parts = Vec::new();
        let mut missing = String::new();
        for (name, ids) in [("admins", &self.admins), ("authorized", &self.authorized), ("blacklist", &self.blacklist)] {
            match child(root, name) {
                Some(node) => {
                    let mut list = String::new();
                    write_ids(&mut list, name, ids);
                    parts.push((node.range(), list.trim().to_owned()));
                }
                None => write_ids(&mut missing, name, ids),
            }
        }
        let end = text[..root.range().end].rfind("</").filter(|_| root.has_children());
        match end {
            Some(end) => parts.push((end..end, missing)),
            // Nothing in it: nothing of its owner's to keep but its settings.
            None => return Ok(self.to_xml()),
        }
        parts.sort_by_key(|(range, _)| std::cmp::Reverse(range.start));
        let mut text = text.to_owned();
        for (range, list) in parts {
            text.replace_range(range, &list);
        }
        Ok(text)
    }

    pub fn to_xml(&self) -> String {
        let mut out = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
        out.push('<');
        out.push_str(ROOT);
        self.write_scalars(&mut out);
        out.push_str(">\n");
        write_ids(&mut out, "admins", &self.admins);
        write_ids(&mut out, "authorized", &self.authorized);
        write_ids(&mut out, "blacklist", &self.blacklist);
        write_ids(&mut out, "whitelist", &self.whitelist);
        write_paths(&mut out, "playlists", &self.playlists);
        write_paths(&mut out, "mods", &self.mods);
        let _ = writeln!(out, "</{ROOT}>");
        out
    }

    /// The game settings a new world gets from this configuration, in the
    /// form the reply to a handshake carries them. As the original's `main`
    /// copies them (0x1406B54F3..): three settings have two attributes each,
    /// either of which switches them on; `rogue_mode` is always off; the
    /// lengths and the money are held to the original's limits, which it
    /// applies as to unsigned numbers, so that a negative one becomes the
    /// largest allowed. `event_flags` is what the date says, see
    /// [`event_flags`].
    pub fn game_settings(&self, event_flags: u32) -> GameSettings {
        let minutes = |v: i32| (v as u32).clamp(1, 60);
        let mut base_island = self.base_island.clone().into_bytes();
        base_island.truncate(sw_proto::buffer::MAX_STRING_LEN);
        GameSettings {
            third_person: self.third_person,
            third_person_vehicle: self.third_person_vehicle,
            vehicle_damage: self.vehicle_damage,
            player_damage: self.player_damage,
            npc_damage: self.npc_damage,
            sharks: self.sharks || self.aggressive_animals,
            starting_currency: starting_money(self.starting_currency),
            fast_travel: self.fast_travel,
            teleport_vehicle: self.teleport_vehicle,
            rogue_mode: false,
            auto_refuel: self.auto_refuel,
            megalodon: self.megalodon || self.sea_monsters,
            lightning: self.lightning,
            map_show_players: self.map_show_players,
            map_show_vehicles: self.map_show_vehicles,
            show_3d_waypoints: self.show_3d_waypoints,
            show_name_plates: self.show_name_plates,
            day_length: minutes(self.day_length),
            night_length: minutes(self.night_length),
            infinite_money: self.infinite_money || self.infinite_resources,
            creative_menu: self.settings_menu,
            base_island,
            unlock_all_islands: self.unlock_all_islands,
            infinite_batteries: self.infinite_batteries,
            infinite_fuel: self.infinite_fuel,
            engine_overheating: self.engine_overheating,
            ceasefire: self.ceasefire,
            infinite_ammo: self.infinite_ammo,
            no_clip: self.no_clip,
            dev_goto: self.map_teleport,
            cleanup_vehicle: self.cleanup_vehicle,
            clear_fow: self.clear_fow,
            vehicle_spawning: self.vehicle_spawn,
            photo_mode: self.photo_mode,
            respawning: self.respawning,
            host_lock: self.settings_menu_lock,
            despawn_on_leave: self.despawn_on_leave,
            unlock_all_components: self.unlock_components,
            override_weather: self.override_weather,
            override_time: self.override_time,
            override_wind: self.override_wind,
            event_flags,
            component_mods: self.component_mods,
        }
    }

    /// Loads `<dir>/server_config.xml`, or writes one with defaults (and a
    /// fresh seed) when the file does not exist. Returns the config and
    /// whether it was created.
    pub fn load_or_create(dir: &Path) -> Result<(Self, bool), ConfigError> {
        let path = dir.join(CONFIG_FILE_NAME);
        match std::fs::read_to_string(&path) {
            Ok(text) => Ok((Self::from_xml(&text)?, false)),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                let cfg = ServerConfig { seed: random_seed(), ..ServerConfig::default() };
                std::fs::create_dir_all(dir)?;
                std::fs::write(&path, cfg.to_xml())?;
                Ok((cfg, true))
            }
            Err(e) => Err(e.into()),
        }
    }
}

/// The seasonal flags of the settings, which are not a setting: the original
/// works them out once, from the date it is started on (`sub_1401B2FD0`).
/// Bit 0 from 24 October to 1 November, bit 1 from 8 to 31 December, UTC.
pub fn event_flags(now: std::time::SystemTime) -> u32 {
    let days = now.duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs() / 86_400);
    let (_, month, day) = crate::log::civil_from_days(days as i64);
    match (month, day) {
        (10, 24..) | (11, 1) => 1,
        (12, 8..) => 2,
        _ => 0,
    }
}

/// Stand-in for the original's `rand()` seed default: 0..=32767 (MSVC
/// `RAND_MAX`), derived from the clock.
fn random_seed() -> u32 {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.subsec_nanos() ^ (d.as_secs() as u32))
        .unwrap_or(0);
    nanos.wrapping_mul(0x9E37_79B9) >> 17
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_match_the_original() {
        let c = ServerConfig::default();
        assert_eq!(c.port, 25564);
        assert_eq!(c.name, "Stormworks-Server");
        assert_eq!(c.save_name, "autosave_server");
        assert_eq!(c.max_players, 32);
        assert_eq!(c.base_island, "data/tiles/island12.xml");
        assert_eq!(c.starting_currency, 20000);
        assert!(c.settings_menu_lock && c.ceasefire && c.infinite_ammo && c.wildlife_enabled);
        assert!(!c.vehicle_damage && !c.dlc_weapons && !c.despawn_on_leave);
    }

    #[test]
    fn physics_timestep_selects_only_supported_fixed_rates() {
        let cases: [(f32, Option<u32>); 4] = [
            (0.0, None),
            (60.0, Some(60)),
            (120.0, Some(120)),
            (180.0, Some(180)),
        ];
        for (physics_timestep, expected) in cases {
            let config = ServerConfig { physics_timestep, ..Default::default() };
            assert_eq!(config.physics_timestep_rate(), expected);
        }
    }

    #[test]
    fn unsupported_physics_timestep_uses_automatic_rate() {
        for physics_timestep in [1.0, 59.5, 240.0, -60.0, f32::NAN, f32::INFINITY] {
            let config = ServerConfig { physics_timestep, ..Default::default() };
            assert_eq!(config.physics_timestep_rate(), None, "setting {physics_timestep}");
        }
    }

    #[test]
    fn the_default_configuration_gives_the_settings_the_original_sent() {
        // The settings block of the handshake reply recorded from an
        // original server running the configuration it writes by default.
        let recorded: Vec<u8> = [
            &[1, 1, 0, 0, 0, 0, 0x20, 0x4e, 0, 0, 1, 1, 0, 0, 0, 0, 1, 1, 1, 1][..],
            &[30, 0, 0, 0, 30, 0, 0, 0, 0, 0, 23, 0],
            b"data/tiles/island12.xml",
            &[0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 1, 1, 1, 1, 0, 1, 0, 0, 0],
            &[0, 0, 0, 0, 1],
        ]
        .concat();
        assert_eq!(ServerConfig::default().game_settings(0).encode().unwrap(), recorded);
    }

    #[test]
    fn settings_follow_the_configuration_as_the_original_copies_it() {
        let quiet = ServerConfig::default().game_settings(0);
        assert!(!quiet.sharks && !quiet.megalodon && !quiet.infinite_money && !quiet.rogue_mode);
        // Either of two attributes switches these on.
        let c = ServerConfig { aggressive_animals: true, sea_monsters: true, infinite_resources: true, ..Default::default() };
        let s = c.game_settings(0);
        assert!(s.sharks && s.megalodon && s.infinite_money);
        let c = ServerConfig { sharks: true, megalodon: true, infinite_money: true, ..Default::default() };
        let s = c.game_settings(0);
        assert!(s.sharks && s.megalodon && s.infinite_money);
        // Attributes whose setting has another name.
        let c = ServerConfig {
            settings_menu: true,
            settings_menu_lock: false,
            map_teleport: true,
            vehicle_spawn: false,
            unlock_components: false,
            ..Default::default()
        };
        let s = c.game_settings(2);
        assert!(s.creative_menu && !s.host_lock && s.dev_goto && !s.vehicle_spawning && !s.unlock_all_components);
        assert_eq!(s.event_flags, 2);
        // Limits, applied as to unsigned numbers.
        let c = ServerConfig { day_length: 0, night_length: 500, starting_currency: -1, ..Default::default() };
        let s = c.game_settings(0);
        assert_eq!((s.day_length, s.night_length, s.starting_currency), (1, 60, 1_000_000_000));
        let c = ServerConfig { day_length: -5, starting_currency: 123, ..Default::default() };
        let s = c.game_settings(0);
        assert_eq!((s.day_length, s.starting_currency), (60, 123));
    }

    #[test]
    fn seasonal_flags_follow_the_date() {
        let at = |days: u64| event_flags(std::time::UNIX_EPOCH + std::time::Duration::from_secs(days * 86_400 + 3_600));
        // Days since 1970-01-01: 2026-10-23 is 20749.
        assert_eq!(at(20_749), 0, "23 October");
        assert_eq!(at(20_750), 1, "24 October");
        assert_eq!(at(20_757), 1, "31 October");
        assert_eq!(at(20_758), 1, "1 November");
        assert_eq!(at(20_759), 0, "2 November");
        assert_eq!(at(20_773), 0, "16 November");
        assert_eq!(at(20_794), 0, "7 December");
        assert_eq!(at(20_795), 2, "8 December");
        assert_eq!(at(20_818), 2, "31 December");
        assert_eq!(at(20_819), 0, "1 January");
    }

    #[test]
    fn empty_root_yields_defaults() {
        let mut c = ServerConfig::from_xml("<server_data/>").unwrap();
        assert!((0..=32767).contains(&c.seed), "absent seed is randomized");
        c.seed = 0;
        assert_eq!(c, ServerConfig::default());
    }

    #[test]
    fn reads_attributes_and_lists() {
        let xml = r#"<?xml version="1.0" encoding="UTF-8"?>
<server_data port="25570" name="A &amp; B" max_players="8" password="pw" vehicle_damage="true" physics_timestep="180">
    <admins><id value="76561198000000001"/></admins>
    <blacklist><id value="5"/><id value="6"/></blacklist>
    <whitelist><id value="7"/></whitelist>
    <playlists><path path="rom/data/missions/default_ai"/></playlists>
    <mods/>
</server_data>"#;
        let c = ServerConfig::from_xml(xml).unwrap();
        assert_eq!(c.port, 25570);
        assert_eq!(c.name, "A & B");
        assert_eq!(c.max_players, 8);
        assert_eq!(c.password, "pw");
        assert!(c.vehicle_damage);
        assert_eq!(c.physics_timestep, 180.0);
        assert_eq!(c.admins, [76561198000000001]);
        assert_eq!(c.blacklist, [5, 6]);
        assert_eq!(c.whitelist, [7]);
        assert_eq!(c.authorized, [7], "whitelisted ids become authorized");
        assert_eq!(c.playlists, ["rom/data/missions/default_ai"]);
        assert!(c.mods.is_empty());
    }

    #[test]
    fn xml_round_trip() {
        let mut c = ServerConfig::default();
        c.name = "x \"quoted\" <tag> & more".to_owned();
        c.seed = 1234;
        c.admins = vec![1, 2];
        c.authorized = vec![9];
        c.playlists = vec!["a/b".to_owned(), "c&d".to_owned()];
        c.megalodon = true;
        assert_eq!(ServerConfig::from_xml(&c.to_xml()).unwrap(), c);
    }

    #[test]
    fn malformed_values_are_errors() {
        assert!(matches!(
            ServerConfig::from_xml(r#"<server_data port="abc"/>"#),
            Err(ConfigError::BadValue { key: "port", .. })
        ));
        assert!(matches!(
            ServerConfig::from_xml(r#"<server_data sharks="maybe"/>"#),
            Err(ConfigError::BadValue { key: "sharks", .. })
        ));
        assert!(matches!(ServerConfig::from_xml("<other/>"), Err(ConfigError::WrongRoot(_))));
    }

    #[test]
    fn any_text_is_a_seed() {
        let seed = |text: &str| ServerConfig::from_xml(&format!(r#"<server_data seed="{text}"/>"#)).unwrap().seed;
        assert_eq!(["7", " +7x", "4294967295", "-1", "5000000000", "12abc", "abc", ""].map(seed), [7, 7, u32::MAX, u32::MAX, 705_032_704, 12, 0, 0]);
        assert_eq!(["99999999999999999999", "-99999999999999999999"].map(seed), [u32::MAX, 0], "the ends of 64 bits, cut to 32");
    }

    #[test]
    fn the_lists_change_in_the_file_and_nothing_else_does() {
        let text = "<?xml version=\"1.0\"?>\n<server_data port=\"1\" mine=\"x\">\n\t<!-- ours -->\n\t<admins>\n\t\t<id value=\"1\"/>\n\t</admins>\n\t<authorized/>\n\t<playlists/>\n</server_data>\n";
        let mut cfg = ServerConfig::from_xml(text).unwrap();
        use crate::session::AccessChange::*;
        assert_eq!([AddAdmin(2), AddAdmin(2), RemoveAuth(2), Ban(3)].map(|c| cfg.apply_access(c)), [true, false, false, true]);
        let changed = cfg.access_lists_into(text).unwrap();
        for kept in ["mine=\"x\"", "<!-- ours -->", "port=\"1\"", "<playlists/>"] {
            assert!(changed.contains(kept), "{changed}");
        }
        let read = ServerConfig::from_xml(&changed).unwrap();
        assert_eq!((read.admins, read.authorized, read.blacklist), (vec![1, 2], vec![], vec![3]));
        // Who is whitelisted is authorized, in the file too then, but for
        // an admin (`sub_1401BFE40`).
        let cfg = ServerConfig::from_xml("<server_data><admins><id value=\"1\"/></admins><whitelist><id value=\"1\"/><id value=\"7\"/></whitelist></server_data>").unwrap();
        assert_eq!(cfg.authorized, [7]);
        // An empty one gets the whole configuration.
        assert_eq!(cfg.access_lists_into("<server_data/>").unwrap(), cfg.to_xml());
    }
}
