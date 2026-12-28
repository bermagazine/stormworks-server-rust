//! The game's constants: the attributes of `<game_constants>` in
//! `data/game_constants.xml`, a file the game itself does not come with
//! but a mod may bring (its SDK has the sample). The original takes the
//! defaults (`sub_140204E60`), then the file (`sub_140204080`) into
//! settings+92 on, before anything of the world is made
//! (`sub_1406E7570`, 0x1406E77CC).
//!
//! [`get`] is asked in the inner loops of the water and the air: a load and
//! a branch.

use std::path::Path;
use std::sync::OnceLock;

macro_rules! constants {
    ($($name:ident = $value:expr,)*) => {
        /// By their names in the file, in the original's order
        /// (settings+92 is the first).
        #[derive(Debug, Clone, Copy, PartialEq)]
        pub struct Constants {
            $(pub $name: f32,)*
        }

        /// What `sub_140204E60` sets, and what an attribute the file leaves
        /// out is.
        pub const DEFAULTS: Constants = Constants { $($name: $value,)* };

        impl Constants {
            fn read(tag: &crate::xml::Tag<'_>) -> Constants {
                Constants { $($name: tag.get(stringify!($name)).map_or($value, |text| atof(text)),)* }
            }

            /// Those that are not the game's own, as `name value`.
            pub fn changed(&self) -> Vec<String> {
                let mut out = Vec::new();
                $(if self.$name != $value {
                    out.push(format!("{} {}", stringify!($name), self.$name));
                })*
                out
            }
        }
    };
}

// `vehicle_linear_damping` and `vehicle_angular_damping` are read for a
// body as it is made only (0x14040E3E0); from the first tick on its damping
// is `sub_1403F0200`'s, which has 0.1 of its own. They change nothing.
constants! {
    gravity = 10.0,
    air_drag_factor_linear_pressure = 0.05,
    air_drag_factor_quadratic_pressure = 0.1,
    air_drag_factor_linear_suction = 0.025,
    air_drag_factor_quadratic_suction = 0.05,
    air_falloff_power_pressure = 0.6,
    air_falloff_power_suction = 0.4,
    drag_factor_linear_pressure = 15.0,
    drag_factor_quadratic_pressure = 17.0,
    drag_factor_linear_suction = 12.0,
    drag_factor_quadratic_suction = 5.0,
    falloff_power_pressure = 2.5,
    falloff_power_suction = 0.3,
    water_drag_factor = 1.0,
    air_drag_factor = 0.2,
    air_speed_threshold = 15.0,
    air_high_speed_threshold = 50.0,
    air_high_speed_factor_scale = 8.0,
    buoyancy_mass_multiplier = 10.0,
    buoyancy_mass_modifier = 10.0,
    buoyancy_mass_modifier_lower = 2000.0,
    buoyancy_mass_modifier_upper = 23000.0,
    buoyancy_mass_modifier_pow = 1.0,
    vehicle_linear_damping = 0.1,
    vehicle_angular_damping = 0.1,
    vehicle_friction = 0.8,
    air_density = 1.225,
    water_density = 1000.0,
    water_compartment_force_factor = 1.0,
    gas_compartment_force_factor = 1.0,
    water_drag_weight_factor_multiplier = 4.0,
    wave_velocity_factor = 0.5,
    wave_velocity_factor_reverse = 0.3,
    viscous_resistance_factor = 0.5,
    slamming_force_multiplier = 100.0,
    viscous_air_resistance = 0.25,
    lift_force = 0.25,
    buoyancy_damping = 0.05,
    buoyancy_damping_submerged = 0.92,
    sonar_noise = 0.001,
    radar_noise = 0.001,
    radar_distance_noise = 0.01,
    ai_handheld_weapon_spread = 0.002,
    recoil_machine_gun = 5.0,
    recoil_light_autocannon = 10.0,
    recoil_rotary_autocannon = 15.0,
    recoil_heavy_autocannon = 25.0,
    recoil_battle_cannon = 100.0,
    recoil_artillery_cannon = 200.0,
    recoil_bertha_cannon = 400.0,
    recoil_rocket_launcher = 50.0,
}

impl Constants {
    /// The constants of such a file; none when it has no `<game_constants>`.
    pub fn parse(text: &str) -> Result<Option<Constants>, String> {
        Ok(crate::xml::tags(text)?.iter().find(|tag| tag.opens && tag.name == "game_constants").map(Constants::read))
    }

    /// What the water's lift is divided by for a body of this mass (`k`,
    /// 0x1403F06C9): 10 up to 2 t, 20 from 25 t.
    pub fn buoyancy_divisor(&self, mass: f32) -> f32 {
        let share = (mass - self.buoyancy_mass_modifier_lower) / self.buoyancy_mass_modifier_upper;
        let share = if share > 0.0 { share.min(1.0) } else { 0.0 };
        let share = if self.buoyancy_mass_modifier_pow == 1.0 { share } else { share.powf(self.buoyancy_mass_modifier_pow) };
        share * self.buoyancy_mass_modifier + self.buoyancy_mass_multiplier
    }

    /// The recoil of a gun of this class (0x14038F87D: the switch over
    /// `def+10556`).
    pub fn recoil(&self, weapon_class: u32) -> f32 {
        match weapon_class {
            0 => self.recoil_machine_gun,
            1 => self.recoil_light_autocannon,
            2 => self.recoil_rotary_autocannon,
            3 => self.recoil_heavy_autocannon,
            4 => self.recoil_battle_cannon,
            5 => self.recoil_artillery_cannon,
            6 => self.recoil_bertha_cannon,
            _ => 0.0,
        }
    }
}

/// A number as the C runtime's `atof` reads it: as much of the text as is
/// one, else 0.
fn atof(text: &str) -> f32 {
    let text = text.trim_start();
    let end = (0..=text.len()).rev().find(|end| text.is_char_boundary(*end) && text[..*end].parse::<f64>().is_ok());
    end.map_or(0.0, |end| text[..end].parse::<f64>().unwrap_or(0.0) as f32)
}

static CURRENT: OnceLock<Constants> = OnceLock::new();

/// The constants of this run.
#[inline]
pub fn get() -> &'static Constants {
    CURRENT.get().unwrap_or(&DEFAULTS)
}

/// The constants of this run from now on. Once, before the world is made.
pub fn set(constants: Constants) {
    let _ = CURRENT.set(constants);
}

/// Takes the constants of `data/game_constants.xml` - the last mod's that
/// has one, else `rom`'s ([`crate::mods::file`]) - when there is such a file.
/// What is not as in the game.
pub fn load(rom: &Path) -> Result<Vec<String>, String> {
    let path = crate::mods::file(rom, "data/game_constants.xml");
    let text = match std::fs::read(&path) {
        Ok(text) => text,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(e) => return Err(format!("{}: {e}", path.display())),
    };
    let read = Constants::parse(&String::from_utf8_lossy(&text)).map_err(|e| format!("{}: {e}", path.display()))?;
    let Some(constants) = read else { return Ok(Vec::new()) };
    set(constants);
    Ok(constants.changed())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_file_of_constants_is_read_as_the_original_does() {
        assert_eq!(Constants::parse("<?xml version=\"1.0\"?><!-- a mod --><other gravity=\"3\"/>"), Ok(None));
        let read = Constants::parse("<game_constants gravity=\"1.62\" lift_force = \"2x\" air_density=\"thick\" nothing=\"4\"\n/>").unwrap().unwrap();
        assert_eq!(read, Constants { gravity: 1.62, lift_force: 2.0, air_density: 0.0, ..DEFAULTS });
        assert_eq!(read.changed(), ["gravity 1.62", "air_density 0", "lift_force 2"]);
        assert!(DEFAULTS.changed().is_empty());
    }

    #[test]
    fn the_games_sample_says_what_the_defaults_are() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
        let Ok(text) = std::fs::read_to_string(Path::new(&rom).join("../sdk/data/game_constants.xml")) else { return };
        assert_eq!(Constants::parse(&text), Ok(Some(DEFAULTS)));
    }

    #[test]
    fn a_heavy_body_displaces_lighter_water() {
        assert_eq!([500.0, 2000.0, 13_500.0, 25_000.0, 1e6].map(|m| DEFAULTS.buoyancy_divisor(m)), [10.0, 10.0, 15.0, 20.0, 20.0]);
        let bent = Constants { buoyancy_mass_modifier_pow: 2.0, buoyancy_mass_multiplier: 4.0, ..DEFAULTS };
        assert_eq!(bent.buoyancy_divisor(13_500.0), 6.5);
    }

    /// Constants are of the whole process: a run of its own has others.
    #[test]
    fn a_mods_constants_rule_the_physics() {
        const OWN: &str = "SW_TEST_OF_OTHER_CONSTANTS";
        if std::env::var(OWN).is_err() {
            let name = "constants::tests::a_mods_constants_rule_the_physics";
            let run = std::process::Command::new(std::env::current_exe().unwrap()).args([name, "--exact"]).env(OWN, "1").output().unwrap();
            let said = String::from_utf8_lossy(&run.stdout);
            assert!(run.status.success() && said.contains("1 passed"), "{said}{}", String::from_utf8_lossy(&run.stderr));
            return;
        }
        set(Constants::parse(
            "<game_constants gravity=\"5\" water_density=\"500\" buoyancy_mass_multiplier=\"5\" drag_factor_linear_pressure=\"0\" drag_factor_quadratic_pressure=\"34\" \
             viscous_resistance_factor=\"0\" viscous_air_resistance=\"0\" air_speed_threshold=\"5\" air_falloff_power_pressure=\"1\" air_drag_factor_linear_pressure=\"1\" \
             air_drag_factor_quadratic_pressure=\"0\" lift_force=\"0\" gas_compartment_force_factor=\"3\"/>",
        ).unwrap().unwrap());
        // The skin, in the water and in the air.
        let wet = crate::skin::water_face([0.0, 0.0, 1.0], 1.0, [0.0, 0.0, 2.0], (0.0, [0.0, 1.0, 0.0], [0.0; 3]), 0.0, -1.0, 1e6, 1.0, 6.0, 10.0);
        assert_eq!(wet, [0.0, 0.0, -34.0 * 4.0]);
        assert_eq!(crate::flight::air::face([0.0, 0.0, 1.0], 2.0, [0.0, 0.0, 9.0], 6.0), [0.0, 0.0, -8.0]);
        // What floats a body, and what a compartment weighs on it.
        assert_eq!(crate::space::water_density(1000.0), 100.0);
        assert_eq!(crate::fluid::compartment_force(0.0, 2.0, 60.0, 1000.0, 10.0), 2.0 * (500.0 * 3.0 * -10.0 * 0.01 / 5.0));
        // A body falls half as fast, under either physics.
        let solid = vec![crate::mass::Solid { position: [0; 3], shape: 0 }];
        let block = crate::mass::BodyMass { mass: 10.0, centre: [0.0; 3], solid, wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() };
        let hull = crate::hull::Hull::of(&[block]).unwrap();
        let mut space = crate::space::Space::new();
        let body = space.add_vehicle(&hull, [0.0, 50.0, 0.0], [0.0, 0.0, 0.0, 1.0], false);
        for _ in 0..60 {
            space.step();
        }
        let fell = space.frame(body).unwrap().velocity[1];
        assert!((fell + 4.75).abs() < 0.1, "{fell}");
    }
}
