//! How a character the server keeps alive fares: `sub_140634760` of
//! v1.15.33, the last part of the pass over the characters
//! (`sub_140630780`). A player's client works this out for its own
//! character and tells the server (request 58, event 103); for the
//! characters that are no player's the host does it, and tells every
//! peer with the same event 103.
//!
//! Rates are per second, applied by the tick (`seconds`, 1/60). What it
//! reads of the world - the heat, the rain, the air of the compartment it
//! is in - is the caller's to find ([`Around`]).

use crate::fluid::{Volume, CO2, OXYGEN};

/// What of an object the pass changes (`object+1012..+1056`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body {
    pub health: f32,
    pub max_health: f32,
    /// `+1020`: the health at the end of the last pass.
    pub last_health: f32,
    /// `+1024`: what is still to be healed.
    pub healing: f32,
    pub oxygen: f32,
    pub temperature: f32,
    /// `+1036`: the heat it felt last.
    pub air_temperature: f32,
    pub dryness: f32,
    pub radiation: f32,
    /// `+1048`: how long it can still lie down before it is lost.
    pub incapacitated: i32,
    pub damaged: bool,
    /// `+1056`: what ails it, by bit ([`ailment`]).
    pub debuffs: u32,
}

/// The bits of `object+1056`.
pub mod ailment {
    pub const BURNING: u32 = 0x1;
    pub const SUFFOCATING: u32 = 0x2;
    pub const WET: u32 = 0x4;
    pub const COLD: u32 = 0x8;
    pub const PRESSURE: u32 = 0x10;
    pub const FREEZING: u32 = 0x20;
    pub const HOT: u32 = 0x40;
    pub const RADIATION: u32 = 0x400;
}

/// What the entity keeps between passes (`entity+1768..+1796`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Harm {
    /// `+1768`: ticks until a knock counts again.
    pub impact_wait: u32,
    /// `+1772`: rates of this tick: blades and beams.
    pub cut: f32,
    /// `+1776`: fire.
    pub burn: f32,
    /// `+1780`: the rest.
    pub other: f32,
    /// `+1784`: taken at once.
    pub blow: f32,
    /// `+1788`: oxygen still to be given.
    pub breath: f32,
    /// `+1792`: how much the wet slows it, 0 to 1.
    pub damp: f32,
    /// `+1796`: how much the cold does.
    pub cold: f32,
}

/// The air of a compartment as the pass reads it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Compartment {
    /// The oxygen and carbon dioxide among its gases, 0 to 1.
    pub oxygen: f32,
    pub carbon: f32,
    /// Its pressure, atmospheres (`sub_140253470` times 7.5, or its fill
    /// times 60 over its capacity when that is 8 or less).
    pub pressure: f32,
}

/// Where the character is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Around {
    /// The tick, seconds.
    pub seconds: f32,
    /// Where it stands (`entity+112`) and where its head is
    /// (`sub_1404452C0`).
    pub height: f64,
    pub head: f64,
    /// `+1548`, `+1552`: how deep in the water it and its head are, 0 to 1,
    /// and the water's height over its head.
    pub wet: f32,
    pub head_wet: f32,
    pub water: f32,
    /// `+1600`, `+1612`: the capsule's velocity the tick before and now.
    pub velocity_before: [f32; 3],
    pub velocity: [f32; 3],
    /// It sits or hangs on a ladder.
    pub held: bool,
    /// What its seat heals (`seat_health_per_sec`), none without a seat.
    pub bed: Option<f32>,
    /// The heat (`sub_140278100`), degrees.
    pub heat: f32,
    /// The rain (0 to 1), when it falls on it.
    pub rain: f32,
    /// The radiation where it is (`sub_140277D50`).
    pub radiation: f32,
    pub compartment: Option<Compartment>,
}

/// How fast an outfit's air is used, a second (`sub_1401E5C20`).
pub fn air_used(outfit: u32) -> f32 {
    match outfit {
        3 | 149 => -100.0 / 300.0,
        1 => -100.0 / 1200.0,
        79 => -100.0 / 1500.0,
        80 => -100.0 / 2000.0,
        _ => -100.0 / 10.0,
    }
}

fn has_air(outfit: u32) -> bool {
    matches!(outfit, 1 | 3 | 79 | 80 | 149)
}

/// `fminf(fmaxf(x, low), high)`.
fn within(x: f32, low: f32, high: f32) -> f32 {
    x.max(low).min(high)
}

fn flag(bits: &mut u32, bit: u32, on: bool) {
    if on {
        *bits |= bit;
    } else {
        *bits &= !bit;
    }
}

/// One pass. `outfit` is the item in slot 10 and `charge` what it still
/// holds. `true` when the peers are to be told (event 103): the health or
/// the time left changed, or the oxygen or the temperature did and `due`
/// (every 61st tick, `logic+3192`).
pub fn tick(body: &mut Body, harm: &mut Harm, outfit: u32, charge: &mut f32, a: &Around, due: bool) -> bool {
    let before = *body;
    let t = a.seconds;
    let (mut heal, mut radiated) = (0.0f32, -0.2f32);
    if body.incapacitated > 0 {
        if let Some(bed) = a.bed.filter(|bed| *bed > 0.0 || body.health > 0.0) {
            heal = bed;
            radiated = -0.2 - (bed + bed);
        }
    }
    let mut rate = ((harm.cut + heal) + harm.burn) + harm.other;
    // Out of breath: 10 a second, whatever else it had this tick.
    let choking = body.health > 0.0 && body.oxygen <= 0.0 && *charge <= 0.0;
    flag(&mut body.debuffs, ailment::SUFFOCATING, choking);
    if choking {
        rate = -10.0;
    }
    rate = knock(harm, a, rate);
    let oxygen = if body.incapacitated > 0 { breathe(outfit, charge, a) } else { 0.0 };

    // The heat.
    flag(&mut body.debuffs, ailment::BURNING, harm.burn != 0.0 || a.heat > 150.0);
    if a.heat > 150.0 {
        let through = match outfit {
            2 | 149 => 0.05,
            79 | 80 => 0.35,
            _ => 1.0,
        };
        rate -= (a.heat / 40.0) * through;
    }
    body.dryness = body.dryness.min((1.0 - a.wet) * 100.0);
    let mut drying = if a.rain > 0.1 {
        let r = (a.rain - 0.1) / 0.9;
        0.0 - (r * r) * 10.0
    } else {
        within(100.0 - body.temperature, -1.0, 1.0) + 0.0
    };
    if a.heat > 28.0 {
        drying += within(a.heat - body.temperature, -50.0, 50.0);
    }
    body.dryness = within(drying * t + body.dryness, 0.0, 100.0);
    flag(&mut body.debuffs, ailment::WET, body.dryness < 80.0);
    harm.damp = within((body.dryness - 80.0) / -80.0, 0.0, 1.0);
    flag(&mut body.debuffs, ailment::HOT, a.heat > 28.0);

    let (felt, warming, cooling) = match outfit {
        5 => (a.heat + 25.0, (1.0 - harm.damp) * 0.2, 1.0),
        79 | 80 => (within(a.heat, 5.0, 35.0), (1.0 - harm.damp) * 0.2, 1.0),
        1 | 3 => (a.heat, (1.0 - harm.damp) * 0.1, 0.4),
        _ => (a.heat, (1.0 - harm.damp) * 0.1, 1.0),
    };
    let off = felt - body.temperature;
    let change = if a.wet <= 0.0 { within(off, -0.01, warming) } else { within(off, cooling * -0.05, 0.25) };
    body.air_temperature = felt;
    body.temperature = within((change + 0.0) * t + body.temperature, -0.1, 5.0);
    flag(&mut body.debuffs, ailment::COLD, body.temperature < 5.0);
    flag(&mut body.debuffs, ailment::FREEZING, body.temperature <= 0.0);
    harm.cold = within((body.temperature - 5.0) / -5.0, 0.0, 1.0);
    if body.temperature <= 0.0 {
        rate += -1.0;
    }

    let shield = if outfit == 29 { 0.05 } else { 1.0 };
    body.radiation = within((radiated + a.radiation * shield) * t + body.radiation, 0.0, 100.0);
    flag(&mut body.debuffs, ailment::RADIATION, body.radiation > 10.0);
    if body.radiation > 10.0 {
        rate -= body.radiation * 0.01;
    }

    let crushed = squeeze(outfit, a);
    flag(&mut body.debuffs, ailment::PRESSURE, crushed > 0.0);
    rate -= crushed;

    body.health += rate * t;
    body.oxygen += oxygen * t;
    body.health -= harm.blow;
    if body.health > 0.0 && body.healing != 0.0 {
        let left = body.healing * 0.95;
        body.health += body.healing - left;
        body.healing = if left < 0.01 { 0.0 } else { left };
    }
    if harm.breath > 0.0 {
        let left = harm.breath * 0.95;
        body.oxygen += harm.breath - left;
        harm.breath = if left < 0.01 { 0.0 } else { left };
    }
    // What hits one that lies down shortens the time it has.
    if body.health <= 0.0 && body.incapacitated > 301 {
        let lost = (body.health * 10.0 + 0.5).floor() as i32;
        body.incapacitated = (body.incapacitated + lost).max(301);
    }
    body.damaged = body.health - before.health < 0.0;
    body.health = within(body.health, 0.0, body.max_health);
    body.oxygen = within(body.oxygen, 0.0, 100.0);
    let hurt = body.health != before.health || body.incapacitated != before.incapacitated;
    let worn = body.oxygen != before.oxygen || body.temperature != before.temperature;
    hurt || (due && worn)
}

/// The end of a pass, once death is dealt with: the rates are of one
/// tick, the health is the last one's for the next.
pub fn close(body: &mut Body, harm: &mut Harm) {
    (harm.cut, harm.burn, harm.other, harm.blow) = (0.0, 0.0, 0.0, 0.0);
    body.last_health = body.health;
}

/// One breath out of a compartment's air (0x140634760 past its water):
/// that much of its oxygen to carbon dioxide, if it has more.
pub fn breath(air: &mut Volume) {
    const BREATH: f32 = 0.000_35;
    if air.vol[OXYGEN] > BREATH {
        air.vol[OXYGEN] -= BREATH;
        air.vol[CO2] += BREATH;
        air.recount();
    }
}

/// What stopping or being thrown does: the change of the capsule's fall or
/// half that of its pace, past 12 m/s in a tick (50 when held), up to 600
/// to 6000 a second for the one tick, once in ten.
fn knock(harm: &mut Harm, a: &Around, rate: f32) -> f32 {
    let (v, b) = (a.velocity, a.velocity_before);
    let (vx, vz) = (v[0] * v[0], v[2] * v[2]);
    let speed = (v[1] * v[1] + vx + vz).sqrt();
    let flat = (vz + vx).sqrt() - (b[0] * b[0] + b[2] * b[2]).sqrt();
    let mut change = (v[1] - b[1]).abs().max(flat.abs() * 0.5);
    harm.impact_wait = harm.impact_wait.saturating_sub(1);
    if a.wet == 1.0 && change > 3.0 {
        change = speed;
    }
    let bears = if a.held { 50.0f32 } else { 12.0 };
    if change > bears && harm.impact_wait == 0 {
        harm.impact_wait = 10;
        let hard = (within((change.abs() - bears) / (30.0 - bears), 0.0, 1.0) * 10.0 + 0.5).floor() * 0.1;
        return rate - (hard * 9.0 + 1.0) * 10.0 * 60.0;
    }
    rate
}

/// The oxygen a second: 50 in the open air, less high up; in a
/// compartment 10 with enough oxygen in it; else 10 out of the outfit's
/// supply, and -10 without one.
fn breathe(outfit: u32, charge: &mut f32, a: &Around) -> f32 {
    if a.head_wet <= 0.95 {
        match a.compartment {
            None if a.height <= 6000.0 => return 50.0,
            None if !has_air(outfit) || *charge <= 0.0 => {
                let thin = if a.height <= 40_000.0 { (1.0 - (a.height as f32 - 0.0) * 0.000_022_413_793).powf(5.359_502_3) } else { 0.0 };
                return (1.0 - thin) * -10.0;
            }
            // 0x140634DCC: 0.15 of oxygen at least; 0x140634DD9: 0.1 of
            // carbon dioxide at most.
            Some(c) if c.oxygen >= 0.15 && c.carbon <= 0.1 => return 10.0,
            _ => {}
        }
    }
    if !has_air(outfit) || *charge <= 0.0 {
        return -10.0;
    }
    *charge = within(air_used(outfit) * a.seconds + *charge, 0.0, 100.0);
    10.0
}

/// What the pressure at its head does, a second: none within what the
/// outfit bears, 0.5 to 10 outside it.
fn squeeze(outfit: u32, a: &Around) -> f32 {
    let (low, high) = match outfit {
        3 => (0.06f32, 5.0f32),
        1 => (0.06, 24.0),
        79 | 80 => (0.0, 10.0),
        _ => (0.12, 4.0),
    };
    let mut p = if a.head <= 40_000.0 { (1.0 - ((a.head as f32) - 0.0) * 0.000_022_413_793).powf(5.359_502_3) } else { 0.0 };
    if a.wet > 0.95 {
        let depth = (f64::from(a.water) - a.head) as f32;
        p = 29.0 / (-1.0 - depth.max(0.0) * 0.001) + 30.0;
    }
    if let Some(c) = a.compartment {
        p = c.pressure;
    }
    let least = low - 0.06;
    let over = (1.0 - within((p - least) / (low - least), 0.0, 1.0)) + within((p - high) / ((high + 2.0) - high), 0.0, 1.0);
    if over <= 0.0 {
        0.0
    } else {
        over * 9.5 + 0.5
    }
}

/// Who struck a character: what event 102 `damage_character` says of it
/// (`sub_14064D5A0`), for one the host keeps.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Blow {
    pub amount: f32,
    /// The head's hit box.
    pub head: bool,
    /// An explosion's, not a round's.
    pub explosive: bool,
    /// Fire: a rate for this tick rather than a blow.
    pub fire: bool,
}

/// Event 102 on the host's character: the outfit softens a blow.
pub fn strike(harm: &mut Harm, outfit: u32, blow: Blow) {
    if blow.fire {
        harm.burn -= blow.amount;
        return;
    }
    let (body, head) = match (blow.explosive, outfit) {
        (true, 74) => (0.2, 0.6),
        (true, _) => (1.0, 3.0),
        (false, 74) => (0.5, 2.0),
        (false, 75) => (0.8, 1.5),
        (false, 76) => (0.8, 3.0),
        (false, 77) => (0.6, 1.0),
        (false, 78) => (0.4, 0.5),
        (false, _) => (1.0, 3.0),
    };
    harm.blow += blow.amount * if blow.head { head } else { body };
}

#[cfg(test)]
mod tests {
    use super::*;

    fn whole() -> Body {
        Body {
            health: 100.0,
            max_health: 100.0,
            last_health: 100.0,
            healing: 0.0,
            oxygen: 100.0,
            temperature: 5.0,
            air_temperature: 0.0,
            dryness: 100.0,
            radiation: 0.0,
            incapacitated: 36000,
            damaged: false,
            debuffs: 0,
        }
    }

    fn shore() -> Around {
        Around {
            seconds: 1.0 / 60.0,
            height: 2.0,
            head: 2.7,
            wet: 0.0,
            head_wet: 0.0,
            water: 0.0,
            velocity_before: [0.0; 3],
            velocity: [0.0; 3],
            held: false,
            bed: None,
            heat: 15.0,
            rain: 0.0,
            radiation: 0.0,
            compartment: None,
        }
    }

    fn run(body: &mut Body, harm: &mut Harm, a: &Around, ticks: u32) -> u32 {
        let mut told = 0;
        for k in 0..ticks {
            told += u32::from(tick(body, harm, 0, &mut 0.0, a, k % 61 == 0));
            close(body, harm);
        }
        told
    }

    #[test]
    fn ashore_nothing_changes_and_nobody_is_told() {
        let (mut b, mut h) = (whole(), Harm::default());
        assert_eq!(run(&mut b, &mut h, &shore(), 600), 0);
        assert_eq!((b.health, b.oxygen, b.debuffs), (100.0, 100.0, 0));
    }

    /// Ten seconds of breath, then 10 health a second.
    #[test]
    fn it_drowns_in_ten_and_ten_seconds() {
        let (mut b, mut h) = (whole(), Harm::default());
        let sea = Around { height: -3.0, head: -2.3, wet: 1.0, head_wet: 1.0, water: 0.0, heat: 9.0, ..shore() };
        run(&mut b, &mut h, &sea, 590);
        assert!(b.oxygen > 0.0 && b.health == 100.0, "{b:?}");
        run(&mut b, &mut h, &sea, 20);
        assert!(b.oxygen == 0.0 && b.health < 100.0 && b.debuffs & ailment::SUFFOCATING != 0, "{b:?}");
        run(&mut b, &mut h, &sea, 600);
        assert_eq!(b.health, 0.0);
    }

    #[test]
    fn a_diver_breathes_from_its_tank() {
        let (mut b, mut h, mut charge) = (whole(), Harm::default(), 100.0f32);
        let sea = Around { height: -3.0, head: -2.3, wet: 1.0, head_wet: 1.0, ..shore() };
        for _ in 0..1200 {
            tick(&mut b, &mut h, 1, &mut charge, &sea, false);
            close(&mut b, &mut h);
        }
        assert_eq!((b.oxygen, b.health), (100.0, 100.0));
        assert!((charge - (100.0 - 20.0 / 12.0)).abs() < 0.01, "{charge}");
    }

    /// A fall: at 12 m/s nothing, just past it 10, at 30 m/s dead.
    #[test]
    fn a_fall_hurts_by_how_hard_it_ends() {
        let landed = |speed: f32| {
            let (mut b, mut h) = (whole(), Harm::default());
            let a = Around { velocity_before: [0.0, -speed, 0.0], ..shore() };
            tick(&mut b, &mut h, 0, &mut 0.0, &a, false);
            b.health
        };
        assert_eq!(landed(12.0), 100.0);
        assert!((landed(12.5) - 90.0).abs() < 1e-3);
        assert!((landed(21.0) - 45.0).abs() < 1e-2);
        assert_eq!(landed(30.0), 0.0);
        // Held in a seat it takes 50.
        let (mut b, mut h) = (whole(), Harm::default());
        tick(&mut b, &mut h, 0, &mut 0.0, &Around { velocity_before: [0.0, -40.0, 0.0], held: true, ..shore() }, false);
        assert_eq!(b.health, 100.0);
    }

    #[test]
    fn the_cold_sea_freezes_and_a_fire_burns() {
        let (mut b, mut h) = (whole(), Harm::default());
        let cold = Around { wet: 0.8, heat: -2.0, height: -0.4, ..shore() };
        run(&mut b, &mut h, &cold, 60 * 101);
        assert!(b.temperature <= 0.0 && b.debuffs & ailment::FREEZING != 0 && b.health < 100.0, "{b:?}");
        assert_eq!(h.cold, 1.0);
        let (mut b, mut h) = (whole(), Harm::default());
        run(&mut b, &mut h, &Around { heat: 400.0, ..shore() }, 60);
        assert!((b.health - 90.0).abs() < 0.01 && b.debuffs & ailment::BURNING != 0, "{b:?}");
        // In a fire suit a twentieth of it.
        let (mut b, mut h) = (whole(), Harm::default());
        for _ in 0..60 {
            tick(&mut b, &mut h, 2, &mut 0.0, &Around { heat: 400.0, ..shore() }, false);
        }
        assert!((b.health - 99.5).abs() < 0.01, "{b:?}");
    }

    #[test]
    fn a_blow_is_softened_by_the_outfit_and_shortens_the_time_of_one_down() {
        let blow = |outfit, head, explosive| {
            let mut h = Harm::default();
            strike(&mut h, outfit, Blow { amount: 10.0, head, explosive, fire: false });
            h.blow
        };
        assert_eq!((blow(0, false, false), blow(0, true, false), blow(78, true, false), blow(74, false, true)), (10.0, 30.0, 5.0, 2.0));
        let mut b = Body { health: 0.0, ..whole() };
        let mut h = Harm { blow: 50.0, ..Harm::default() };
        assert!(tick(&mut b, &mut h, 0, &mut 0.0, &shore(), false));
        assert_eq!((b.health, b.incapacitated), (0.0, 35500));
    }

    #[test]
    fn a_bed_heals_and_medicine_comes_by_twentieths() {
        let mut b = Body { health: 50.0, ..whole() };
        let mut h = Harm::default();
        run(&mut b, &mut h, &Around { held: true, bed: Some(2.0), ..shore() }, 60);
        assert!((b.health - 52.0).abs() < 0.01, "{}", b.health);
        let mut b = Body { health: 50.0, healing: 20.0, ..whole() };
        run(&mut b, &mut h, &shore(), 1);
        assert!((b.health - 51.0).abs() < 1e-4);
        run(&mut b, &mut h, &shore(), 300);
        assert!((b.health - 70.0).abs() < 0.02 && b.healing == 0.0, "{b:?}");
    }

    #[test]
    fn bad_air_and_deep_water_hurt() {
        let (mut b, mut h) = (whole(), Harm::default());
        let foul = Compartment { oxygen: 0.05, carbon: 0.2, pressure: 1.0 };
        run(&mut b, &mut h, &Around { compartment: Some(foul), ..shore() }, 60);
        assert!((b.oxygen - 90.0).abs() < 0.01, "{b:?}");
        // Over a tenth of carbon dioxide is too much, whatever the oxygen.
        for (oxygen, carbon, left) in [(0.18, 0.12, 90.0), (0.18, 0.09, 100.0), (0.14, 0.0, 90.0)] {
            let (mut b, mut h) = (whole(), Harm::default());
            run(&mut b, &mut h, &Around { compartment: Some(Compartment { oxygen, carbon, pressure: 1.0 }), ..shore() }, 60);
            assert!((b.oxygen - left).abs() < 0.01, "{oxygen} {carbon}: {b:?}");
        }
        let mut air = Volume::empty(20.0);
        (air.vol[OXYGEN], air.vol[CO2]) = (0.0005, 0.1);
        breath(&mut air);
        breath(&mut air);
        assert!((air.vol[OXYGEN] - 0.000_15).abs() < 1e-7 && (air.vol[CO2] - 0.100_35).abs() < 1e-7 && air.total == air.vol[OXYGEN] + air.vol[CO2]);
        let (mut b, mut h) = (whole(), Harm::default());
        let deep = Around { height: -200.0, head: -200.0, wet: 1.0, head_wet: 0.0, water: 0.0, ..shore() };
        tick(&mut b, &mut h, 0, &mut 0.0, &deep, false);
        assert!(b.debuffs & ailment::PRESSURE != 0 && b.health < 100.0, "{b:?}");
    }
}
