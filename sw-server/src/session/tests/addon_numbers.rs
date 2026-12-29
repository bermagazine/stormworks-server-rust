//! Every function of `server` that takes a number, given numbers no game
//! has: none of them may end the server or hold it up. The place of a
//! number in a call is written `<what a script would give>`.
//!
//! One call a tick: each number of a call made one of [`FEW`] with the
//! others as they are, and all of them at once. To look closer:
//! `SW_NUMBERS=many` tries [`MANY`], `each` gives every call a server of its
//! own, `all` tries all at sea too, `SW_NUMBERS_OF=text` takes only the
//! calls with that text in them.

use super::*;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::time::{Duration, Instant};
use sw_core::space::{with_backend, Backend};

use crate::session::lab::{Lab, HERE};

const FEW: [&str; 4] = ["0/0", "1/0", "-1e300", "3e9"];
const MANY: [&str; 18] =
    ["0/0", "1/0", "-1/0", "1e300", "-1e300", "1e38", "-1e38", "1e19", "1e12", "-1e12", "4294967296", "3e9", "-3e9", "2147483647", "-2147483648", "1e-310", "0", "-1"];

/// `$M` is a place near the player and `$T` one turned, `v` and `w`
/// vehicles, `g` the group of the first, `c` a character, `a` an animal, `o`
/// a crate; `on` calls a function with the voxel of each component of a list
/// of `v`'s.
const CALLS: &[&str] = &[
    "server.setPlayerPos(1, $M)",
    "server.setObjectPos(c, $M)",
    "server.setObjectPos(o, $M)",
    "server.setObjectPos(a, $M)",
    "server.setVehiclePos(v, $M)",
    "server.moveVehicle(v, $M)",
    "server.setGroupPos(g, $M)",
    "server.moveGroup(g, $M)",
    "server.setVehiclePosSafe(v, $M)",
    "server.moveVehicleSafe(v, $M)",
    "server.setGroupPosSafe(g, $M)",
    "server.moveGroupSafe(g, $M)",
    "server.setVehiclePos(v, $T)",
    "server.moveVehicle(v, $T)",
    "server.setObjectPos(o, $T)",
    "server.getAstroPos($M)",
    "server.getVehiclePos(v, <0>, <0>, <0>)",
    "server.spawnAddonVehicle($M, <0>, <37>)",
    "server.spawnAddonComponent($M, <0>, <0>, <0>, <0>)",
    "server.spawnAddonLocation($M, <0>, <0>)",
    "server.spawnNamedAddonLocation('labs', $M)",
    "server.spawnObject($M, <2>)",
    "server.spawnObject($T, <2>)",
    "server.spawnCharacter($M, <1>)",
    "server.spawnAnimal($M, <1>, <1>)",
    "server.spawnCreature($M, <1>, <1>)",
    "server.spawnEquipment($M, <15>, <1>, <1>)",
    "server.spawnEquipment($M, <31>, <1>, <1>)",
    "server.spawnFire($M, <1>, <1>, true, false, <0>, <1>)",
    "server.spawnFire($M, <1>, <1>, true, true, v, <1>)",
    "server.spawnExplosion($M, <1>)",
    "server.spawnTsunami($M, <1>)",
    "server.spawnWhirlpool($M, <1>)",
    "server.spawnTornado($M)",
    "server.spawnMeteor($M, <1>, true)",
    "server.spawnMeteorShower($M, <1>, true)",
    "server.spawnVolcano($M)",
    "server.setOilSpill($M, <1>)",
    "server.getOilSpill($M)",
    "server.setWeather(<0>, <0>, <0>)",
    "server.getWeather($M)",
    "server.getTile($M)",
    "server.getTilePurchased($M)",
    "server.getTileTransform($M, 'data/tiles/island12.xml', <5000>)",
    "server.getOceanTransform($M, <0>, <5000>)",
    "server.getOceanFloor($M)",
    "server.pathfind($M, at(<1000>, 0, <1000>), 'ocean_path', '')",
    "server.pathfindOcean($M, at(<1000>, 0, <1000>))",
    "server.getTileInventory($M)",
    "server.setTileInventory($M, <1>, <1>, <1>, <1>, <1>)",
    "server.isInZone($M, 'zone')",
    "server.isInTransformArea($M, $T, <1>, <1>, <1>)",
    "server.isLocationClear($T, <1>, <1>, <1>)",
    "server.setCharacterData(c, <50>, true, true)",
    "server.setCharacterData(a, <50>, true, true)",
    "server.setCharacterItem(c, <2>, <15>, true, <1>, <1>)",
    "server.setCharacterItem(c, <1>, <31>, true, <1>, <1>)",
    "server.getCharacterItem(c, <2>)",
    "server.setCharacterSeated(c, v, <0>, <1>, <0>)",
    "server.setAITarget(c, $M) server.setAIState(c, <1>)",
    "server.setAITargetVehicle(c, <1>) server.setAITargetCharacter(c, <1>)",
    "server.setAICharacterTeam(c, <1>)",
    "server.setAIVehicleTeam(v, <1>)",
    "server.setCreatureMoveTarget(a, $M)",
    "server.addDamage(v, <10>, <0>, <0>, <0>, <1>)",
    "server.addDamage(w, <10>, <0>, <0>, <0>, <1>)",
    "on('seats', function(x, y, z) server.setVehicleSeat(v, x, y, z, <1>, <1>, <1>, <1>, true, true, true, true, true, true, true) end)",
    "on('buttons', function(x, y, z) server.setVehicleKeypad(v, x, y, z, <1>, <1>) end)",
    "on('tanks', function(x, y, z) server.setVehicleTank(v, x, y, z, <10>, <1>) end)",
    "on('hoppers', function(x, y, z) server.setVehicleHopper(v, x, y, z, <10>, <0>) end)",
    "on('batteries', function(x, y, z) server.setVehicleBattery(v, x, y, z, <1>) end)",
    "on('guns', function(x, y, z) server.setVehicleWeapon(v, x, y, z, <10>) end)",
    "server.spawnVehicleRope(v, <0>, <0>, <0>, w, <0>, <0>, <0>, <5>, <0>)",
    "server.setCurrency(<1>, <1>)",
    "server.setGameSetting('day_length', <30>)",
    "server.addMapObject(-1, <1>, <0>, <0>, <1>, <1>, <1>, <1>, <1>, <1>, 'l', <1>, 'h', <1>, <1>, <1>, <1>)",
    "server.setPopup(-1, <1>, 'n', true, 't', <1>, <1>, <1>, <1>, <1>, <1>)",
    "server.notify(<-1>, 't', 'm', <1>)",
    "server.setAudioMood(<-1>, <1>)",
    "server.getPlaylistData(<0>) server.getLocationData(<0>, <0>) server.getLocationComponentData(<0>, <0>, <0>)",
    "server.getAddonData(<0>) server.getLocationIndex(<0>, 'labs') server.spawnMissionLocation($M, <0>, <0>)",
    "server.setPlayerPos(<1>, $M)",
    "server.getPlayerPos(<1>) server.getPlayerName(<1>) server.getPlayerLookDirection(<1>) server.getPlayerCharacterID(<1>)",
    "server.kickPlayer(<3>) server.addAdmin(<3>) server.removeAdmin(<3>) server.addAuth(<3>) server.removeAuth(<3>)",
    "server.getVehicleData(<1>) server.getVehicleComponents(<1>) server.getVehicleGroup(<1>) server.getVehicleSimulating(<1>) server.getVehicleLocal(<1>) server.getVehicleFireCount(<1>)",
    "server.setVehicleEditable(<1>, true) server.setVehicleInvulnerable(<1>, true) server.setVehicleShowOnMap(<1>, true) server.setVehicleTooltip(<1>, 'a') server.setVehicleTransponder(<1>, true) server.resetVehicleState(<1>)",
    "server.setVehiclePos(<1>, $M) server.moveVehicle(<1>, $M) server.setGroupPos(<1>, $M) server.moveGroup(<1>, $M)",
    "server.despawnVehicle(<1>, true) server.despawnVehicleGroup(<1>, true)",
    "server.getObjectData(<1>) server.getObjectPos(<1>) server.getObjectSimulating(<1>) server.getCharacterData(<1>) server.getCharacterVehicle(<1>) server.getFireData(<1>) server.getAITarget(<1>)",
    "server.setObjectPos(<1>, $M) server.setCharacterTooltip(<1>, 'a') server.setCreatureTooltip(<1>, 'a') server.setFireData(<1>, true, true)",
    "server.killCharacter(<1>) server.reviveCharacter(<1>) server.despawnObject(<1>, true)",
    "server.setAICharacterTargetTeam(c, <1>, true)",
    "server.setCreatureSeated(a, v, <0>, <1>, <0>) server.setSeated(c, v, <0>, <1>, <0>)",
    "server.pressVehicleButton(<1>, <1>)",
    "server.getVehicleSeat(v, <0>, <0>, <0>) server.getVehicleButton(v, <0>, <0>, <0>) server.getVehicleTank(v, <0>, <0>, <0>) server.getVehicleHopper(v, <0>, <0>, <0>) server.getVehicleBattery(v, <0>, <0>, <0>)",
    "server.getVehicleDial(v, <0>, <0>, <0>) server.getVehicleSign(v, <0>, <0>, <0>) server.getVehicleWeapon(v, <0>, <0>, <0>) server.getVehicleRopeHook(v, <0>, <0>, <0>)",
    "server.addMapLabel(<-1>, <1>, <1>, 'l', <1>, <1>) server.addMapLine(<-1>, <1>, $M, $M, <1>)",
    "server.removeMapObject(<-1>, <1>) server.removeMapLabel(<-1>, <1>) server.removeMapLine(<-1>, <1>) server.removeMapID(<-1>, <1>) server.removePopup(<-1>, <1>)",
    "server.setPopupScreen(<-1>, <1>, 'n', true, 't', <0>, <0>)",
    "server.httpGet(<0>, '/')",
];

/// The call with each number in turn, then with all, one of `tried`. The
/// places are apart, so that what is spawned at them does not meet.
fn made(call: &str, tried: &[&str]) -> Vec<String> {
    let numbers = call.replace("$M", "<><><>").replace("$T", "<><><><><><>").matches('<').count();
    let mut out = Vec::new();
    for (row, hostile) in tried.iter().enumerate() {
        for which in (0..=numbers).filter(|which| numbers != 1 || *which == 0) {
            let (x, z) = (3 + 15 * which, 3 + 20 * row);
            let call = call.replace("$M", &format!("at(<{x}>, <1>, <{z}>)")).replace("$T", &format!("turned(<1>, <0>, <0>, <{x}>, <1>, <{z}>)"));
            let one = |(k, piece): (usize, &str)| if k % 2 == 1 && (which == numbers || k / 2 == which) { format!("({hostile})") } else { piece.to_owned() };
            out.push(call.split(['<', '>']).enumerate().map(one).collect());
        }
    }
    out
}

/// What is tried at sea as well, where the waves are.
const AT_SEA: [&str; 16] = [
    "server.setPlayerPos(1", "server.moveVehicle(v, $M", "server.setVehiclePos(v, $T", "server.spawnObject($M", "server.spawnEquipment($M, <31>", "server.spawnFire($M, <1>, <1>, true, true",
    "server.spawnExplosion", "server.spawnTsunami", "server.spawnWhirlpool", "server.spawnTornado", "server.spawnMeteor(", "server.setOilSpill", "server.setWeather", "'tanks'", "'batteries'",
    "server.spawnVehicleRope",
];

/// Two vehicles with one of what a script can set.
fn bench(lab: &mut Lab, by: [f64; 3]) {
    let mut parts: Vec<(&str, u8, &str, [i32; 3], &str)> = (0..18 * 6).map(|i| ("01_block", 0, "", [i % 18, 0, i / 18], "")).collect();
    let above = ["seat", "button_keypad_large", "button_throttle_lever", "battery_small", "fluid_tank_small", "gun_drum_small", "gun_s", "steam_coal_hopper", "rope_hook"];
    parts.extend(above.iter().enumerate().map(|(k, name)| (*name, 0, "", [(k as i32 % 6) * 3 + 1, if above[k].starts_with("button") { 1 } else { 2 }, (k as i32 / 6) * 3 + 1], "")));
    let text = built(&parts, &[]);
    for x in [0.0, 8.0] {
        let definitions = Definition::cut(&text, lab.s.catalog.as_mut()).unwrap();
        lab.s.spawn_vehicles("bench", definitions, Transform { pos: [by[0] + x, by[1] + 2.0, by[2] + 8.0], rot: [0.0, 0.0, 0.0, 1.0] }).unwrap();
    }
}

/// The scene, whose script makes `calls` from tick 90 on, one a tick.
fn scene(calls: &[String], sea: bool) -> Option<Lab> {
    let [x, y, z] = if sea { [0.0, 1.0, 1000.0] } else { HERE };
    let list: String = calls.iter().map(|c| format!("function() {c} end,\n")).collect();
    let script = format!(
        "function turned(a, b, c, x, y, z) local m = at(x, y, z) m[1] = a m[2] = b m[7] = c return m end
         function on(list, f) for _, part in pairs(parts[list]) do f(part.pos.x, part.pos.y, part.pos.z) end end
         calls = {{ {list} }}
         function act(t)
             if t == 0 then
                 X, Y, Z = {x}, {y}, {z}
                 if {sea} then server.setPlayerPos(1, at(0, 1, 0)) put('boat', at(-15, 0, 0), 1) end
             end
             if t == 1 then
                 man('c', at(4, 0.5, 0)) a = server.spawnAnimal(at(-4, 0.5, 0), 1, 1) o = server.spawnObject(at(0, 0.5, -4), 2)
             end
             if t == 80 then
                 for id = 1, 400 do
                     local _, there = server.getVehicleData(id)
                     if there and #server.getVehicleComponents(id).components.guns > 0 then v, w = v or id, id end
                 end
                 g = server.getVehicleData(v).group_id
                 parts = server.getVehicleComponents(v).components
                 kinds = 0 for name, list in pairs(parts) do if #list > 0 then kinds = kinds + 1 else server.announce('none', name) end end
             end
             if t >= 90 and calls[t - 89] then calls[t - 89]() end
         end"
    );
    let mut lab = Lab::new(&script, &[37])?;
    lab.s.addons.as_mut().unwrap().with_every_dlc();
    bench(&mut lab, [x, y, z]);
    lab.until(80);
    assert_eq!(lab.number("kinds"), 7.0, "of the signs, dials and what else: {:?}", lab.said());
    lab.until(89);
    Some(lab)
}

#[test]
fn no_number_an_addon_gives_ends_the_server_or_holds_it_up() {
    try_all(false);
}

#[test]
fn no_number_an_addon_gives_at_sea_ends_the_server_or_holds_it_up() {
    try_all(true);
}

/// A server goes on from the world as this one keeps it.
fn kept(lab: &mut Lab) {
    let save = lab.s.world_to_keep(None, &[]).unwrap();
    let (read, unread) = crate::save::WorldSave::decode(&save.encode()).unwrap();
    assert_eq!(unread, 0);
    let back = |world: &mut World, catalog: &mut sw_core::definition::Catalog| {
        read.restore(world, Some(catalog), None);
    };
    let mut lab = Lab::of_world("function act(t) end", &[37], back).unwrap();
    lab.s.restore_rods(&read.rods);
    lab.s.keep_ropes(read.scene.and_then(|scene| scene.ropes));
    lab.until(60);
}

/// Every kind of what a script spawns, of a size or with values no such
/// thing has.
#[test]
fn no_kind_of_thing_of_an_odd_size_ends_the_server_or_holds_it_up() {
    let mut wrong = Vec::new();
    for hostile in ["0/0", "-1", "1/0", "0"] {
        let call = |(k, call): (usize, String)| call
            .replace("$M", &format!("at({}, 1, {})", 3 + k % 16 * 6, 3 + k / 16 * 6))
            .replace("$N", &format!("({hostile})"));
        let creatures = (0..105).map(|kind| format!("server.spawnCreature($M, {kind}, $N)"));
        let animals = [0, 1, 4].into_iter().map(|kind| format!("server.spawnAnimal($M, {kind}, $N)"));
        let objects = (0..90).map(|kind| format!("server.spawnObject($M, {kind})"));
        let items = (1..155).map(|item| format!("server.spawnEquipment($M, {item}, $N, $N)"));
        let calls: Vec<String> = creatures.chain(animals).chain(objects).chain(items).enumerate().map(call).collect();
        run(calls, false, &mut wrong);
    }
    assert!(wrong.is_empty(), "{} ended it: {wrong:#?}", wrong.len());
}

fn try_all(sea: bool) {
    let how = std::env::var("SW_NUMBERS").unwrap_or_default();
    let tried: &[&str] = if how.contains("many") { &MANY } else { &FEW };
    let only = std::env::var("SW_NUMBERS_OF").unwrap_or_default();
    let mut wrong = Vec::new();
    for call in CALLS.iter().filter(|c| c.contains(&only) && (!sea || how.contains("all") || AT_SEA.iter().any(|part| c.contains(part)))) {
        let made = made(call, tried);
        let together = if how.contains("each") { 1 } else { made.len() };
        for calls in made.chunks(together) {
            run(calls.to_vec(), sea, &mut wrong);
        }
    }
    assert!(wrong.is_empty(), "{} ended it: {wrong:#?}", wrong.len());
}

/// The calls one a tick on a server, a new one from the next call on when a
/// call ends it or the script. What ended a server goes to `wrong`.
fn run(calls: Vec<String>, sea: bool, wrong: &mut Vec<String>) {
    let mut left = &calls[..];
    let (began, mut slowest) = (Instant::now(), (Duration::ZERO, String::new()));
    while !left.is_empty() {
        let (mut at, mut last) = (0, left.len() - 1);
        let ran = catch_unwind(AssertUnwindSafe(|| {
            with_backend(Backend::Bullet, || {
                let mut lab = scene(left, sea)?;
                // Some ticks more for what the last ones do, a pass of the
                // streamer at the least.
                let more = if sea { 200 } else { 70 };
                while at < last + more {
                    at += 1;
                    let tick = Instant::now();
                    lab.tick();
                    slowest = slowest.clone().max((tick.elapsed(), left[last.min(at - 1)].clone()));
                    assert!(tick.elapsed() < Duration::from_secs(5), "{:?} for a tick", tick.elapsed());
                    // An addon that did wrong is called no more.
                    if let (Some(wrong), true) = (lab.s.addons().unwrap().list()[0].first_errors().get("onTick"), last >= at) {
                        println!("    {}: {wrong}", left[at - 1]);
                        last = at - 1;
                    }
                }
                kept(&mut lab);
                Some(())
            })
        }));
        last = last.min(at.max(1) - 1);
        match ran {
            Ok(None) => return,
            Ok(Some(())) => {}
            Err(why) => {
                let why = why.downcast_ref::<String>().cloned().or_else(|| why.downcast_ref::<&str>().map(|s| (*s).to_owned())).unwrap_or_default();
                println!("ENDED at tick {at} by {}: {why}", left[last]);
                wrong.push(format!("{}: {why}", left[last]));
            }
        }
        left = &left[last + 1..];
    }
    println!("{:.1} s, a tick up to {:?} ({}) from {}", began.elapsed().as_secs_f64(), slowest.0, slowest.1, calls[0]);
}
