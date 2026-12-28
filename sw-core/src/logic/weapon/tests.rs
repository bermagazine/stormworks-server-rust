use super::*;

fn definition(weapon_type: u32, weapon_class: u32) -> ComponentDefinition {
    ComponentDefinition { class: CLASS_WEAPON, weapon_type, weapon_class, ..ComponentDefinition::default() }
}

struct Bench {
    bools: Vec<bool>,
    numbers: Vec<f32>,
    power: Grid,
    damage: u32,
    infinite_ammo: bool,
    ceasefire: bool,
    host: bool,
    frame: Option<BodyFrame>,
}

impl Bench {
    fn new(slots: usize) -> Bench {
        let mut power = Grid::default();
        power.infinite = true;
        Bench { bools: vec![false; slots], numbers: vec![0.0; slots], power, damage: 0, infinite_ammo: false, ceasefire: false, host: true, frame: None }
    }

    fn tick(&mut self, weapons: &mut Weapons, index: u32) -> bool {
        let mut around = Around {
            bools: &mut self.bools,
            numbers: &mut self.numbers,
            power: &mut self.power,
            damage: self.damage,
            infinite_ammo: self.infinite_ammo,
            ceasefire: self.ceasefire,
            dlc: true,
            host: self.host,
            frame: self.frame.as_ref(),
        };
        weapons.tick(index, &mut around)
    }

    fn tick_all(&mut self, weapons: &mut Weapons) {
        weapons.begin_tick();
        for i in 0..weapons.list.len() as u32 {
            self.tick(weapons, i);
        }
    }
}

/// A frame at rest: the grid's origin at `at`, unturned.
fn still(at: [f64; 3]) -> BodyFrame {
    BodyFrame { centre: at, axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], velocity: [0.0; 3], spin: [0.0; 3], mass: 1000.0, body_mass: 1000.0, gravity: 10.0, carried: false, waters: crate::drive::Waters::Patch, mass_centre: [0.0; 3] }
}

fn slots(base: u32) -> [u32; 6] {
    [base, base + 1, base + 2, base + 3, base + 4, base + 5]
}

#[test]
fn breech_target_runs_its_reload_timer_and_infinite_ammo_close_loads_one() {
    let mut weapons = Weapons::default();
    let index = weapons.add(&definition(2, 0), &[0, 1, 2, 3, 4, 5]);
    weapons.list[0].state.has_state = true;
    let mut b = Bench::new(6);

    b.bools[1] = true;
    b.tick(&mut weapons, index);
    assert_eq!((weapons.list[0].state.breech_open_target, weapons.list[0].state.reload_counter), (true, 2));
    b.tick(&mut weapons, index);
    assert_eq!(weapons.list[0].state.reload_counter, 1);
    b.tick(&mut weapons, index);
    assert!(weapons.list[0].state.breech_open);

    b.bools[1] = false;
    b.infinite_ammo = true;
    b.tick(&mut weapons, index);
    assert_eq!((weapons.list[0].state.breech_open_target, weapons.list[0].state.reload_counter, weapons.list[0].state.ammo_loaded), (false, 2, 1));
    b.tick(&mut weapons, index);
    b.tick(&mut weapons, index);
    assert!(!weapons.list[0].state.breech_open);
    b.tick(&mut weapons, index);
    assert!(b.bools[3]);
    assert_eq!(b.numbers[5], 1.0);
}

#[test]
fn rotary_spinup_counts_up_idle_and_down_when_the_trigger_is_held() {
    let mut weapons = Weapons::default();
    let index = weapons.add(&definition(2, 2), &[0, 1, 2, 3, 4, 5]);
    let mut b = Bench::new(6);
    for _ in 0..30 {
        b.tick(&mut weapons, index);
    }
    assert_eq!(weapons.list[0].spinup_counter, 30);
    b.bools[0] = true;
    b.tick(&mut weapons, index);
    assert_eq!(weapons.list[0].spinup_counter, 29);
    b.ceasefire = true;
    b.tick(&mut weapons, index);
    assert_eq!(weapons.list[0].spinup_counter, 30);
}

#[test]
fn a_damaged_gun_takes_no_input() {
    let mut weapons = Weapons::default();
    let index = weapons.add(&definition(2, 0), &[0, 1, 2, 3, 4, 5]);
    let mut b = Bench::new(6);
    b.damage = 1;
    b.bools[1] = true;
    b.tick(&mut weapons, index);
    assert!(!weapons.list[0].state.breech_open_target);
}

/// A machine gun (class 0) with a round, pointing along its definition's
/// y axis at rest: one projectile of ammunition 6 at 800 m/s, the recoil
/// `-v * 0.1 * 50` at the muzzle, the latch set and two numbers drawn.
#[test]
fn a_loaded_gun_fires_one_round_with_its_recoil() {
    let mut weapons = Weapons::default();
    let index = weapons.add(&definition(2, 0), &[0, 1, 2, 3, 4, 5]);
    weapons.list[0].state.ammo_loaded = 1;
    weapons.list[0].state.ammo_damage = 0;
    weapons.list[0].muzzle = 2.0 * 0.25 + 0.175;
    let mut b = Bench::new(6);
    b.frame = Some(still([0.0, 10.0, 0.0]));
    b.bools[0] = true;
    weapons.begin_tick();
    b.tick(&mut weapons, index);
    let fired = weapons.take_fired();
    let Fired::Projectile { ammo, kind, position, velocity, direction, fuse, .. } = fired[0] else { panic!("{fired:?}") };
    assert_eq!((ammo, kind, fuse), (6, 0, 0.0));
    assert!((length(velocity) - 800.0).abs() < 1e-2);
    assert!(direction[1] > 0.999);
    // The muzzle: 0.675 - 0.05 along y, 0.03 back along z.
    assert!((position[1] - (10.0 + 0.625)).abs() < 1e-4 && (position[2] + 0.03).abs() < 1e-6, "{position:?}");
    let Fired::Push { force, wake, .. } = fired[1] else { panic!() };
    assert!(wake);
    assert!((force[1] - -velocity[1] * 0.1 * 50.0).abs() < 1e-2);
    let w = &weapons.list[0];
    assert!(w.state.is_detonated);
    assert_eq!(w.state.rng, lcg(lcg(0)));
    assert_eq!(weapons.shots[0], 1);
    // Fired: no longer ready; the latch holds until the breech opens.
    b.tick(&mut weapons, index);
    assert!(weapons.take_fired().is_empty());
    assert!(!b.bools[3]);
}

#[test]
fn the_vehicle_fires_at_most_the_class_cap_in_a_tick() {
    let mut weapons = Weapons::default();
    for n in 0..8 {
        let i = weapons.add(&definition(2, 0), &slots(0));
        weapons.list[i as usize].state.ammo_loaded = 1;
        let _ = n;
    }
    let mut b = Bench::new(6);
    b.frame = Some(still([0.0; 3]));
    b.bools[0] = true;
    b.tick_all(&mut weapons);
    let shots = weapons.take_fired().iter().filter(|f| matches!(f, Fired::Projectile { .. })).count();
    assert_eq!(shots, 6);
    assert!(weapons.list[6].capped && weapons.list[7].capped);
}

#[test]
fn a_fuse_is_set_for_large_he_and_any_fragmentation_round() {
    let mut weapons = Weapons::default();
    let index = weapons.add(&definition(2, 3), &slots(0));
    weapons.list[0].state.ammo_loaded = 1;
    weapons.list[0].state.ammo_damage = 1;
    let mut b = Bench::new(6);
    b.frame = Some(still([0.0; 3]));
    b.bools[0] = true;
    b.numbers[2] = 0.5;
    weapons.begin_tick();
    b.tick(&mut weapons, index);
    let Fired::Projectile { fuse, ammo, .. } = weapons.take_fired()[0] else { panic!() };
    assert_eq!(ammo, 9);
    // 0.5 with a jitter of +-0.01 from the third number.
    let third = lcg(lcg(lcg(0)));
    assert_eq!(fuse, ((unit(third) * 0.02) - 0.0099999998) + 0.5);
}

fn port(name: &str, gender: u32, joined: Option<(u32, &str, u32)>) -> Port {
    Port { name: name.into(), gender, orientation: 0, alignment: 0, joined_any: joined.is_some(), joined: joined.map(|(w, n, g)| (w, n.into(), g)) }
}

/// A receiver (`weapon_belt_type` 2) on body `body` at `voxel`, turned by
/// `rotation`, with the stock receiver's couplings: "connector" facing +y
/// aligned +z, free, and "a" facing -y; `magnet_offset` (0, 0.5, 0).
fn receiver(weapons: &mut Weapons, body: u32, voxel: [i32; 3], rotation: [i32; 9]) -> u32 {
    let i = weapons.add(&ComponentDefinition { weapon_belt_type: 2, ..definition(3, 1) }, &slots(0));
    let w = &mut weapons.list[i as usize];
    (w.body, w.voxel, w.rotation, w.magnet_offset) = (body, voxel, rotation, [0.0, 0.5, 0.0]);
    w.ports = vec![
        Port { name: "connector".into(), gender: 0, orientation: 2, alignment: 4, joined: None, joined_any: false },
        Port { name: "a".into(), gender: 0, orientation: 3, alignment: 4, joined: None, joined_any: true },
    ];
    i
}

/// Two receivers face to face across two bodies (`sub_14045A130`): the
/// one of body 0 at voxel (0, 0, 0) facing +y, the one of body 1 at
/// (0, 1, 0), turned half round z (facing -y): both ends are 0.125 m up.
#[test]
fn two_receivers_face_to_face_on_two_bodies_are_joined() {
    let mut weapons = Weapons::default();
    let a = receiver(&mut weapons, 0, [0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1]);
    let b = receiver(&mut weapons, 1, [0, 1, 0], [-1, 0, 0, 0, -1, 0, 0, 0, 1]);
    weapons.centres = vec![[0.0; 3], [0.0; 3]];
    let frames = [still([0.0; 3]), still([0.0, 0.0, 0.0])];
    let ends = weapons.receiver_ends(&frames);
    assert_eq!(ends.len(), 2);
    assert!((ends[0].point[1] - 0.125).abs() < 1e-9 && (ends[1].point[1] - 0.125).abs() < 1e-9, "{ends:?}");
    assert!(ends[0].meets(&ends[1]) && ends[1].meets(&ends[0]));
    weapons.join_receivers(a, b);
    let mut bench = Bench::new(6);
    bench.tick_all(&mut weapons);
    assert!(bench.bools[4], "connected");
    weapons.clear_peers();
    bench.tick_all(&mut weapons);
    assert!(!bench.bools[4]);
    // Facing the same way, or too far apart: not joined.
    let frames = [still([0.0; 3]), still([0.0, 0.2, 0.0])];
    let ends = weapons.receiver_ends(&frames);
    assert!(!ends[0].meets(&ends[1]));
    weapons.list[b as usize].rotation = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    weapons.list[b as usize].voxel = [0, 0, 0];
    let ends = weapons.receiver_ends(&[still([0.0; 3]), still([0.0; 3])]);
    assert!(!ends[0].meets(&ends[1]), "both face +y");
    // A connector joined to something does not join.
    weapons.list[a as usize].ports[0].joined_any = true;
    let ends = weapons.receiver_ends(&[still([0.0; 3]), still([0.0; 3])]);
    assert!(ends[0].connector.is_none());
}

/// A receiver joined to one of another vehicle says so, and the feed
/// does not follow it.
#[test]
fn a_receiver_joined_across_vehicles_is_connected_but_hands_nothing() {
    let mut weapons = Weapons::default();
    let a = receiver(&mut weapons, 0, [0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1]);
    weapons.list[a as usize].state.ammo_loaded = 0;
    weapons.join_foreign(a);
    let mut bench = Bench::new(6);
    bench.tick_all(&mut weapons);
    assert!(bench.bools[4]);
    let mut around = Around { bools: &mut bench.bools, numbers: &mut bench.numbers, power: &mut bench.power, damage: 0, infinite_ammo: false, ceasefire: false, dlc: true, host: true, frame: None };
    assert!(!weapons.pull(a as usize, None, &mut around));
}

/// A drum (`b` -> `a`), a belt (`a` / `b`) and a gun's `in`: when the
/// breech opens with feed, the gun takes the belt's round and the belt
/// one from the drum, of its first kind with rounds.
#[test]
fn an_opening_breech_pulls_a_round_down_the_belt_from_the_drum() {
    let mut weapons = Weapons::default();
    let drum = weapons.add(&ComponentDefinition { weapon_ammo_capacity: 100, ..definition(5, 1) }, &slots(0));
    let belt = weapons.add(&definition(3, 1), &slots(6));
    let gun = weapons.add(&ComponentDefinition { weapon_ammo_feed: true, ..definition(2, 1) }, &slots(12));
    weapons.list[drum as usize].ports = vec![port("b", 0, Some((belt, "a", 0))), port("a", 0, None)];
    weapons.list[belt as usize].ports = vec![port("a", 0, Some((drum, "b", 0))), port("b", 0, Some((gun, "in", 2)))];
    weapons.list[gun as usize].ports = vec![port("in", 2, Some((belt, "b", 0)))];
    for w in &mut weapons.list {
        w.state.ammo_type = 7;
    }
    weapons.list[drum as usize].property_ammo_type = 7;
    weapons.list[drum as usize].state.ammo_storage = [0, 3, 0, 0, 0];
    weapons.list[belt as usize].state.ammo_loaded = 1;
    weapons.list[belt as usize].state.ammo_damage = 2;
    let mut b = Bench::new(18);
    // Open the breech: 4 ticks of class 1 reload, then it opens and pulls.
    b.bools[13] = true;
    for _ in 0..6 {
        b.tick_all(&mut weapons);
    }
    let g = &weapons.list[gun as usize].state;
    assert_eq!((g.breech_open, g.ammo_loaded, g.ammo_damage), (true, 1, 2));
    let belt_state = &weapons.list[belt as usize].state;
    assert_eq!((belt_state.ammo_loaded, belt_state.ammo_damage), (1, 1));
    assert_eq!(weapons.list[drum as usize].state.ammo_storage, [0, 2, 0, 0, 0]);
    // The belt says it holds a round; the drum's count.
    assert!(b.bools[9]);
    assert_eq!(b.numbers[5], 2.0);
}

/// A junction lets nothing through `b1` while switched on.
#[test]
fn a_switched_junction_closes_its_b1_side() {
    let mut weapons = Weapons::default();
    let junction = weapons.add(&ComponentDefinition { weapon_belt_type: 3, ..definition(3, 4) }, &slots(0));
    let left = weapons.add(&definition(3, 4), &slots(6));
    weapons.list[junction as usize].ports = vec![port("b1", 0, Some((left, "a", 0)))];
    weapons.list[left as usize].ports = vec![port("a", 0, Some((junction, "b1", 0)))];
    weapons.list[left as usize].state.ammo_loaded = 1;
    let mut b = Bench::new(12);
    b.bools[0] = true;
    let mut around = Around { bools: &mut b.bools, numbers: &mut b.numbers, power: &mut b.power, damage: 0, infinite_ammo: false, ceasefire: false, dlc: true, host: true, frame: None };
    assert!(!weapons.pull(junction as usize, None, &mut around));
    weapons.begin_tick();
    around.bools[0] = false;
    assert!(weapons.pull(junction as usize, None, &mut around));
    assert_eq!(weapons.list[junction as usize].state.ammo_loaded, 1);
    // A class-4 belt part waits 30 ticks while the shell moves.
    assert_eq!(weapons.list[junction as usize].state.ammo_shift_counter, 30);
}

/// A loader (`out` 1, `in` 2) pushes: the part ahead of it takes from
/// the loader, which takes from behind.
#[test]
fn a_powered_loader_moves_its_line_forward() {
    let mut weapons = Weapons::default();
    let back = weapons.add(&definition(3, 4), &slots(0));
    let loader = weapons.add(&ComponentDefinition { weapon_belt_type: 1, ..definition(3, 4) }, &slots(6));
    let ahead = weapons.add(&definition(3, 4), &slots(12));
    weapons.list[back as usize].ports = vec![port("b", 0, Some((loader, "in", 2)))];
    weapons.list[loader as usize].ports = vec![port("out", 1, Some((ahead, "a", 0))), port("in", 2, Some((back, "b", 0)))];
    weapons.list[ahead as usize].ports = vec![port("a", 0, Some((loader, "out", 1)))];
    weapons.list[back as usize].state.ammo_loaded = 1;
    weapons.list[loader as usize].state.ammo_loaded = 1;
    let mut b = Bench::new(18);
    b.bools[6] = true;
    b.tick_all(&mut weapons);
    let loaded: Vec<u32> = weapons.list.iter().map(|w| w.state.ammo_loaded).collect();
    assert_eq!(loaded, [0, 1, 1]);
}

#[test]
fn a_rocket_launcher_fires_a_missile_and_reloads() {
    let mut weapons = Weapons::default();
    let index = weapons.add(&ComponentDefinition { weapon_ammo_capacity: 4, ..definition(6, 3) }, &slots(0));
    weapons.list[0].state.ammo_loaded = 4;
    weapons.list[0].state.ammo_damage = 1;
    let mut b = Bench::new(6);
    b.frame = Some(still([0.0; 3]));
    b.bools[0] = true;
    weapons.begin_tick();
    b.tick(&mut weapons, index);
    let fired = weapons.take_fired();
    let Fired::Projectile { ammo, kind, velocity, .. } = fired[0] else { panic!() };
    assert_eq!((ammo, kind), (11, 1));
    assert!((length(velocity) - 50.0).abs() < 1e-3);
    assert_eq!((weapons.list[0].state.reload_counter, weapons.list[0].state.ammo_loaded), (60, 3));
    // While reloading: not ready, no pass-through while rockets are left.
    b.tick(&mut weapons, index);
    assert!(!b.bools[3] && !b.bools[4]);
}

/// A medium warhead, armed, older than a second, that stops dead: an
/// impact of ammunition 14, kind 1, energy 2, from the host.
#[test]
fn an_armed_warhead_that_hits_goes_off() {
    let mut weapons = Weapons::default();
    let index = weapons.add(&definition(1, 3), &slots(0));
    weapons.list[0].impact_threshold = 5.0;
    let mut b = Bench::new(6);
    let mut moving = still([0.0; 3]);
    moving.velocity = [0.0, 0.0, 20.0];
    b.frame = Some(moving);
    b.bools[0] = true;
    for _ in 0..62 {
        b.tick(&mut weapons, index);
    }
    assert!(weapons.take_fired().is_empty());
    b.frame = Some(still([0.0; 3]));
    b.tick(&mut weapons, index);
    let fired = weapons.take_fired();
    assert!(matches!(fired[..], [Fired::Impact { ammo: 14, kind: 1, energy, .. }] if energy == 2.0), "{fired:?}");
    assert!(weapons.list[0].state.is_detonated);
    b.frame = Some(moving);
    b.tick(&mut weapons, index);
    assert!(weapons.take_fired().is_empty());
}

#[test]
fn an_emp_warhead_makes_the_hosts_emp() {
    let mut weapons = Weapons::default();
    let index = weapons.add(&definition(0, 1), &slots(0));
    let mut b = Bench::new(6);
    b.frame = Some(still([1.0, 2.0, 3.0]));
    b.damage = 1;
    for _ in 0..61 {
        b.tick(&mut weapons, index);
    }
    assert_eq!(weapons.take_fired(), [Fired::Emp { position: [1.0, 2.0, 3.0] }]);
}

/// A drum damaged past 10 is told once (event 165), then fires its rounds
/// off in bursts and goes off at the end.
#[test]
fn a_burning_drum_cooks_off_and_then_goes_off() {
    let mut weapons = Weapons::default();
    let index = weapons.add(&ComponentDefinition { weapon_ammo_capacity: 100, ..definition(5, 1) }, &slots(0));
    weapons.list[0].state.ammo_storage = [5, 0, 0, 0, 0];
    weapons.list[0].state.ammo_type = 7;
    let mut b = Bench::new(6);
    b.frame = Some(still([0.0; 3]));
    b.damage = 11;
    let mut fired = Vec::new();
    for _ in 0..2000 {
        b.tick(&mut weapons, index);
        // The host's weight of the rounds is pushed every tick as well.
        fired.extend(weapons.take_fired().into_iter().filter(|f| !matches!(f, Fired::Push { .. })));
    }
    assert!(matches!(fired[0], Fired::Detonate { .. }));
    assert_eq!(fired.iter().filter(|f| matches!(f, Fired::Detonate { .. })).count(), 1);
    // 12 bursts (100 / 10 below the floor of 12); every round of the
    // drum leaves before them or with the end.
    let bursts = fired.iter().filter(|f| matches!(f, Fired::Burst { .. })).count();
    assert!(bursts <= 5 && bursts > 0, "{bursts}");
    assert!(weapons.list[0].state.is_detonated);
    let last = fired.last().unwrap();
    assert!(matches!(last, Fired::Impact { ammo: 12, kind: 2, .. }) || weapons.list[0].state.ammo_storage == [0; 5]);
}

#[test]
fn the_euler_matrix_is_the_originals() {
    // sub_1400C9F60 with only the first angle: a turn about x.
    let m = euler(0.5, 0.0, 0.0);
    assert!((m[4] - 0.5f32.cos()).abs() < 1e-6 && (m[5] - 0.5f32.sin()).abs() < 1e-6);
    let m = euler(0.0, 0.0, 0.5);
    assert!((m[3] + 0.5f32.sin()).abs() < 1e-6 && (m[4] - 0.5f32.cos()).abs() < 1e-6);
}

#[test]
fn unsupported_weapon_types_do_not_touch_logic_slots() {
    let mut weapons = Weapons::default();
    let index = weapons.add(&definition(4, 3), &[]);
    let mut b = Bench::new(2);
    b.bools = vec![true; 2];
    b.numbers = vec![17.0; 2];
    b.tick(&mut weapons, index);
    // Its slots are all 0: the count goes to slot 0, nothing else moves.
    assert_eq!(b.bools, vec![true, true]);
    assert_eq!(b.numbers, vec![0.0, 17.0]);
}

/// With `infinite_ammo` a breech that takes the round of the belt ahead of
/// it leaves the belt its round (`sub_14033E2B0`: `src.ammo_loaded = 0`
/// only for a part that is not a breech, or without infinite ammunition),
/// so the line behind does not move up; without it the belt is emptied
/// and takes the next round from behind. A player's vehicle ran so
/// (its handshake: ceasefire and infinite ammunition on).
#[test]
fn a_breech_with_infinite_ammo_leaves_the_belt_its_round() {
    for infinite in [false, true] {
        let mut weapons = Weapons::default();
        let gun = weapons.add(&ComponentDefinition { weapon_ammo_feed: true, ..definition(2, 4) }, &slots(0));
        let belt = weapons.add(&definition(3, 4), &slots(6));
        let back = weapons.add(&definition(3, 4), &slots(12));
        weapons.list[gun as usize].ports = vec![port("in", 2, Some((belt, "a", 0)))];
        weapons.list[belt as usize].ports = vec![port("a", 0, Some((gun, "in", 2))), port("b", 0, Some((back, "a", 0)))];
        weapons.list[back as usize].ports = vec![port("a", 0, Some((belt, "b", 0)))];
        for (w, damage) in [(belt, 3), (back, 1)] {
            let w = &mut weapons.list[w as usize];
            w.state.ammo_loaded = 1;
            w.state.ammo_damage = damage;
            w.state.ammo_type = 12;
        }
        weapons.list[gun as usize].state.ammo_type = 12;
        let mut b = Bench::new(18);
        b.infinite_ammo = infinite;
        let mut around = Around { bools: &mut b.bools, numbers: &mut b.numbers, power: &mut b.power, damage: 0, infinite_ammo: infinite, ceasefire: true, dlc: true, host: true, frame: None };
        weapons.begin_tick();
        assert!(weapons.pull(gun as usize, None, &mut around));
        let held: Vec<(u32, i32)> = weapons.list.iter().map(|w| (w.state.ammo_loaded, w.state.ammo_damage)).collect();
        if infinite {
            assert_eq!(held, [(1, 3), (1, 3), (1, 1)]);
        } else {
            assert_eq!(held, [(1, 3), (1, 1), (0, 1)]);
        }
    }
}

#[test]
fn a_round_is_priced_as_sub_14033e900_prices_it() {
    let table: Vec<(u32, u32)> = [8, 9, 12, 13, 14, 7, 6, -1].iter().map(|&t| (round_price(t, 0), round_price(t, 3))).collect();
    assert_eq!(table, [(2, 4), (5, 10), (50, 100), (100, 200), (500, 1000), (1, 2), (1, 2), (1, 2)]);
}

/// What a career world pays for the ammunition of a spawn, part by part in
/// the list's order (`sub_14041CB20` of v1.15.33, and its server's answers).
#[test]
fn the_first_fill_is_paid_for_and_cut_to_what_the_money_buys() {
    let part = |weapon_type: u32, class: u32, ammo_type: i32, damage: i32, filled: u32| {
        let mut weapons = Weapons::default();
        weapons.add(&definition(weapon_type, class), &[]);
        let w = &mut weapons.list[0];
        (w.property_ammo_type, w.property_ammo_damage, w.state.ammo_type) = (ammo_type, damage, ammo_type);
        match weapon_type {
            5 => w.state.ammo_storage[damage as usize] = filled,
            _ => w.state.ammo_loaded = filled,
        }
        weapons
    };
    let pay = |mut weapons: Weapons, money: i32, charge: bool| {
        let left = weapons.pay_for_fill(money, charge);
        let s = &weapons.list[0].state;
        (s.ammo_loaded.wrapping_add(s.ammo_storage.iter().fold(0, |n, k| n.wrapping_add(*k))), left)
    };
    // A drum of 100: 2 a round, 1 of the first kind.
    assert_eq!(pay(part(5, 0, 7, 1, 100), 1000, true), (100, 800));
    assert_eq!(pay(part(5, 0, 7, 0, 100), 1000, true), (100, 900));
    assert_eq!(pay(part(5, 0, 7, 1, 100), 151, true), (75, 1));
    assert_eq!(pay(part(5, 0, 7, 1, 100), 0, true), (0, 0));
    // Free for what no player spawned.
    assert_eq!(pay(part(5, 0, 7, 1, 100), 0, false), (100, 0));
    // The original's own: money below 0 buys a count below 0.
    assert_eq!(pay(part(5, 0, 7, 1, 100), -5, true), (-2i32 as u32, -1));
    // A launcher: 50 a rocket.
    assert_eq!(pay(part(6, 0, 7, 0, 4), 120, true), (2, 20));
    assert_eq!(pay(part(6, 0, 7, 0, 4), 120, false), (4, 120));
    // A large belt's one round, at 100: only when the money is there,
    // whoever spawned it.
    assert_eq!(pay(part(3, 4, 12, 1, 1), 100, true), (1, 0));
    assert_eq!(pay(part(3, 4, 12, 1, 1), 100, false), (1, 100));
    assert_eq!(pay(part(3, 4, 12, 1, 1), 99, true), (0, 99));
    assert_eq!(pay(part(3, 4, 12, 1, 1), 99, false), (0, 99));
    // A small belt and a breech have none to pay for.
    assert_eq!(pay(part(3, 0, 7, 1, 0), 100, true), (0, 100));
    assert_eq!(pay(part(2, 4, 12, 1, 0), 100, true), (0, 100));
    // One money for all of them.
    let mut two = part(6, 0, 7, 0, 4);
    two.list.extend(part(5, 0, 7, 1, 100).list);
    assert_eq!(two.pay_for_fill(260, true), 0);
    assert_eq!((two.list[0].state.ammo_loaded, two.list[1].state.ammo_storage[1]), (4, 30));

    // One vehicle as the original's server v1.15.33 filled it for the money
    // there was, and the money it left: four kinds of drum, one set to no
    // rounds, a launcher and a belt part of each of the two large classes.
    let parts = [(5, 0, 7, 1, 100), (5, 0, 7, 0, 100), (5, 2, 8, 2, 50), (5, 2, 9, 3, 20), (6, 0, 7, 0, 4), (3, 4, 12, 1, 1), (3, 5, 13, 0, 1)];
    let mut arms = Weapons::default();
    for (weapon_type, class, ammo_type, damage, filled) in parts {
        arms.list.extend(part(weapon_type, class, ammo_type, damage, filled).list);
    }
    for (money, charge, rounds, left) in [
        (20_000, true, [100, 100, 50, 20, 4, 1, 1], 18_900),
        (350, true, [100, 100, 12, 0, 0, 0, 0], 2),
        (199, true, [99, 1, 0, 0, 0, 0, 0], 0),
        (100, true, [50, 0, 0, 0, 0, 0, 0], 0),
        (99, true, [49, 1, 0, 0, 0, 0, 0], 0),
        // Spawned by an addon.
        (100, false, [100, 100, 50, 20, 4, 1, 1], 100),
    ] {
        let mut arms = arms.clone();
        assert_eq!(arms.pay_for_fill(money, charge), left);
        let held = |w: &Weapon| w.state.ammo_loaded + w.state.ammo_storage.iter().sum::<u32>();
        assert_eq!(arms.list.iter().map(held).collect::<Vec<_>>(), rounds, "with {money}");
    }
}

/// Money below 0 buys a count below 0; one of -1 in a drum on fire is the
/// original's division by zero (`idiv` at 0x140390705), which ends its
/// server. Not this one.
#[test]
fn a_drum_with_a_count_of_minus_one_burns_without_a_division_by_zero() {
    let mut weapons = Weapons::default();
    let index = weapons.add(&ComponentDefinition { weapon_ammo_capacity: 100, ..definition(5, 1) }, &slots(0));
    let w = &mut weapons.list[0];
    (w.property_ammo_type, w.property_ammo_damage) = (7, 1);
    w.state.ammo_storage = [0, 100, 0, 0, 0];
    assert_eq!(weapons.pay_for_fill(-2, true), 0);
    assert_eq!(weapons.list[0].state.ammo_storage, [0, u32::MAX, 0, 0, 0]);
    let mut b = Bench::new(6);
    b.frame = Some(still([0.0; 3]));
    b.damage = 11;
    for _ in 0..2000 {
        b.tick(&mut weapons, index);
    }
    assert!(weapons.list[0].state.is_detonated);
}

/// A first spawn that has a state file: a full fill is paid for, the
/// file's rounds stay.
#[test]
fn a_first_spawn_with_a_state_file_pays_for_a_fill_and_keeps_its_rounds() {
    let mut weapons = Weapons::default();
    weapons.add(&ComponentDefinition { weapon_ammo_capacity: 4, ..definition(6, 0) }, &slots(0));
    weapons.list[0].state.ammo_loaded = 1;
    assert_eq!(weapons.pay_for_refill(1000, true), 800);
    assert_eq!(weapons.list[0].state.ammo_loaded, 1);
    assert_eq!(weapons.pay_for_refill(1000, false), 1000);
    assert_eq!(weapons.pay_for_refill(120, true), 20);
    assert_eq!(weapons.list[0].state.ammo_loaded, 1);
}

#[test]
fn the_rounds_are_put_back_as_they_were_kept() {
    let armed = || {
        let mut weapons = Weapons::default();
        weapons.add(&definition(5, 0), &slots(0));
        (weapons.list[0].body, weapons.list[0].component) = (2, 3);
        weapons.of.insert((2, 3), 0);
        weapons
    };
    let mut weapons = armed();
    let s = &mut weapons.list[0].state;
    (s.ammo_type, s.ammo_damage, s.ammo_loaded, s.ammo_storage) = (8, 2, 1, [0, 5, 6, 0, 7]);
    let kept = weapons.ammunition();
    assert_eq!(kept, [Ammunition { body: 2, component: 3, ammo_type: 8, ammo_damage: 2, loaded: 1, stored: [0, 5, 6, 0, 7] }]);
    let mut fresh = armed();
    assert!(fresh.set_ammunition(&kept[0]));
    assert_eq!(fresh.ammunition(), kept);
    assert!(!fresh.set_ammunition(&Ammunition { component: 4, ..kept[0] }));
}
