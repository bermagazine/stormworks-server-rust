//! The characters addons command from the seats of vehicles
//! (`server.setAIState` and its fellows): each tick, before the vehicles'
//! logic, what `sw_core::drive::ai` makes of the addon's orders goes into
//! the seat. Addresses are those of v1.15.33.

use super::*;
use sw_core::drive::ai::{self, Senses, Target};
use sw_script::addon::AiRecord;

/// Event 160 `set_input_ai`: the 48 hotkeys and the trigger of an AI's
/// seat. (Its axes are never told.)
fn set_input_ai(character: u32, keys: u64, trigger: bool) -> PoolItem {
    let mut body = character.to_le_bytes().to_vec();
    body.extend((0..48).map(|k| (keys >> k & 1) as u8));
    body.push(u8::from(trigger));
    PoolItem { type_id: 160, body }
}

impl Sessions {
    /// `sub_14060D2D0` for each character with `is_ai` that is no player's.
    pub(super) fn drive_npcs(&mut self) {
        self.npc_guns_tick();
        let commanded = |o: &&Object| matches!(&o.body, Body::Character { character, .. } if character.is_ai && character.char_type != 0);
        let ids: Vec<u32> = self.loose.iter().filter(commanded).map(|o| o.id as u32).collect();
        for id in ids {
            self.drive_npc(id);
        }
    }

    /// What it is about (`object+988`, `+992`, `+1000`) stays with the
    /// object while it is away and while nobody commands it.
    fn drive_npc(&mut self, id: u32) {
        let set = self.addons.as_ref().map(|h| h.orders(id)).unwrap_or_default();
        let orders = self.npc_orders.entry(id).or_default();
        orders.countdown = orders.countdown.saturating_sub(1);
        (orders.state, orders.target) = (set.state, set.target);
        let Some((vehicle, seat)) = self.seats.seat_of(id).map(|s| (s.place.vehicle, s.seat)) else {
            self.npc_fights(id, &set);
            return;
        };
        let mut orders = *orders;
        let (character, target) = (self.ai_target(&set, true), self.ai_target(&set, false));
        let (Some(physics), Some(world)) = (self.physics.as_ref(), self.world.as_mut()) else { return };
        let Some(v) = world.spawned().iter().find(|v| v.id == vehicle) else { return };
        let Some(logic) = v.logic.as_ref() else { return };
        // One without a node for its first axis or hotkey is not steered.
        let Some(seen) = logic.seat_now(seat) else {
            self.npc_fights(id, &set);
            return;
        };
        let (Some((crew, loaded)), Some(craft)) = (logic.crew(seat), physics.craft(v)) else { return };
        let barrel = crew.aims.as_ref().and_then(|a| physics.barrel(vehicle, a, loaded));
        let seed = &mut self.host_seed;
        let mut rand = || {
            *seed = seed.wrapping_mul(214_013).wrapping_add(2_531_011);
            (*seed >> 16 & 0x7FFF) as i32
        };
        let ray = |from, to| physics.met(vehicle, from, to);
        let mut senses = Senses { ray: &ray, rand: &mut rand, character, vehicle: target };
        let now = [seen.axis_input[0], seen.axis_input[1]];
        let to = ai::drive(crew.kind, &mut orders, &craft, now, barrel.as_ref(), &mut senses);
        let input = world.spawned_mut().iter_mut().find(|v| v.id == vehicle).and_then(|v| v.logic.as_mut()).and_then(|l| l.seat_input(seat));
        let changed = input.is_some_and(|input| to.into_seat(input)).then_some((to.pathing, to.idle, to.trigger));
        self.npc_orders.insert(id, orders);
        // A ship that has arrived has nothing more to do.
        if orders.state != set.state {
            if let Some(addons) = self.addons.as_mut() {
                addons.set_ai_state(id, orders.state);
            }
        }
        if let Some((pathing, idle, trigger)) = changed {
            self.tell_everyone_item(&set_input_ai(id, u64::from(pathing) | u64::from(idle) << 1, trigger));
        }
    }

    /// Whom (`object+972`) or what (`+968`) it is after: where that is and
    /// how fast it moves, a vehicle only as long as it is loaded.
    fn ai_target(&self, set: &AiRecord, character: bool) -> Option<Target> {
        let physics = self.physics.as_ref()?;
        if character {
            let id = (set.character != u32::MAX).then_some(set.character)?;
            return physics.character_moves(id).map(|(at, velocity)| Target { at, velocity });
        }
        let record = (set.vehicle != u32::MAX).then_some(set.vehicle).and_then(|id| self.world.as_ref()?.record(id))?;
        let craft = physics.craft(record);
        Some(craft.map_or(Target { at: record.transform.pos, velocity: [0.0; 3] }, |c| Target { at: c.at, velocity: c.velocity.map(f64::from) }))
    }
}

#[cfg(test)]
mod tests {
    use super::lab::Lab;
    use super::*;
    use sw_core::space::{with_backend, Backend};

    fn word(item: &PoolItem, at: usize) -> u32 {
        u32::from_le_bytes(item.body[at..at + 4].try_into().unwrap())
    }

    /// The boat of the stock addon `default_ai`, an NPC put at its helm and
    /// told to go somewhere, as in a run on the original server v1.15.33:
    /// there it sat a tick after it was told to (event 20), event 160 said
    /// once that it steers, and the boat was 119 m nearer to its place after
    /// 2000 ticks and had turned toward it. What unseats it: its health
    /// set to nothing, being killed, being moved; only the first is told
    /// to the addons.
    #[test]
    fn an_npc_at_the_helm_steers_as_on_the_original() {
        with_backend(Backend::Bullet, || {
            let script = "sat, up = '', '' function onCharacterSit(c, v, seat) sat = sat .. t .. ' ' .. seat .. ';' end\n\
                function onCharacterUnsit(c, v, seat) up = up .. t .. ' ' .. seat .. ';' end\n\
                function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1) man('helm', matrix.translation(0, 6, 1000)) end\n\
                if t == 40 then for _, n in ipairs({'diesel1', 'diesel2'}) do server.setVehicleTank(boat, n, 999, 1) end\n\
                for _, n in ipairs({'battery1', 'battery2'}) do server.setVehicleBattery(boat, n, 1) end\n\
                server.setCharacterSeated(helm, boat, 'Captain') server.setCharacterData(helm, 100, true, true)\n\
                server.setAITarget(helm, matrix.translation(300, 0, 1600)) server.setAIState(helm, 1) end\n\
                if t == 2100 then server.setCharacterData(helm, 0, true, true) end\n\
                if t == 2101 then d = server.getVehicleSeat(boat, 'Captain') left = d.seated_id end end";
            let Some(mut lab) = Lab::new(script, &[37]) else { return };
            let heard = lab.hear(2000, &[20, 160]);
            let helm = lab.id("helm");
            assert_eq!(heard.iter().filter(|(_, i)| i.type_id == 20 && word(i, 0) == helm).count(), 1, "{heard:?}");
            let keys: Vec<(i32, u8, usize)> = heard.iter().filter(|(_, i)| i.type_id == 160 && word(i, 0) == helm).map(|(t, i)| (*t, i.body[4], i.body.len())).collect();
            println!("160: {keys:?}");
            assert_eq!((keys.len(), keys[0].1, keys[0].2), (1, 1, 53));
            let boat = lab.id("boat");
            let at = |lab: &Lab| {
                let v = lab.s.world.as_ref().unwrap().record(boat).unwrap();
                v.transform.pos
            };
            let end = at(&lab);
            println!("the boat at {end:.2?}, the original's at 77.59, -0.27, 1191.57");
            let gone = (end[0] - 77.59).hypot(end[2] - 1191.57);
            assert!(gone < 40.0, "{end:?}");
            let heard = lab.hear(2110, &[42, 100]);
            assert!(heard.iter().any(|(_, i)| i.type_id == 100 && word(i, 0) == helm), "{heard:?}");
            let addon = &lab.s.addons().unwrap().list()[0];
            let text = |name: &str| format!("{:?}", addon.global(name));
            assert!(text("sat").contains(" Captain;") && text("up").contains(" Captain;"), "{} {}", text("sat"), text("up"));
            assert!(lab.s.seats.seat_of(helm).is_none());
        });
    }
}
