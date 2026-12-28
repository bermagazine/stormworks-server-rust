//! Hands what is looked at on a screen to the vehicle whose scripts draw it
//! (`sw_core::logic::screens`, not the original's: a server never draws).
//!
//! The way is the picture's own, backwards: over the radio a receiver
//! hears, when both carry pictures (`sub_1404AD7C0`, flag 8), to the
//! connector at the other side (`sub_1401FE940`), and along a rope to the
//! hook at its other end, through any cable pulleys between
//! (`sub_14031D590`). What was shown in one tick is drawn in the next.

use sw_core::logic::hook::subtypes;
use sw_core::logic::screens::{End, Wish};
use sw_core::logic::signal::{Radio, Signal, REC_VIDEO};

use super::connection::{logic_mut, logic_of};
use super::Physics;
use crate::vehicle::Vehicle;

impl Physics {
    /// Every picture of another end that a screen showed in the last tick
    /// is asked of the end that sends it.
    pub(super) fn pass_wishes(&mut self, vehicles: &mut [Vehicle]) {
        for mut wish in std::mem::take(&mut self.board.wishes) {
            let Some((vehicle, end)) = self.sender(vehicles, &mut wish) else { continue };
            if let Some(logic) = logic_mut(vehicles, vehicle) {
                logic.want_picture(Wish { vehicle, end, ..wish });
            }
        }
    }

    fn sender(&self, vehicles: &[Vehicle], wish: &mut Wish) -> Option<(u32, End)> {
        wish.hops = wish.hops.checked_sub(1)?;
        match wish.end {
            End::Radio(signal) => {
                let own = radio(vehicles, wish.vehicle, |at, _| at == signal)?.1;
                let (vehicle, index) = self.board.hears((wish.vehicle, own.index))?;
                Some((vehicle, End::Radio(radio(vehicles, vehicle, |_, r| r.index == index)?.0)))
            }
            End::Connector(connector) => self.connections.partner((wish.vehicle, connector)).map(|(vehicle, at)| (vehicle, End::Connector(at))),
            End::Hook(hook) => {
                let whole = |(vehicle, hook)| logic_of(vehicles, vehicle).filter(|l| l.hook_damage(hook) < 5)?.hooks().get(hook as usize);
                let (mut at, mut rope) = ((wish.vehicle, hook), 0);
                loop {
                    let partner = whole(at)?.partners[rope]?;
                    at = (partner.vehicle, partner.hook);
                    if whole(at)?.subtype != subtypes::CABLE_PULLEY {
                        // Any other end sends to its first partner only.
                        return (!partner.second).then_some((at.0, End::Hook(at.1)));
                    }
                    // A cable pulley hands on what comes along its other rope.
                    rope = usize::from(!partner.second);
                    wish.hops = wish.hops.checked_sub(1)?;
                }
            }
        }
    }
}

/// A radio that carries pictures, with its place among its vehicle's
/// signals.
fn radio(vehicles: &[Vehicle], vehicle: u32, is: impl Fn(u32, &Radio) -> bool) -> Option<(u32, &Radio)> {
    logic_of(vehicles, vehicle)?.signals().iter().enumerate().find_map(|(at, s)| match s {
        Signal::Radio(r) if r.flags & REC_VIDEO != 0 && is(at as u32, r) => Some((at as u32, r)),
        _ => None,
    })
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::Ordering::Relaxed;

    use super::*;
    use sw_core::definition::{Catalog, ComponentDefinition, LogicNode, Voxel};
    use sw_core::logic::hook::{self, Partner};
    use sw_core::logic::{connector, screens, signal};
    use sw_proto::Transform;

    /// The parts of a picture's way, all with the picture they take at
    /// their own voxel: a monitor whose power comes in there too, a video
    /// radio that sends and one that receives, a relay's of each (channel
    /// one apart), a connector, a hook, a cable pulley, a seat, a scope.
    fn catalog() -> Catalog {
        let mut catalog = Catalog::empty();
        let mut define = |name: &str, class: u32, more: &dyn Fn(&mut ComponentDefinition), nodes: &[(bool, u32)]| {
            let mut definition = ComponentDefinition {
                class,
                mass: 1.0,
                voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }],
                nodes: nodes.iter().map(|&(is_output, kind)| LogicNode { is_output, kind, position: [0; 3] }).collect(),
                node_orientations: vec![0; nodes.len()],
                node_labels: vec![String::new(); nodes.len()],
                ..Default::default()
            };
            more(&mut definition);
            catalog.insert(name, definition);
        };
        let (takes, gives) = ((false, 6), (true, 6));
        define("microprocessor", sw_core::definition::CLASS_MICROPROCESSOR, &|_| (), &[]);
        define("monitor", signal::CLASS_MONITOR, &|_| (), &[takes, (true, 5), (false, 0)]);
        define("scope", signal::CLASS_SCOPE, &|_| (), &[takes, (true, 0)]);
        define("seat", 1, &|_| (), &[takes]);
        let radio = |flags: u64| move |d: &mut ComponentDefinition| (d.flags, d.signal.rx_range) = (flags | signal::RADIO_VIDEO, 1000.0);
        define("sender", signal::CLASS_RADIO, &radio(signal::RADIO_SENDS), &[takes, (false, 1)]);
        define("receiver", signal::CLASS_RADIO, &radio(signal::RADIO_RECEIVES), &[gives, (false, 1)]);
        define("connector", connector::CLASS_CONNECTOR, &|_| (), &[takes, gives]);
        define("hook", hook::CLASS_ROPE_HOOK, &|d| d.logic_gate_subtype = subtypes::ANCHOR, &[takes, gives]);
        define("pulley", hook::CLASS_ROPE_HOOK, &|d| d.logic_gate_subtype = subtypes::CABLE_PULLEY, &[]);
        catalog
    }

    /// A vehicle of these parts, 2 m apart, with these picture links by
    /// their places; 0 of them is a script that counts how often it draws
    /// and on how wide a screen.
    fn vehicle(id: u32, x: f64, parts: &[&str], links: &[[usize; 2]]) -> Vehicle {
        let chip = "><microprocessor_definition width=\"2\" length=\"1\"><nodes>\
            <n id=\"1\" component_id=\"1\"><node mode=\"0\" type=\"6\"/></n>\
            <n id=\"2\" component_id=\"2\"><node mode=\"0\" type=\"5\"><position x=\"1\"/></node></n></nodes>\
            <group><components><c type=\"56\"><object id=\"10\" script=\"n=0 function onDraw() n=n+1 w=screen.getWidth() end \
            function onTick() output.setNumber(1,n) output.setNumber(2,w or 0) end\"/></c></components>\
            <components_bridge><c type=\"7\"><object id=\"1\"><in1 component_id=\"10\" node_index=\"1\"/></object></c>\
            <c type=\"5\"><object id=\"2\"><in1 component_id=\"10\"/></object></c></components_bridge>\
            </group></microprocessor_definition";
        let mut text = String::from("<vehicle is_static=\"true\"><bodies><body><components>");
        for (n, part) in parts.iter().enumerate() {
            let more = if *part == "microprocessor" { chip } else { "" };
            text += &format!("<c d=\"{part}\"><o r=\"1,0,0,0,1,0,0,0,1\" {more}><vp x=\"{}\"/></o></c>", n * 8);
        }
        text += "</components></body></bodies><logic_node_links>";
        for [from, to] in links {
            text += &format!("<logic_node_link type=\"6\"><voxel_pos_0 x=\"{}\"/><voxel_pos_1 x=\"{}\"/></logic_node_link>", from * 8, to * 8);
        }
        text += "</logic_node_links></vehicle>";
        let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog())).unwrap();
        let mut logic = definition.logic.take();
        if let Some(logic) = logic.as_mut() {
            logic.set_infinite_batteries(true);
            let power: Vec<u32> = logic.signals().iter().filter_map(|s| if let Signal::Monitor(m) = s { Some(m.power) } else { None }).collect();
            power.into_iter().for_each(|p| logic.values_mut().0[p as usize] = true);
        }
        Vehicle { transform: Transform { pos: [x, 20.0, 0.0], ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(id) }
    }

    /// Whether the first script of the first vehicle goes on drawing, and
    /// the width of the screen it was told. On a busy machine a drawing
    /// can cost it a rest, which is shorter than what is waited here.
    fn drawn(physics: &mut Physics, vehicles: &mut [Vehicle], people: &[[f64; 3]]) -> (bool, u32) {
        let count = |v: &[Vehicle]| {
            let numbers = v[0].logic.as_ref().unwrap().values().2.iter().find(|c| c.numbers[0] > 0.0).map_or([0.0; 2], |c| [c.numbers[0], c.numbers[1]]);
            numbers.map(|n| n as u32)
        };
        physics.board_mut().people = people.to_vec();
        for tick in 0..10 {
            physics.tick_logic(vehicles, tick);
        }
        let before = count(vehicles)[0];
        for tick in 10..60 {
            physics.tick_logic(vehicles, tick);
            let [n, width] = count(vehicles);
            if n > before {
                return (true, width);
            }
        }
        (false, count(vehicles)[1])
    }

    fn world(vehicles: &mut [Vehicle]) -> Physics {
        let mut physics = Physics::new(None, Vec::new());
        vehicles.iter_mut().for_each(|v| assert!(physics.add(v)));
        physics
    }

    fn hooks_joined(vehicles: &mut [Vehicle], [a, b]: [(usize, usize, usize); 2]) {
        for ((v, hook, rope), (w, other, second)) in [(a, b), (b, a)] {
            let (vehicle, subtype) = (vehicles[w].id, vehicles[w].logic.as_ref().unwrap().hooks()[other].subtype);
            let partner = Partner { vehicle, hook: other as u32, subtype, second: second == 1, local: v == w };
            vehicles[v].logic.as_mut().unwrap().hooks_mut()[hook].partners[rope] = Some(partner);
        }
    }

    /// The scripts of one vehicle draw for what is shown on another, over
    /// each of the ways a picture can take, while a player is at the
    /// monitor.
    #[test]
    fn a_script_draws_for_a_monitor_on_another_vehicle() {
        let near = |m: u32| screens::DRAW_NEAR.store(m, Relaxed);
        let by = [[303.0, 20.0, 0.0]];
        let sender = |end: &str| vehicle(1, 0.0, &["microprocessor", end], &[[0, 1]]);
        let shown = |end: &str| vehicle(2, 300.0, &["monitor", end], &[[1, 0]]);
        near(15);

        // A radio.
        let mut pair = [sender("sender"), shown("receiver")];
        let mut physics = world(&mut pair);
        assert_eq!(drawn(&mut physics, &mut pair, &[[0.0, 20.0, 0.0]]), (false, 0), "nobody is at the monitor");
        assert_eq!(drawn(&mut physics, &mut pair, &by), (true, 32));
        near(0);
        assert!(!drawn(&mut physics, &mut pair, &by).0, "as the original's server");
        near(15);
        assert!(drawn(&mut physics, &mut pair, &by).0);
        let tune = |v: &mut Vehicle, to: f32| {
            let slot = v.logic.as_ref().unwrap().signals().iter().find_map(|s| if let Signal::Radio(r) = s { Some(r.numbers[0]) } else { None }).unwrap();
            v.logic.as_mut().unwrap().values_mut().1[slot as usize] = to;
        };
        tune(&mut pair[1], 7.0);
        assert!(!drawn(&mut physics, &mut pair, &by).0, "it does not hear");

        // Radios that relay each other's picture: it ends when the player
        // has gone, and no script is asked twice in a tick meanwhile.
        let relay = |id: u32, x: f64| vehicle(id, x, &["microprocessor", "receiver", "sender", "monitor"], &[[1, 2], [1, 3]]);
        let mut ring = [relay(1, 0.0), relay(2, 300.0)];
        for (v, [hears, says]) in ring.iter_mut().zip([[1.0, 2.0], [2.0, 1.0]]) {
            let slots: Vec<u32> = v.logic.as_ref().unwrap().signals().iter().filter_map(|s| if let Signal::Radio(r) = s { Some(r.numbers[0]) } else { None }).collect();
            let values = v.logic.as_mut().unwrap().values_mut().1;
            (values[slots[0] as usize], values[slots[1] as usize]) = (hears, says);
        }
        let mut physics = world(&mut ring);
        drawn(&mut physics, &mut ring, &by);
        let waiting = |physics: &mut Physics, vehicles: &mut [Vehicle]| {
            let one = |tick: u32| {
                physics.tick_logic(vehicles, tick);
                physics.board_mut().turn(tick + 1);
                physics.board_mut().wishes.len()
            };
            (60..100).map(one).max().unwrap()
        };
        let asked = waiting(&mut physics, &mut ring);
        assert!((2..=4).contains(&asked), "{asked} asked round the ring");
        drawn(&mut physics, &mut ring, &[]);
        assert_eq!(waiting(&mut physics, &mut ring), 0, "it ended");

        // A connector, connected and loose.
        let mut pair = [sender("connector"), shown("connector")];
        let mut physics = world(&mut pair);
        assert!(!drawn(&mut physics, &mut pair, &by).0, "loose");
        physics.connections.join((1, 0), (2, 0));
        assert_eq!(drawn(&mut physics, &mut pair, &by), (true, 32));

        // A rope, and one over a cable pulley between.
        let mut pair = [sender("hook"), shown("hook")];
        let mut physics = world(&mut pair);
        assert!(!drawn(&mut physics, &mut pair, &by).0, "no rope");
        hooks_joined(&mut pair, [(0, 0, 0), (1, 0, 0)]);
        assert_eq!(drawn(&mut physics, &mut pair, &by), (true, 32));
        let mut three = [sender("hook"), shown("hook"), vehicle(3, 150.0, &["pulley"], &[])];
        let mut physics = world(&mut three);
        hooks_joined(&mut three, [(0, 0, 0), (2, 0, 0)]);
        hooks_joined(&mut three, [(2, 0, 1), (1, 0, 0)]);
        assert_eq!(drawn(&mut physics, &mut three, &by), (true, 32));

        // Both ends on one vehicle.
        let mut one = [vehicle(1, 300.0, &["microprocessor", "connector", "connector", "monitor"], &[[0, 1], [2, 3]])];
        let mut physics = world(&mut one);
        physics.connections.join((1, 0), (1, 1));
        assert_eq!(drawn(&mut physics, &mut one, &[[306.0, 20.0, 0.0]]), (true, 32));

        // A seat's headset while a player sits there, a scope while one
        // looks through it.
        let mut worn = [vehicle(1, 0.0, &["microprocessor", "seat", "scope"], &[[0, 1]])];
        let mut physics = world(&mut worn);
        assert!(!drawn(&mut physics, &mut worn, &by).0, "nobody sits there");
        worn[0].logic.as_mut().unwrap().wear_headset(0, 1);
        assert_eq!(drawn(&mut physics, &mut worn, &by), (true, 256));
        worn[0].logic.as_mut().unwrap().occupy(0, false);
        assert!(!drawn(&mut physics, &mut worn, &by).0);
        let mut scope = [vehicle(1, 0.0, &["microprocessor", "scope"], &[[0, 1]])];
        let mut physics = world(&mut scope);
        assert!(!drawn(&mut physics, &mut scope, &by).0);
        assert!(scope[0].logic.as_mut().unwrap().attach_scope([8, 0, 0], 5));
        assert_eq!(drawn(&mut physics, &mut scope, &by), (true, 256));
        near(0);
    }
}
