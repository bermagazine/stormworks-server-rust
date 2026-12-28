//! The oil on the sea and the volcanoes on the server (`sw_core::oil_spill`,
//! `sw_core::volcano`; addresses of 1.15.33): taken from what the world
//! tells a joining client (events 65 and 66), worked on each tick after the
//! meteors (0x140547AD0), told to addons, given back in those events as
//! they are now to whoever joins later and to the save. Clients work on
//! their own copies: nothing is sent when an addon sets or clears the oil
//! (`sub_140278E70` and `sub_140605780` tell nobody either). What the
//! vehicles let out onto the sea they put there in their tick
//! ([`crate::sensing::Board::spill`]); what an eruption does to those near
//! it is [`super::volcano`]'s.

use super::*;
use sw_core::oil_spill::OilSpill;
use sw_core::volcano::Volcano;
use sw_script::addon::{translation, Arg, Matrix};

/// Event 65's blobs of the volcanoes and of the oil's counters.
const VOLCANOES: usize = 3;
const OIL: usize = 5;
/// Event 115 `spawn_volcanic_eruption`.
const ERUPTION: u32 = 115;

impl Sessions {
    /// The volcanoes and the oil of the world, from its recorded events.
    pub(super) fn nature_from_world(&mut self) {
        let Some(world) = self.world.as_ref() else { return };
        let blobs = world.recorded(65).and_then(|b| Event::decode_body(65, &mut sw_proto::Reader::new(b))).and_then(|e| match e {
            Event::LoadEnvState { blobs } => Some(blobs),
            _ => None,
        });
        self.volcanoes = blobs.as_ref().and_then(|b| Volcano::read_blob(&b[VOLCANOES])).unwrap_or_default();
        // The event's body is one blob, its length before it.
        let grids = world.recorded(66).and_then(|b| b.get(4..)).unwrap_or_default();
        self.oil_spill = OilSpill::read(blobs.as_ref().map_or(&[], |b| &b[OIL]), grids);
        self.oil_recorded = !self.oil_spill.is_empty();
    }

    /// The oil on the sea.
    pub fn oil_spill(&self) -> &OilSpill {
        &self.oil_spill
    }

    pub(crate) fn oil_spill_mut(&mut self) -> &mut OilSpill {
        &mut self.oil_spill
    }

    pub fn volcanoes(&self) -> &[Volcano] {
        &self.volcanoes
    }

    /// The volcanoes' tick, then the oil's, whose changes the addons hear
    /// of (`onOilSpill`: the cell's x and z, the change, what is there now,
    /// the vehicle it came from or -1).
    pub(super) fn nature_step(&mut self) {
        self.health_told();
        self.volcano_step();
        let changes = self.oil_spill.tick();
        // A spill changes cells every tick: nothing is queued for nobody.
        if changes.is_empty() || !self.addons_handle("onOilSpill") {
            return;
        }
        for change in changes {
            let args = vec![
                Arg::Num(f64::from(change.cell.0)),
                Arg::Num(f64::from(change.cell.1)),
                Arg::Num(f64::from(change.delta)),
                Arg::Num(f64::from(change.total)),
                Arg::Int(i64::from(change.vehicle)),
            ];
            self.addon_event("onOilSpill", args);
        }
    }

    /// Whether a tile is among those the server has loaded; without tiles
    /// of its own every one is.
    fn tile_loaded(&self, (x, z): (i32, i32)) -> bool {
        self.tiles.as_ref().is_none_or(|t| t.is_active(x, z))
    }

    /// `server.spawnVolcano` (`sub_1405F9AD0`): the volcano nearest to the
    /// place erupts, unless that is east of 156 km. The addons hear of it
    /// with the script's matrix.
    pub(crate) fn spawn_volcano(&mut self, at: &Matrix) -> bool {
        let km = (at[12] * 0.001 + 0.5).floor();
        if (1000 * ((km * 1000.0 / 1000.0 + 0.5).floor() as i32)) as f32 > 156_000.0 {
            return false;
        }
        self.erupt([at[12], at[13], at[14]], Some(at))
    }

    /// The volcano nearest to a place erupts, if there is one and its tile
    /// is loaded: the addons hear of it with `told`, else with its own
    /// place, every peer is told (event 115: the volcano's tile), and every
    /// one of that tile is triggered (`sub_14064F2B0`).
    fn erupt(&mut self, near: [f64; 3], told: Option<&Matrix>) -> bool {
        let Some(index) = Volcano::nearest(&self.volcanoes, near) else { return false };
        let Volcano { tile, position, .. } = self.volcanoes[index];
        if !self.tile_loaded(tile) {
            return false;
        }
        self.addon_event("onVolcano", vec![Arg::Matrix(told.copied().unwrap_or_else(|| translation(position)))]);
        let body: Vec<u8> = [tile.0, tile.1].iter().flat_map(|v| v.to_le_bytes()).collect();
        self.tell_everyone_item(&PoolItem { type_id: ERUPTION, body });
        let rom = self.physics.as_ref().and_then(|p| p.rom()).map(std::path::Path::to_owned);
        for v in self.volcanoes.iter_mut().filter(|v| v.tile == tile) {
            v.trigger();
            v.load(rom.as_deref());
        }
        true
    }

    /// Request 64 `spawn_volcanic_eruption` of the menu (`sub_1406EF370`,
    /// case 0x40): a place, east of 156 km too. For admins when the menu is
    /// locked, and refused silently else.
    pub(super) fn eruption_request(&mut self, index: usize, body: &[u8]) {
        if !self.peers[index].is_admin && self.menu_locked {
            return;
        }
        let label = self.peers[index].label();
        let at: Option<Vec<f64>> = (0..3).map(|k| Some(f64::from_le_bytes(body.get(8 * k..8 * k + 8)?.try_into().ok()?))).collect();
        let Some(at) = at else { return self.unhandled(&label, 64, body) };
        if self.erupt([at[0], at[1], at[2]], None) {
            self.info(format!("{label} woke the volcano nearest to ({:.0}, {:.0})", at[0], at[2]));
        }
    }

    /// Event 65 as the world is now: its fish, its mineral and oil
    /// deposits, its volcanoes and the oil's counters; and event 66, the
    /// oil on the sea, when there is some or the world came with some. What
    /// a joining client is told and what a save keeps.
    pub(super) fn nature_now(&self) -> Vec<PoolItem> {
        let Some(world) = self.world.as_ref() else { return Vec::new() };
        let mut events = Vec::new();
        if let Some(env) = minerals::env_now(world, &self.wildlife, &self.minerals, &self.oil, &self.contamination) {
            events.push(self.env_with_nature(&env).unwrap_or(env));
        }
        if self.oil_recorded || !self.oil_spill.is_empty() {
            let grids = self.oil_spill.write_grids();
            let body = (grids.len() as u32).to_le_bytes().into_iter().chain(grids).collect();
            events.push(PoolItem { type_id: 66, body });
        }
        events
    }

    fn env_with_nature(&self, env: &PoolItem) -> Option<PoolItem> {
        let Some(Event::LoadEnvState { mut blobs }) = Event::decode_body(65, &mut sw_proto::Reader::new(&env.body)) else {
            return None;
        };
        // A blob this server could not read stays as it was.
        if Volcano::read_blob(&blobs[VOLCANOES]).is_some() {
            blobs[VOLCANOES] = Volcano::write_blob(&self.volcanoes);
        }
        blobs[OIL] = self.oil_spill.write_blob();
        Event::LoadEnvState { blobs }.to_item().ok()
    }
}
