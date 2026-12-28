//! What a vehicle gives back to its tile when it is taken into a workbench
//! (`sub_1405FD1D0`).
//!
//! The original, body by body: unless `settings+8` (`infinite_money`), the
//! price (`def+644`) of every component whose registry flags have neither
//! 0x800 nor 0x20000000 goes to the money. Then, again only without
//! `infinite_money`, the body's contents go to the warehouse row of the
//! vehicle's tile (`sub_14047FD00`) and its ammunition to the money (see
//! [`Vehicle::take_workbench_resources`]). With `infinite_money` nothing is
//! paid, nothing is returned and nothing of the vehicle is cleared.

use super::*;
use sw_core::definition::Catalog;
use sw_script::addon::TileInventory;
use crate::vehicle::Vehicle;

/// The money and the warehouse delta of a returned vehicle, its live state
/// emptied of what was returned, and the binary document the client gets
/// back from the editor patched to match.
fn recover(vehicle: &mut Vehicle, catalog: Option<&mut Catalog>) -> Result<(TileInventory, u32, (i32, i32)), String> {
    vehicle.write_state();
    let mut catalog = catalog;
    let mut refund = 0u32;
    if let Some(catalog) = catalog.as_deref_mut() {
        for component in vehicle.definition.component_plans.iter().flatten() {
            if let Ok(definition) = catalog.get(&component.definition) {
                if definition.flags & 0x2000_0800 == 0 {
                    refund = refund.wrapping_add(definition.value);
                }
            }
        }
    }

    if let Some(workbench) = vehicle.workbench.as_mut() {
        let catalog = catalog.as_deref_mut().ok_or("component definitions are unavailable to update the workbench vehicle")?;
        let unpacked = sw_proto::pack::unpack(&workbench.packed).ok_or("the workbench vehicle does not unpack")?;
        let updated = sw_core::binary::clear_returned_resources(&unpacked, &mut |name| {
            catalog.get(name).ok().map(|definition| sw_core::classes::Sort::of(&definition))
        })?;
        workbench.packed = sw_proto::pack::pack(&updated);
    }

    let tile = vehicle.workbench.as_ref().map(|workbench| workbench.place).unwrap_or(vehicle.transform.pos);
    let tile = crate::tiles::tile_of(tile);
    let (inventory, ammo) = vehicle.take_workbench_resources();
    Ok((inventory, refund.wrapping_add(ammo), tile))
}

impl Sessions {
    /// Recovers one loaded vehicle into its original workbench tile: the
    /// money it pays back and the document to hand the editor, when it was
    /// changed. The caller then removes the record from the world. With
    /// `infinite_money` it is `(0, None)` and the vehicle is left as it is;
    /// so it is for one of a group that is not loaded (0x140652850 and
    /// 0x140656A80 pay back what `V+224` holds), its ammunition is not paid.
    pub(super) fn return_workbench_vehicle(&mut self, vehicle_id: u32) -> Result<(u32, Option<Vec<u8>>), String> {
        let infinite_money = self.world.as_ref().and_then(World::settings).is_some_and(|settings| settings.infinite_money);
        if infinite_money {
            return Ok((0, None));
        }
        let Some(mut vehicle) = self.world.as_ref().and_then(|world| world.spawned().iter().find(|v| v.id == vehicle_id)).cloned() else {
            return Ok((0, None));
        };
        let (delta, refund, tile) = recover(&mut vehicle, self.catalog.as_mut())?;
        let packed = vehicle.workbench.as_ref().map(|workbench| workbench.packed.clone());
        let changed = delta != TileInventory::default();
        let item = {
            let Some(world) = self.world.as_mut() else { return Ok((refund, packed)) };
            if let Some(current) = world.record_mut(vehicle_id) {
                *current = vehicle;
            }
            changed.then(|| world.return_tile_inventory(tile, delta))
        };
        if let Some(item) = item {
            self.tell_everyone_item(&item);
        }
        Ok((refund, packed))
    }
}
