//! The events of damage (`reference/notes/damage_weapons.md`, 0): what the
//! host tells every peer, the server's own included, so that each applies
//! the same damage to its own copy of a vehicle. Kept apart from
//! [`crate::event::Event`] as a module of their own; each makes its pool
//! item and reads one back.
//!
//! Wire layouts are the serializers' (vtable slot 0 of each event class),
//! read in IDA; none has been recorded.

use crate::buffer::{Reader, Writer};
use crate::pool::PoolItem;

/// 52, `add_vehicle_physics_contact` (`sub_140160340`; serializer
/// `sub_140153850`, 45 bytes): a hard contact of a vehicle's body, or a
/// shot at a component of its own shape. Every peer puts it on the body's
/// list of contacts (`sub_1403B1DC0`, without `flag`) and the body's tick
/// turns it into damage (`sub_1403AF550`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehicleContact {
    /// 0 damages; 1 strikes a blade off a rotor.
    pub kind: u32,
    pub vehicle_id: u32,
    pub body: u32,
    /// In the body's space (from its centre of mass), metres.
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub amount: f32,
    /// Whether the other side met a voxel too (`+56`): not passed on by
    /// the peers.
    pub flag: bool,
    pub radius: f32,
}

impl VehicleContact {
    pub const TYPE: u32 = 52;

    pub fn to_item(&self) -> PoolItem {
        let mut w = Writer::new();
        w.u32(self.kind);
        w.u32(self.vehicle_id);
        w.u32(self.body);
        w.vec3f(self.position);
        w.vec3f(self.normal);
        w.f32(self.amount);
        w.bool(self.flag);
        w.f32(self.radius);
        PoolItem { type_id: Self::TYPE, body: w.into_bytes() }
    }

    pub fn read(body: &[u8]) -> Option<VehicleContact> {
        let mut r = Reader::new(body);
        Some(VehicleContact {
            kind: r.u32()?,
            vehicle_id: r.u32()?,
            body: r.u32()?,
            position: r.vec3f()?,
            normal: r.vec3f()?,
            amount: r.f32()?,
            flag: r.bool()?,
            radius: r.f32()?,
        })
    }
}

/// 53, `add_vehicle_damage` (`sub_140160460`; serializer `sub_140153A70`,
/// 30 bytes): damage in a sphere about a place of a vehicle's body, which
/// every peer applies (`sub_1403B03C0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehicleDamage {
    pub vehicle_id: u32,
    pub body: u32,
    /// In the body's space (from its centre of mass), metres.
    pub position: [f32; 3],
    pub amount: f32,
    pub radius: f32,
    /// Set the body on fire there first (`sub_1403B01A0`): an incendiary
    /// round's chance.
    pub ignite: bool,
    /// Show the hit (particles): a blast's.
    pub effects: bool,
}

impl VehicleDamage {
    pub const TYPE: u32 = 53;

    pub fn to_item(&self) -> PoolItem {
        let mut w = Writer::new();
        w.u32(self.vehicle_id);
        w.u32(self.body);
        w.vec3f(self.position);
        w.f32(self.amount);
        w.f32(self.radius);
        w.bool(self.ignite);
        w.bool(self.effects);
        PoolItem { type_id: Self::TYPE, body: w.into_bytes() }
    }

    pub fn read(body: &[u8]) -> Option<VehicleDamage> {
        let mut r = Reader::new(body);
        Some(VehicleDamage {
            vehicle_id: r.u32()?,
            body: r.u32()?,
            position: r.vec3f()?,
            amount: r.f32()?,
            radius: r.f32()?,
            ignite: r.bool()?,
            effects: r.bool()?,
        })
    }
}

/// 116, `spawn_emp` (`sub_140160EC0`; serializer `sub_140155380`, 36
/// bytes): an EMP at a place of the world for `ticks`, full within
/// `inner` metres of a body's centre and none beyond `outer`; every peer
/// hands each component of the bodies near the ticks (`sub_1405FA3D0`,
/// component vt+1008).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpawnEmp {
    pub position: [f64; 3],
    pub ticks: u32,
    pub inner: f32,
    pub outer: f32,
}

impl SpawnEmp {
    pub const TYPE: u32 = 116;

    pub fn to_item(&self) -> PoolItem {
        let mut w = Writer::new();
        w.vec3d(self.position);
        w.u32(self.ticks);
        w.f32(self.inner);
        w.f32(self.outer);
        PoolItem { type_id: Self::TYPE, body: w.into_bytes() }
    }

    pub fn read(body: &[u8]) -> Option<SpawnEmp> {
        let mut r = Reader::new(body);
        Some(SpawnEmp { position: r.vec3d()?, ticks: r.u32()?, inner: r.f32()?, outer: r.f32()? })
    }
}

/// 117, `spawn_explosion` (`sub_140160FB0`; serializer `sub_140155470`,
/// 32 bytes): what a peer shows and plays of an explosion
/// (`sub_1405FAC80` -> `sub_14049DEB0`, the magnitude kept at 10 at
/// most); it damages nothing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpawnExplosion {
    pub position: [f64; 3],
    pub magnitude: f32,
    pub size: f32,
}

impl SpawnExplosion {
    pub const TYPE: u32 = 117;

    pub fn to_item(&self) -> PoolItem {
        let mut w = Writer::new();
        w.vec3d(self.position);
        w.f32(self.magnitude);
        w.f32(self.size);
        PoolItem { type_id: Self::TYPE, body: w.into_bytes() }
    }

    pub fn read(body: &[u8]) -> Option<SpawnExplosion> {
        let mut r = Reader::new(body);
        Some(SpawnExplosion { position: r.vec3d()?, magnitude: r.f32()?, size: r.f32()? })
    }
}

/// Request 9 `repair_vehicle` (48 bytes, `c2s_requests.md`; relayed as
/// event 25 with the sender's peer id in front): the vehicle, the body,
/// the voxel the player repairs, where the player is (three `f64`, not
/// read by the repair), and by how much.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Repair {
    pub vehicle_id: u32,
    pub body: u32,
    pub voxel: [i32; 3],
    pub position: [f64; 3],
    pub amount: i32,
}

impl Repair {
    pub fn read(body: &[u8]) -> Option<Repair> {
        let mut r = Reader::new(body);
        Some(Repair {
            vehicle_id: r.u32()?,
            body: r.u32()?,
            voxel: [r.i32()?, r.i32()?, r.i32()?],
            position: r.vec3d()?,
            amount: r.i32()?,
        })
    }
}

/// Request 99 `damage_raycast` (52 bytes, `c2s_requests.md`; handler at
/// 0x14069FDBE): a ray from `from` to `to` in the world, and the amount of
/// damage where it meets a vehicle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DamageRaycast {
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub amount: f32,
}

impl DamageRaycast {
    pub fn read(body: &[u8]) -> Option<DamageRaycast> {
        let mut r = Reader::new(body);
        Some(DamageRaycast { from: r.vec3d()?, to: r.vec3d()?, amount: r.f32()? })
    }
}

/// 156, `spawn_projectile` (`sub_140162210`; serializer `sub_140157230`,
/// the same 64 bytes as request 94): a projectile every peer makes
/// (`sub_14021FDB0`, case 0x9D); with a parent object its place is in the
/// parent's frame and the parent is the owner.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpawnProjectile {
    pub ammo: u32,
    /// The kind; a drum's cook-off writes the slot's index here.
    pub kind: u32,
    pub position: [f64; 3],
    pub velocity: [f32; 3],
    pub direction: [f32; 3],
    pub fuse: f32,
    /// -1: none, the position is in the world.
    pub parent: u32,
}

impl SpawnProjectile {
    pub const TYPE: u32 = 156;

    pub fn to_item(&self) -> PoolItem {
        let mut w = Writer::new();
        w.u32(self.ammo);
        w.u32(self.kind);
        w.vec3d(self.position);
        w.vec3f(self.velocity);
        w.vec3f(self.direction);
        w.f32(self.fuse);
        w.u32(self.parent);
        PoolItem { type_id: Self::TYPE, body: w.into_bytes() }
    }

    pub fn read(body: &[u8]) -> Option<SpawnProjectile> {
        let mut r = Reader::new(body);
        Some(SpawnProjectile {
            ammo: r.u32()?,
            kind: r.u32()?,
            position: r.vec3d()?,
            velocity: r.vec3f()?,
            direction: r.vec3f()?,
            fuse: r.f32()?,
            parent: r.u32()?,
        })
    }
}

/// 157, `spawn_impact` (`sub_140162340`; serializer `sub_1401573E0`, 83
/// bytes): an impact every peer pushes (case 0x9E, `sub_14021FF00`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpawnImpact {
    pub ammo: u32,
    pub kind: u32,
    pub position: [f64; 3],
    /// `+48`: the impact's direction; `+60`: its normal.
    pub direction: [f32; 3],
    pub normal: [f32; 3],
    pub energy: f32,
    /// Whole vehicles may be destroyed.
    pub destroys: bool,
    /// `+78`: -1 from the builder.
    pub word: u16,
    pub vehicle_id: u32,
    pub body: u32,
    /// In the body's space: where the impact is when it is processed.
    pub local: [f32; 3],
}

impl SpawnImpact {
    pub const TYPE: u32 = 157;

    pub fn to_item(&self) -> PoolItem {
        let mut w = Writer::new();
        w.u32(self.ammo);
        w.u32(self.kind);
        w.vec3d(self.position);
        w.vec3f(self.direction);
        w.vec3f(self.normal);
        w.f32(self.energy);
        w.bool(self.destroys);
        w.u16(self.word);
        w.u32(self.vehicle_id);
        w.u32(self.body);
        w.vec3f(self.local);
        PoolItem { type_id: Self::TYPE, body: w.into_bytes() }
    }

    pub fn read(body: &[u8]) -> Option<SpawnImpact> {
        let mut r = Reader::new(body);
        Some(SpawnImpact {
            ammo: r.u32()?,
            kind: r.u32()?,
            position: r.vec3d()?,
            direction: r.vec3f()?,
            normal: r.vec3f()?,
            energy: r.f32()?,
            destroys: r.bool()?,
            word: r.u16()?,
            vehicle_id: r.u32()?,
            body: r.u32()?,
            local: r.vec3f()?,
        })
    }
}

/// 154, `detonate_bomb` (serializer `sub_1401576C0`, 6 bytes): a bomb
/// object goes off on every peer (case 0x9B: an impact of ammunition 12,
/// kind 1, energy 1 at it; the object deleted).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DetonateBomb {
    pub object_id: u32,
    pub peer: u16,
}

impl DetonateBomb {
    pub const TYPE: u32 = 154;

    pub fn to_item(&self) -> PoolItem {
        let mut w = Writer::new();
        w.u32(self.object_id);
        w.u16(self.peer);
        PoolItem { type_id: Self::TYPE, body: w.into_bytes() }
    }
}

/// 165, `vehicle_weapon_detonate` (serializer `sub_1401579A0`, 20 bytes):
/// a drum of a vehicle starts to cook off.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehicleWeaponDetonate {
    pub vehicle_id: u32,
    pub body: u32,
    pub voxel: [i32; 3],
}

impl VehicleWeaponDetonate {
    pub const TYPE: u32 = 165;

    pub fn to_item(&self) -> PoolItem {
        let mut w = Writer::new();
        w.u32(self.vehicle_id);
        w.u32(self.body);
        for v in self.voxel {
            w.i32(v);
        }
        PoolItem { type_id: Self::TYPE, body: w.into_bytes() }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_damage_raycast_is_two_points_and_an_amount() {
        let mut body = Vec::new();
        for v in [1.0f64, 2.0, 3.0, -4.0, 5.0, 6.5] {
            body.extend_from_slice(&v.to_le_bytes());
        }
        body.extend_from_slice(&250.0f32.to_le_bytes());
        assert_eq!(body.len(), 52);
        assert_eq!(DamageRaycast::read(&body), Some(DamageRaycast { from: [1.0, 2.0, 3.0], to: [-4.0, 5.0, 6.5], amount: 250.0 }));
        assert_eq!(DamageRaycast::read(&body[..51]), None);
    }

    #[test]
    fn the_events_have_the_serializers_lengths_and_order() {
        let contact = VehicleContact { kind: 0, vehicle_id: 7, body: 1, position: [1.0, 2.0, 3.0], normal: [0.0, 1.0, 0.0], amount: 2500.0, flag: true, radius: 1.25 };
        let item = contact.to_item();
        assert_eq!((item.type_id, item.body.len()), (52, 45));
        assert_eq!(&item.body[..8], &[0, 0, 0, 0, 7, 0, 0, 0]);
        assert_eq!(item.body[40], 1);
        assert_eq!(VehicleContact::read(&item.body), Some(contact));
        let damage = VehicleDamage { vehicle_id: 7, body: 0, position: [0.5, -1.0, 2.0], amount: 5000.0, radius: 2.5, ignite: false, effects: true };
        let item = damage.to_item();
        assert_eq!((item.type_id, item.body.len()), (53, 30));
        assert_eq!(&item.body[20..30], &[0x00, 0x40, 0x9C, 0x45, 0, 0, 0x20, 0x40, 0, 1]);
        assert_eq!(VehicleDamage::read(&item.body), Some(damage));
        assert_eq!(VehicleDamage::read(&item.body[..29]), None);
        let mut request = Vec::new();
        for v in [7u32, 1, 2, 0xFFFF_FFFF, 3] {
            request.extend_from_slice(&v.to_le_bytes());
        }
        request.extend_from_slice(&[0; 24]);
        request.extend_from_slice(&4i32.to_le_bytes());
        assert_eq!(Repair::read(&request), Some(Repair { vehicle_id: 7, body: 1, voxel: [2, -1, 3], position: [0.0; 3], amount: 4 }));
        let emp = SpawnEmp { position: [1.0, -2.0, 3.5], ticks: 1, inner: 0.5, outer: 1.0 };
        let item = emp.to_item();
        assert_eq!((item.type_id, item.body.len()), (116, 36));
        assert_eq!(&item.body[24..36], &[1, 0, 0, 0, 0, 0, 0, 0x3F, 0, 0, 0x80, 0x3F]);
        assert_eq!(SpawnEmp::read(&item.body), Some(emp));
        let blast = SpawnExplosion { position: [1.0, -2.0, 3.5], magnitude: 0.25, size: 1.0 };
        let item = blast.to_item();
        assert_eq!((item.type_id, item.body.len()), (117, 32));
        assert_eq!(&item.body[24..32], &[0, 0, 0x80, 0x3E, 0, 0, 0x80, 0x3F]);
        assert_eq!(SpawnExplosion::read(&item.body), Some(blast));
        assert_eq!(SpawnExplosion::read(&item.body[..31]), None);
    }

    #[test]
    fn weapon_events_have_their_serializers_sizes() {
        let p = SpawnProjectile { ammo: 12, kind: 2, position: [1.0, 2.0, 3.0], velocity: [0.0, 500.0, 0.0], direction: [0.0, 1.0, 0.0], fuse: 0.0, parent: u32::MAX };
        assert_eq!(p.to_item().body.len(), 64);
        assert_eq!(SpawnProjectile::read(&p.to_item().body), Some(p));
        let i = SpawnImpact { ammo: 14, kind: 1, position: [1.0; 3], direction: [0.0, 1.0, 0.0], normal: [0.0; 3], energy: 2.0, destroys: true, word: u16::MAX, vehicle_id: 5, body: 0, local: [0.0, -0.75, 3.5] };
        assert_eq!(i.to_item().body.len(), 83);
        assert_eq!(SpawnImpact::read(&i.to_item().body), Some(i));
        assert_eq!(DetonateBomb { object_id: 9, peer: u16::MAX }.to_item().body.len(), 6);
        assert_eq!(VehicleWeaponDetonate { vehicle_id: 1, body: 0, voxel: [1, 2, 3] }.to_item().body.len(), 20);
    }
}
