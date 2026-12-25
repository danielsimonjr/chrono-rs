//! `ChConveyor`: a belt conveyor made of a truss body and a plate body whose surface moves along the truss X axis.
//!
//! The C++ locks the plate to the truss with a `ChLinkLockLock` whose X motion ramps with the belt speed, and at
//! each update puts the plate back on the truss pose with the truss velocity plus the belt speed. With a fixed truss
//! the plate is then a fixed surface that carries the belt velocity into the contacts, which a fixed [Body] of the
//! [System] does: it keeps its pose and the velocities it stores, and the smooth contacts read them. [Conveyor]
//! holds the two bodies so; a free truss would need the moving lock of `ChLinkLockLock` (ChLinkLock.h:322-340),
//! which the system does not have, and is refused.
//!
//! The C++ differs in three places that this port does not copy. `ChConveyor::Update` sets the plate velocity to
//! `(speed, 0, 0) >> truss`, a point transform that adds the truss position to the belt velocity. `ChConveyor`
//! never sets the state offsets of its plate, so the reaction of a smooth contact on the plate goes to offset 0 (the
//! first body of the system). `SetMaterialSurface` replaces the stored material but not the material of the plate
//! shape, which keeps the NSC material of the constructor, and a smooth contact with an NSC shape is dropped.
//! [Conveyor::set_material_surface] sets the plate materials.
mod archive;

pub use archive::ConveyorRecord;

use super::{Body, Error, Material, SmcMaterial, System};
use crate::math::{Frame, Quat, Vec3};

/// Mass (kg) and moments of inertia (kg m²) that `ChConveyor::Update` gives the plate of a fixed conveyor.
pub const CONVEYOR_PLATE_MASS: f64 = 100_000.;

/// `ChConveyor`: the indices in [System::bodies] of its truss and plate, and the belt speed in m/s along the truss X
/// axis.
#[derive(Debug, Clone, PartialEq)]
pub struct Conveyor {
    truss: usize,
    plate: usize,
    identifiers: [u32; 2],
    speed: f64,
    compiled_quirks: bool,
}

impl Conveyor {
    /// `ChConveyor(xlength, ythick, zwidth)` with a fixed truss (`SetFixed(true)`): a truss body of mass 1 kg and
    /// unit inertia without shape, and a plate body with a box of the given sizes (m) along the truss X, Y and Z
    /// axes, both at the world origin. The belt speed is 1 m/s, as in the C++. Sizes that are not positive and
    /// finite are refused with the system unchanged.
    pub fn new(world: &mut System, length: f64, thickness: f64, width: f64) -> Result<Self, Error> {
        let mut truss = Body::new(1., Vec3::ZERO)?;
        truss.fixed = true;
        truss.inertia = Vec3::new(1., 1., 1.);
        let mut plate = Body::cuboid(
            CONVEYOR_PLATE_MASS,
            Vec3::ZERO,
            Vec3::new(length, thickness, width),
        )?;
        plate.fixed = true;
        plate.inertia = Vec3::new(
            CONVEYOR_PLATE_MASS,
            CONVEYOR_PLATE_MASS,
            CONVEYOR_PLATE_MASS,
        );
        plate.collide = true;
        let identifiers = [truss.identifier(), plate.identifier()];
        let truss = world.add_body(truss);
        let plate = world.add_body(plate);
        let conveyor = Self {
            truss,
            plate,
            identifiers,
            speed: 1.,
            compiled_quirks: false,
        };
        conveyor.place(world, Frame::IDENTITY)?;
        Ok(conveyor)
    }

    fn check(&self, world: &System) -> Result<(), Error> {
        let same = |id: usize, identifier: u32| {
            world.body(id).is_some_and(|b| b.identifier() == identifier)
        };
        if same(self.truss, self.identifiers[0]) && same(self.plate, self.identifiers[1]) {
            Ok(())
        } else {
            Err(Error::InvalidBody)
        }
    }

    /// The truss at `pose`, the plate on it with the belt velocity.
    fn place(&self, world: &mut System, pose: Frame) -> Result<(), Error> {
        self.check(world)?;
        if !pose.position.is_finite() || !pose.rotation.norm().is_normal() {
            return Err(Error::InvalidBody);
        }
        for id in [self.truss, self.plate] {
            let body = world.body_mut(id).ok_or(Error::InvalidBody)?;
            body.position = pose.position;
            body.orientation = pose.rotation;
            body.rotation_state = None;
            body.velocity = Vec3::ZERO;
            body.angular_velocity = Vec3::ZERO;
        }
        self.write_speed(world)
    }

    /// The velocity of a plate at `pose` with the belt speed `speed`.
    fn belt(&self, pose: Frame, speed: f64) -> Vec3 {
        let belt = pose.rotation.rotate(Vec3::new(speed, 0., 0.));
        if self.compiled_quirks {
            belt + pose.position
        } else {
            belt
        }
    }

    fn write_speed(&self, world: &mut System) -> Result<(), Error> {
        let truss = world.body(self.truss).ok_or(Error::InvalidBody)?;
        let pose = Frame {
            position: truss.position,
            rotation: truss.orientation,
        };
        let belt = self.belt(pose, self.speed);
        let plate = world.body_mut(self.plate).ok_or(Error::InvalidBody)?;
        plate.velocity = belt;
        plate.angular_velocity = Vec3::ZERO;
        Ok(())
    }

    /// `ChConveyor::SetConveyorSpeed`, in m/s along the truss X axis. The plate takes it at once; the C++ plate takes
    /// it at the next update of the system. A non-finite speed is refused.
    pub fn set_conveyor_speed(&mut self, world: &mut System, speed: f64) -> Result<(), Error> {
        self.check(world)?;
        if !speed.is_finite() {
            return Err(Error::InvalidBody);
        }
        self.speed = speed;
        self.write_speed(world)
    }

    /// Off (the default): the plate moves with the belt speed along the truss X axis, as the comment of
    /// `ChConveyor::Update` states. On: the plate velocity is `(speed, 0, 0) >> truss`, the point transform that the
    /// compiled `ChConveyor::Update` (ChConveyor.cpp:281) uses, which adds the truss position (m) to the velocity
    /// (m/s). The plate takes the new velocity at once.
    pub fn set_compiled_quirks(&mut self, world: &mut System, on: bool) -> Result<(), Error> {
        self.check(world)?;
        let previous = self.compiled_quirks;
        self.compiled_quirks = on;
        self.write_speed(world)
            .inspect_err(|_| self.compiled_quirks = previous)
    }

    /// Whether [Self::set_compiled_quirks] is on.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `ChConveyor::GetConveyorSpeed`, in m/s.
    pub fn conveyor_speed(&self) -> f64 {
        self.speed
    }

    /// `ChConveyor::GetTruss`: index of the truss body.
    pub fn truss(&self) -> usize {
        self.truss
    }

    /// `ChConveyor::GetPlate`: index of the plate body.
    pub fn plate(&self) -> usize {
        self.plate
    }

    /// `ChConveyor::SetFixed`: true keeps the conveyor; false is refused (see the module notes) with no change.
    pub fn set_fixed(&self, world: &System, fixed: bool) -> Result<(), Error> {
        self.check(world)?;
        if fixed {
            Ok(())
        } else {
            Err(Error::InvalidEnvironment)
        }
    }

    /// `ChConveyor::IsFixed`: always true.
    pub fn is_fixed(&self) -> bool {
        true
    }

    /// `ChConveyor::GetCoordsys`: the truss pose in world axes (m).
    pub fn coordsys(&self, world: &System) -> Option<Frame> {
        self.check(world).ok()?;
        let b = world.body(self.truss)?;
        Some(Frame {
            position: b.position,
            rotation: b.orientation,
        })
    }

    /// `ChConveyor::GetPos`, in m.
    pub fn pos(&self, world: &System) -> Option<Vec3> {
        Some(self.coordsys(world)?.position)
    }

    /// `ChConveyor::GetRot`.
    pub fn rot(&self, world: &System) -> Option<Quat> {
        Some(self.coordsys(world)?.rotation)
    }

    /// `ChConveyor::SetCoordsys`: truss and plate at `pose` (rotation normalized), at rest but for the belt. A
    /// non-finite pose is refused with no change.
    pub fn set_coordsys(&self, world: &mut System, pose: Frame) -> Result<(), Error> {
        if !pose.rotation.norm().is_normal() {
            return Err(Error::InvalidBody);
        }
        self.place(world, Frame::new(pose.position, pose.rotation))
    }

    /// `ChConveyor::SetPos`, in m; the rotation is kept.
    pub fn set_pos(&self, world: &mut System, position: Vec3) -> Result<(), Error> {
        let rotation = self.rot(world).ok_or(Error::InvalidBody)?;
        self.place(world, Frame { position, rotation })
    }

    /// `ChConveyor::SetRot` (normalized); the position is kept.
    pub fn set_rot(&self, world: &mut System, rotation: Quat) -> Result<(), Error> {
        let position = self.pos(world).ok_or(Error::InvalidBody)?;
        self.set_coordsys(world, Frame { position, rotation })
    }

    /// `ChConveyor::SetMaterialSurface`: the friction and the other surface data of `material` and the smooth
    /// contact coefficients of `smc` become those of the plate. Coefficients the body refuses leave it unchanged.
    pub fn set_material_surface(
        &self,
        world: &mut System,
        material: Material,
        smc: SmcMaterial,
    ) -> Result<(), Error> {
        self.check(world)?;
        let plate = world.body_mut(self.plate).ok_or(Error::InvalidBody)?;
        let (old_material, old_smc) = (plate.material, plate.smc_material);
        plate.material = material;
        plate.smc_material = smc;
        if plate.validate().is_err() {
            plate.material = old_material;
            plate.smc_material = old_smc;
            return Err(Error::InvalidBody);
        }
        Ok(())
    }

    /// `ChConveyor::GetMaterialSurface`: the surface data and smooth contact coefficients of the plate.
    pub fn material_surface(&self, world: &System) -> Option<(Material, SmcMaterial)> {
        self.check(world).ok()?;
        let plate = world.body(self.plate)?;
        Some((plate.material, plate.smc_material))
    }

    /// `ChConveyor::GetNumCoordsPosLevel`: 14 (truss and plate).
    pub fn num_coords_pos_level(&self) -> usize {
        14
    }

    /// `ChConveyor::GetNumCoordsVelLevel`: 12.
    pub fn num_coords_vel_level(&self) -> usize {
        12
    }

    /// `ChConveyor::GetNumConstraintsBilateral`: the 6 rows of the internal lock.
    pub fn num_constraints_bilateral(&self) -> usize {
        6
    }

    /// `ChConveyor::IsCollisionEnabled`: true.
    pub fn is_collision_enabled(&self) -> bool {
        true
    }
}
