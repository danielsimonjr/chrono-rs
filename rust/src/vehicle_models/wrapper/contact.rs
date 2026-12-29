// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The collision models that `Initialize` of a wrapper gives the chassis and the spindles.
use super::{ChassisCollision, ModelError, TireKind, VehicleModel};
use crate::{
    collision::{
        model::{CollisionModel, ModelDefaults},
        shape::{CollisionShape, ShapeGeometry},
    },
    physics::contact_material::{ContactMaterialData, ContactMethod},
    vehicle_core::collision_family,
    vehicle_json::Object,
    vehicle_models::contact,
    wheel::{RigidTire, Side, WheelVisual},
};

/// The rim classes whose `Construct` adds a contact cylinder to the spindle.
const RIMS_WITH_CONTACT: [&str; 3] = ["Generic_Wheel", "HMMWV_Wheel", "Cherokee_Wheel"];

impl VehicleModel {
    pub(super) fn install_chassis_geometry(
        &self,
        body: &mut crate::physics::Body,
        method: ContactMethod,
        geometry: &crate::utils::body_geometry::BodyGeometry,
    ) -> Result<(), ModelError> {
        use crate::physics::{contact_material::ContactMaterial, HertzMaterial, SmcMaterial};
        let model = self.chassis_collision_geometry(method, geometry)?;
        let shapes = model.shape_instances();
        let material = shapes
            .first()
            .and_then(|s| s.shape.material())
            .ok_or(ModelError::Invalid)?;
        // Keep the first material as the fallback for custom contacts without a shape.
        // Detected contacts of a mixed list use the actual child on each side.
        // ContactMaterialData supplies friction and restitution for both methods
        // and the Hertz and linear spring parameters for SMC.
        let friction = match material {
            ContactMaterial::Nsc(m) => m.friction,
            ContactMaterial::Smc(m) => {
                body.hertz_material = HertzMaterial {
                    young: m.young_modulus.into(),
                    poisson: m.poisson_ratio.into(),
                };
                body.smc_material = SmcMaterial {
                    kn: m.kn.into(),
                    kt: m.kt.into(),
                    gn: m.gn.into(),
                    gt: m.gt.into(),
                    adhesion: m.constant_adhesion.into(),
                    adhesion_dmt: m.adhesion_mult_dmt.into(),
                };
                m.friction
            }
        };
        body.material.friction = Some(friction.sliding_friction.into());
        body.material.restitution = Some(friction.restitution.into());
        body.collide = true;
        body.set_collision_model_with_materials(&model)
            .then_some(())
            .ok_or(ModelError::Invalid)
    }

    /// HMMWV::SetChassisCollisionGeometry followed by chassis initialization.
    /// Use this model in place of the stock chassis model returned by
    /// [Self::chassis_collision_models]. Only the collision lists and materials
    /// are used. As with the stock model, the caller handles collision detection.
    pub fn chassis_collision_geometry(
        &self,
        method: ContactMethod,
        geometry: &crate::utils::body_geometry::BodyGeometry,
    ) -> Result<CollisionModel, ModelError> {
        if !matches!(self.name(), "HMMWV_Full" | "HMMWV_Reduced") || !geometry.has_collision() {
            return Err(ModelError::Invalid);
        }
        let mut model = ModelDefaults::for_system(method).model();
        geometry
            .create_collision_shapes(
                &mut model,
                crate::math::Frame::IDENTITY,
                i32::from(collision_family::CHASSIS),
                method,
            )
            .ok_or(ModelError::Invalid)?;
        // A hull group can exist without containing any hulls.
        if model.shape_instances().is_empty() {
            return Err(ModelError::Invalid);
        }
        Ok(model)
    }

    /// The Wavefront files that `Initialize` reads with these options, by their paths in `data/vehicle`: the hulls or
    /// the mesh of the chassis and the contact meshes of the front and rear rigid tires.
    pub fn contact_files(&self) -> Result<Vec<&'static str>, ModelError> {
        let parts = self.parts()?;
        let mut out = Vec::new();
        if let Some((_, class)) = crate::vehicle_models::chassis_classes(parts.vehicle).next() {
            let collision = self.options.chassis_collision;
            let shapes = contact::chassis_contact(class, collision, self.compiled_quirks);
            out.extend(shapes.ok_or(ModelError::Invalid)?.file);
        }
        if let Some(class) = self.trailer_chassis() {
            let collision = self.options.chassis_collision;
            let shapes = contact::chassis_contact(class, collision, self.compiled_quirks);
            out.extend(shapes.ok_or(ModelError::Invalid)?.file);
        }
        if self.options.tire == TireKind::RigidMesh {
            let rear = crate::vehicle_models::car_wrappers::rear_tire(parts.tire);
            let meshes = [parts.tire, rear].map(contact::tire_contact_mesh);
            out.extend(meshes.into_iter().flatten().map(|m| m.0));
        }
        out.dedup();
        Ok(out)
    }

    /// The collision models of `SetChassisCollisionType` after `Initialize` in a system of `method`, in the reference
    /// frame of their chassis: the front chassis, then the rear chassis of the LMTV, which the vehicle class
    /// constructs without a collision type (LMTV_Vehicle.cpp:65), or the trailer chassis of the Kraz. None for a chassis without contact shapes. `files`
    /// returns the text of a Wavefront file by its path in `data/vehicle`; errors as in
    /// [contact::chassis_collision_model].
    ///
    /// The [System](crate::physics::System) does not detect the contacts of these shapes: the caller gives them.
    pub fn chassis_collision_models(
        &self,
        method: ContactMethod,
        files: &dyn Fn(&str) -> Option<String>,
    ) -> Result<Vec<Option<CollisionModel>>, ModelError> {
        let vehicle = self.parts()?.vehicle;
        let quirks = self.compiled_quirks;
        let mut out = Vec::new();
        for (path, class) in crate::vehicle_models::chassis_classes(vehicle) {
            let collision = match path {
                "Chassis|Input File" => self.options.chassis_collision,
                _ => ChassisCollision::None,
            };
            let model = contact::chassis_collision_model(class, collision, method, files, quirks)?;
            out.push(model);
        }
        if let Some(class) = self.trailer_chassis() {
            let collision = self.options.chassis_collision;
            let model = contact::chassis_collision_model(class, collision, method, files, quirks)?;
            out.push(model);
        }
        Ok(out)
    }

    /// The chassis class of the trailer, which takes the collision type of the wrapper (Kraz.cpp:101).
    fn trailer_chassis(&self) -> Option<&'static str> {
        let (class, _) = crate::vehicle_models::trucks::trailer(self.name())?;
        let mut chassis = crate::vehicle_models::chassis_classes(class);
        Some(chassis.next()?.1)
    }

    /// The collision models of the spindles after `Initialize` in a system of `method`, in body axes, left and right
    /// of every axle from the front: the cylinders of the HMMWV and Cherokee rims and the shapes of rigid tires, the
    /// inside wheel before the outside one. None for a spindle without contact shapes. `files` as in
    /// [Self::chassis_collision_models].
    ///
    /// A spindle with a rigid tire has the tire family, one with a rim shape alone the wheel family, and a rim does
    /// not collide with the wheel family. `ChWheel::Initialize` sets both on the collision model that the spindle has
    /// before `Construct` adds the first shape (ChWheel.cpp:60-65), so the compiled rims have the family 0 and
    /// collide with every family; [Self::set_compiled_quirks] gives that, and the place of the offset cylinders
    /// ([RigidTire] and [WheelVisual::add_rim_collision]).
    pub fn spindle_collision_models(
        &self,
        method: ContactMethod,
        files: &dyn Fn(&str) -> Option<String>,
    ) -> Result<Vec<[Option<CollisionModel>; 2]>, ModelError> {
        let bad = ModelError::Invalid;
        let parts = self.parts()?;
        let text = crate::vehicle_models::json(parts.vehicle).ok_or(bad)?;
        let object = Object::parse_vehicle(&text).ok_or(bad)?;
        let rear = crate::vehicle_models::car_wrappers::rear_tire(parts.tire);
        let tires = [
            self.rigid_shape(parts.tire, method, files)?,
            self.rigid_shape(rear, method, files)?,
        ];
        let mut out = Vec::new();
        for (index, axle) in object.objects("Axles").ok_or(bad)?.iter().enumerate() {
            let mut pair = [None, None];
            let rims = super::visual::rims(axle).ok_or(bad)?;
            for &(class, side, offset) in &rims {
                if !RIMS_WITH_CONTACT.contains(&class) {
                    continue;
                }
                let model = pair[usize::from(side == Side::Right)]
                    .get_or_insert_with(|| ModelDefaults::for_system(method).model());
                let text = self.class_json(class).ok_or(bad)?;
                let rim = WheelVisual::from_json(&text).ok_or(bad)?;
                let material = ContactMaterialData::default().create_material(method);
                let quirks = self.compiled_quirks;
                let wheel = i32::from(collision_family::WHEEL);
                if !rim.add_rim_collision(model, material, side, offset, quirks)
                    || !quirks
                        && !(model.set_family(wheel) && model.disallow_collisions_with(wheel))
                {
                    return Err(bad);
                }
            }
            let Some((shape, tire)) = &tires[index.min(1)] else {
                out.push(pair);
                continue;
            };
            for &(_, side, offset) in &rims {
                let model = pair[usize::from(side == Side::Right)]
                    .get_or_insert_with(|| ModelDefaults::for_system(method).model());
                let offset = if side == Side::Left { offset } else { -offset };
                let mesh = matches!(shape.geometry(), ShapeGeometry::TriangleMesh { .. });
                let frame = tire.contact_frame(mesh, offset);
                if !model.add_shape(shape.clone(), frame)
                    || !model.set_family(i32::from(collision_family::TIRE))
                {
                    return Err(bad);
                }
            }
            out.push(pair);
        }
        // The rims and TMeasy tires of a trailer have no contact shapes.
        if let Some((class, _)) = crate::vehicle_models::trucks::trailer(self.name()) {
            let text = crate::vehicle_models::json(class).ok_or(bad)?;
            let object = Object::parse_vehicle(&text).ok_or(bad)?;
            let axles = object.objects("Axles").ok_or(bad)?.len();
            out.extend(std::iter::repeat_with(|| [None, None]).take(axles));
        }
        Ok(out)
    }

    /// The contact shape of a rigid tire class with its material; None for another tire template.
    fn rigid_shape(
        &self,
        class: &str,
        method: ContactMethod,
        files: &dyn Fn(&str) -> Option<String>,
    ) -> Result<Option<(CollisionShape, RigidTire)>, ModelError> {
        let bad = ModelError::Invalid;
        let text = self.fitted_tire(class, files)?;
        if super::template(&text)? != "RigidTire" {
            return Ok(None);
        }
        let mut surface = None;
        let read = |file: &str| {
            let text = files(file)?;
            surface = RigidTire::contact_surface(&text);
            Some(text)
        };
        let (mut tire, _) = RigidTire::from_json(&text, read).ok_or(bad)?;
        tire.compiled_quirks = self.compiled_quirks;
        let material = tire.contact_material_data().create_material(method);
        let material = Some(material.ok_or(bad)?);
        let shape = match surface {
            Some(surface) => {
                let geometry = ShapeGeometry::TriangleMesh {
                    mesh: Some(surface),
                    is_static: false,
                    is_convex: false,
                    radius: tire.sweep_radius,
                };
                CollisionShape::new(geometry, material)
            }
            None => CollisionShape::cylinder(material, tire.radius, tire.width),
        };
        Ok(Some((shape.ok_or(bad)?, tire)))
    }
}

/// The description of a rigid tire class for `kind`, with the mesh that the class names for `RIGID_MESH`.
pub(super) fn with_contact_mesh(class: &str, kind: TireKind, text: String) -> Option<String> {
    let mesh = (kind == TireKind::RigidMesh)
        .then(|| contact::tire_contact_mesh(class))
        .flatten();
    let Some((file, radius)) = mesh else {
        return Some(text);
    };
    let body = text.strip_suffix('}')?;
    Some(format!(
        "{body},\"Contact Mesh\":{{\"Mesh Filename\":\"{file}\",\"Sweep Sphere Radius\":{radius:?}}}}}"
    ))
}
