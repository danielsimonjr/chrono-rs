//! Chrono's ChRigidTire and RigidTire: a rigid cylinder or triangle mesh that
//! the contact solver pushes against the terrain. The tire has no force law.
//! Mounting adds the tire mass and inertia to the spindle and gives the spindle
//! the collision shape. The rigid solvers then produce the wheel load.
//!
//! The C++ places the cylinder with the offset along the spindle Z axis
//! (ChRigidTire.cpp, `Initialize`), while the mesh and the visualization use
//! the Y axis. The documented placement is the Y axis, the wheel axle. With
//! `compiled_quirks` set the Z placement of the library as built applies.
use crate::{
    archive::{Reader, Writer},
    chassis::contact_material,
    geometry::CollisionMesh,
    math::{Frame, Quat, Vec3},
    physics::{contact_material::ContactMaterialData, Body, HertzMaterial, Material, SmcMaterial},
    surface::{ObjSurface, TriangleMesh},
    vehicle_core::collision_family,
    vehicle_json::Object,
};
use std::f64::consts::FRAC_PI_2;

/// A mesh moves only when the wheel offset exceeds this distance in metres.
const MESH_OFFSET_THRESHOLD: f64 = 1e-3;

/// RigidTire parameters in SI units. The shape is a cylinder of `radius` and
/// `width`, or the contact mesh given to the mount call.
#[derive(Clone, Debug, PartialEq)]
pub struct RigidTire {
    pub mass: f64,
    pub inertia: Vec3,
    /// Cylinder radius in metres.
    pub radius: f64,
    /// Cylinder width in metres.
    pub width: f64,
    /// Contact coefficients: friction, restitution, normal stiffness and damping.
    pub material: Material,
    /// Elastic constants of the Hertz smooth contact law.
    pub hertz: HertzMaterial,
    /// Smooth contact coefficients.
    pub smc: SmcMaterial,
    /// Sweep sphere radius of the contact mesh in metres. Used only with a mesh.
    pub sweep_radius: f64,
    /// Place the cylinder as the compiled C++ does, see the module documentation.
    pub compiled_quirks: bool,
}

impl RigidTire {
    /// Parse a RigidTire description. `mesh` maps the `Mesh Filename` of a
    /// `Contact Mesh` section to the text of that Wavefront file. The result
    /// holds the collision mesh when the description names one.
    pub fn from_json(
        text: &str,
        mesh: impl FnOnce(&str) -> Option<String>,
    ) -> Option<(Self, Option<CollisionMesh>)> {
        let p = Object::parse_tabulated(text)?;
        if p.part()? != ("Tire", "RigidTire") {
            return None;
        }
        let &[x, y, z] = p.numbers("Inertia")? else {
            return None;
        };
        let m = p.object("Contact Material")?;
        let mut tire = Self {
            mass: p.number("Mass")?,
            inertia: Vec3::new(x, y, z),
            radius: p.number("Radius")?,
            width: p.number("Width")?,
            material: contact_material(m)?,
            hertz: HertzMaterial::default(),
            smc: SmcMaterial::default(),
            sweep_radius: 0.,
            compiled_quirks: false,
        };
        if m.contains("Properties") {
            let properties = m.object("Properties")?;
            tire.hertz = HertzMaterial {
                young: properties.number("Young Modulus")?,
                poisson: properties.number("Poisson Ratio")?,
            };
        }
        if m.contains("Coefficients") {
            let c = m.object("Coefficients")?;
            tire.smc.kn = c.number("Normal Stiffness")?;
            tire.smc.gn = c.number("Normal Damping")?;
            tire.smc.kt = c.number("Tangential Stiffness")?;
            tire.smc.gt = c.number("Tangential Damping")?;
        }
        let collision = if p.contains("Contact Mesh") {
            let c = p.object("Contact Mesh")?;
            tire.sweep_radius = c.number("Sweep Sphere Radius")?;
            let text = mesh(c.string("Mesh Filename")?)?;
            let surface = Self::contact_surface(&text)?;
            Some(CollisionMesh::new(surface)?)
        } else {
            None
        };
        tire.valid().then_some((tire, collision))
    }

    /// The contact mesh of a Wavefront file, given its text: the coordinates in the single precision of Chrono's
    /// reader, without the triangles that have no area ([ObjSurface]). None for an invalid file.
    pub(crate) fn contact_surface(obj: &str) -> Option<TriangleMesh> {
        Some(ObjSurface::from_obj(obj, false, false).ok()?.asset.mesh)
    }

    /// Positive finite geometry and mass, valid contact coefficients.
    pub fn valid(&self) -> bool {
        [
            self.mass,
            self.inertia.x,
            self.inertia.y,
            self.inertia.z,
            self.radius,
            self.width,
        ]
        .into_iter()
        .all(|x| x.is_finite() && x > 0.)
            && self.material.valid()
            && self.hertz.valid()
            && self.smc.valid()
            && self.sweep_radius.is_finite()
            && self.sweep_radius >= 0.
    }

    /// The place of the contact mesh (`mesh`) or the cylinder in spindle axes for a wheel centered `offset` metres
    /// along the spindle Y axis.
    pub(crate) fn contact_frame(&self, mesh: bool, offset: f64) -> Frame {
        let along = Vec3::new(0., offset, 0.);
        if mesh {
            let moved = offset.abs() > MESH_OFFSET_THRESHOLD;
            return Frame::new(if moved { along } else { Vec3::ZERO }, Quat::IDENTITY);
        }
        let center = if self.compiled_quirks {
            Vec3::new(0., 0., offset)
        } else {
            along
        };
        Frame::new(center, Quat::from_axis_angle(Vec3::X, FRAC_PI_2))
    }

    /// `ChRigidTire::m_mat_info` in the single precision of the class; an absent coefficient has its default value.
    pub(crate) fn contact_material_data(&self) -> ContactMaterialData {
        let default = ContactMaterialData::default();
        let or = |x: Option<f64>, y: f32| x.map_or(y, |x| x as f32);
        ContactMaterialData {
            mu: or(self.material.friction, default.mu),
            cr: or(self.material.restitution, default.cr),
            young: self.hertz.young as f32,
            poisson: self.hertz.poisson as f32,
            kn: self.smc.kn as f32,
            gn: self.smc.gn as f32,
            kt: self.smc.kt as f32,
            gt: self.smc.gt as f32,
        }
    }

    /// Give `body` the collision shape of this tire for a wheel centered
    /// `offset` metres along the spindle Y axis. A body that already has a shape
    /// is rejected without change.
    pub(super) fn install(
        &self,
        body: &mut Body,
        mesh: Option<CollisionMesh>,
        offset: f64,
    ) -> Option<()> {
        let free = body.radius == 0.
            && body.cuboid.is_none()
            && body.capsule.is_none()
            && body.cylinder.is_none()
            && body.mesh.is_none();
        if !free || !offset.is_finite() || !self.valid() {
            return None;
        }
        let mut result = body.clone();
        match mesh {
            Some(mesh) => {
                result.mesh = Some(mesh);
                result.mesh_sweep_radius = self.sweep_radius;
                if offset.abs() > MESH_OFFSET_THRESHOLD {
                    result.reference_to_com = self.contact_frame(true, offset);
                }
            }
            None => {
                result.cylinder = Some(crate::geometry::Cylinder::new(self.radius, self.width)?);
                // The collision model of the spindle has the suggested safe margin, which
                // ChCollisionModelBullet::Populate applies to the cylinder.
                result.set_safe_margin(Body::SAFE_MARGIN);
                result.reference_to_com = self.contact_frame(false, offset);
                result.compound = Some(Frame::IDENTITY);
            }
        }
        result.material = self.material;
        result.hertz_material = self.hertz;
        result.smc_material = self.smc;
        result.family = collision_family::TIRE;
        result.validate().ok()?;
        *body = result;
        Some(())
    }

    pub(super) fn write(&self, w: &mut Writer) -> Option<()> {
        w.f64(self.mass)?;
        w.vec3(self.inertia)?;
        for x in [self.radius, self.width, self.sweep_radius] {
            w.f64(x)?;
        }
        for x in [
            self.material.friction,
            self.material.restitution,
            self.material.stiffness,
            self.material.damping,
        ] {
            w.bool(x.is_some())?;
            w.f64(x.unwrap_or(0.))?;
        }
        for x in [self.hertz.young, self.hertz.poisson] {
            w.f64(x)?;
        }
        for x in [
            self.smc.kn,
            self.smc.kt,
            self.smc.gn,
            self.smc.gt,
            self.smc.adhesion,
            self.smc.adhesion_dmt,
        ] {
            w.f64(x)?;
        }
        w.bool(self.compiled_quirks)
    }

    pub(super) fn read(r: &mut Reader<'_>) -> Option<Self> {
        let (mass, inertia) = (r.f64()?, r.vec3()?);
        let (radius, width, sweep_radius) = (r.f64()?, r.f64()?, r.f64()?);
        let mut coefficient = || -> Option<Option<f64>> {
            let present = r.bool()?;
            let value = r.f64()?;
            Some(present.then_some(value))
        };
        let material = Material {
            friction: coefficient()?,
            restitution: coefficient()?,
            stiffness: coefficient()?,
            damping: coefficient()?,
        };
        let hertz = HertzMaterial {
            young: r.f64()?,
            poisson: r.f64()?,
        };
        let smc = SmcMaterial {
            kn: r.f64()?,
            kt: r.f64()?,
            gn: r.f64()?,
            gt: r.f64()?,
            adhesion: r.f64()?,
            adhesion_dmt: r.f64()?,
        };
        let tire = Self {
            mass,
            inertia,
            radius,
            width,
            material,
            hertz,
            smc,
            sweep_radius,
            compiled_quirks: r.bool()?,
        };
        tire.valid().then_some(tire)
    }
}
