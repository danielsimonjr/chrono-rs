//! `ChParticleCloud::ArchiveOut`, `ArchiveIn` and the copy of a cloud (ChParticleCloud.cpp).
use super::{write_load, Body, Error, ParticleCloud, System, MAX_PARTICLES};
use crate::{
    collision::{
        archive::{read_model, write_model, Seen},
        CollisionModel, CollisionShape,
    },
    geometry::archive::{class, Node, Reader, Writer},
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::ContactMaterial,
        item_archive::{ItemRecord, PARTICLES},
    },
};

const CLOUD: &str = "ChParticleCloud";
const PARTICLE: &str = "N6chrono10ChParticleE";
const MOVING: &str = "N6chrono13ChFrameMovingIdEE";
/// The fields that this port adds to the C++ text.
const MASS: &str = "particle_mass";
const INERTIA_XX: &str = "particle_inertia_xx";
const INERTIA_XY: &str = "particle_inertia_xy";
const FIXED: &str = "fixed";

/// What the text of a cloud holds beside the data of a [ParticleCloud].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CloudRecord {
    pub item: ItemRecord,
    /// The surface of the collision shape. The template body of a cloud has its own surface values, which an archive
    /// neither reads nor writes. None for a shape without a material.
    pub material: Option<ContactMaterial>,
}

/// One particle of a text: its frame, the rates of its position and quaternion, and its user load.
struct Particle {
    frame: Frame,
    rate: (Vec3, Quat),
    rate2: (Vec3, Quat),
    force: Vec3,
    torque: Vec3,
}

/// The collision model of the template with `material` on its shape. None for a template without a shape.
fn sample_model(template: &Body, material: Option<ContactMaterial>) -> Option<CollisionModel> {
    let bare = template.collision_model()?;
    let mut model = CollisionModel::default();
    let same = model.set_envelope(bare.envelope())
        && model.set_safe_margin(bare.safe_margin())
        && model.set_family_group(bare.family_group())
        && model.set_family_mask(bare.family_mask());
    let shapes = bare.shape_instances().iter().all(|si| {
        CollisionShape::new(si.shape.geometry().clone(), material)
            .is_some_and(|shape| model.add_shape(shape, si.frame))
    });
    (same && shapes).then_some(model)
}

/// The margin that ChCollisionModelBullet::Populate gives the model of a colliding particle or conveyor plate.
pub(in crate::physics) fn bound_margin(template: &Body, margin: f32) -> f32 {
    let limit = |v: f64| f64::from(margin).min(v) as f32;
    if let Some(cuboid) = template.cuboid {
        let l = cuboid.lengths();
        limit(0.1 * l.x.min(l.y).min(l.z))
    } else if let Some(c) = template.capsule {
        limit(0.2 * c.radius().min(c.height() / 2.))
    } else if let Some(c) = template.cylinder {
        limit(0.2 * c.radius().min(c.height() / 2.))
    } else if template.mesh.is_none() {
        template.radius as f32
    } else {
        margin
    }
}

/// Whether `model` has the shape and envelope of `own`, and its family or the default one, which a C++ text gives (it
/// leaves the family out). The margin and the material may differ.
fn same_model(model: &CollisionModel, own: &CollisionModel) -> bool {
    let default = CollisionModel::default();
    let family = |m: &CollisionModel| (m.family_group(), m.family_mask());
    let shapes = |m: &CollisionModel| {
        let shapes = m.shape_instances().iter();
        shapes
            .map(|si| {
                let shape = CollisionShape::new(si.shape.geometry().clone(), None)?;
                Some((shape.to_archive(false)?, si.frame))
            })
            .collect::<Option<Vec<_>>>()
    };
    let known = [family(&default), family(own)].contains(&family(model));
    let shapes = shapes(model).filter(|s| shapes(own).as_ref() == Some(s));
    known && model.envelope() == own.envelope() && shapes.is_some()
}

/// The material of the shapes of `model`, which must all have the same one.
fn model_material(model: &CollisionModel) -> Option<Option<ContactMaterial>> {
    let mut materials = model.shape_instances().iter().map(|s| s.shape.material());
    let first = materials.next()?;
    materials.all(|m| m == first).then_some(first.copied())
}

/// `ChFrameMoving::ArchiveIn` with that of the user load; the collision model must be that of the cloud.
fn read_particle(
    r: &mut Reader,
    n: &Node,
    own: Option<&CollisionModel>,
    material: &mut Vec<Option<ContactMaterial>>,
) -> Option<Particle> {
    let id = r.identity(n)?;
    r.version(n, PARTICLE, 0)?;
    r.version(n, MOVING, 0)?;
    r.version(n, class::FRAME, 0)?;
    let frame = r.coordsys(n, "m_csys")?;
    let rate = r.coordsys_rate(n, "m_csys_dt")?;
    let rate2 = r.coordsys_rate(n, "m_csys_dtdt")?;
    let owner = read_pointer(r, n, "collision_model", own, material)?;
    // C++ gives a model its particle as the contactable.
    (owner == 0 || owner == id).then_some(())?;
    Some(Particle {
        frame,
        rate,
        rate2,
        force: r.vector(n, "UserForce")?,
        torque: r.vector(n, "UserTorque")?,
    })
}

/// A pointer to a collision model equal to `own`, or null for None. Returns the ID of its contactable.
fn read_pointer(
    r: &mut Reader,
    n: &Node,
    key: &str,
    own: Option<&CollisionModel>,
    materials: &mut Vec<Option<ContactMaterial>>,
) -> Option<u32> {
    let Some(own) = own else {
        r.null(n, key)?;
        return Some(0);
    };
    r.object(n, key, |r, n| {
        r.identity(n)?;
        let (model, contactable) = read_model(r, n)?;
        same_model(&model, own).then_some(())?;
        let material = model_material(&model)?;
        if materials.is_empty() {
            materials.push(material);
        }
        (materials[0] == material).then_some(contactable)
    })
}

impl ParticleCloud {
    /// `ChParticleCloud::ArchiveOut`, as `{"cloud": {...}}`: the item, the frame, rates, collision model and user load of
    /// each particle, the sample collision model with the surface of `record`, and the flags. C++ leaves out the mass and
    /// inertia of the particles (ChParticleCloud.cpp:770), the fixed flag and the family of the collision model; the
    /// default adds them, the family in a form that the C++ reader refuses, and `compiled_quirks` gives the C++ text.
    /// None for an invalid record, for bodies that are no longer those of the cloud, for a template with several shapes
    /// ([Body::set_collision_model]) and above 2 MiB.
    pub fn to_archive(
        &self,
        world: &System,
        record: &CloudRecord,
        compiled_quirks: bool,
    ) -> Option<String> {
        self.check(world).ok()?;
        if self.template.shapes.is_some() {
            return None;
        }
        let sample = sample_model(&self.template, record.material);
        if sample.is_none() && record.material.is_some() {
            return None;
        }
        let bound = match &sample {
            Some(model) if self.collide => {
                let mut bound = model.clone();
                bound
                    .set_safe_margin(bound_margin(&self.template, model.safe_margin()))
                    .then_some(())?;
                Some(bound)
            }
            _ => sample.clone(),
        };
        let mut seen = Seen::default();
        Writer::document("cloud", |w| {
            w.version(CLOUD, 0);
            w.version(PARTICLES, 0);
            record.item.write(w)?;
            w.objects("particles", &self.particles, |w, slot| {
                // Stop before a large cloud fills the memory.
                w.fits().then_some(())?;
                let body = world.body(slot.body)?;
                let turn = body.reference_to_com.rotation;
                let (dt, dt2) = body.quaternion_derivatives().ok()?;
                let id = w.object_id();
                w.version(PARTICLE, 0);
                w.version(MOVING, 0);
                w.version(class::FRAME, 0);
                w.coordsys("m_csys", body.reference_moving_frame().frame)?;
                for (key, position, rotation) in [
                    ("m_csys_dt", body.velocity, dt * turn),
                    ("m_csys_dtdt", body.acceleration, dt2 * turn),
                ] {
                    w.coordsys(key, Frame { position, rotation })?;
                }
                match &bound {
                    Some(model) => w.object("collision_model", |w| {
                        w.object_id();
                        write_model(w, &mut seen, model, compiled_quirks, ("", id))
                    })?,
                    None => w.null("collision_model"),
                }
                w.vector("UserForce", slot.force)?;
                w.vector("UserTorque", slot.torque)
            })?;
            let key = "particle_collision_model";
            match &sample {
                Some(model) => w.object(key, |w| {
                    w.object_id();
                    write_model(w, &mut seen, model, compiled_quirks, ("", 0))
                })?,
                None => w.null(key),
            }
            w.raw("collide", self.collide);
            w.raw("limit_speed", self.limit_speed);
            for (key, value) in [
                ("max_speed", self.max_speed),
                ("max_wvel", self.max_wvel),
                ("sleep_time", self.sleep_time),
                ("sleep_minspeed", self.sleep_min_speed),
                ("sleep_minwvel", self.sleep_min_wvel),
                // The class never changes it.
                ("sleep_starttime", 0.),
            ] {
                value.is_finite().then(|| w.raw(key, value))?;
            }
            if !compiled_quirks {
                w.number(MASS, self.mass)?;
                w.vector(INERTIA_XX, self.inertia_xx)?;
                w.vector(INERTIA_XY, self.inertia_xy)?;
                w.raw(FIXED, self.fixed);
            }
            Some(())
        })
    }

    /// `ChParticleCloud::ArchiveIn`: take the particles and flags of the text, and its mass, inertia and fixed flag if it
    /// has them; a C++ text has none, and the cloud keeps its own. The text must have the collision shape, envelope and
    /// family of the template of this cloud, or no shape for a template without one; its margin is not used. Returns the
    /// rest of the text, or None with the system and the cloud unchanged.
    pub fn restore_archive(&mut self, world: &mut System, text: &str) -> Option<CloudRecord> {
        self.restore_within(world, text, MAX_PARTICLES)
    }

    /// [Self::restore_archive] of a text with at most `limit` particles.
    pub(crate) fn restore_within(
        &mut self,
        world: &mut System,
        text: &str,
        limit: usize,
    ) -> Option<CloudRecord> {
        self.check(world).ok()?;
        if self.template.shapes.is_some() {
            return None;
        }
        let own = self.template.collision_model();
        let mut next = self.clone();
        let (record, particles) = Reader::document(text, |r, n| {
            r.version(n, CLOUD, 0)?;
            r.version(n, PARTICLES, 0)?;
            let item = ItemRecord::read(r, n)?;
            let mut materials = Vec::new();
            let particles = r.objects(n, "particles", |r, n| {
                read_particle(r, n, own.as_ref(), &mut materials)
            })?;
            let key = "particle_collision_model";
            (read_pointer(r, n, key, own.as_ref(), &mut materials)? == 0).then_some(())?;
            next.collide = n.boolean("collide")?;
            next.limit_speed = n.boolean("limit_speed")?;
            let float =
                |key: &str| Some(n.number(key)? as f32).filter(|v| v.is_finite() && *v >= 0.);
            next.max_speed = float("max_speed")?;
            next.max_wvel = float("max_wvel")?;
            next.sleep_time = float("sleep_time")?;
            next.sleep_min_speed = float("sleep_minspeed")?;
            next.sleep_min_wvel = float("sleep_minwvel")?;
            float("sleep_starttime")?;
            if n.has(MASS) {
                next.mass = n.number(MASS)?;
                next.inertia_xx = r.vector(n, INERTIA_XX)?;
                next.inertia_xy = r.vector(n, INERTIA_XY)?;
                next.fixed = n.boolean(FIXED)?;
            }
            let material = materials.pop().flatten();
            Some((CloudRecord { item, material }, particles))
        })?;
        (particles.len() <= limit).then_some(())?;
        // Every value is checked on a body of its own before the first change of the system.
        next.make(Frame::IDENTITY).ok()?;
        let bodies = particles
            .iter()
            .map(|p| {
                let mut body = next.make(p.frame).ok()?;
                let back = body.reference_to_com.rotation.conjugate();
                body.set_coordsys_dt(p.rate.0, p.rate.1 * back).ok()?;
                body.set_coordsys_dt2(p.rate2.0, p.rate2.1 * back).ok()?;
                (body.validate().is_ok() && p.force.is_finite() && p.torque.is_finite())
                    .then_some(body)
            })
            .collect::<Option<Vec<_>>>()?;
        next.resize(world, particles.len()).ok()?;
        for ((slot, p), from) in next.particles.iter_mut().zip(&particles).zip(&bodies) {
            slot.force = p.force;
            slot.torque = p.torque;
            let body = world.body_mut(slot.body)?;
            body.position = from.position;
            body.orientation = from.orientation;
            body.velocity = from.velocity;
            body.angular_velocity = from.angular_velocity;
            body.acceleration = from.acceleration;
            body.angular_acceleration = from.angular_acceleration;
            body.scatter_qddot = from.scatter_qddot;
            body.rate_along = from.rate_along;
            write_load(world, slot).ok()?;
        }
        *self = next;
        Some(record)
    }

    /// The copy constructor and `Clone` of ChParticleCloud: a new cloud of new bodies with the template, mass, inertia,
    /// flags and number of particles of this one. Its particles are at rest at the origin without user load, and it has no
    /// color or visibility callback, as in C++. The C++ copy leaves its fixed flag without a value
    /// (ChParticleCloud.cpp:257-281); here it is that of this cloud. `Clone` of [ParticleCloud] gives another handle of the
    /// same bodies.
    pub fn duplicate(&self, world: &mut System) -> Result<Self, Error> {
        self.check(world)?;
        let mut copy = Self {
            particles: Vec::new(),
            parked: Vec::new(),
            color: None,
            visibility: None,
            ..self.clone()
        };
        copy.resize(world, self.particles.len())?;
        Ok(copy)
    }
}
