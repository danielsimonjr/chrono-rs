//! Shared grain and boundary contact laws. A step reads the committed
//! shear springs and writes a separate map for the trial contacts.
use super::{
    material::Effective, Contact, ContactGeometry, Cylinder, Error, Friction, Mesh, Sphere, Vec3,
};
use std::collections::BTreeMap;

pub(super) struct ContactLoad {
    pub(super) tangent: Vec3,
    pub(super) force: Vec3,
    pub(super) shear_torque: Vec3,
    pub(super) rolling_torque: Vec3,
    // The normal force before attraction, for the contact records.
    pub(super) normal: Vec3,
    // v_rot and t_collision of the material-based pair kernel.
    pub(super) rolling_velocity: Vec3,
    pub(super) collision_time: f64,
}

// Schwartz resistance from ChDemHelpers.cuh::computeRollingAngAcc. The
// double cross product removes relative twist about the contact normal.
fn rolling_torque(
    coefficient: f64,
    load: f64,
    arm: Vec3,
    relative_spin: Vec3,
) -> Result<Vec3, Error> {
    if coefficient == 0. {
        return Ok(Vec3::ZERO);
    }
    let velocity = relative_spin.cross(arm);
    let speed = velocity.norm();
    if !speed.is_finite() {
        return Err(Error::NonFinite);
    }
    if speed < 1e-4 {
        return Ok(Vec3::ZERO);
    }
    Ok(arm.cross(velocity / speed) * (coefficient * load.abs()))
}

impl Friction {
    // ChDemHelpers.cuh projects the spring onto the current contact plane.
    // Sliding resets its extension to match the capped total force.
    fn multi_step(
        self,
        displacement: &mut Vec3,
        normal: Vec3,
        slip: Vec3,
        effective_mass: f64,
        hertz: f64,
        load: f64,
    ) -> Result<Vec3, Error> {
        *displacement -= normal * displacement.dot(normal);
        let damper = slip * (self.damping * effective_mass);
        let mut force = -hertz * (*displacement * self.stiffness + damper);
        let magnitude = force.norm();
        let limit = self.coefficient * load.abs();
        if !magnitude.is_finite() || !limit.is_finite() {
            return Err(Error::NonFinite);
        }
        if magnitude > limit {
            force *= limit / magnitude;
            *displacement = -(force / hertz + damper) / self.stiffness;
        }
        if !displacement.is_finite() {
            return Err(Error::NonFinite);
        }
        Ok(force)
    }
}

// mM / (m + M), avoiding overflow in the product or sum.
pub(super) fn reduced_mass(m: f64, other: f64) -> f64 {
    let smaller = m.min(other);
    smaller / (1. + smaller / m.max(other))
}

pub(super) struct ContactSolver<'a> {
    pub radius: f64,
    pub mass: f64,
    pub stiffness: f64,
    pub damping: f64,
    pub friction: Option<Friction>,
    pub multi_step: bool,
    pub rolling: [f64; 2],
    pub mesh_rolling: f64,
    // False in the frictionless mode, where the C++ kernels skip rolling
    // resistance with the friction branch.
    pub frictional: bool,
    pub attraction: [f64; 2],
    // Adhesion of mesh contacts when set apart from the walls (N).
    pub mesh_attraction: Option<f64>,
    pub materials: Option<([Effective; 2], f64)>,
    // The law of mesh contacts when a mesh material is set.
    pub mesh_effective: Option<Effective>,
    // Pair, wall and mesh coefficients when set apart.
    pub surfaces: Option<[super::SurfaceCoefficients; 3]>,
    pub dt: f64,
    pub spins: &'a [Vec3],
    pub cylinders: &'a [Cylinder],
    pub spheres: &'a [Sphere],
    pub meshes: &'a [Mesh],
    pub history: &'a BTreeMap<Contact, Vec3>,
    pub next_history: &'a mut BTreeMap<Contact, Vec3>,
    // Contact durations of the material-based law (s).
    pub durations: &'a BTreeMap<Contact, f64>,
    pub next_durations: &'a mut BTreeMap<Contact, f64>,
}

impl ContactSolver<'_> {
    pub(super) fn contact(
        &mut self,
        key: Contact,
        geometry: ContactGeometry,
    ) -> Result<ContactLoad, Error> {
        let ContactGeometry {
            normal,
            overlap,
            relative,
            arm,
            surface_rotation,
        } = geometry;
        let (grain, other) = match key {
            Contact::Pair(i, j) => (i, self.spins[j]),
            Contact::Wall(i, _)
            | Contact::Cylinder(i, _)
            | Contact::Sphere(i, _)
            | Contact::Mesh(i, _) => (i, Vec3::ZERO),
        };
        let mine = self.spins[grain];
        // Boundary rotation is already in the relative speed or slip. The angular
        // velocity is needed separately for rolling resistance.
        let rolling_spin = match key {
            Contact::Cylinder(_, id) => Vec3::Z * self.cylinders[id].spin,
            Contact::Sphere(_, id) => self.spheres[id].angular_velocity,
            Contact::Mesh(_, id) => self.meshes[id].angular_velocity,
            _ => other,
        };
        let wall = usize::from(!matches!(key, Contact::Pair(..)));
        let coefficient = if !self.frictional {
            0.
        } else if matches!(key, Contact::Mesh(..)) {
            self.mesh_rolling
        } else {
            self.rolling[wall]
        };
        let attraction = match (key, self.mesh_attraction) {
            (Contact::Mesh(..), Some(force)) => force,
            _ => self.attraction[wall],
        };
        let surface = match key {
            Contact::Pair(..) => 0,
            Contact::Mesh(..) => 2,
            _ => 1,
        };
        let (stiffness, damping, friction_law) = match self.surfaces {
            Some(s) => (
                s[surface].normal_stiffness,
                s[surface].normal_damping,
                s[surface].friction_law(),
            ),
            None => (self.stiffness, self.damping, self.friction),
        };
        let speed = relative.dot(normal);
        let mut effective_mass = if wall == 1 { self.mass } else { self.mass / 2. };
        let mut scale_radius = self.radius;
        let mut spring_sign = 1.;
        if let Contact::Sphere(_, id) = key {
            let sphere = self.spheres[id];
            if self.materials.is_some() {
                effective_mass = reduced_mass(self.mass, sphere.mass);
            }
            scale_radius = (self.radius + sphere.radius) / 2.;
            if sphere.outward {
                spring_sign = -1.;
            }
        }
        let mesh_contact = matches!(key, Contact::Mesh(..));
        if let Contact::Mesh(_, id) = key {
            effective_mass = reduced_mass(self.mass, self.meshes[id].mass);
        }
        let (load, friction, hertz) = if let Some((properties, mu)) = self.materials {
            let effective_radius = if wall == 1 {
                self.radius
            } else {
                self.radius / 2.
            };
            // Reversing the spring must leave the damping term unchanged.
            let law = match (key, self.mesh_effective) {
                (Contact::Mesh(..), Some(mesh)) => mesh,
                _ => properties[wall],
            };
            let (load, friction) = law.response(
                effective_radius,
                effective_mass,
                overlap,
                spring_sign * speed,
                mu,
            )?;
            (spring_sign * load, friction, 1.)
        } else {
            let scale = (overlap / scale_radius).sqrt();
            let load =
                scale * (spring_sign * stiffness * overlap - damping * effective_mass * speed);
            (load, friction_law, scale)
        };
        // ChDemSMCtrimesh.cu limits friction and rolling after adhesion.
        // Other surfaces and grains use the original compression load.
        let normal_load = load - attraction;
        let load = if mesh_contact { normal_load } else { load };
        // The material-based law waits one collision time before rolling
        // resistance acts on grain pairs, walls, planes and cylinders.
        let (rolling_acts, collision_time) = match (self.materials, key) {
            (
                Some((properties, _)),
                Contact::Pair(..) | Contact::Wall(..) | Contact::Cylinder(..),
            ) => {
                let duration = self.durations.get(&key).copied().unwrap_or(0.) + self.dt;
                self.next_durations.insert(key, duration);
                let (radius, mass, pi) = if wall == 1 {
                    (self.radius, self.mass, super::record::BOUNDARY_PI)
                } else {
                    (self.radius / 2., self.mass / 2., super::record::PAIR_PI)
                };
                let law = properties[wall];
                let time = super::record::collision_time(law.e, radius, law.beta, mass, pi);
                let acts = super::record::rolling_acts(law.e, radius, law.beta, mass, duration, pi);
                (acts, time.unwrap_or(0.))
            }
            _ => (true, 0.),
        };
        let rolling = if rolling_acts {
            rolling_torque(coefficient, load, arm, rolling_spin - mine)?
        } else {
            Vec3::ZERO
        };
        let mut result = ContactLoad {
            tangent: Vec3::ZERO,
            force: normal * normal_load,
            shear_torque: Vec3::ZERO,
            rolling_torque: rolling,
            normal: normal * load,
            // v_rot = (omega_other - omega_mine) x (contact point - centre)
            // of the pair kernel; boundaries record none.
            rolling_velocity: if self.materials.is_some()
                && rolling_acts
                && coefficient != 0.
                && wall == 0
            {
                (rolling_spin - mine).cross(-arm)
            } else {
                Vec3::ZERO
            },
            collision_time,
        };
        let Some(f) = friction.filter(|f| f.coefficient > 0.) else {
            return Ok(result);
        };
        let slip = relative - normal * speed + (mine + other).cross(arm) - surface_rotation;
        let tangent = if self.multi_step {
            // Faces of the same mesh share one spring. A second hit in
            // this step must see the displacement left by the first face.
            let previous = if mesh_contact {
                self.next_history
                    .get(&key)
                    .or_else(|| self.history.get(&key))
            } else {
                self.history.get(&key)
            };
            let mut displacement = previous.copied().unwrap_or(Vec3::ZERO) + slip * self.dt;
            let tangent =
                f.multi_step(&mut displacement, normal, slip, effective_mass, hertz, load)?;
            self.next_history.insert(key, displacement);
            tangent
        } else {
            let magnitude = slip.norm();
            if !magnitude.is_finite() {
                return Err(Error::NonFinite);
            }
            if magnitude == 0. {
                return Ok(result);
            }
            let resistance = hertz * (f.stiffness * self.dt + f.damping * effective_mass);
            -slip * resistance.min(f.coefficient * load.abs() / magnitude)
        };
        result.force += tangent;
        result.tangent = tangent;
        // The mesh kernel uses the overlap midpoint for slip but the
        // full grain radius for its tangential force moment.
        let lever = if mesh_contact {
            -normal * self.radius
        } else {
            arm
        };
        result.shear_torque = lever.cross(tangent);
        Ok(result)
    }
}
