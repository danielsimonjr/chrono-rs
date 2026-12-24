//! Read-only prediction under constant world velocities.
use super::{Body, CollisionMesh, Frame, Quat, System, Vec3};
use crate::geometry::{closest_triangle_cores, RotationSweepError};
use RotationSweepError::InvalidInput;

/// Physical offset-surface witnesses at the upper contact time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImpactWitness {
    pub point_a: Vec3,
    pub point_b: Vec3,
    /// Unit world direction from the first core triangle to the second.
    pub normal: Vec3,
    /// Signed physical gap (negative inside).
    pub depth: f64,
    /// Velocity of the second witness minus that of the first, in world axes.
    pub relative_velocity: Vec3,
}

/// First impact of two assigned rigid mesh colliders under prescribed motion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshImpactPrediction {
    /// Earliest possible contact in elapsed seconds from the current state.
    pub lower: f64,
    /// Confirmed contact in elapsed seconds from the current state.
    pub upper: f64,
    /// Original triangle IDs in query order.
    pub faces: [usize; 2],
    /// Predicted center-of-mass frames at the upper time in query order.
    pub frames: [Frame; 2],
    /// Absent for intersecting cores or an indeterminate closest direction.
    pub witness: Option<ImpactWitness>,
}

struct Motion {
    mesh: CollisionMesh,
    start: Frame,
    velocity: Vec3,
    omega: Vec3,
}

pub(super) fn mesh_about_com(body: &Body) -> Result<CollisionMesh, RotationSweepError> {
    let mesh = body.mesh.as_ref().ok_or(InvalidInput)?;
    // A displaced reference origin follows an arc, not a straight line.
    // Bake its attachment into the vertices and turn about the COM.
    let mesh = if body.reference_to_com == Frame::IDENTITY {
        mesh.clone()
    } else {
        let points = mesh
            .vertices()
            .iter()
            .map(|&p| body.reference_to_com.transform_point(p))
            .collect();
        CollisionMesh::from_nodes(points, mesh.faces().to_vec()).ok_or(InvalidInput)?
    };
    Ok(mesh)
}

impl Motion {
    fn new(body: &Body) -> Result<Self, RotationSweepError> {
        let mesh = mesh_about_com(body)?;
        let (velocity, omega) = if body.fixed {
            (Vec3::ZERO, Vec3::ZERO)
        } else {
            body.limited_velocities()
        };
        Ok(Self {
            mesh,
            start: body.frame(),
            velocity,
            omega,
        })
    }

    fn at(&self, t: f64) -> Frame {
        let dq = Quat::from_axis_angle(self.omega, self.omega.norm() * t);
        Frame::new(
            self.start.position + t * self.velocity,
            dq * self.start.rotation,
        )
    }

    fn face(&self, id: usize, rotation: Quat) -> [Vec3; 3] {
        self.mesh.faces()[id].map(|i| rotation.rotate(self.mesh.vertices()[i]))
    }
}

fn witness(
    a: &Motion,
    b: &Motion,
    hit: &MeshImpactPrediction,
    radii: [f64; 2],
) -> Option<ImpactWitness> {
    // Use arms relative to A while computing the closest pair so a large
    // common translation does not erase angular velocity contributions.
    let origin = hit.frames[0].position;
    let offset = (b.start.position - a.start.position) + hit.upper * (b.velocity - a.velocity);
    let first = a.face(hit.faces[0], hit.frames[0].rotation);
    let second = b
        .face(hit.faces[1], hit.frames[1].rotation)
        .map(|p| p + offset);
    let [ca, cb] = closest_triangle_cores(first, second)?;
    let distance = (cb - ca).norm();
    if !distance.is_normal() {
        return None;
    }
    let normal = (cb - ca) / distance;
    let pa = ca + radii[0] * normal;
    let pb = cb - radii[1] * normal;
    let point_a = origin + pa;
    let point_b = origin + pb;
    let relative_velocity =
        (b.velocity - a.velocity) + b.omega.cross(pb - offset) - a.omega.cross(pa);
    let depth = distance - (radii[0] + radii[1]);
    if !point_a.is_finite() || !point_b.is_finite() || !relative_velocity.is_finite() {
        return None;
    }
    Some(ImpactWitness {
        point_a,
        point_b,
        normal,
        relative_velocity,
        depth,
    })
}

impl System {
    /// Predict the first physical mesh contact over `dt` seconds. The
    /// tolerance is a fraction of that interval in `(0, 1]`. Both bodies
    /// need indexed meshes with a positive combined sweep radius.
    ///
    /// Uses current speed-limited world velocities, reference attachments,
    /// fixed flags and mutual family masks. Fixed pairs and filtered pairs
    /// return no hit. The query ignores forces, gyroscopic changes, joints,
    /// solver envelopes and discrete winding rules. No time step, solver
    /// history or stored contact reports are changed.
    pub fn mesh_impact(
        &self,
        first: usize,
        second: usize,
        dt: f64,
        tolerance: f64,
    ) -> Result<Option<MeshImpactPrediction>, RotationSweepError> {
        if first == second || !dt.is_finite() || dt <= 0. {
            return Err(InvalidInput);
        }
        if !(tolerance > 0. && tolerance <= 1.) {
            return Err(InvalidInput);
        }
        let a = self.body(first).ok_or(InvalidInput)?;
        let b = self.body(second).ok_or(InvalidInput)?;
        for body in [a, b] {
            body.validate().map_err(|_| InvalidInput)?;
            if body.mesh.is_none() {
                return Err(InvalidInput);
            }
        }
        let radii = [a.mesh_sweep_radius, b.mesh_sweep_radius];
        let radius = radii[0] + radii[1];
        if !radius.is_finite() || radius <= 0. {
            return Err(InvalidInput);
        }
        if (a.fixed && b.fixed)
            || a.partners() & (1 << b.family) == 0
            || b.partners() & (1 << a.family) == 0
        {
            return Ok(None);
        }
        let (a, b) = (Motion::new(a)?, Motion::new(b)?);
        let Some(impact) = a.mesh.sweep_rotation(
            &b.mesh,
            [a.start, b.start],
            [a.velocity * dt, b.velocity * dt],
            [a.omega * dt, b.omega * dt],
            radii,
            tolerance,
        )?
        else {
            return Ok(None);
        };
        let upper = dt * impact.upper;
        let frames = [a.at(upper), b.at(upper)];
        if frames
            .iter()
            .any(|f| !f.position.is_finite() || !f.rotation.is_finite())
        {
            return Err(InvalidInput);
        }
        let mut hit = MeshImpactPrediction {
            lower: dt * impact.lower,
            upper,
            faces: impact.faces,
            frames,
            witness: None,
        };
        hit.witness = witness(&a, &b, &hit, radii);
        Ok(Some(hit))
    }
}
