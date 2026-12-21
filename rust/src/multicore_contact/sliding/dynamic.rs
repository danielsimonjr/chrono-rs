//! Finite box inertia for the matrix-free multicore contact solve.
use super::{Ball, Boundaries, Motion, Resistance, Sliding, Solution, Wall};
use crate::{
    math::{Quat, Vec3},
    mbd_matrix::{Matrix, Matrix33},
    multicore_contact::spheres::FixedBox,
};

/// A free rigid body with one centered box shape. Inertia may represent
/// a nonuniform body. Center, velocity and angular velocity are world
/// vectors. Orientation maps the local shape and inertia axes to world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DynamicBox {
    pub shape: FixedBox,
    pub orientation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub mass: f64,
    /// Diagonal of the center-of-mass inertia tensor in local coordinates.
    pub inertia: Vec3,
    /// Signed off-diagonal entries in XY, XZ, YZ order, as in SetInertiaXY.
    pub inertia_xy: Vec3,
}

#[derive(Clone, Copy)]
pub(super) struct Mobility {
    inverse_mass: f64,
    rotation: Quat,
    inverse_local: Matrix33,
}

impl Mobility {
    pub(super) fn apply(self, impulse: Motion) -> Motion {
        let local = self.rotation.conjugate().rotate(impulse.angular);
        Motion {
            linear: impulse.linear * self.inverse_mass,
            angular: self.rotation.rotate(self.inverse_local * local),
        }
    }
}

// Scale to unit diagonal before Cholesky. A raw determinant can overflow
// or underflow even for a well-conditioned, invertible inertia tensor.
fn inverse(diag: Vec3, off: Vec3) -> Option<Matrix33> {
    if !diag.is_finite() || !off.is_finite() || diag.x <= 0. || diag.y <= 0. || diag.z <= 0. {
        return None;
    }
    let (x, y, z) = (diag.x.sqrt(), diag.y.sqrt(), diag.z.sqrt());
    let u = off.x / x / y;
    let v = off.y / x / z;
    let p = (1. - u * u).sqrt();
    let t = (off.z / y / z - u * v) / p;
    let q = (1. - v * v - t * t).sqrt();
    if !(p > 0. && q > 0.) {
        return None;
    }
    let inv_l = Matrix([
        [1. / x, 0., 0.],
        [-u / p / x, 1. / p / y, 0.],
        [(t * u / p - v) / q / x, -t / p / q / y, 1. / q / z],
    ]);
    let result = inv_l.transpose() * inv_l;
    result
        .0
        .as_flattened()
        .iter()
        .all(|v| v.is_finite())
        .then_some(result)
}

impl DynamicBox {
    fn free(self, dt: f64, gravity: Vec3) -> Option<(Mobility, Motion)> {
        if !self.mass.is_finite()
            || self.mass <= 0.
            || !self.mass.recip().is_finite()
            || !self.angular_velocity.is_finite()
        {
            return None;
        }
        let rotation = self.orientation.normalized();
        let inverse_local = inverse(self.inertia, self.inertia_xy)?;
        // ChBody::VariablesFbLoadForces subtracts the local gyroscopic
        // torque from the applied torque at the incoming configuration.
        let w = rotation.conjugate().rotate(self.angular_velocity);
        let gyro = w.cross(Matrix33::symmetric(self.inertia, self.inertia_xy) * w);
        let angular = rotation.rotate(w - inverse_local * (gyro * dt));
        Some((
            Mobility {
                inverse_mass: self.mass.recip(),
                rotation,
                inverse_local,
            },
            Motion {
                linear: self.velocity + gravity * dt,
                angular,
            },
        ))
    }
}

impl Sliding {
    /// Couple one free, full-inertia box to the spheres, including
    /// sphere-sphere contacts. Positive mass and a symmetric positive
    /// definite body-local inertia are required. The same staged solve
    /// handles all impulses, including the optional resistance pass.
    /// The box and spheres advance together or remain unchanged on error.
    pub fn step_dynamic(
        self,
        balls: &mut [Ball],
        body: &mut DynamicBox,
        resistance: Option<Resistance>,
        dt: f64,
        workers: usize,
    ) -> Option<Solution> {
        let (mobility, free) = body.free(dt, self.settings.gravity)?;
        let mut walls = [Wall {
            shape: body.shape,
            orientation: body.orientation,
            velocity: free.linear,
        }];
        let (result, motion) = self.advance(
            balls,
            Boundaries {
                walls: &mut walls,
                spin: &[free.angular],
                mobile: Some(mobility),
            },
            resistance,
            dt,
            workers,
        )?;
        body.shape = walls[0].shape;
        body.orientation = walls[0].orientation;
        body.velocity = motion.linear;
        body.angular_velocity = motion.angular;
        Some(result)
    }
}
