// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Section recovery and equivalent nodal loads from ChElementBeamEuler.

use super::{GenericSection, Load, Motion, Quat, Vec3};

/// Fields at one material station. Position and orientation use world
/// coordinates. The other quantities use the corotating element axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Station {
    pub displacement: Vec3,
    /// Local small-rotation vector in radians.
    pub rotation_vector: Vec3,
    pub position: Vec3,
    pub rotation: Quat,
    /// Elastic force, excluding damping and inertia.
    pub force: Vec3,
    /// Elastic moment about the reference line.
    pub torque: Vec3,
}

// Per-end compressed shape functions. Axial translation and twist are
// linear. The transverse cubic and its slope use Hermite interpolation.
struct Shape {
    axial: f64,
    transverse: f64,
    arm: f64,
    slope: f64,
    bend: f64,
}

fn shapes(length: f64, eta: f64) -> Option<[Shape; 2]> {
    if !(-1.0..=1.).contains(&eta) {
        return None;
    }
    Some([-1., 1.].map(|side| {
        let u = side * eta;
        Shape {
            axial: 0.5 * (1. + u),
            transverse: 0.25 * (1. + u).powi(2) * (2. - u),
            arm: -side * length / 8. * (1. + u).powi(2) * (1. - u),
            slope: side * 1.5 / length * (1. - eta * eta),
            bend: 0.25 * (-1. + 2. * u + 3. * eta * eta),
        }
    }))
}

impl Shape {
    fn interpolate(&self, u: Vec3, r: Vec3) -> (Vec3, Vec3) {
        let v = Vec3::new(
            self.axial * u.x,
            self.transverse * u.y,
            self.transverse * u.z,
        );
        let w = Vec3::new(self.axial * r.x, self.bend * r.y, self.bend * r.z);
        (
            v + self.arm * r.cross(Vec3::X),
            w + self.slope * Vec3::X.cross(u),
        )
    }

    // Transpose of interpolate() for a wrench applied at the station.
    fn project(&self, load: Load) -> Load {
        let Load {
            force: f,
            torque: t,
        } = load;
        Load {
            force: Vec3::new(
                self.axial * f.x,
                self.transverse * f.y,
                self.transverse * f.z,
            ) + self.slope * t.cross(Vec3::X),
            torque: Vec3::new(self.axial * t.x, self.bend * t.y, self.bend * t.z)
                + self.arm * Vec3::X.cross(f),
        }
    }
}

impl GenericSection {
    fn wrench(&self, length: f64, eta: f64, [ua, ra, ub, rb]: [Vec3; 4]) -> (Vec3, Vec3) {
        // The recovery transform in EvaluateSectionForceTorque applies
        // both centroid and shear-center offsets to transverse translation.
        // This differs from Chrono's stiffness assembly.
        let [cy, cz] = self.placement.centroid;
        let [sy, sz] = self.placement.shear_center;
        let c = Vec3::new(0., cy, cz);
        let s = Vec3::new(0., sy, sz);
        let (sin, cos) = self.placement.rotation.sin_cos();
        let rotate =
            |v: Vec3, sin: f64| Vec3::new(v.x, cos * v.y - sin * v.z, sin * v.y + cos * v.z);
        let offset = |r: Vec3| r.cross(c) + r.x * Vec3::X.cross(s);
        let du = rotate((ub + offset(rb)) - (ua + offset(ra)), -sin);
        let a = rotate(ra, -sin);
        let b = rotate(rb, -sin);
        let inv = length.recip();
        let curvature = inv * ((b - a) + 3. * eta * (a + b) - (6. * eta * inv) * Vec3::X.cross(du));
        let gradient = (6. * inv * inv) * (a + b - (2. * inv) * Vec3::X.cross(du));
        let force = rotate(
            Vec3::new(
                self.ea * inv * du.x,
                -self.eiz * gradient.z,
                self.eiy * gradient.y,
            ),
            sin,
        );
        let moment = rotate(
            Vec3::new(
                self.gj * inv * (b.x - a.x),
                self.eiy * curvature.y,
                self.eiz * curvature.z,
            ),
            sin,
        );
        (force, moment + c.cross(force) + Vec3::X * s.cross(force).x)
    }
}

impl Motion {
    /// Interpolate displacement and pose, and recover the elastic
    /// section wrench at `eta` in `[-1, 1]`, from the first end to the second.
    pub fn station(&self, element: usize, eta: f64) -> Option<Station> {
        let e = self.elements.get(element)?;
        let response = &self.responses[element];
        let frame = response.frames[0];
        let [a, b] = shapes(e.length, eta)?;
        let [ua, ra, ub, rb] = response.displacement;
        let (va, wa) = a.interpolate(ua, ra);
        let (vb, wb) = b.interpolate(ub, rb);
        let displacement = va + vb;
        let rotation_vector = wa + wb;
        let position = frame.rotate(displacement + (a.axial * e.rest[0] + b.axial * e.rest[1]));
        let rotation = frame * Quat::from_rotation_vector(rotation_vector)?;
        let (force, torque) = e.section.wrench(e.length, eta, response.displacement);
        (rotation.is_finite()
            && [position, displacement, force, torque]
                .into_iter()
                .all(Vec3::is_finite))
        .then_some(Station {
            displacement,
            rotation_vector,
            position,
            rotation,
            force,
            torque,
        })
    }

    /// Equivalent loads at the two nodes in `member_nodes(element)` order for a
    /// `ChLoadBeamWrench` at `eta` in `[-1, 1]`. As in `ComputeNF` the
    /// six components are projected directly, without a frame rotation.
    pub fn point_load(&self, element: usize, eta: f64, load: Load) -> Option<[Load; 2]> {
        let ends = shapes(self.elements.get(element)?.length, eta)?.map(|n| n.project(load));
        ends.iter().all(Load::finite).then_some(ends)
    }

    /// Uniform force and torque per unit rest length. Uses the same
    /// single midpoint quadrature as `ChLoaderBeamWrenchDistributed`.
    pub fn distributed_load(&self, element: usize, density: Load) -> Option<[Load; 2]> {
        let length = self.elements.get(element)?.length;
        let mut ends = self.point_load(element, 0., density)?;
        for load in &mut ends {
            load.force *= length;
            load.torque *= length;
        }
        ends.iter().all(Load::finite).then_some(ends)
    }
}
