//! Spherical, mate, generic and perfectly plastic bushings from ChLoadsBody.cpp.

use super::{relative, Bushing, Matrix6, Response};
use crate::{
    math::{Frame, Vec3},
    physics::{Body, System},
};

/// `ChLoadCustomMultiple::ComputeJacobian` of a bushing ([Bushing::jacobians]): the generalized force `Q` (per body, the
/// world force in N, then the torque in N·m in the body frame) and the matrices `K = -dQ/dx` and `R = -dQ/dv` on the twelve
/// coordinates, rows and columns in the order of `Q`.
#[derive(Clone, Debug, PartialEq)]
pub struct BushingJacobians {
    pub q: [f64; 12],
    pub stiffness: [[f64; 12]; 12],
    pub damping: [[f64; 12]; 12],
}

/// Terms of a bushing in the system matrix of an implicit step, on twelve degrees of freedom: per body, the world velocity and
/// the angular velocity in the body frame.
pub(crate) struct ImplicitTerms {
    /// `dt R + dt² K`.
    pub matrix: [[f64; 12]; 12],
    /// `dt R v0` over the bodies that are not fixed, for a damper that acts once, otherwise zero.
    pub momentum: [f64; 12],
}

fn valid_frame(frame: Frame) -> bool {
    frame.position.is_finite() && (frame.rotation.norm() - 1.0).abs() <= 1e-10
}

fn valid_body(body: &Body) -> bool {
    !body.is_removed()
        && body.position.is_finite()
        && body.velocity.is_finite()
        && body.angular_velocity.is_finite()
        && body.orientation.is_finite()
        && body.orientation.norm() >= f64::MIN_POSITIVE
}

impl Bushing {
    /// Capture a common world attachment frame in the two local body frames.
    /// Matrix rows and columns use translation XYZ followed by rotation XYZ.
    pub fn new(
        a: usize,
        b: usize,
        frame: Frame,
        stiffness: Matrix6,
        damping: Matrix6,
        bodies: &[Body],
    ) -> Option<Self> {
        if !valid_frame(frame) {
            return None;
        }
        let mount = Self {
            a,
            b,
            local_a: bodies.get(a)?.frame().inverse() * frame,
            local_b: bodies.get(b)?.frame().inverse() * frame,
            stiffness,
            damping,
            neutral: Frame::IDENTITY,
            preload: [0.; 6],
            yield_force: None,
            plastic: Vec3::ZERO,
            consistent_damping: false,
            compiled_quirks: false,
        };
        mount.valid(bodies).then_some(mount)
    }

    /// Check attachment frames, coefficients and the selected constitutive law.
    /// Generic linear bushings allow fully coupled 6×6 matrices. Plasticity
    /// uses independent translating axes with strictly positive yield limits.
    pub fn valid(&self, bodies: &[Body]) -> bool {
        if self.a == self.b
            || !bodies.get(self.a).is_some_and(valid_body)
            || !bodies.get(self.b).is_some_and(valid_body)
            || ![self.local_a, self.local_b, self.neutral]
                .into_iter()
                .all(valid_frame)
            || !self
                .stiffness
                .iter()
                .chain(&self.damping)
                .flatten()
                .chain(&self.preload)
                .all(|x| x.is_finite())
            || !self.plastic.is_finite()
        {
            return false;
        }
        let Some(limit) = self.yield_force else {
            return self.plastic == Vec3::ZERO;
        };
        if !limit.is_finite()
            || limit.x <= 0.
            || limit.y <= 0.
            || limit.z <= 0.
            || self.preload[3..] != [0.; 3]
        {
            return false;
        }
        for i in 0..6 {
            for j in 0..6 {
                let (k, d) = (self.stiffness[i][j], self.damping[i][j]);
                if i == j && i < 3 {
                    if k <= 0. || d < 0. {
                        return false;
                    }
                } else if k != 0. || d != 0. {
                    return false;
                }
            }
        }
        true
    }

    /// `ChLoadBodyBody::GetAbsoluteFrameA` and `GetAbsoluteFrameB`: the attachment frames of A and B in world axes at
    /// the current body states (m and quaternion). None for an invalid mount.
    pub fn absolute_frames(&self, bodies: &[Body]) -> Option<[Frame; 2]> {
        if !self.valid(bodies) {
            return None;
        }
        super::relative::absolute_frames(self, bodies)
    }

    /// Evaluate the local wrench acting on B in its attachment frame. The
    /// returned displacement includes the neutral offset, before subtracting
    /// plastic deformation. This query never changes the plastic history.
    pub fn response(&self, bodies: &[Body]) -> Option<Response> {
        self.trial(bodies).map(|(response, ..)| response)
    }

    fn trial(&self, bodies: &[Body]) -> Option<(Response, Vec3, Frame, Frame)> {
        if !self.valid(bodies) {
            return None;
        }
        let (displacement, rate, a, b) = if self.compiled_quirks {
            // The last ComputeQ of ChLoadBase::Update: the angular velocity of B in its body frame, z, plus the step.
            let mut moved = bodies.to_vec();
            let body = &mut moved[self.b];
            body.angular_velocity += body.orientation.rotate(Vec3::Z) * super::JACOBIAN_DELTA;
            relative(self, &moved)?
        } else {
            relative(self, bodies)?
        };
        let mut plastic = [self.plastic.x, self.plastic.y, self.plastic.z];
        let mut elastic = displacement;
        for i in 0..3 {
            elastic[i] -= plastic[i];
        }
        let mut wrench = [0.; 6];
        for (i, force) in wrench.iter_mut().enumerate() {
            for j in 0..6 {
                *force += self.stiffness[i][j] * elastic[j] + self.damping[i][j] * rate[j];
            }
            *force -= self.preload[i];
            if !force.is_finite() {
                return None;
            }
        }
        if let Some(limit) = self.yield_force {
            // ChLoadBodyBodyBushingPlastic caps the total spring-damper
            // force and resets the elastic extension at the yield surface.
            for (i, yield_force) in [limit.x, limit.y, limit.z].into_iter().enumerate() {
                if wrench[i].abs() > yield_force {
                    wrench[i] = wrench[i].signum() * yield_force;
                    plastic[i] = displacement[i] - wrench[i] / self.stiffness[i][i];
                }
            }
        }
        let next = Vec3::new(plastic[0], plastic[1], plastic[2]);
        if !next.is_finite() {
            return None;
        }
        Some((
            Response {
                displacement,
                rate,
                wrench,
            },
            next,
            a,
            b,
        ))
    }

    /// `ChLoadCustomMultiple::ComputeJacobian` (ChLoad.cpp:419) of the bushing: the generalized force `Q` at the state and
    /// `K = -dQ/dx`, `R = -dQ/dv` by forward differences of 1e-8, on twelve coordinates (per body, the world position or
    /// velocity, then the rotation or angular velocity in the body frame). A rotation is incremented in the body frame as
    /// in ChBody::IntStateIncrement, with the angular velocity in the body frame held. All differences start from one
    /// plastic history. ChLoadBodyBodyBushingPlastic moves its history in each evaluation, so its matrices at the yield
    /// limit depend on the order of the evaluations in C++; inside the limit they agree.
    ///
    /// With [Bushing::compiled_quirks], `R` follows the loop of ChLoad.cpp:449-457: each column adds 1e-8 to its velocity
    /// and subtracts it again, and `1 + 1e-8 - 1e-8` is not 1. The later columns read a velocity one rounding off, which
    /// moves every entry of a column by up to a rounding of the force over 1e-8.
    pub fn jacobians(&self, bodies: &[Body]) -> Option<BushingJacobians> {
        const DELTA: f64 = super::JACOBIAN_DELTA;
        let pair = [
            bodies.get(self.a)?.snapshot(),
            bodies.get(self.b)?.snapshot(),
        ];
        // ComputeJacobian differentiates about the state; only its last evaluation is left behind.
        let local = Self {
            a: 0,
            b: 1,
            compiled_quirks: false,
            ..self.clone()
        };
        let generalized = |bodies: &[Body; 2]| local.generalized(bodies).map(|(q, _)| q);
        let q = generalized(&pair)?;
        // The velocity state of the compiled loop; it lives across the columns of R.
        let mut state = Self::velocity_state([&pair[0], &pair[1]]);
        let (k, r) = crate::fea::jacobian::backward_jacobians(&q, 12, true, DELTA, |j, rate| {
            let (k, axis) = (j / 6, j % 6);
            let unit = [Vec3::X, Vec3::Y, Vec3::Z][axis % 3];
            let mut work = pair.each_ref().map(Body::snapshot);
            let body = &mut work[k];
            match (axis < 3, rate) {
                (true, false) => body.position += unit * DELTA,
                (false, false) => {
                    // Chrono's velocity state holds the angular velocity in the body frame, which stays fixed.
                    let local = body.orientation.conjugate().rotate(body.angular_velocity);
                    body.orientation = (body.orientation
                        * crate::math::Quat::from_axis_angle(unit, DELTA))
                    .normalized();
                    body.angular_velocity = body.orientation.rotate(local);
                }
                // Every column of the compiled loop reads the velocity state that the earlier columns left behind.
                (_, true) if self.compiled_quirks => {
                    state[j] += DELTA;
                    for (body, v) in work.iter_mut().zip(state.as_chunks::<6>().0) {
                        body.velocity = Vec3::new(v[0], v[1], v[2]);
                        body.angular_velocity =
                            body.orientation.rotate(Vec3::new(v[3], v[4], v[5]));
                    }
                    state[j] -= DELTA;
                }
                (true, true) => body.velocity += unit * DELTA,
                (false, true) => {
                    body.angular_velocity += body.orientation.rotate(unit) * DELTA;
                }
            }
            generalized(&work).map(|q| q.to_vec())
        })?;
        let square = |m: Vec<f64>| -> [[f64; 12]; 12] {
            std::array::from_fn(|i| std::array::from_fn(|j| m[12 * i + j]))
        };
        let (stiffness, damping) = (square(k), square(r));
        Some(BushingJacobians {
            q,
            stiffness,
            damping,
        })
    }

    /// `LoadGetStateBlock_w` of the pair: per body, the world velocity, then the angular velocity in the body frame.
    fn velocity_state(pair: [&Body; 2]) -> [f64; 12] {
        let mut state = [0.; 12];
        for (part, body) in state.as_chunks_mut::<6>().0.iter_mut().zip(pair) {
            let (v, w) = (
                body.velocity,
                body.orientation.conjugate().rotate(body.angular_velocity),
            );
            *part = [v.x, v.y, v.z, w.x, w.y, w.z];
        }
        state
    }

    /// The matrix `dt R + dt² K` that ChTimestepperEulerImplicitLinearized adds to the mass matrix, from
    /// [Bushing::jacobians]. A plastic bushing is stiff too (ChLoadBodyBodyBushingPlastic inherits IsStiff): at its yield
    /// limit, a further displacement does not change the force. Without damping, two free bodies then gain energy in C++
    /// and not here, as the C++ matrices at the limit depend on the order of the evaluations.
    pub(crate) fn implicit_terms(&self, bodies: &[Body], dt: f64) -> Option<ImplicitTerms> {
        let jacobians = self.jacobians(bodies)?;
        let pair = [bodies.get(self.a)?, bodies.get(self.b)?];
        let start = Self::velocity_state(pair);
        let mut matrix = [[0.; 12]; 12];
        let mut momentum = [0.; 12];
        for i in 0..12 {
            for j in 0..12 {
                let damper = dt * jacobians.damping[i][j];
                matrix[i][j] = dt * dt * jacobians.stiffness[i][j] + damper;
                // The velocity of a fixed body is data in the force, not an unknown of the solve.
                if self.consistent_damping && !pair[j / 6].fixed {
                    momentum[i] += damper * start[j];
                }
            }
        }
        Some(ImplicitTerms { matrix, momentum })
    }

    /// The generalized force `Q` of `ChLoadCustomMultiple` on a bushing between `bodies[0]` (A) and `bodies[1]` (B),
    /// for a bushing whose indices are 0 and 1: per body, the world force in newtons, then the torque in newton metres
    /// in the body frame. Also the trial plastic deformation of that evaluation.
    pub(crate) fn generalized(&self, bodies: &[Body; 2]) -> Option<([f64; 12], Vec3)> {
        let mut work = bodies.clone();
        for body in &mut work {
            body.clear_loads();
        }
        let plastic = self.apply(&mut work)?;
        let mut q = [0.; 12];
        for (k, body) in work.iter().enumerate() {
            let (force, torque) = body.accumulated_loads();
            let torque = body.orientation.conjugate().rotate(torque);
            q[6 * k..6 * k + 6]
                .copy_from_slice(&[force.x, force.y, force.z, torque.x, torque.y, torque.z]);
        }
        q.iter().all(|v| v.is_finite()).then_some((q, plastic))
    }

    /// Return trial plastic deformation for the caller to commit after a successful step.
    pub(crate) fn apply(&self, bodies: &mut [Body]) -> Option<Vec3> {
        let (response, plastic, a, b) = self.trial(bodies)?;
        let [fx, fy, fz, tx, ty, tz] = response.wrench;
        let force = b.rotation.rotate(Vec3::new(fx, fy, fz));
        let torque = b.rotation.rotate(Vec3::new(tx, ty, tz));
        if !force.is_finite() || !torque.is_finite() {
            return None;
        }
        bodies[self.a].apply_force_at(-force, a.position);
        bodies[self.a].apply_torque(-torque);
        bodies[self.b].apply_force_at(force, b.position);
        bodies[self.b].apply_torque(torque);
        Some(plastic)
    }
}

/// The setters of a registered bushing (a ChLoadBodyBody of [System::add_bushing]).
impl System {
    /// `ChLoadBodyBody::SetApplicationFrameA` and `SetApplicationFrameB`: the attachment frames of bushing `id` in the
    /// axes of bodies A and B (m and quaternion). None, with the bushing unchanged, for an unknown index or a frame
    /// with a non-finite value or a zero quaternion.
    pub fn set_bushing_application_frames(
        &mut self,
        id: usize,
        local_a: Frame,
        local_b: Frame,
    ) -> Option<()> {
        let mut mount = self.bushings.get(id)?.clone();
        if !valid_frame(local_a) || !valid_frame(local_b) {
            return None;
        }
        mount.local_a = local_a;
        mount.local_b = local_b;
        if !mount.valid(self.bodies()) {
            return None;
        }
        self.bushings[id] = mount;
        Some(())
    }

    /// The law of bushing `id`: `SetStiffness`, `SetDamping`, `SetRotationalStiffness` and `SetRotationalDamping` (the
    /// diagonals), `SetStiffnessMatrix` and `SetDampingMatrix`, `NeutralDisplacement`, `SetNeutralForce` and
    /// `SetNeutralTorque` (`preload`) and `SetYield`. The plastic history stays, as in C++. None, with the bushing
    /// unchanged, for an unknown index, a law that [Bushing::valid] refuses, or no yield limit on a bushing that
    /// has yielded.
    pub fn set_bushing_law(
        &mut self,
        id: usize,
        stiffness: Matrix6,
        damping: Matrix6,
        neutral: Frame,
        preload: [f64; 6],
        yield_force: Option<Vec3>,
    ) -> Option<()> {
        let mount = Bushing {
            stiffness,
            damping,
            neutral,
            preload,
            yield_force,
            ..self.bushings.get(id)?.clone()
        };
        if !mount.valid(self.bodies()) {
            return None;
        }
        self.bushings[id] = mount;
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Quat, physics::System};

    const ZERO: Matrix6 = [[0.; 6]; 6];

    fn pair() -> [Body; 2] {
        [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::ZERO).unwrap(),
        ]
    }

    fn plastic(bodies: &[Body]) -> Bushing {
        let mut k = ZERO;
        let mut d = ZERO;
        for i in 0..3 {
            k[i][i] = 10.;
            d[i][i] = 2.;
        }
        let mut b = Bushing::new(0, 1, Frame::IDENTITY, k, d, bodies).unwrap();
        b.yield_force = Some(Vec3::new(3., 4., 5.));
        b
    }

    #[test]
    fn coupled_translation_rotation_damping_and_preload() {
        let mut bodies = pair();
        let mut k = ZERO;
        k[0][0] = 10.;
        k[0][5] = 2.;
        k[5][0] = 2.;
        k[5][5] = 8.;
        let mut d = ZERO;
        d[1][4] = 5.;
        let mut b = Bushing::new(0, 1, Frame::IDENTITY, k, d, &bodies).unwrap();
        b.neutral.position = Vec3::X * 0.1;
        b.preload[0] = 3.;
        bodies[0].position = Vec3::X * 0.4;
        bodies[0].orientation = Quat::from_axis_angle(Vec3::Z, 0.25);
        bodies[0].angular_velocity = Vec3::Y * 2.;
        let result = b.response(&bodies).unwrap();
        assert!((result.wrench[0] - 2.5).abs() < 1e-12);
        assert_eq!(result.wrench[1], 10.);
        assert!((result.wrench[5] - 3.).abs() < 1e-12);
    }

    #[test]
    fn rotated_attachment_applies_opposite_forces_and_moment_arms() {
        let mut bodies = pair();
        let frame = Frame::new(
            Vec3::X,
            Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2),
        );
        let mut k = ZERO;
        k[0][0] = 10.;
        let b = Bushing::new(0, 1, frame, k, ZERO, &bodies).unwrap();
        bodies[0].position = Vec3::Y * 0.2;
        b.apply(&mut bodies).unwrap();
        let mut system = System::default();
        for body in bodies {
            system.add_body(body);
        }
        system.step(0.1).unwrap();
        for (id, sign) in [(0, -1.), (1, 1.)] {
            let body = system.body(id).unwrap();
            assert!((body.velocity - Vec3::Y * (0.2 * sign)).norm() < 1e-12);
            assert!((body.angular_velocity - Vec3::Z * (0.2 * sign)).norm() < 1e-12);
        }
    }

    #[test]
    fn plastic_deformation_only_commits_when_accepted() {
        let mut bodies = pair();
        let mut b = plastic(&bodies);
        bodies[0].position = Vec3::new(0.2, -1., 0.3);
        bodies[0].velocity = Vec3::X;
        let trial = b.response(&bodies).unwrap();
        assert_eq!(trial.wrench, [3., -4., 3., 0., 0., 0.]);
        assert_eq!(b.plastic, Vec3::ZERO);
        let next = b.apply(&mut bodies).unwrap();
        assert_eq!(b.plastic, Vec3::ZERO);
        b.plastic = next;
        assert!((b.plastic - Vec3::new(-0.1, -0.6, 0.)).norm() < 1e-12);
        bodies[0].position = b.plastic;
        bodies[0].velocity = Vec3::ZERO;
        assert_eq!(b.response(&bodies).unwrap().wrench, [0.; 6]);
    }

    #[test]
    fn rejects_unsupported_plastic_coefficients_and_invalid_frames() {
        let bodies = pair();
        let mut b = plastic(&bodies);
        b.stiffness[2][1] = 1.;
        assert!(!b.valid(&bodies));
        b.stiffness[2][1] = 0.;
        b.damping[4][4] = 1.;
        assert!(!b.valid(&bodies));
        b.damping[4][4] = 0.;
        b.stiffness[0][0] = 0.;
        assert!(!b.valid(&bodies));
        let mut b = plastic(&bodies);
        b.yield_force = Some(Vec3::X);
        assert!(!b.valid(&bodies));
        let invalid = Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.),
        };
        assert!(Bushing::new(0, 1, invalid, ZERO, ZERO, &bodies).is_none());
        assert!(Bushing::new(0, 0, Frame::IDENTITY, ZERO, ZERO, &bodies).is_none());
    }

    #[test]
    fn compiled_damping_follows_the_column_loop_with_a_stored_velocity() {
        const DELTA: f64 = crate::loads::JACOBIAN_DELTA;
        let mut bodies = pair();
        let (mut k, mut d) = (ZERO, ZERO);
        for i in 0..6 {
            k[i][i] = 10. + i as f64;
            d[i][i] = 2. + 0.5 * i as f64;
        }
        (k[0][4], k[4][0], d[1][3], d[3][1]) = (1.5, 1.5, 0.75, 0.75);
        let frame = Frame::new(
            Vec3::new(0.25, 0., 0.25),
            Quat::from_axis_angle(Vec3::Y, 0.3),
        );
        let plain = Bushing::new(0, 1, frame, k, d, &bodies).unwrap();
        bodies[0].position = Vec3::new(0.1, -0.2, 0.05);
        // A power of two is the value where `v + 1e-8 - 1e-8` is not `v`: the sum is rounded to a coarser grid.
        bodies[0].velocity = Vec3::new(1024., -512., 256.);
        bodies[0].angular_velocity = Vec3::new(128., 64., -2048.);
        bodies[1].velocity = Vec3::new(-1., 2., 4096.);
        bodies[1].angular_velocity = Vec3::new(512., -1024., 32.);
        let quirks = Bushing {
            compiled_quirks: true,
            ..plain.clone()
        };
        // The R loop of ChLoad.cpp:449-457 on one velocity state: add 1e-8 to column i, evaluate, subtract it again.
        let pair = [bodies[0].snapshot(), bodies[1].snapshot()];
        let q0 = plain.generalized(&pair).unwrap().0;
        let mut state = Bushing::velocity_state([&pair[0], &pair[1]]);
        let mut expected = [[0.; 12]; 12];
        let mut older = [[0.; 12]; 12];
        for i in 0..12 {
            state[i] += DELTA;
            let mut work = pair.each_ref().map(Body::snapshot);
            for (body, v) in work.iter_mut().zip(state.as_chunks::<6>().0) {
                body.velocity = Vec3::new(v[0], v[1], v[2]);
                body.angular_velocity = body.orientation.rotate(Vec3::new(v[3], v[4], v[5]));
            }
            state[i] -= DELTA;
            let q1 = plain.generalized(&work).unwrap().0;
            for row in 0..12 {
                expected[row][i] = (q1[row] - q0[row]) * (-1.0 / DELTA);
                older[row][i] = -(q1[row] - q0[row]) / DELTA;
            }
        }
        let (with, without) = (
            quirks.jacobians(&bodies).unwrap(),
            plain.jacobians(&bodies).unwrap(),
        );
        assert_eq!(with.damping, expected);
        assert_ne!(with.damping, without.damping);
        assert_eq!((&with.q, &with.stiffness), (&without.q, &without.stiffness));
        // The division of the older form differs from the product of ChLoad.cpp by a rounding.
        for (x, y) in with.damping.iter().flatten().zip(older.iter().flatten()) {
            assert!((x - y).abs() <= 4. * f64::EPSILON * x.abs().max(y.abs()));
        }
    }
}
